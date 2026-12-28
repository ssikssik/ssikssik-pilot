from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.alert_presentation import lane_change_wait_text
from openpilot.selfdrive.selfdrived.lane_change_events import outermost_navi_lane_wait, pre_lane_change_event

LCD = log.LaneChangeDirection
E = log.OnroadEvent.EventName


def _cs(available=True, lane=1, count=5, left_blinker=False, right_blinker=False):
  return NS(
    vehicleNaviAvailable=available,
    vehicleNaviCurrentLane=lane,
    vehicleNaviLaneCount=count,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
  )


def test_suppresses_idle_outermost_navi_lane_wait_only():
  fn = outermost_navi_lane_wait
  # Replays 0000049c--21: lane 1/5 or 1/4, fork left, no blinker -> suppressed.
  assert fn(_cs(True, 1, 5, False, False), LCD.left) is True
  assert fn(_cs(True, 1, 4, False, False), LCD.left) is True
  assert fn(_cs(True, 4, 4, False, False), LCD.right) is True
  # Manual blinker keeps the alert.
  assert fn(_cs(True, 1, 5, True, False), LCD.left) is False
  assert fn(_cs(True, 4, 4, False, True), LCD.right) is False
  # Interior lanes keep the alert.
  assert fn(_cs(True, 2, 4, False, False), LCD.left) is False
  assert fn(_cs(True, 3, 4, False, False), LCD.right) is False
  # Unavailable or unknown navi keeps the alert.
  assert fn(_cs(False, 1, 5, False, False), LCD.left) is False
  assert fn(_cs(True, 0, 0, False, False), LCD.left) is False
  assert fn(_cs(True, 1, 15, False, False), LCD.left) is False
  assert fn(_cs(True, 1, 5, False, False), LCD.none) is False


@pytest.mark.parametrize("side, event", [("left", E.preLaneChangeLeft), ("right", E.preLaneChangeRight)])
def test_wait_direction_is_independent_of_control_and_checks_only_the_selected_side(side, event):
  cs = car.CarState.new_message()
  model = log.ModelDataV2.new_message()
  model.meta.laneChangeState = 'preLaneChange'
  model.meta.laneChangeAlertDirection = side
  with log.ModelDataV2.from_bytes(model.to_bytes()) as received:
    meta = received.meta
    assert meta.laneChangeDirection == LCD.none
    cs.leftBlindspot, cs.rightBlindspot = side == 'right', side == 'left'
    assert pre_lane_change_event(cs, meta) == event
    # The selected blind spot may be occupied only in the very first sample.
    cs.leftBlindspot, cs.rightBlindspot = side == 'left', side == 'right'
    assert pre_lane_change_event(cs, meta) == E.laneChangeBlocked
    cs.leftBlindspot = cs.rightBlindspot = False
    assert pre_lane_change_event(cs, meta) == event
    assert meta.laneChangeDirection == LCD.none


def test_alert_direction_respects_outermost_suppression_after_blindspot_check():
  cs = car.CarState.new_message(vehicleNaviAvailable=True, vehicleNaviCurrentLane=1, vehicleNaviLaneCount=4)
  meta = log.ModelDataV2.new_message().meta
  meta.laneChangeAlertDirection = LCD.left
  assert pre_lane_change_event(cs, meta) is None
  cs.leftBlindspot = True
  assert pre_lane_change_event(cs, meta) == E.laneChangeBlocked
  cs.leftBlindspot, cs.leftBlinker = False, True
  assert pre_lane_change_event(cs, meta) == E.preLaneChangeLeft


@pytest.mark.parametrize(("value", "valid", "text"), [
  (log.LaneChangeWaitReason.steering, True, "운전자 조향 입력 대기"),
  (log.LaneChangeWaitReason.steering, False, "변경 조건 확인 중"),
  (log.LaneChangeWaitReason.none, True, "변경 조건 확인 중"),
  (65535, True, "변경 조건 확인 중"),
])
def test_serialized_reason_requires_current_known_model_data(value, valid, text):
  class Messages(dict):
    def all_checks(self, services):
      return valid and services == ["modelV2"]

  model = log.ModelDataV2.new_message()
  model.meta.laneChangeWaitReason = value
  with log.ModelDataV2.from_bytes(model.to_bytes()) as reader:
    assert lane_change_wait_text(Messages(modelV2=reader)) == text


def test_legacy_wait_uses_only_a_known_control_direction():
  cs = car.CarState.new_message(rightBlinker=True, leftBlindspot=True)
  meta = log.ModelDataV2.new_message().meta
  # Missing enum fields from older logs read as none. A lamp is not a reliable request.
  assert pre_lane_change_event(cs, meta) is None
  meta.laneChangeDirection = LCD.left
  assert pre_lane_change_event(cs, meta) == E.laneChangeBlocked
  meta.laneChangeDirection = LCD.right
  assert pre_lane_change_event(cs, meta) == E.preLaneChangeRight
