from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.car.cruise import VCruiseSsikssik
from openpilot.selfdrive.ssikssik import ssikssik_man_input
from openpilot.selfdrive.ssikssik.ssikssik_functions import SsikssikPlanner, XState


class SubMaster(dict):
  def __init__(self, *, seen=True, valid=True, alive=True, age=0.05, speed=50):
    event = log.Event.new_message()
    event.init('carrotMan')
    event.carrotMan.desiredSpeed = speed
    super().__init__(carrotMan=event.carrotMan, carState=SimpleNamespace(leftBlinker=False))
    self.seen = {'carrotMan': seen}
    self.valid = {'carrotMan': valid}
    self.alive = {'carrotMan': alive}
    self.recv_time = {'carrotMan': 100.0 - age}


@pytest.fixture(autouse=True)
def clock(monkeypatch):
  monkeypatch.setattr(ssikssik_man_input.time, 'monotonic', lambda: 100.0)


def planner():
  value = SsikssikPlanner.__new__(SsikssikPlanner)
  value.signal_detection_suspended = False
  value.trafficState_ssikssik = 0
  value.soft_hold_active = 0
  value.xState = XState.e2eCruise
  return value


@pytest.mark.parametrize('overrides', [
  {'seen': False, 'speed': 0},  # Uploaded IONIQ 5: alive/valid defaults were true.
  {'seen': False, 'speed': 50},
  {'valid': False},
  {'alive': False},
  {'age': 1.001},
  {'age': -0.01},
  {'speed': 0},
  {'speed': -1},
  {'speed': 251},
])
def test_unusable_navigation_cannot_reduce_set_speed(overrides):
  sm = SubMaster(**overrides)
  value = planner()
  for cruise_speed in (21.0, 32.0, 50.0):
    assert value._update_ssikssik_man(sm, 20.0, cruise_speed) == (cruise_speed, False)


@pytest.mark.parametrize('speed, expected', [(1, 1), (30, 30), (50, 50), (250, 80)])
def test_received_navigation_preserves_existing_speed_cap(speed, expected):
  assert planner()._update_ssikssik_man(SubMaster(speed=speed), 60, 80) == (expected, False)


def test_navigation_loss_clears_turn_and_red_signal_state_and_recovers():
  sm = SubMaster(speed=30)
  sm['carState'].leftBlinker = True
  sm['carrotMan'].activeCarrot = 3
  sm['carrotMan'].xDistToTurn = 50
  sm['carrotMan'].atcType = 'turn left'
  sm['carrotMan'].trafficState = 1
  value = planner()
  assert value._update_ssikssik_man(sm, 60, 80) == (30, True)
  assert value.ssikssik_stay_stop

  sm.recv_time['carrotMan'] = 98.9
  assert value._update_ssikssik_man(sm, 60, 80) == (80, False)
  assert not value.ssikssik_stay_stop
  assert value.trafficState_ssikssik == value.activeCarrot == value.xDistToTurn == 0
  assert value.atcType == ''
  assert value.xState == XState.e2eCruise

  sm.recv_time['carrotMan'] = 99.95
  assert value._update_ssikssik_man(sm, 60, 80) == (30, True)


def test_navigation_loss_does_not_cancel_model_stop():
  value = planner()
  value.xState = XState.e2eStop
  assert value._update_ssikssik_man(SubMaster(seen=False), 20, 50) == (50, False)
  assert value.xState == XState.e2eStop


def test_cruise_helper_drops_stale_speed_and_commands_then_recovers():
  value = VCruiseSsikssik.__new__(VCruiseSsikssik)
  sm = SubMaster(speed=30)
  sm['carrotMan'].nRoadLimitSpeed = 40
  sm['carrotMan'].carrotCmdIndex = 7
  sm['carrotMan'].carrotCmd = 'SPEED'
  sm['carrotMan'].carrotArg = '30'
  value._update_ssikssik_man(sm)
  assert (value.desiredSpeed, value.nRoadLimitSpeed, value.ssikssik_cmd) == (30, 40, 'SPEED')

  sm.recv_time['carrotMan'] = 98.9
  value._update_ssikssik_man(sm)
  assert (value.desiredSpeed, value.nRoadLimitSpeed, value.ssikssik_cmd, value.ssikssik_arg) == (250, 0, '', '')
  assert value.ssikssik_cmd_index == 7  # Do not replay a previously consumed command.

  sm.recv_time['carrotMan'] = 99.95
  value._update_ssikssik_man(sm)
  assert value.desiredSpeed == 30


@pytest.mark.parametrize('source', ['route', 'vturn', 'hda_curve', 'hda_ramp'])
def test_curve_cap_tracks_live_target_during_lane_change(source):
  value = planner()
  value.lane_change_active = value.lane_change_accel_boost = True
  sm = SubMaster(speed=90)
  sm['carrotMan'].desiredSource = source
  for speed in (90, 85, 95, 120):
    sm['carrotMan'].desiredSpeed = speed
    assert value._update_ssikssik_man(sm, 100, 110) == (min(110, speed), False)
    assert ssikssik_man_input.curve_speed_kph(ssikssik_man_input.get_ssikssik_man(sm)) == speed
  sm.recv_time['carrotMan'] = 98.
  assert ssikssik_man_input.curve_speed_kph(ssikssik_man_input.get_ssikssik_man(sm)) == float('inf')


def test_vision_curve_uses_quick_response_only_for_a_clear_excess_before_a_tight_curve():
  value = planner()

  def active(ego, desired, cruise, *, gas=False, standstill=False, ratio=1.):
    sm = SubMaster(speed=desired)
    sm['carrotMan'].desiredSource = 'vturn'
    sm['carState'].gasPressed = gas
    sm['carState'].vCluRatio = ratio
    sm['carState'].standstill = standstill
    assert value._update_ssikssik_man(sm, ego, cruise)[0] == min(desired, cruise)
    return value.navi_decel_active

  value.navi_decel_active = True  # another source does not lower the starting threshold
  assert not active(62, 60, 80)
  assert active(62, 60, 80, ratio=.96)
  assert not active(58.5, 60, 80, ratio=.96)
  assert not active(62.9, 60, 80)
  assert active(63.1, 60, 80)
  assert active(61.1, 60, 80)
  assert not active(60.9, 60, 80)
  assert not active(100, 81, 110)
  assert not active(70, 60, 50)
  assert not active(70, 60, 80, gas=True)
  assert not active(70, 60, 80, standstill=True)
