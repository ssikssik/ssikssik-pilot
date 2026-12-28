"""EV4 lane changes: check the actual target until the car approaches either boundary."""

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.tests.test_atc_dashed_lane import drive as atc_drive
from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
from openpilot.selfdrive.controls.tests.test_ev4_auto_overtake import _queue, _step, _track

State = log.LaneChangeState
Direction = log.LaneChangeDirection
drive = atc_drive


def _start(direction="pass"):
  h, car, radar = _queue(direction)
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  return h, car, radar


@pytest.mark.parametrize("direction", ["pass", "return", "keep"])
@pytest.mark.parametrize("source", ["Blindspot", "BlindspotOem", "BlindspotOnnx"])
def test_new_target_warning_ends_change_and_drops_automatic_retries(direction, source):
  h, car, radar = _start(direction)
  target, other = ("left", "right") if direction == "pass" else ("right", "left")
  setattr(car, other + source, True)
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  setattr(car, target + source, True)
  _step(h, car, radar)
  assert h.lane_change_state == State.off and h.lane_change_direction == Direction.none
  assert h.desire == log.Desire.none and h.auto_turn_signal == Direction.none
  assert not (h.auto_overtake_in_progress or h.auto_overtake_return_in_progress or h.auto_overtake_return_pending)
  assert not (h.keep_right_in_progress or h.ssikssik_lane_change_count or h.queued_lane_change)
  setattr(car, target + source, False)
  setattr(car, other + source, False)
  for _ in range(120):
    _step(h, car, radar)
    assert h.lane_change_state == State.off


@pytest.mark.parametrize("continued", [False, True])
def test_atc_risk_uses_latched_side_and_no_restart_from_same_instruction(drive, continued):
  d = drive
  d.h.ev4_lane_checks = True
  d.cs.rightLaneLine = 10
  assert d.step(28) == State.laneChangeStarting
  assert d.h.atc_lane_change
  if not continued:
    d.nav.atcType = "none"
  d.cs.tbtRightRearBlocked = True
  assert d.step() == State.off
  assert d.h.auto_turn_signal == Direction.none
  d.cs.tbtRightRearBlocked = False
  for _ in range(90):
    assert d.step() != State.laneChangeStarting


@pytest.mark.parametrize("direction", ["pass", "return"])
@pytest.mark.parametrize("source", ["lead", "leads", "secondary"])
def test_only_risk_projected_into_target_lane_cancels(direction, source):
  h, car, radar = _start(direction)
  side = "Left" if direction == "pass" else "Right"
  obj = _track(-35., -2., left=side == "Left")
  if source == "lead":
    setattr(radar, "lead" + side, obj)
  else:
    setattr(radar, "leads" + side + ("2" if source == "secondary" else ""), [obj])
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  obj.vRel = 8.
  _step(h, car, radar, valid=False)
  assert h.lane_change_state == State.laneChangeStarting
  radar.radarErrors.radarFault = True
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  radar.radarErrors.radarFault = False
  _step(h, car, radar)
  assert h.lane_change_state == State.off


@pytest.mark.parametrize("distance, relative, expected", [(10., -2., State.off), (10., 2., State.laneChangeStarting),
                                                       (4., 1., State.off), (50., -3., State.laneChangeStarting)])
def test_new_target_front_vehicle(distance, relative, expected):
  h, car, radar = _start("return")
  radar.leadsRight = [_track(distance, relative)]
  _step(h, car, radar)
  assert h.lane_change_state == expected


@pytest.mark.parametrize("near_start", [True, False])
@pytest.mark.parametrize("geometry", [-.9, -1., float("nan"), None])
def test_near_or_missing_line_then_relabel_never_commands_abort(near_start, geometry):
  h, car, radar = _queue("pass")
  model = _model()
  if not near_start:
    _step(h, car, radar)
  model.laneLines[1].y = [] if geometry is None else [geometry]
  h.update(car, model, True, .1, _cm(), radar)
  assert h.lane_change_state == State.laneChangeStarting
  car.leftBlindspot = True
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting and h.desire == log.Desire.laneChangeLeft


@pytest.mark.parametrize("phase", ["crossed", "finishing", "driver", "other_vehicle"])
def test_late_warning_and_driver_steering_are_not_overridden(phase):
  h, car, radar = _start("pass")
  if phase == "crossed":
    h.crossing.since = 0.
  if phase == "finishing":
    h.lane_change_state = State.laneChangeFinishing
    h.lane_change_ll_prob = .2
  if phase == "driver":
    car.steeringPressed, car.steeringTorque = True, 1.
  if phase == "other_vehicle":
    h.ev4_lane_checks = False
  car.leftBlindspot = True
  _step(h, car, radar)
  car.steeringPressed, car.steeringTorque = False, 0.
  _step(h, car, radar)
  assert h.lane_change_state == (State.laneChangeFinishing if phase == "finishing" else State.laneChangeStarting)


def _lamp(*, torque=False, receding=False):
  h, car, radar = _helper(), _car(), _radar()
  h.autoOvertakeEnabled = False
  _step(h, car, radar)
  car.rightBlinker = True
  car.steeringPressed, car.steeringTorque = torque, -2. if torque else 0.
  car.rightBlindspot = h.right.bsd_rear_receding = receding
  for _ in range(3):
    _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  return h, car, radar


def test_driver_torque_at_admission_survives_release_and_new_bsd():
  h, car, radar = _lamp(torque=True)
  car.steeringPressed, car.steeringTorque = False, 0.
  car.rightBlindspot = True
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting


def test_existing_steadily_receding_vehicle_needs_continuous_evidence():
  h, car, radar = _lamp(receding=True)
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  h.right.bsd_rear_receding = False
  _step(h, car, radar)
  assert h.lane_change_state == State.off


def test_unverified_blinker_tail_cannot_retry_but_a_fresh_stalk_can(monkeypatch):
  now = 10.
  monkeypatch.setattr("time.monotonic", lambda: now)
  h, car, radar = _lamp()
  car.rightBlindspot = True
  _step(h, car, radar)
  assert h.lane_change_state == State.off
  car.rightBlindspot = False
  for blinking in (True, False, True, True):
    now += .1
    car.rightBlinker = blinking
    _step(h, car, radar)
    assert h.lane_change_state == State.off
  car.rightBlinkerStalkCount += 1
  for _ in range(4):
    _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting and h.lane_change_direction == Direction.right


@pytest.mark.parametrize("direction,expected", [
  ("pass", Direction.left),
  ("return", Direction.right),
  ("keep", Direction.right),
])
def test_auto_overtake_and_keep_right_emit_auto_turn_signal(direction, expected):
  h, car, radar = _start(direction)
  assert h.auto_turn_signal == expected
  assert h.auto_turn_signal_lane_change is True
  # Echoing our own physical blinker (e.g. B1/Jetson AutoBlinkerControl=2) must not cancel the maneuver.
  if expected == Direction.left:
    car.leftBlinker = True
  else:
    car.rightBlinker = True
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  assert h.auto_turn_signal == expected
  assert h.auto_turn_signal_lane_change is True


def test_atc_pre_lane_move_emits_auto_turn_signal(drive):
  d = drive
  d.nav.atcType = "fork right prepare"
  d.nav.xDistToTurn = 1200.0
  d.cs.vehicleNaviControlledAccessRoad = True
  d.cs.vehicleNaviCurrentLane = 1
  d.cs.vehicleNaviLaneCount = 3
  d.cs.rightLaneLine = 10
  d.h.atcPreLaneChange = True
  assert d.step(28) == State.laneChangeStarting
  assert d.h.atc_lane_change
  assert d.h.auto_turn_signal == Direction.right
  assert d.h.auto_turn_signal_lane_change is True


@pytest.mark.parametrize("mask", [0, 1, 2, 3, 4])
def test_navigation_atc_not_blocked_by_voluntary_object_gap(drive, mask):
  drive.h.ev4_lane_checks = True
  drive.cs.rightLaneLine = 10
  drive.cs.rearGapCheckRequired = True
  drive.cs.ev4RearObjectClear = mask
  assert drive.step(28) == State.laneChangeStarting


def test_navigation_atc_still_blocked_by_signed_rear_gap(drive):
  drive.h.ev4_lane_checks = True
  drive.cs.rightLaneLine = 10
  drive.cs.rearGapCheckRequired = True
  drive.cs.ev4RearObjectClear = 3
  drive.radar.rearGapBlocked = 2
  assert drive.step(28) == State.preLaneChange
