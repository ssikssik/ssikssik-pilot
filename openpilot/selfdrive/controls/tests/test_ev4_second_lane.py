import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar

State = log.LaneChangeState
Direction = log.LaneChangeDirection


@pytest.fixture
def drive(monkeypatch):
  h, cs, nav, model, radar = _helper(), _car(lane=4), _cm(), _model(), _radar()
  h.autoOvertakeEnabled = False
  h.keepRightLaneTime = 5
  h.second_lane_enabled = True
  cs.vehicleNaviMainline = True
  cs.vehicleNaviExpresswayMainline = False
  cs.vehicleNaviMappedLaneCount = 4
  cs.vehicleNaviCurveIsRamp = cs.vehicleNaviTurnDistanceUnconfirmed = False
  cs.vehicleNaviTurnDistance, cs.vehicleNaviTurnInfo = 0, -1
  cs.brakePressed = cs.gasPressed = cs.vehicleSensorsInvalid = False
  cs.steerFaultTemporary = cs.steerFaultPermanent = False
  cs.leftBlindspotOem = cs.rightBlindspotOem = False
  cs.gearShifter = 'drive'
  now = 10.
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: now)

  def step(n=1, valid=True, stale=False):
    nonlocal now
    for _ in range(n):
      now += .05
      cs.laneLineInfoMonoTime = int((now - (.5 if stale else .01)) * 1e9)
      h.update(cs, model, True, .01, nav, radar, atc_valid=valid)
    return h.lane_change_state

  return h, cs, nav, radar, step


@pytest.mark.parametrize('lane', [1, 3, 4])
@pytest.mark.parametrize('express', [True, False])
def test_move_one_lane(drive, lane, express):
  h, cs, _, _, step = drive
  cs.vehicleNaviCurrentLane = lane
  cs.vehicleNaviMainline, cs.vehicleNaviExpresswayMainline = not express, express
  assert step(159) == State.off
  assert step(6) == State.laneChangeStarting
  assert h.lane_change_direction == (Direction.left if lane > 2 else Direction.right)
  assert not h.auto_overtake_in_progress
  assert h.keep_right_lane_change == (lane == 1)
  assert not h.atc_lane_change and h.auto_overtake_direction == Direction.none
  assert h.second_lane_expected == (lane - 1 if lane > 2 else 2, 4)


@pytest.mark.parametrize('block', [
  'disabled', 'delay', 'second', 'two', 'invalid', 'conflict', 'road', 'ramp', 'junction', 'exit', 'stale', 'nav', 'torque',
  'solid', 'bus', 'unknown', 'blind', 'rear', 'radar', 'pressed', 'slow', 'fault', 'brake', 'inputs', 'approach',
])
def test_block_and_recheck(drive, block):
  h, cs, nav, radar, step = drive
  for _ in range(165):
    step()
    if h.second_lane_queued:
      break
  assert h.second_lane_queued and h.lane_change_state == State.preLaneChange
  if block == 'disabled':
    h.second_lane_enabled = False
  elif block == 'delay':
    h.keepRightLaneTime = 0
  elif block == 'second':
    cs.vehicleNaviCurrentLane = 2
  elif block == 'two':
    cs.vehicleNaviLaneCount = cs.vehicleNaviMappedLaneCount = 2
    cs.vehicleNaviCurrentLane = 1
  elif block == 'invalid':
    cs.vehicleNaviCurrentLane = 0
  elif block == 'conflict':
    cs.vehicleNaviMappedLaneCount = 3
  elif block == 'road':
    cs.vehicleNaviMainline = False
  elif block == 'ramp':
    cs.vehicleNaviCurveIsRamp = True
  elif block == 'junction':
    cs.vehicleNaviJunctionType = 2
  elif block == 'exit':
    nav.atcType, nav.xDistToTurn = 'fork right prepare', 900
  elif block == 'torque':
    h.laneChangeNeedTorque = 1
  elif block in ('solid', 'bus', 'unknown'):
    cs.leftLaneLine = {'solid': 11, 'bus': 30, 'unknown': 0}[block]
  elif block == 'blind':
    cs.leftBlindspotOem = True
  elif block == 'rear':
    cs.tbtLeftRearBlocked = True
  elif block == 'radar':
    radar.radarErrors.radarFault = True
  elif block == 'pressed':
    cs.steeringPressed, cs.steeringTorque = True, -100.
  elif block == 'slow':
    cs.vEgo = 14.
  elif block == 'fault':
    cs.steerFaultTemporary = True
  elif block == 'brake':
    cs.brakePressed = True
  elif block == 'inputs':
    cs.tbtRearInputsAvailable = False
  elif block == 'approach':
    cs.leftRearLongDist = 5.
  assert step(valid=block != 'nav', stale=block == 'stale') != State.laneChangeStarting
  assert not h.second_lane_queued and not h.ssikssik_lane_change_count


def test_confirm_each_move_and_stop_at_second(drive):
  h, cs, _, _, step = drive
  assert step(165) == State.laneChangeStarting
  assert step(230) == State.off
  assert not h.auto_overtake_return_pending
  cs.vehicleNaviCurrentLane = 3
  assert step(159) == State.off
  assert step(6) == State.laneChangeStarting
  cs.vehicleNaviCurrentLane = 2
  assert step(250) == State.off
  assert not h.second_lane_queued


def test_second_lane_notice_only_for_admitted_right_move(drive):
  h, cs, _, _, step = drive
  cs.vehicleNaviCurrentLane = 1
  for _ in range(165):
    step()
    if h.second_lane_queued:
      break
  assert h.second_lane_queued and not h.keep_right_lane_change
  assert step() == State.laneChangeStarting and h.keep_right_lane_change
  assert not h.keep_right_in_progress
  h.lane_change_state = State.laneChangeFinishing
  h.lane_change_ll_prob = .90
  cs.vehicleNaviCurrentLane = 2
  assert step() == State.laneChangeFinishing and h.keep_right_lane_change
  step(3)
  assert not h.keep_right_lane_change


def test_pass_ending_in_second_does_not_return_to_third(drive):
  h, cs, _, radar, step = drive
  h.autoOvertakeEnabled = h.auto_overtake_return_pending = True
  cs.vehicleNaviCurrentLane = 2
  radar.leadOne.status = False
  assert step(180) == State.off
  assert not h.auto_overtake_return_pending and not h.auto_overtake_return_in_progress


@pytest.mark.parametrize('lane,count', [(2, 3), (2, 4), (1, 2), (3, 2), (0, 0)])
def test_never_arm_at_target_or_without_three_lanes(drive, lane, count):
  h, cs, _, _, step = drive
  cs.vehicleNaviCurrentLane = lane
  cs.vehicleNaviLaneCount = cs.vehicleNaviMappedLaneCount = count
  assert all(step() == State.off for _ in range(200))
  assert not h.second_lane_queued


def test_three_lanes_and_delay(drive):
  h, cs, _, _, step = drive
  cs.vehicleNaviCurrentLane = cs.vehicleNaviLaneCount = cs.vehicleNaviMappedLaneCount = 3
  h.laneChangeDelay = 1.
  assert step(170) == State.preLaneChange
  assert step(16) == State.laneChangeStarting
  assert h.lane_change_direction == Direction.left


def test_nearby_target_blocks_then_requires_three_seconds(drive):
  h, _, _, radar, step = drive
  radar.leadLeft.status, radar.leadLeft.dRel = True, 3.
  assert step(180) == State.off
  radar.leadLeft.status = False
  assert step(59) == State.off
  assert step(5) == State.laneChangeStarting
