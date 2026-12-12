from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.fork_cancel import ForkCancel

LCS = log.LaneChangeState


@pytest.fixture
def drive(monkeypatch):
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.Params', lambda: NS())
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.CommandReader', lambda *a, **kw: NS(read=lambda **kw: None))
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.read_json', lambda *a: {})
  helper = DesireHelper()
  helper._update_params_periodic = lambda: None
  helper.atcPreLaneChangeDistance = 2000
  helper._check_desire_state = lambda *args: None
  cs = car.CarState.new_message(
    canValid=True, gearShifter='drive', vEgo=20.0, tbtRearInputsAvailable=True, tbtRightRearBlocked=False, leftLaneLine=11, rightLaneLine=21
  )
  md = log.ModelDataV2.new_message()
  md.laneLines = [{'x': list(range(33)), 'y': [y] * 33} for y in (-5.4, -1.8, 1.8, 5.4)]
  md.roadEdges = [{'x': list(range(33)), 'y': [y] * 33} for y in (-8.0, 8.0)]
  md.laneLineProbs = [1.0] * 4
  md.meta.desireState = [0.0] * 8
  radar = log.RadarState.new_message()
  nav = NS(atcType='', carrotCmdIndex=0, carrotCmd='', carrotArg='')
  state = NS(h=helper, cs=cs, md=md, radar=radar, nav=nav, now=10.0, valid=True, lateral=True, stale_line=False)

  def step(n=1, probability=0.5):
    for _ in range(n):
      state.now += 0.05
      cs.laneLineInfoMonoTime = int((state.now - (1.0 if state.stale_line else 0.01)) * 1e9)
      helper.update(cs, md, state.lateral, probability, nav, radar, atc_valid=state.valid)
    return helper.lane_change_state

  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: state.now)
  state.step = step
  step(30)  # Existing adjacent lane: do not arm the last-lane geometry shortcut.
  nav.atcType = 'fork right'
  step(3)
  assert helper.lane_change_state == LCS.preLaneChange
  assert not helper.auto_lane_change_enable
  yield state


# WIP ATC accepts fresh white/blue dashed lines under its existing safety gates.
CITY_AUTO_LINES = (10, 15, 30, 35)


@pytest.mark.parametrize('controlled', [False, True])
@pytest.mark.parametrize('line', [10, 15, 30, 35])
def test_yellow_dashed_to_permitted_dashed_starts_without_torque(drive, line, controlled):
  drive.cs.vehicleNaviControlledAccessRoad = controlled
  drive.cs.rightLaneLine = 25
  assert drive.step(10) == LCS.preLaneChange
  drive.cs.rightLaneLine = line
  assert drive.step(2) == LCS.preLaneChange
  starts = True
  assert drive.step(8) == (LCS.laneChangeStarting if starts else LCS.preLaneChange)
  assert not drive.cs.steeringPressed


@pytest.mark.parametrize('previous_line', [21, 25])
@pytest.mark.parametrize('line', [10, 15])
@pytest.mark.parametrize('block', ['object', 'bsd', 'rear', 'narrow', 'stale_line', 'inputs', 'radar_fault'])
def test_dashed_waits_for_safety_then_rechecks_without_another_line_edge(drive, block, previous_line, line):
  drive.cs.rightLaneLine = previous_line
  drive.step(2)
  if block == 'object':
    drive.radar.leadsRight = [{'status': True, 'dRel': 3.0, 'vRel': -1.0, 'vLead': 19.0, 'dPath': 2.0, 'radarTrackId': 1}]
  elif block == 'bsd':
    drive.cs.rightBlindspot = True
  elif block == 'rear':
    drive.cs.tbtRightRearBlocked = True
  elif block == 'narrow':
    drive.md.laneLines[3].y = [2.8] * 33
    drive.md.roadEdges[1].y = [2.8] * 33
  elif block == 'stale_line':
    drive.stale_line = True
  elif block == 'inputs':
    drive.valid = False
  else:
    drive.radar.radarErrors.radarFault = True
  drive.step(40)
  drive.cs.rightLaneLine = line
  assert drive.step(40) == LCS.preLaneChange
  drive.radar.leadsRight = []
  drive.radar.radarErrors.radarFault = False
  drive.cs.rightBlindspot = drive.cs.tbtRightRearBlocked = False
  drive.md.laneLines[3].y = [5.4] * 33
  drive.md.roadEdges[1].y = [8.0] * 33
  drive.stale_line, drive.valid = False, True
  drive.step(60)
  assert drive.h.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize('raw', [0, 5, 11, 14, 20, 21, 25, 31, 45, -1])
def test_retry_does_not_treat_solid_yellow_or_unknown_as_permitted_dashed(drive, raw):
  drive.cs.rightLaneLine = 25
  drive.step(3)
  drive.cs.rightLaneLine = raw
  assert drive.step(20) == LCS.preLaneChange


@pytest.mark.parametrize('crossed', [True, False])
@pytest.mark.parametrize('next_line', [10, 15, 30, 35])
def test_second_atc_lane_rechecks_conditions_without_torque(drive, crossed, next_line):
  drive.cs.rightLaneLine = 15
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -500.0
  assert drive.step(3) == LCS.laneChangeStarting
  drive.cs.steeringPressed, drive.cs.steeringTorque = False, 0.0
  drive.cs.rightLaneLine = next_line
  if crossed:
    drive.md.laneLines[2].y[0] = 0.3
    drive.step()
    drive.md.laneLines[2].y[0] = 2.1
    drive.step()
    assert drive.h.crossing.since >= 0.
    drive.md.laneLines[2].y[0] = 1.8
  for _ in range(50):
    if drive.step(probability=0.0) == LCS.preLaneChange:
      break
  assert drive.h.next_lane_change
  assert drive.h.atc_dashed_count == 0
  assert drive.step(2) == LCS.preLaneChange
  assert drive.step(8) == (LCS.laneChangeStarting if crossed and next_line in CITY_AUTO_LINES else LCS.preLaneChange)


def test_three_atc_lanes_each_require_crossing_finish_and_new_admission(drive):
  drive.cs.rightLaneLine = 15
  assert drive.step(25) == LCS.laneChangeStarting  # the fixture's solid 21 holds automatic ATC for 1 s
  assert drive.h.atc_lane_change
  for _ in range(2):
    drive.md.laneLines[2].y[0] = 0.3
    drive.step()
    drive.md.laneLines[2].y[0] = 2.1
    drive.step()
    drive.md.laneLines[2].y[0] = 1.8
    drive.cs.rightLaneLine = 10
    for _ in range(50):
      if drive.step(probability=0.) == LCS.preLaneChange:
        break
    assert drive.h.lane_change_state == LCS.preLaneChange
    assert drive.h.next_lane_change and drive.h.atc_repeat_crossed
    assert not drive.h.atc_lane_change
    drive.cs.tbtRightRearBlocked = True
    assert drive.step(10) == LCS.preLaneChange
    drive.cs.tbtRightRearBlocked = False
    assert drive.step(2) == LCS.preLaneChange
    assert drive.step(8) == LCS.laneChangeStarting
    assert not drive.cs.steeringPressed
    assert drive.h.atc_lane_change


@pytest.mark.parametrize(
  'block',
  [
    'torque_setting',
    'disabled_setting',
    'left',
    'prepare',
    'cancel',
    'can',
    'rear_missing',
    'fault',
    'trailer',
    'speed',
    'gear',
    'inactive',
    'opposite_torque',
  ],
)
@pytest.mark.parametrize('line', [10, 15])
def test_retry_keeps_configuration_driver_and_vehicle_guards(drive, block, line):
  drive.cs.rightLaneLine = 25
  drive.step(3)
  if block == 'torque_setting':
    drive.h.laneChangeNeedTorque = 1
  elif block == 'disabled_setting':
    drive.h.laneChangeNeedTorque = -1
  elif block == 'left':
    drive.nav.atcType = 'fork left'
  elif block == 'prepare':
    drive.nav.atcType = 'fork right prepare'
  elif block == 'cancel':
    drive.cs.cruiseCancelState = True
  elif block == 'can':
    drive.cs.canValid = False
  elif block == 'rear_missing':
    drive.cs.tbtRearInputsAvailable = False
  elif block == 'fault':
    drive.cs.steerFaultTemporary = True
  elif block == 'trailer':
    drive.cs.trailerConnected = True
  elif block == 'speed':
    drive.cs.vEgo = 5.0
  elif block == 'gear':
    drive.cs.gearShifter = 'park'
  elif block == 'inactive':
    drive.lateral = False
  else:
    drive.cs.steeringPressed, drive.cs.steeringTorque = True, 500.0
  drive.cs.rightLaneLine = line
  for _ in range(20):
    assert drive.step() != LCS.laneChangeStarting


def test_confirmation_resets_on_jitter_and_honors_start_delay(drive):
  drive.cs.rightLaneLine = 25
  drive.step(3)
  drive.cs.rightLaneLine = 15
  drive.step(2)
  drive.valid = False
  drive.step()
  drive.valid = True
  assert drive.step(2) == LCS.preLaneChange
  drive.h.lane_change_delay = 0.5
  assert drive.step(5) == LCS.preLaneChange
  assert drive.step(10) == LCS.laneChangeStarting


def test_confirmation_restarts_after_model_gap(drive):
  drive.cs.rightLaneLine = 15
  assert drive.step(3) == LCS.preLaneChange
  drive.now += 1.0
  assert drive.step(3) == LCS.preLaneChange
  assert drive.step(5) == LCS.laneChangeStarting


@pytest.mark.parametrize('field', ['naviTunnel', 'naviRoundabout'])
def test_branch_tunnel_guard_still_requires_torque(drive, field):
  setattr(drive.cs, field, True)
  drive.cs.rightLaneLine = 15
  assert drive.step(30) == LCS.preLaneChange
  assert drive.h.atc_dashed_count == 0


@pytest.mark.parametrize(('command', 'distance'), [('fork prepare', 1607), ('fork', 83)])
def test_unsided_fork_releases_previous_right_request(drive, command, distance):
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviControlledAccessRoad = True
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = 1, 5
  drive.cs.rightLaneLine = 15
  drive.nav.xTurnInfo, drive.nav.xDistToTurn, drive.nav.atcType = 11, distance, command
  for _ in range(45):
    assert drive.step() != LCS.laneChangeStarting
    assert not drive.h.atc_pre_lane_move
  assert drive.h.lane_change_state == LCS.off
  assert drive.h._right_exit_blocks_left_overtake(drive.cs, drive.nav)










def test_ev4_overtake_requires_same_direction_lane_on_ordinary_roads(drive):
  h, cs = drive.h, drive.cs
  h.ev4_lane_checks = True
  cs.leftLaneLine = 10
  for lane, count, allowed in [(0, 0, False), (1, 1, False), (1, 2, False), (2, 2, True)]:
    cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = lane, count
    assert h._overtake_lane_confirmed(cs) == allowed
  cs.leftLaneLine = 20
  assert not h._overtake_lane_confirmed(cs)
  # On controlled-access highways EV4 dusk/night camera reads dashed white dividers as 20; lane > 1 still protects lane 1.
  cs.vehicleNaviControlledAccessRoad = True
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 2, 2
  assert h._overtake_lane_confirmed(cs)
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 1, 2
  assert not h._overtake_lane_confirmed(cs)
  cs.leftLaneLine = 21
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 2, 2
  assert not h._overtake_lane_confirmed(cs)


def test_ev4_pass_nearer_exit_before_following_route_fork(drive):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = True
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide = 1, 2
  nav.atcType, nav.xDistToTurn = 'fork right prepare', 573
  assert h._earlier_exit(cs, nav)
  cs.vehicleNaviJunctionSide = 1
  assert not h._earlier_exit(cs, nav)
  nav.atcType, nav.xDistToTurn = 'fork left', 80
  assert not h._earlier_exit(cs, nav)




def test_wip_atc_does_not_promote_yellow_reading_to_dashed(drive):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = True
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 1, 2
  nav.atcType, nav.xDistToTurn = 'fork right', 300
  # Dusk/night EV4 camera reads white dashed right divider as 20 -> must NOT be blocked as yellow.
  cs.rightLaneLine = 20
  assert drive.step(25) == LCS.preLaneChange  # WIP does not reinterpret yellow as a dashed white line





# Manjong JCT westbound (000003d0 20:24, 000003c7 17:45), positions relative to the route TBT point:
# earlier exit taper -681 (154 m) / branch -395, route exit taper -245 (129 m) / branch -4.
MANJONG = [(2, 0, -681, 154.0), (1, 2, -395, 0.0), (2, 0, -245, 129.0), (1, 2, -4, 0.0)]


def _exit_points(cs, layout, xd, drop=()):
  cs.vehicleNaviExitPoints = [{"source": s, "side": side, "distance": xd + rel, "length": length}
                              for i, (s, side, rel, length) in enumerate(layout) if i not in drop]


def _fork(drive, xd, lane, count, right_line):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = True
  nav.atcType, nav.xDistToTurn = 'fork right prepare', xd
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount, cs.rightLaneLine = lane, count, right_line
  return h, cs, nav


@pytest.mark.parametrize("xd,expected", [
  (660, True), (528, True), (450, True),   # inside the earlier exit lane zone (ATC started at 528 m on 12/5)
  (340, False), (232, False),              # past its branch: the route exit lane is open from its taper start
])
def test_ev4_earlier_exit_uses_stub_branch_position(drive, xd, expected):
  h, cs, nav = _fork(drive, xd, 2, 3, 25)
  _exit_points(cs, MANJONG, xd)
  # The stock junction pointer had already moved on to the route exit (280 m) at 528 m, releasing the old guard.
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, 2, 280.0
  assert h._earlier_exit(cs, nav) == expected


def test_ev4_earlier_exit_only_blocks_moves_into_the_exit_lane(drive):
  h, cs, nav = _fork(drive, 528, 1, 3, 10)   # lane 1 -> 2 is a through-lane move
  _exit_points(cs, MANJONG, 528)
  assert not h._earlier_exit(cs, nav)
  cs.vehicleNaviCurrentLane = cs.vehicleNaviLaneCount = 0   # unknown lanes stay conservative
  assert h._earlier_exit(cs, nav)


def test_ev4_earlier_exit_survives_missing_route_stub_and_falls_back_to_tapers(drive):
  h, cs, nav = _fork(drive, 528, 2, 3, 25)
  _exit_points(cs, MANJONG, 528, drop=(3,))      # route stub missing: taper cross-check
  assert h._earlier_exit(cs, nav)
  _exit_points(cs, MANJONG, 600, drop=(1, 3))    # no stubs at all: taper order
  nav.xDistToTurn = 600
  assert h._earlier_exit(cs, nav)
  _exit_points(cs, MANJONG, 232, drop=(1, 3))
  nav.xDistToTurn = 232
  assert not h._earlier_exit(cs, nav)


@pytest.mark.parametrize("offset", [-100, 0, 100])
def test_ev4_single_exit_long_decel_lane_is_never_blocked(drive, offset):
  # The legacy pointer heuristic blocked a route exit whose taper starts >100 m before TBT until ~100 m.
  layout = [(2, 0, -700, 600.0), (1, 2, -10, 0.0)]
  for xd in (690, 500, 300, 150):
    h, cs, nav = _fork(drive, xd + offset, 2, 3, 15)
    _exit_points(cs, layout, xd)
    cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, 2, 0.0
    assert not h._earlier_exit(cs, nav)


def test_ev4_opposite_side_earlier_exit_does_not_block(drive):
  layout = [(2, 0, -650, 150.0), (1, 1, -400, 0.0), (2, 0, -230, 120.0), (1, 2, 0, 0.0)]
  h, cs, nav = _fork(drive, 500, 2, 3, 25)
  _exit_points(cs, layout, 500)
  assert not h._earlier_exit(cs, nav)


def test_automatic_atc_never_crosses_a_recent_solid_line(drive):
  # 3d0 2026-12-05 21:44:39: the right line stayed solid 11 (its stamp stopped moving) and ATC still crossed it.
  drive.cs.rightLaneLine = 11
  drive.stale_line = True
  assert drive.step(40) == LCS.preLaneChange
  drive.stale_line = False
  for _ in range(5):  # one-frame dashed flicker inside a solid line
    drive.cs.rightLaneLine = 10
    drive.step()
    drive.cs.rightLaneLine = 11
    assert drive.step(4) == LCS.preLaneChange
  drive.cs.rightLaneLine = 10
  assert drive.step(15) == LCS.preLaneChange
  assert drive.step(15) == LCS.laneChangeStarting
  assert not drive.cs.steeringPressed


def test_driver_torque_still_crosses_a_solid_line(drive):
  drive.cs.rightLaneLine = 11
  assert drive.step(20) == LCS.preLaneChange
  drive.cs.rightLaneLine = 10
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -1.0
  assert drive.step(8) == LCS.laneChangeStarting


def test_unverified_lamp_opposite_to_atc_needs_driver_torque(drive):
  # 3d1 2026-12-06 00:10:20: a left lamp nobody confirmed with the lever cancelled right ATC and changed left.
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 10
  assert drive.step(10) == LCS.preLaneChange
  drive.cs.leftBlinker = True
  assert drive.step(40) == LCS.preLaneChange
  assert drive.h.atc_unverified_lamp != 0
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 1.0
  assert drive.step(8) == LCS.laneChangeStarting


def test_ev4_same_fork_waits_after_countersteer(drive):
  drive.h.fork_cancel = ForkCancel()
  drive.nav.xTurnInfo, drive.nav.xDistToTurn = 4, 310
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, 420
  assert drive.step() == LCS.off
  drive.cs.steeringPressed, drive.cs.steeringTorque = False, 0
  drive.cs.rightLaneLine = 10
  assert drive.step(30) == LCS.off
  # An unverified car-state update must not promote the lamp to driver input.
  drive.cs.rightBlinker = True
  assert drive.step(10) == LCS.off
  drive.cs.rightBlinker = False
  drive.nav.xDistToTurn = 1500
  drive.step(20)
  assert drive.h.fork_cancel.side == 0


@pytest.mark.parametrize('cancel_first', [False, True])
def test_driver_blinker_with_same_atc_route_keeps_manual_origin(drive, cancel_first):
  drive.cs.rightLaneLine = 10
  if cancel_first:
    assert drive.step(25) == LCS.laneChangeStarting
    assert drive.h.atc_lane_change
    drive.lateral = False
    drive.step()
    assert drive.h.lane_change_state == LCS.off
    assert not drive.h.atc_lane_change
    drive.lateral = True
  drive.cs.rightBlinker = True
  drive.cs.turnSignalDriverValid = True
  drive.cs.turnSignalDriverDirection = 2
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -500.0
  assert drive.step(10) == LCS.laneChangeStarting
  assert not drive.h.atc_lane_change
  drive.cs.rightBlinker = False
  drive.cs.turnSignalDriverDirection = 0
  drive.cs.steeringPressed, drive.cs.steeringTorque = False, 0.0
  drive.step(10)
  assert drive.h.lane_change_state == LCS.laneChangeStarting
  assert not drive.h.atc_lane_change
