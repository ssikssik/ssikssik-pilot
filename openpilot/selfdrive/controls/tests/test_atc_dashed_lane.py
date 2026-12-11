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


# City ATC only crosses white dashed lines by itself; blue city lines mark bus lanes.
CITY_AUTO_LINES = (10, 15)


@pytest.mark.parametrize('controlled', [False, True])
@pytest.mark.parametrize('line', [10, 15, 30, 35])
def test_yellow_dashed_to_permitted_dashed_starts_without_torque(drive, line, controlled):
  drive.cs.vehicleNaviControlledAccessRoad = controlled
  drive.cs.rightLaneLine = 25
  assert drive.step(10) == LCS.preLaneChange
  drive.cs.rightLaneLine = line
  assert drive.step(2) == LCS.preLaneChange
  starts = controlled or line in CITY_AUTO_LINES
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


def test_existing_freeway_pre_lane_move_remains_independent(drive):
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviControlledAccessRoad = True
  drive.nav.atcType = 'fork left prepare'
  drive.nav.xDistToTurn = 1000
  drive.cs.leftLaneLine = 15
  drive.step(40)
  assert drive.h.atc_pre_lane_move
  assert drive.h.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize(('side', 'lane', 'count', 'move'), [
  ('left', 1, 3, False), ('right', 3, 3, False), ('left', 2, 3, True),
  ('right', 2, 3, True), ('right', 0, 0, True),
])
def test_ev4_lane_position_limits_freeway_preparation(drive, side, lane, count, move):
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviControlledAccessRoad = True
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = lane, count
  drive.nav.atcType = f'fork {side} prepare'
  drive.nav.xDistToTurn = 1000
  drive.step(5)
  assert drive.h.atc_pre_lane_move == move


@pytest.mark.parametrize(('side', 'direction'), [('left', 1), ('right', 2)])
def test_city_turn_prepare_uses_current_lane_once(drive, side, direction):
  drive.nav.atcType = f'turn {side} prepare'
  drive.nav.xTurnInfo, drive.nav.xDistToTurn = direction, 400
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = 3, 5
  setattr(drive.cs, side + 'LaneLine', 15)
  assert drive.step(40) == LCS.laneChangeStarting
  assert drive.h.auto_turn_signal == direction
  drive.step(100, probability=0.0)
  assert drive.h.lane_change_state == LCS.off
  drive.cs.vehicleNaviCurrentLane = 2 if direction == 1 else 4
  assert drive.step(40) == LCS.laneChangeStarting


@pytest.mark.parametrize(('lane', 'distance', 'marking', 'bsd', 'fresh'), [
  (3, 400, 15, False, True), (0, 400, 15, False, True), (2, 510, 15, False, True),
  (2, 400, 11, False, True), (2, 400, 15, True, True), (2, 400, 15, False, False),
])
def test_city_turn_prepare_requires_lane_and_clear_boundary(drive, lane, distance, marking, bsd, fresh):
  drive.h.atcPreLaneChange = True
  drive.nav.atcType, drive.nav.xTurnInfo, drive.nav.xDistToTurn = 'turn right prepare', 2, distance
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = lane, 3
  drive.cs.rightLaneLine, drive.cs.rightBlindspot, drive.valid = marking, bsd, fresh
  assert drive.step(40) == LCS.off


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


def test_ev4_navi_last_lane_arms_atc_and_middle_lane_survives_vision_flicker(drive):
  h, cs, md, nav = drive.h, drive.cs, drive.md, drive.nav
  h.ev4_lane_checks = True
  h.atcPreLaneChange = True
  cs.vehicleNaviControlledAccessRoad = True

  # 1. Already in rightmost lane (2/2) even while vision still sees a wide shoulder as a lane:
  #    auto_lane_change_enable MUST arm so exit-lane appearance can start cleanly.
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 2, 2
  nav.atcType, nav.xDistToTurn = 'fork right', 300
  drive.step(5)
  assert h.auto_lane_change_enable

  # 2. In middle lane (1/3) with vision momentarily losing outer right lane line (_is_last_lane=True):
  #    the distance still follows the right-lane setting even when two lanes remain.
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 1, 3
  md.laneLineProbs = [1.0, 1.0, 1.0, 0.0]
  md.laneLines[3].y = [2.2] * 33
  md.roadEdges[1].y = [2.2] * 33
  h.atcPreLaneChangeDistance = 1000
  nav.atcType, nav.xDistToTurn = 'fork right prepare', 1001
  drive.step(10)
  assert not h.atc_pre_lane_move
  nav.xDistToTurn = 1000
  drive.step(10)
  assert h._is_last_lane(h.right)
  assert h.atc_pre_lane_move


def test_ev4_highway_atc_accepts_regular_and_dusk_dashed_lines(drive):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = True
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 1, 2
  nav.atcType, nav.xDistToTurn = 'fork right', 300
  # Dusk/night EV4 camera reads white dashed right divider as 20 -> must NOT be blocked as yellow.
  cs.rightLaneLine = 20
  assert drive.step(25) == LCS.laneChangeStarting  # after the fixture's solid 21 hold


def test_ev4_city_turn_active_and_right_dusk_dashed_pre_lane(drive):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  h.atcPreLaneChange = True
  cs.vehicleNaviControlledAccessRoad = False
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 2, 3
  cs.rightLaneLine = 20  # dusk/night EV4 right dashed divider (lane 2 < count 3 -> not a centerline)
  nav.atcType, nav.xTurnInfo, nav.xDistToTurn = 'turn right', 2, 120
  assert drive.step(40) == LCS.laneChangeStarting

  # Too close to the intersection (< 40 m) on active 'turn right' must NOT start a fresh lane change.
  h2 = DesireHelper(fingerprint='KIA_EV4')
  h2.atcPreLaneChange = True
  h2.right.lane_available = True
  h2.right.lane_change_available = True
  h2.right.lane_line_info_raw = 10
  cs.laneLineInfoMonoTime = int((drive.now - 0.01) * 1e9)
  nav_close = NS(atcType='turn right', xTurnInfo=2, xDistToTurn=30)
  assert h2._city_pre_lane_direction(cs, nav_close, drive.radar, True) == 0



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


@pytest.mark.parametrize(('side', 'lane', 'count', 'move'), [
  ('left', 1, 3, False), ('right', 3, 3, False), ('left', 2, 3, True),
  ('right', 2, 3, True), ('right', 0, 0, True),
])
def test_ev4_lane_position_limits_freeway_preparation(drive, side, lane, count, move):
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviControlledAccessRoad = True
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = lane, count
  drive.nav.atcType = f'fork {side} prepare'
  drive.nav.xDistToTurn = 1000
  drive.step(5)
  assert drive.h.atc_pre_lane_move == move


@pytest.mark.parametrize(('side', 'direction'), [('left', 1), ('right', 2)])
def test_city_turn_prepare_uses_current_lane_once(drive, side, direction):
  drive.nav.atcType = f'turn {side} prepare'
  drive.nav.xTurnInfo, drive.nav.xDistToTurn = direction, 400
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = 3, 5
  setattr(drive.cs, side + 'LaneLine', 15)
  assert drive.step(40) == LCS.laneChangeStarting
  assert drive.h.auto_turn_signal == direction
  assert drive.h.atc_lane_change
  drive.step(100, probability=0.0)
  assert drive.h.lane_change_state == LCS.off
  drive.cs.vehicleNaviCurrentLane = 2 if direction == 1 else 4
  assert drive.step(40) == LCS.laneChangeStarting


@pytest.mark.parametrize(('lane', 'distance', 'marking', 'bsd', 'fresh'), [
  (3, 400, 15, False, True), (0, 400, 15, False, True), (2, 510, 15, False, True),
  (2, 400, 11, False, True), (2, 400, 15, True, True), (2, 400, 15, False, False),
])
def test_city_turn_prepare_requires_lane_and_clear_boundary(drive, lane, distance, marking, bsd, fresh):
  drive.h.atcPreLaneChange = True
  drive.nav.atcType, drive.nav.xTurnInfo, drive.nav.xDistToTurn = 'turn right prepare', 2, distance
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = lane, 3
  drive.cs.rightLaneLine, drive.cs.rightBlindspot, drive.valid = marking, bsd, fresh
  assert drive.step(40) == LCS.off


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


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('fault', ['stale_inputs', 'can_invalid', 'stale_line', 'unknown_line', 'front', 'rear', 'radar_fault'])
def test_pre_lane_both_sides_require_full_admission(drive, side, fault):
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviControlledAccessRoad = True
  drive.nav.atcType, drive.nav.xDistToTurn = f'fork {side} prepare', 1500
  setattr(drive.cs, side + 'LaneLine', 15)
  if fault == 'stale_inputs':
    drive.valid = False
  elif fault == 'can_invalid':
    drive.cs.canValid = False
  elif fault == 'stale_line':
    drive.stale_line = True
  elif fault == 'unknown_line':
    setattr(drive.cs, side + 'LaneLine', 0)
  elif fault == 'front':
    setattr(drive.radar, 'leadsLeft' if side == 'left' else 'leadsRight', [{'status': True, 'dRel': 3., 'vRel': 0.}])
  elif fault == 'rear':
    drive.cs.tbtRearInputsAvailable = False
  else:
    drive.radar.radarErrors.radarFault = True
  assert drive.step(50) != LCS.laneChangeStarting


@pytest.mark.parametrize('side', ['left', 'right'])
def test_pre_lane_both_sides_start_after_confirmation(drive, side):
  drive.h.atcPreLaneChange = True
  drive.cs.vehicleNaviControlledAccessRoad = True
  drive.nav.atcType, drive.nav.xDistToTurn = f'fork {side} prepare', 1500
  setattr(drive.cs, side + 'LaneLine', 15)
  assert drive.step(50) == LCS.laneChangeStarting


def test_ev4_non_controlled_fork_right_second_lane_accepts_interior_dusk_25(drive):
  """000003f6 s66: LinkClass 5 expressway (ca=0) 2nd right fork into opened exit lane (3/5) with night rLine=25."""
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = False
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 2, 3
  nav.atcType, nav.xDistToTurn = 'fork right', 300

  # 1st lane change (2/3 -> 3/3) across white dashed 10, then crosses into lane 3/3 beside solid 11.
  cs.rightLaneLine = 10
  assert drive.step(25) == LCS.laneChangeStarting
  drive.md.laneLines[2].y[0] = 0.3
  drive.step()
  drive.md.laneLines[2].y[0] = 2.1
  drive.step()
  drive.md.laneLines[2].y[0] = 1.8
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 3, 3
  cs.rightLaneLine = 11
  for _ in range(50):
    if drive.step(probability=0.0) == LCS.preLaneChange:
      break
  assert h.lane_change_state == LCS.preLaneChange
  assert h.next_lane_change and h.atc_repeat_crossed

  # Exit lanes open (3/5): brief white inner-dashed 15 during solid hold, then EV4 night misread 25.
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 3, 5
  cs.rightLaneLine = 15
  assert drive.step(10) == LCS.preLaneChange  # still inside 1.0 s solid hold
  cs.rightLaneLine = 25
  assert drive.step(20) == LCS.laneChangeStarting
  assert not cs.steeringPressed


@pytest.mark.parametrize('lane,count,line', [
  (3, 3, 25),  # rightmost lane: no interior lane confirmed on right
  (0, 0, 25),  # unknown lane count: stay conservative
  (3, 5, 21),  # solid yellow must still block even on interior lane
])
def test_ev4_non_controlled_fork_right_dusk_25_guards(drive, lane, count, line):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = False
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = lane, count
  nav.atcType, nav.xDistToTurn = 'fork right', 120
  cs.rightLaneLine = line
  assert drive.step(40) == LCS.preLaneChange


def test_ev4_non_controlled_fork_left_still_blocks_yellow_dashed_25(drive):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  h.atcPreLaneChange = True
  cs.vehicleNaviControlledAccessRoad = False
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 2, 3
  nav.atcType, nav.xDistToTurn = 'fork left', 120
  cs.leftLaneLine = 25
  assert drive.step(40) != LCS.laneChangeStarting


def test_ev4_freeway_pre_lane_retries_after_vision_flicker_when_nav_lane_unknown(drive):
  """000003f4 s8: lane=0/0 preLaneChange dropped to off on brief llp0 dip must retry once dashed lane opens."""
  h, cs, md, nav = drive.h, drive.cs, drive.md, drive.nav
  h.ev4_lane_checks = True
  h.atcPreLaneChange = True
  cs.vehicleNaviControlledAccessRoad = True
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 0, 0
  nav.atcType, nav.xDistToTurn = 'fork left prepare', 550
  cs.leftLaneLine = 21
  assert drive.step(5) == LCS.preLaneChange

  # Brief vision outer-left dropout forces pre_lane_direction=NONE -> FSM falls back to off.
  md.laneLineProbs = [0.1, 1.0, 1.0, 0.0]
  md.laneLines[0].y = [-2.0] * 33
  md.roadEdges[0].y = [-2.2] * 33
  assert drive.step(20) == LCS.off
  assert h.freeway_pre_lane_start is None

  # Mainline opens on left (wide edge + dashed 15): pre_lane_retry must recover after ATC_PRE_LANE_RETRY_S.
  md.laneLineProbs = [0.95, 1.0, 1.0, 0.0]
  md.laneLines[0].y = [-5.4] * 33
  md.roadEdges[0].y = [-10.0] * 33
  cs.leftLaneLine = 15
  assert drive.step(80) == LCS.laneChangeStarting
  assert h.lane_change_direction == log.LaneChangeDirection.left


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
