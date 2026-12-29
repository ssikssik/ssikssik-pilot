from types import SimpleNamespace as NS

import pytest

from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, ShortExitDashes
from openpilot.selfdrive.controls.lib.desire_lib.fork_cancel import AtcCrossing, ForkCancel
from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import atc_lane_change_unneeded, atc_prep_plan

LCS = log.LaneChangeState
Wait = log.LaneChangeWaitReason


@pytest.fixture
def drive(monkeypatch):
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.Params', lambda: NS())
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.CommandReader', lambda *a, **kw: NS(read=lambda **kw: None))
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.read_json', lambda *a: {})
  helper = DesireHelper(has_rear_bsm=True)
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
  state = NS(h=helper, cs=cs, md=md, radar=radar, nav=nav, now=10.0, valid=True, indicator_valid=False, lateral=True, stale_line=False)
  state.stock_tbt_age = None

  def step(n=1, probability=0.5, *, repeat_line=False):
    for _ in range(n):
      state.now += 0.05
      if not repeat_line:
        cs.laneLineInfoMonoTime = int((state.now - (1.0 if state.stale_line else 0.01)) * 1e9)
      if state.stock_tbt_age is not None:
        cs.vehicleNaviStockTbtMonoTime = int((state.now - state.stock_tbt_age) * 1e9)
      helper.update(cs, md, state.lateral, probability, nav, radar, atc_valid=state.valid, indicator_valid=state.indicator_valid,
                    long_active=getattr(state, "long_active", False))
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
  assert drive.h.lane_change_wait_reason == Wait.none


def test_wait_reason_follows_live_gate_and_resets_without_affecting_atc(drive):
  drive.cs.rightLaneLine = 11
  assert drive.step(10) == LCS.preLaneChange
  assert drive.h.lane_change_wait_reason == Wait.dashed
  drive.cs.rightLaneLine = 10
  drive.h.lane_change_delay = 0.5
  assert drive.step(2) == LCS.preLaneChange
  assert drive.h.lane_change_wait_reason == Wait.delay
  drive.h.laneChangeNeedTorque = 1
  assert drive.step(20) == LCS.preLaneChange
  assert drive.h.lane_change_wait_reason == Wait.steering
  drive.cs.tbtRightRearBlocked = True
  assert drive.step() == LCS.preLaneChange
  assert drive.h.lane_change_wait_reason == Wait.rear
  drive.cs.tbtRightRearBlocked = False
  drive.h.laneChangeNeedTorque = 0
  assert drive.step(10) == LCS.laneChangeStarting
  assert drive.h.lane_change_wait_reason == Wait.none
  assert drive.h.atc_lane_change and not drive.cs.steeringPressed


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
  assert drive.h.lane_change_wait_reason == {
    'object': Wait.front, 'bsd': Wait.blindspot, 'rear': Wait.rear, 'narrow': Wait.lane,
    'stale_line': Wait.line, 'inputs': Wait.inputs, 'radar_fault': Wait.inputs,
  }[block]
  drive.radar.leadsRight = []
  drive.radar.radarErrors.radarFault = False
  drive.cs.rightBlindspot = drive.cs.tbtRightRearBlocked = False
  drive.md.laneLines[3].y = [5.4] * 33
  drive.md.roadEdges[1].y = [8.0] * 33
  drive.stale_line, drive.valid = False, True
  drive.step(60)
  assert drive.h.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("reports,side,blocked", [(1, -1, False), (30, 1, False), (30, -1, True)])
def test_gv80_approach_gates_only_the_requested_side(drive, reports, side, blocked):
  from opendbc.can import CANPacker
  from opendbc.car.hyundai.gv80_radar import Gv80CornerRadar
  from opendbc.car.hyundai.radar_interface import get_corner_object_241_can_parser
  from opendbc.car.hyundai.values import CAR, HyundaiFlags

  cp = car.CarParams.new_message(carFingerprint=CAR.GENESIS_GV80, flags=int(HyundaiFlags.CANFD), safetyConfigs=[{}])
  parser = get_corner_object_241_can_parser(cp, True)
  packer = CANPacker(parser.dbc_name)
  radar = Gv80CornerRadar()
  addr = 0x279 if side < 0 else 0x241
  for i in range(30):
    now = 1_000_000_000 + i * 50_000_000
    frames = []
    if i < reports:
      frames.append(packer.make_can_msg(addr, parser.bus, {
        "OBJECT_ID": 7, "LONG_DIST": -45 + .75 * i, "LAT_DIST": 3.5 * side, "REL_SPEED": 15,
      }))
    parser.update([now, frames])
    drive.cs.leftBlindspot = drive.cs.rightBlindspot = False
    radar.update(parser, drive.cs, now)
    drive.cs.leftBlindspotOem = drive.cs.leftBlindspot
    drive.cs.rightBlindspotOem = drive.cs.rightBlindspot
    if i == 5:
      drive.cs.rightLaneLine = 15
    if drive.step() == LCS.laneChangeStarting:
      break
  assert drive.h.lane_change_state == (LCS.preLaneChange if blocked else LCS.laneChangeStarting)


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
  assert drive.h.lane_change_wait_reason != Wait.steering
  if not crossed:
    assert drive.h.lane_change_wait_reason == Wait.crossing
  assert drive.step(8) == (LCS.laneChangeStarting if crossed and next_line in CITY_AUTO_LINES else LCS.preLaneChange)


def _finish_right_atc(drive, crossed=True):
  assert drive.h.lane_change_state == LCS.laneChangeStarting
  if crossed:
    drive.md.laneLines[2].y[0] = 0.3
    drive.step()
    drive.md.laneLines[2].y[0] = 2.1
    drive.step()
    drive.md.laneLines[2].y[0] = 1.8
  for _ in range(50):
    if drive.step(probability=0.) == LCS.preLaneChange:
      break
  assert drive.h.lane_change_state == LCS.preLaneChange
  assert drive.h.next_lane_change and drive.h.atc_repeat_crossed == crossed
  assert drive.h.ev4_change_end == (1 if crossed else 2)
  assert not drive.h.atc_lane_change


def test_three_atc_lanes_each_require_crossing_finish_and_new_admission(drive):
  drive.cs.rightLaneLine = 15
  assert drive.step(25) == LCS.laneChangeStarting
  assert drive.h.atc_lane_change
  for _ in range(2):
    drive.cs.rightLaneLine = 10
    _finish_right_atc(drive)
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




@pytest.mark.parametrize('lane,count,line,opening,allowed', [
  (1, 2, 20, False, True),
  (4, 5, 20, False, True),   # EV4 00000442--24: interior right dusk dashed
  (3, 5, 25, False, True),   # EV4 interior right dusk inner-dashed
  (5, 5, 20, False, False),  # Outer right lane stays blocked
  (0, 0, 20, False, False),  # Unknown navi lane stays blocked
  (4, 5, 20, True, False),   # Short-exit opening requires white dashed 10/15
])
def test_ev4_highway_right_atc_uses_navi_interior_lane_for_dusk_20_25(drive, lane, count, line, opening, allowed):
  h, cs, nav = drive.h, drive.cs, drive.nav
  h.ev4_lane_checks = True
  cs.vehicleNaviControlledAccessRoad = True
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = lane, count
  nav.atcType, nav.xDistToTurn = 'fork right', 300
  cs.rightLaneLine = line
  if opening:
    cs.vehicleNaviForkLaneOpeningMonoTime = int(drive.now * 1e9)
  assert drive.step(25) == (LCS.laneChangeStarting if allowed else LCS.preLaneChange)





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


@pytest.fixture
def city_drive(drive, monkeypatch):
  d = drive
  d.h.kick_supported = d.h.boundary_indicator_supported = d.h.city_lane_signal_enabled = True
  d.indicator_valid = d.cs.turnSignalDriverValid = d.h.atcPreLaneChange = True
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviLaneCount = 2, 4
  d.cs.leftLaneLine = d.cs.rightLaneLine = 10
  d.nav.vehicleNaviAtcActive = True
  d.nav.atcType, d.nav.xTurnInfo, d.nav.xDistToTurn = 'atc right', 2, 160.
  d.echo = {}
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.read_json',
                      lambda path, default: {'stamp': d.now, 'mode': 2, **d.echo})
  return d


def city_request(d, side):
  for _ in range(30):
    assert d.step() != LCS.laneChangeStarting
    if d.h.city_lane_signal.request_ns:
      break
  assert d.h.city_lane_signal.request_ns > 0
  assert d.h.lane_change_state == LCS.preLaneChange
  assert d.h.auto_turn_signal == side and d.h.auto_turn_signal_lane_change
  return d.h.city_lane_signal.request_ns


def city_light(d, side, request):
  d.cs.leftBlinker, d.cs.rightBlinker = side == 1, side == 2
  d.cs.blinkerLamp = side
  d.echo = {'city_lane_signal': {'request': request, 'direction': 'left' if side == 1 else 'right', 'id': 'test:1'}}


@pytest.mark.parametrize('veto', ['brake', 'source', 'long_off'])
def test_stock_lamp_request_expires_when_permission_ends(city_drive, veto):
  d = city_drive
  d.nav.vehicleNaviAtcRequiresLong = d.long_active = True
  city_light(d, 2, city_request(d, 2))
  assert d.step(5) == LCS.preLaneChange
  d.cs.brakePressed = veto == 'brake'
  d.nav.vehicleNaviAtcBlocked = veto == 'source'
  d.long_active = veto != 'long_off'
  assert d.step() == LCS.off
  assert not d.h.city_lane_signal.request_ns and not d.h.auto_turn_signal


def test_stock_prepare_requires_long_control_even_with_earlier_atc_message(city_drive):
  d = city_drive
  d.nav.vehicleNaviAtcRequiresLong = True
  assert d.step(30) == LCS.off and not d.h.city_lane_signal.request_ns
  d.cs.blinkerLever = d.cs.turnSignalDriverDirection = 2
  d.cs.rightBlinker = True
  assert d.step() == LCS.preLaneChange and d.h.driver_blinker_state == 2


@pytest.mark.parametrize(('speed', 'wait_ticks'), [(20., 39), (10., 59)])
@pytest.mark.parametrize(('atc_type', 'side'), [('atc right', 2), ('turn left prepare', 1)])
def test_city_waits_for_its_actual_lamp_time_and_distance(city_drive, speed, wait_ticks, atc_type, side):
  d = city_drive
  d.cs.vEgo = speed
  d.nav.atcType, d.nav.xTurnInfo = atc_type, side
  request = city_request(d, side)
  assert d.step(10) == LCS.preLaneChange
  assert d.h.lane_change_wait_reason == Wait.signal
  city_light(d, side, request)
  assert d.step() == LCS.preLaneChange
  for frame in range(wait_ticks):
    d.cs.blinkerLamp = side if frame % 16 < 8 else 0
    assert d.step() == LCS.preLaneChange
  assert d.step(3) == LCS.laneChangeStarting
  assert d.h.city_lane_signal.request_ns == 0 and d.h.auto_turn_signal == side
  assert d.h.auto_turn_signal_lane_change


def test_city_can_indicate_while_waiting_for_front_gap(city_drive):
  d = city_drive
  d.radar.leadsRight = [{'status': True, 'dRel': 3., 'vRel': 0.}]
  request = city_request(d, 2)
  city_light(d, 2, request)
  assert d.step(48) == LCS.preLaneChange
  assert d.h.lane_change_wait_reason == Wait.front
  d.radar.leadsRight = []
  assert d.step(7) == LCS.laneChangeStarting


@pytest.mark.parametrize('fault', ['stale', 'route', 'road', 'direction', 'disabled', 'stale_feedback', 'new_id',
                                   'other_request', 'gap', 'no_more_flashes', 'new_target', 'new_source', 'hazard'])
def test_city_wait_cannot_transfer_or_restart_after_interruption(city_drive, fault):
  d = city_drive
  request = city_request(d, 2)
  city_light(d, 2, request)
  assert d.step(12) == LCS.preLaneChange
  if fault == 'stale':
    d.valid = False
  elif fault == 'route':
    d.nav.vehicleNaviAtcActive = False
  elif fault == 'road':
    d.cs.vehicleNaviControlledAccessRoad = True
  elif fault == 'direction':
    d.nav.xTurnInfo = 1
  elif fault == 'disabled':
    d.h.city_lane_signal_enabled = False
  elif fault == 'stale_feedback':
    d.echo = {'stamp': d.now - 1.}
  elif fault == 'new_id':
    d.echo['city_lane_signal']['id'] = 'another-hold'
  elif fault == 'other_request':
    d.echo['city_lane_signal']['request'] = request - 1
  elif fault == 'gap':
    d.now += .5
  elif fault == 'no_more_flashes':
    d.cs.blinkerLamp = 0
  elif fault == 'new_target':
    d.nav.xDistToTurn += 50.
  elif fault == 'new_source':
    d.cs.vehicleNaviTurnSource = 1
  else:
    d.cs.leftBlinker = True
  for _ in range(50):
    assert d.step() != LCS.laneChangeStarting
  assert d.h.city_lane_signal.request_ns == 0 and d.h.auto_turn_signal == 0
  d.cs.leftBlinker = d.cs.rightBlinker = False
  d.cs.blinkerLamp = 0
  d.valid = d.nav.vehicleNaviAtcActive = d.h.city_lane_signal_enabled = True
  d.cs.vehicleNaviControlledAccessRoad = False
  d.nav.xTurnInfo = 2
  assert d.step(50) == LCS.off
  assert d.h.city_lane_signal.request_ns == 0


@pytest.mark.parametrize('reason', ['outermost', 'solid', 'bsd', 'bad_radar', 'bad_lever', 'torque_mode', 'no_feedback'])
def test_city_never_starts_without_current_matched_lamp(city_drive, reason):
  d = city_drive
  if reason == 'outermost':
    d.cs.vehicleNaviCurrentLane = d.cs.vehicleNaviLaneCount
  elif reason == 'solid':
    d.cs.rightLaneLine = 11
  elif reason == 'bsd':
    d.cs.rightBlindspotOem = True
  elif reason == 'bad_radar':
    d.radar.radarErrors.canError = True
  elif reason == 'bad_lever':
    d.cs.turnSignalDriverValid = False
  elif reason == 'torque_mode':
    d.h.laneChangeNeedTorque = 1
  else:
    request = city_request(d, 2)
    city_light(d, 2, request - 1)
  for _ in range(180):
    assert d.step() != LCS.laneChangeStarting
    if reason != 'no_feedback':
      assert d.h.auto_turn_signal == 0
  assert d.h.city_lane_signal.request_ns == 0


def test_verified_driver_can_take_over_city_preparation(city_drive):
  d = city_drive
  city_request(d, 2)
  d.cs.rightBlinker, d.cs.turnSignalDriverDirection, d.cs.rightBlinkerStalkCount = True, 2, 1
  assert d.step() == LCS.laneChangeStarting
  assert d.h.city_lane_signal.request_ns == 0
  assert d.h.auto_turn_signal == 0


@pytest.mark.parametrize('other', ['highway', 'external', 'mode_off', 'fork', 'turn'])
def test_other_atc_never_uses_city_lead(city_drive, other):
  d = city_drive
  if other == 'highway':
    d.cs.vehicleNaviControlledAccessRoad = True
  elif other == 'external':
    d.nav.vehicleNaviAtcActive = False
  elif other == 'mode_off':
    d.h.city_lane_signal_enabled = False
  elif other == 'fork':
    d.nav.atcType, d.nav.xTurnInfo = 'fork right', 4
  else:
    d.nav.atcType = 'turn right'
  for _ in range(20):
    d.step()
    assert d.h.city_lane_signal.request_ns == 0
  if other != 'turn':
    assert d.h.lane_change_state == LCS.laneChangeStarting


@pytest.fixture
def obscured_city_lane(city_drive, monkeypatch):
  d = city_drive
  original = d.h._process_sides
  observed = NS(width=False, traffic=True, geometry=True, near_edge=3., far_edge=3.)

  def process(cs, md, radar):
    original(cs, md, radar)
    side = d.h.right
    side.lane_available, side.side_object_detected = observed.width, observed.traffic
    side.object_detected_count = 1 if observed.traffic else -1
    side.lane_change_available_geom = observed.geometry
    side.dist_to_edge, side.dist_to_edge_far = observed.near_edge, observed.far_edge
    side.lane_change_available = observed.geometry and not side.side_object_detected

  monkeypatch.setattr(d.h, '_process_sides', process)
  return d, observed


def test_obscured_lane_requires_fresh_evidence_and_never_grants_steering(obscured_city_lane):
  d, observed = obscured_city_lane
  d.nav.xDistToTurn = 205.
  d.step(15)
  assert d.h.city_lane_signal.request_ns == 0
  d.cs.vEgo = 12.
  d.nav.xDistToTurn = 193.  # Outside the 16-second signal window at this speed.
  d.step(3)
  assert d.h.city_lane_signal.request_ns == 0
  d.nav.xDistToTurn = 190.
  observed.geometry = False
  assert d.step(3) == LCS.preLaneChange
  assert d.h.city_lane_signal.request_ns == 0  # Raw edge clearance alone cannot start an indication.
  observed.geometry = True
  request = city_request(d, 2)
  city_light(d, 2, request)
  assert d.step(4) == LCS.preLaneChange
  observed.geometry = False
  observed.near_edge, observed.far_edge = 1.82, 1.96
  assert d.step(6) == LCS.preLaneChange
  observed.near_edge, observed.far_edge = 2.8, 3.1
  assert d.step(8) == LCS.preLaneChange  # Measured clearance recovers before the geometry filter.
  assert d.h.city_lane_signal.request_ns == request
  observed.geometry = True
  assert d.step(40) == LCS.preLaneChange  # Lamp lead is complete but the side vehicle still blocks movement.
  observed.traffic = False
  assert d.step(6) == LCS.preLaneChange
  assert d.h.city_lane_signal.request_ns == request
  observed.width = True
  assert d.step(4) == LCS.laneChangeStarting


@pytest.mark.parametrize('loss', ['solid', 'stale_line', 'bsd', 'front_only', 'nan_edge', 'zero_edge', 'near_edge', 'far_edge'])
def test_occluded_lamp_releases_on_hard_veto_or_sustained_geometry_loss(obscured_city_lane, loss):
  d, observed = obscured_city_lane
  request = city_request(d, 2)
  city_light(d, 2, request)
  assert d.step(3) == LCS.preLaneChange
  observed.geometry = False
  if loss == 'solid':
    d.cs.rightLaneLine = 11
  elif loss == 'stale_line':
    d.stale_line = True
  elif loss == 'bsd':
    d.cs.rightBlindspotOem = True
  elif loss == 'front_only':
    observed.traffic = False
    d.radar.leadsRight = [{'status': True, 'dRel': 3., 'vRel': 0.}]
  elif loss == 'nan_edge':
    observed.near_edge = float('nan')
  elif loss == 'zero_edge':
    observed.far_edge = 0.
  elif loss == 'near_edge':
    observed.near_edge = 2.
  else:
    observed.far_edge = 2.
  if loss in ('near_edge', 'far_edge'):
    assert d.step(6) == LCS.preLaneChange
    assert d.h.city_lane_signal.request_ns == request
    d.step(2)  # More than 0.35 s without both open edges.
  else:
    d.step()
  assert d.h.lane_change_state == LCS.off
  assert d.h.city_lane_signal.request_ns == 0 and d.h.auto_turn_signal == 0


def test_city_drops_obscured_lane_when_width_fails_to_reappear(city_drive, monkeypatch):
  d = city_drive
  original = d.h._process_sides

  def process(cs, md, radar):
    original(cs, md, radar)
    d.h.right.lane_available = False
    d.h.right.lane_change_available_geom = True

  monkeypatch.setattr(d.h, '_process_sides', process)
  d.radar.leadsRight = [{'status': True, 'dRel': 3., 'vRel': 0.}]
  request = city_request(d, 2)
  city_light(d, 2, request)
  assert d.step(15) == LCS.preLaneChange
  d.radar.leadsRight = []
  assert d.step(11) == LCS.off
  assert d.h.city_lane_signal.request_ns == 0 and d.h.auto_turn_signal == 0


@pytest.mark.parametrize('permission', ['tbt_lane_request', 'bluetooth_lane_request'])
def test_existing_kick_right_lamp_cannot_stand_in_for_city_lead(city_drive, monkeypatch, permission):
  d = city_drive
  d.h.params = NS(get_int=lambda name: 2 if name == 'AutoBlinkerControl' else 0,
                  get_bool=lambda name: name in ('CanfdBlinkerKick', 'AtcPreLaneChange'), get_float=lambda _: 0.)
  d.h._update_params_periodic = DesireHelper._update_params_periodic.__get__(d.h)
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.read_json', lambda path, default:
                      {'time': d.now, 'direction': 2, 'mask': 2, permission: 'accepted:1'}
                      if path.name == 'boundary-indicator.json' else {})
  d.cs.rightBlinker, d.cs.blinkerLamp = True, 2
  d.step(12)
  assert d.h.city_lane_signal.request_ns == 0
  if permission == 'tbt_lane_request':
    assert d.h.tbt_lane_signal
    assert d.h.driver_blinker_state == 0 and d.h.lane_change_state == LCS.preLaneChange
    d.cs.turnSignalDriverDirection, d.cs.rightBlinkerStalkCount = 2, 1
    assert d.step() == LCS.laneChangeStarting
  else:
    assert d.h.bluetooth_lane_signal == 2 and d.h.lane_change_state == LCS.laneChangeStarting
  assert d.h.auto_turn_signal == 0


@pytest.mark.parametrize('phase,setting,lane,count,external', [
  ('atc right', True, 2, 3, True), ('turn right prepare', False, 2, 3, False),
  ('turn right prepare', True, 0, 0, False), ('turn right prepare', True, 3, 3, False),
])
def test_independent_right_lamp_scope(city_drive, phase, setting, lane, count, external):
  from openpilot.selfdrive.controls.lib.desire_lib.city_lane_signal import city_signal_direction
  d = city_drive
  d.nav.atcType, d.nav.externalRouteActive = phase, external
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviLaneCount = lane, count
  assert city_signal_direction(d.cs, d.nav, setting) == 0


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_atc_confirms_dashes_without_an_extra_solid_hold(drive, mode):
  drive.h.laneLineCheck = mode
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
  assert drive.step(4) == LCS.preLaneChange
  assert drive.step() == LCS.laneChangeStarting
  assert not drive.cs.steeringPressed


def _open_right_lane(drive, mode, line):
  drive.h.laneLineCheck = mode
  drive.cs.rightLaneLine = 11
  drive.md.laneLineProbs[3] = 0.0
  drive.md.laneLines[3].y = drive.md.roadEdges[1].y = [2.8] * 33
  assert drive.step(30) == LCS.preLaneChange
  assert drive.h.auto_lane_change_enable
  drive.cs.rightLaneLine = line
  drive.md.laneLineProbs[3] = 1.0
  drive.md.laneLines[3].y = [5.4] * 33
  drive.md.roadEdges[1].y = [8.0] * 33


@pytest.mark.parametrize('repeat', [False, True])
@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('line', [11, 14, 2, 21])
def test_atc_new_lane_obeys_lane_line_check(drive, mode, line, repeat):
  if repeat:
    drive.cs.rightLaneLine = 10
    assert drive.step(10) == LCS.laneChangeStarting
    _finish_right_atc(drive)
  _open_right_lane(drive, mode, line)
  allowed = mode == 0 and line != 21
  assert drive.step(10) == (LCS.laneChangeStarting if allowed else LCS.preLaneChange)
  assert drive.h.right.lane_available_trigger
  assert not drive.cs.steeringPressed
  assert drive.h.atc_lane_change == allowed


def test_held_torque_cannot_repeat_unconfirmed_atc(drive):
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -540.
  _finish_right_atc(drive, crossed=False)
  for _ in range(12):
    assert drive.step() == LCS.preLaneChange
    assert not drive.h.atc_lane_change


@pytest.mark.parametrize('gap', ('none', 'invalid'))
def test_unconfirmed_atc_cannot_restart_after_a_short_cue_gap(drive, gap):
  d = drive
  d.h.ev4_lane_checks = True
  d.nav.xTurnInfo, d.nav.xDistToTurn = 4, 150
  d.cs.vehicleNaviControlledAccessRoad = True
  d.cs.rightLaneLine = 10
  assert d.step(36) == LCS.laneChangeStarting, d.h.lane_change_wait_reason
  _finish_right_atc(d, crossed=False)
  d.nav.atcType = 'none'
  d.valid = gap != 'invalid'
  d.nav.xTurnInfo, d.nav.xDistToTurn = -1, 0
  d.step(3)
  d.valid = True
  d.nav.xTurnInfo, d.nav.xDistToTurn = 4, 130
  d.nav.atcType = 'fork right'
  for _ in range(24):
    assert d.step() not in (LCS.laneChangeStarting, LCS.laneChangeFinishing)
  assert d.h.lane_change_wait_reason == Wait.crossing
  d.nav.atcType = 'none'
  d.step(3)
  d.nav.atcType, d.nav.xDistToTurn = 'fork right', 400
  assert d.step(20) == LCS.laneChangeStarting


def test_unconfirmed_atc_uses_published_turn_codes_and_empty_timeout():
  guard = AtcCrossing()
  nav = NS(atcType='fork right', xTurnInfo=4, xDistToTurn=150)
  guard.start(2, nav, 1.)
  guard.finish(True, 2, True, False)
  nav.xDistToTurn = 250
  assert guard.observe(nav, True, 1.05) == 2
  nav.xTurnInfo, nav.xDistToTurn = -1, 0
  for i in range(25):  # Contradictory direction still present.
    assert guard.observe(nav, True, 1.1 + i * .05) == 2
  nav.atcType = 'none'
  for i in range(21):  # Exactly a second from the first valid empty sample.
    assert guard.observe(nav, True, 4. + i * .05) == 2
  assert guard.observe(nav, True, 5.05) == 0
  nav.xTurnInfo, nav.xDistToTurn = 4, 150
  guard.start(2, nav, 6.)
  guard.finish(True, 2, True, False)
  for i, turn in enumerate((9, 10, 12, 255, 11)):
    nav.xTurnInfo = turn
    assert guard.observe(nav, True, 6.05 + i * .05) == (0 if turn == 11 else 2)


@pytest.mark.parametrize('gap', ['invalid', 'clock', 'unsupported', 'contradictory', 'held', 'continuous'])
def test_unconfirmed_atc_needs_continuous_valid_absence(drive, gap):
  d = drive
  d.h.ev4_lane_checks = True
  d.nav.xTurnInfo, d.nav.xDistToTurn = 4, 150
  d.cs.vehicleNaviControlledAccessRoad = True
  d.cs.rightLaneLine = 10
  assert d.step(36) == LCS.laneChangeStarting
  _finish_right_atc(d, crossed=False)
  d.nav.atcType, d.nav.xTurnInfo, d.nav.xDistToTurn = 'none', -1, 0
  d.step(5)
  if gap == 'invalid':
    d.valid = False
    d.step(22)
    d.valid = True
  elif gap == 'clock':
    d.now += 1.
  elif gap == 'unsupported':
    d.nav.xTurnInfo, d.nav.xDistToTurn = 255, 65535
    d.step(22)
  elif gap == 'contradictory':
    d.nav.xDistToTurn = 900
    d.step(22)
  elif gap == 'held':
    d.nav.xTurnInfo, d.nav.xDistToTurn = 4, 0
    d.step(12)
    d.nav.xDistToTurn = -50
    d.step(12)
  else:
    d.step(18)
  d.nav.xTurnInfo, d.nav.xDistToTurn = -1, 0
  d.step()
  d.nav.atcType, d.nav.xTurnInfo, d.nav.xDistToTurn = 'fork right', 4, 130
  if gap == 'continuous':
    assert d.step(20) == LCS.laneChangeStarting
  else:
    for _ in range(24):
      assert d.step() not in (LCS.laneChangeStarting, LCS.laneChangeFinishing)
    assert d.h.lane_change_wait_reason == Wait.crossing


@pytest.mark.parametrize('bsd_mode,blind,allowed', [(0, False, True), (0, True, True), (1, True, False)])
def test_new_driver_request_after_unconfirmed_atc_keeps_bsd_policy(drive, bsd_mode, blind, allowed):
  d = drive
  d.h.ev4_lane_checks = True
  d.h.laneChangeBsd = bsd_mode
  d.nav.xTurnInfo, d.nav.xDistToTurn = 4, 150
  d.cs.rightLaneLine = 10
  d.cs.vehicleNaviControlledAccessRoad = True
  assert d.step(36) == LCS.laneChangeStarting
  _finish_right_atc(d, crossed=False)
  d.nav.atcType = 'none'
  d.step(3)
  d.nav.atcType = 'fork right'
  d.cs.rightBlindspot = blind
  assert d.step(12) == LCS.preLaneChange
  d.cs.turnSignalDriverValid = d.indicator_valid = True
  d.cs.blinkerLever = d.cs.turnSignalDriverDirection = 2
  d.cs.rightBlinker, d.cs.rightBlinkerStalkCount = True, 1
  d.cs.steeringPressed, d.cs.steeringTorque = True, -300.
  for _ in range(10):
    if d.step() == LCS.laneChangeStarting:
      break
  assert (d.h.lane_change_state == LCS.laneChangeStarting) == allowed
  assert d.h.ev4_manual_bsd_start == (blind and allowed)
  d.step()
  assert not d.h.ev4_manual_bsd_start


def test_new_lane_repeat_needs_crossing(drive):
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting
  _finish_right_atc(drive, crossed=False)
  _open_right_lane(drive, 0, 11)
  assert drive.step(15) == LCS.preLaneChange
  assert drive.h.right.lane_available_trigger


def test_repeat_cannot_reuse_previous_opening(drive):
  _open_right_lane(drive, 0, 11)
  drive.md.roadEdges[1].y = [5.6] * 33
  assert drive.step(10) == LCS.laneChangeStarting
  _finish_right_atc(drive)
  assert drive.h.right.lane_appeared
  assert drive.step(20) == LCS.preLaneChange
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting


def test_repeat_cannot_reuse_previous_opening_with_stock_navi_last_lane(drive):
  _open_right_lane(drive, 0, 11)
  drive.md.roadEdges[1].y = [5.6] * 33
  assert drive.step(10) == LCS.laneChangeStarting
  drive.cs.vehicleNaviCurrentLane, drive.cs.vehicleNaviLaneCount = 3, 3
  _finish_right_atc(drive)
  assert drive.h.right.lane_appeared
  assert drive.step(20) == LCS.preLaneChange
  assert not drive.h.auto_lane_change_enable
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting


def test_repeat_opening_keeps_dashed_confirmation(drive):
  _open_right_lane(drive, 0, 11)
  assert drive.step(10) == LCS.laneChangeStarting
  _finish_right_atc(drive)
  _open_right_lane(drive, 1, 10)
  assert drive.step(6) == LCS.preLaneChange
  assert drive.step(6) == LCS.laneChangeStarting


@pytest.mark.parametrize('repeat', [False, True])
@pytest.mark.parametrize('block', ['stale_line', 'rear', 'bsd', 'radar', 'inputs', 'front_gap', 'earlier_exit', 'torque_setting'])
def test_atc_new_lane_still_requires_clear_inputs(drive, block, repeat):
  if repeat:
    drive.cs.rightLaneLine = 10
    assert drive.step(10) == LCS.laneChangeStarting
    _finish_right_atc(drive)
  _open_right_lane(drive, 0, 11)
  drive.stale_line = block == 'stale_line'
  drive.cs.tbtRightRearBlocked = block == 'rear'
  drive.cs.rightBlindspotOem = block == 'bsd'
  drive.radar.radarErrors.radarFault = block == 'radar'
  drive.valid = block != 'inputs'
  if block == 'front_gap':
    drive.radar.leadsRight = [{'status': True, 'dRel': 32.0, 'vRel': -10.0, 'vLead': 10.0}]
  elif block == 'earlier_exit':
    _, cs, nav = _fork(drive, 528, 2, 3, 11)
    nav.atcType = 'fork right'
    _exit_points(cs, MANJONG, 528)
  elif block == 'torque_setting':
    drive.h.laneChangeNeedTorque = 1
  assert drive.step(15) == LCS.preLaneChange


@pytest.mark.parametrize('mode', [1, 2])
def test_atc_solid_line_torque_override_requires_mode_two(drive, mode):
  _open_right_lane(drive, mode, 11)
  assert drive.step(10) == LCS.preLaneChange
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -1.0
  assert drive.step(2) == (LCS.laneChangeStarting if mode == 2 else LCS.preLaneChange)


def test_unverified_lamp_opposite_to_atc_needs_driver_torque(drive):
  # 3d1 2026-12-06 00:10:20: a left lamp nobody confirmed with the lever cancelled right ATC and changed left.
  drive.cs.leftLaneLine = drive.cs.rightLaneLine = 10
  assert drive.step(3) == LCS.preLaneChange  # Opposite lamp arrives during dashed confirmation.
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


@pytest.mark.parametrize("fault", ["missing", "old", "stale", "no_light", "ok"])
def test_ev4_native_city_requires_sent_request_and_fresh_lamp(city_drive, fault):
  d = city_drive
  d.h.kick_supported = False
  d.h.kick_model = d.h.ev4_lane_checks = True
  d.h.drive_profile = drive_profile("KIA_EV4")
  d.cs.turnSignalDriverValid = False
  d.cs.citySignalInputsValid = True
  request = city_request(d, 2)
  d.cs.citySignalSentRequest = {"missing": 0, "old": request - 1}.get(fault, request)
  for tick in range(46):
    d.cs.rightBlinker = fault != "no_light"
    d.cs.blinkerLamp = 2 if d.cs.rightBlinker and tick % 14 < 7 else 0
    if fault == "stale" and tick >= 10:
      d.cs.citySignalInputsValid = False
    if tick < 40 or fault != "ok":
      assert d.step() != LCS.laneChangeStarting
    else:
      d.step()
  assert (d.h.lane_change_state == LCS.laneChangeStarting) == (fault == "ok")


@pytest.mark.parametrize("distance, allowed", [(2001, False), (2000, True), (1500, True)])
def test_ev4_highway_stock_preparation_limit(drive, distance, allowed):
  d = drive
  d.h.ev4_lane_checks = d.h.atcPreLaneChange = True
  d.nav.vehicleNaviAtcActive = d.cs.vehicleNaviControlledAccessRoad = True
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviLaneCount = 2, 4
  d.cs.rightLaneLine = 15
  d.nav.atcType, d.nav.xDistToTurn = "fork right prepare", distance
  d.step(8)
  assert d.h.atc_pre_lane_move == allowed


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("block", ["none", "solid", "stale", "blindspot", "disabled", "tunnel"])
def test_ev4_freeway_preparation_full_admission(drive, side, block):
  d = drive
  d.h.ev4_lane_checks = True
  d.h.atcPreLaneChange = block != "disabled"
  d.cs.vehicleNaviControlledAccessRoad = True
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviLaneCount = 2, 4
  d.cs.naviTunnel = block == "tunnel"
  setattr(d.cs, side + "LaneLine", 11 if block == "solid" else 15)
  setattr(d.cs, side + "Blindspot", block == "blindspot")
  d.stale_line = block == "stale"
  d.nav.atcType, d.nav.xDistToTurn = f"fork {side} prepare", 1800
  began = any(d.step() == LCS.laneChangeStarting for _ in range(60))
  assert began == (block == "none")


@pytest.mark.parametrize("stock,separate,highway,city", [
  (False, False, 1200, 250), (False, True, 1200, 250), (True, False, 1200, 250), (True, True, 1200, 250)])
@pytest.mark.parametrize("freeway", [True, False])
def test_pre_lane_distance_source_and_edge(drive, stock, separate, highway, city, freeway):
  d = drive
  values = {
    'AtcPreLaneChange': True, 'VehicleNaviAtcPreLaneChange': True, 'VehicleNaviAtcSeparateSettings': separate,
    'AtcPreLaneChangeDistance': 1200, 'AtcCityPreLaneChangeDistance': 250,
    'VehicleNaviAtcPreLaneChangeDistance': 3100, 'VehicleNaviAtcCityPreLaneChangeDistance': 850,
  }
  d.h.params = NS(get_bool=values.__getitem__, get_int=values.__getitem__)
  d.h._read_pre_lane_settings()
  d.nav.vehicleNaviAtcActive = stock
  d.nav.atcType = 'fork right prepare' if freeway else 'turn right prepare'
  d.nav.xTurnInfo = 2
  d.cs.vehicleNaviControlledAccessRoad = freeway
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviLaneCount = 2, 4
  d.cs.rightLaneLine = 15
  d.nav.xDistToTurn = (highway if freeway else city) + 1
  d.step(8)
  assert not d.h.atc_pre_lane_move
  d.nav.xDistToTurn -= 1
  d.step(3)
  assert d.h.atc_pre_lane_move
  key = 'Atc' + ('PreLaneChangeDistance' if freeway else 'CityPreLaneChangeDistance')
  values[key] = 0
  d.h._read_pre_lane_settings()
  d.step(3)
  assert not d.h.atc_pre_lane_move
  assert d.h._pre_lane_distances() == ((0, city) if freeway else (highway, 0))


def test_stock_city_presignal_follows_city_distance(city_drive):
  d = city_drive
  d.h.atcPreLaneChange = True
  d.h.atcCityPreLaneChangeDistance = 800
  d.nav.atcType, d.nav.xTurnInfo, d.nav.xDistToTurn = 'turn right prepare', 2, 801
  d.step(15)
  assert not d.h.city_lane_signal.request_ns
  d.nav.xDistToTurn = 800
  city_request(d, 2)
  d.h.atcCityPreLaneChangeDistance = 0
  d.step()
  assert not d.h.city_lane_signal.request_ns


def _ic_split(drive):
  h, cs, nav, md = drive.h, drive.cs, drive.nav, drive.md
  h.ev4_lane_checks = True
  h.laneLineCheck = 1
  nav.vehicleNaviAtcActive, nav.xTurnInfo, nav.xDistToTurn, nav.nRoadLimitSpeed = True, 4, 20, 40
  cs.cruiseState.enabled = cs.vehicleNaviCurveRoadAllowed = cs.vehicleNaviIsolatedRightFork = True
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionDistance = 1, 2, 24.
  cs.vehicleNaviExitPoints = [{'source': 1, 'side': 2, 'distance': 24.}]
  cs.rightLaneLine = 12
  md.laneLineProbs = [0., .9, .5, 0.]
  md.roadEdgeStds = [.3, .4]
  md.roadEdges[1].y = [3.8] * 33
  assert drive.step(25) == LCS.preLaneChange
  # Opening ahead for 0.2 s, but still only a shoulder at the 1 s probe.
  md.roadEdges[1].y = [3.8] * 11 + [4.1, 4.3, 4.5, 4.6, 4.7] + [4.9] * 17
  assert drive.step(5) == LCS.preLaneChange
  md.roadEdges[1].y = [4.1] * 9 + [4.25, 4.45, 4.55, 4.65, 4.75, 4.85, 4.95] + [5.05] * 17
  assert drive.step() == LCS.preLaneChange


def _prepared_ic(d, *, crossed=True, interrupt=None):
  h, cs, nav, md = d.h, d.cs, d.nav, d.md
  h.ev4_lane_checks = h.atcPreLaneChange = True
  h.laneLineCheck = 1
  cs.cruiseState.enabled = cs.vehicleNaviCurveRoadAllowed = True
  cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnSource = 0x42, 4, 1
  cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide = 1, 2
  nav.vehicleNaviAtcActive, nav.xTurnInfo, nav.nRoadLimitSpeed = True, 4, 50
  nav.atcType = "fork right prepare"
  cs.rightLaneLine = 10
  md.roadEdgeStds = [.3, .5]
  began = finished = False
  # At 20 m/s, advance one metre per sample. Neither lane number is available.
  for distance in range(160, 32, -1):
    cs.vehicleNaviJunctionDistance = nav.xDistToTurn = distance
    cs.vehicleNaviIsolatedRightFork = distance <= 120
    if distance == 116 and crossed:
      md.laneLines[2].y[0] = .3
    if distance == 115:
      md.laneLines[2].y[0] = 2.1
    if distance == 114:
      md.laneLines[2].y[0] = 1.8
    if distance == 110:
      cs.rightLaneLine = 11
      md.laneLineProbs = [0., .9, .5, 0.]
      md.roadEdges[1].y = [3.8] * 33
    if distance == 65:
      nav.atcType = "fork right"
    if interrupt:
      interrupt(d, distance)
    state = d.step(probability=0. if distance <= 108 else .5)
    began |= state == LCS.laneChangeStarting and h.atc_lane_change
    finished |= state == LCS.laneChangeFinishing
  assert began and finished and h.freeway_pre_lane_start == 0
  if crossed:
    assert h.freeway_pre_lane_crossing.since >= 0.
  assert state == LCS.preLaneChange and not h.next_lane_change and h.auto_lane_change_enable


def _ramp_frame(d, distance, *, wide=False, std=.65, repeat_line=False):
  d.cs.vehicleNaviJunctionDistance = d.nav.xDistToTurn = distance
  d.cs.rightLaneLine = 12
  d.md.roadEdgeStds = [.3, std]
  d.md.roadEdges[1].y = ([4.1] * 9 + [4.25, 4.45, 4.55, 4.65, 4.75, 4.85, 4.95] + [5.05] * 17 if wide else
                        [3.8] * 11 + [4.1, 4.3, 4.5, 4.6, 4.7] + [4.9] * 17)
  return d.step(repeat_line=repeat_line)


@pytest.mark.parametrize('std,repeat', [(.68, False), (.852, False), (.852, True)])
def test_prepared_ic_waits_for_two_width_checks_after_crossing(drive, std, repeat):
  _prepared_ic(drive)
  for distance in range(32, 26, -1):
    assert _ramp_frame(drive, distance, repeat_line=repeat and distance == 30) == LCS.preLaneChange
  assert _ramp_frame(drive, 26, wide=True, std=.79) == LCS.preLaneChange
  assert _ramp_frame(drive, 25, wide=True, std=std) == LCS.laneChangeStarting
  assert drive.h.atc_lane_change and drive.h.lane_change_direction == log.LaneChangeDirection.right
  assert not drive.h._previous_freeway_lane_crossed(0, 2)
  assert drive.h.prepared_ramp is None
  # A persistent cue cannot launch a third change, even after the ramp move finishes.
  finished = False
  for _ in range(55):
    state = drive.step(probability=0.)
    finished |= state == LCS.laneChangeFinishing
    if finished:
      assert state != LCS.laneChangeStarting
  assert finished and state in (LCS.off, LCS.preLaneChange)


@pytest.mark.parametrize('field,value', [
  ('vehicleNaviTurnSource', 0), ('vehicleNaviTurnInfo', 3), ('vehicleNaviTurnDisplayType', 0),
  ('vehicleNaviTurnDistanceUnconfirmed', True), ('vehicleNaviMainline', True), ('vehicleNaviJunctionSide', 1),
  ('vehicleNaviLaneCount', 2), ('vehicleNaviCurrentLane', 15), ('vehicleNaviIsolatedRightFork', False),
  ('vehicleNaviJunctionDistance', 95.), ('steeringPressed', True), ('vehicleSensorsInvalid', True),
])
def test_prepared_ic_discards_changed_approach(drive, field, value):
  def interrupt(d, distance):
    if distance == 75:
      d.old = getattr(d.cs, field)
      setattr(d.cs, field, value)
    if distance == 74 and field != 'vehicleNaviJunctionDistance':
      setattr(d.cs, field, d.old)

  _prepared_ic(drive, interrupt=interrupt)
  for distance in range(32, 22, -1):
    assert _ramp_frame(drive, distance, wide=distance <= 26) != LCS.laneChangeStarting


@pytest.mark.parametrize('fault', [
  'not_crossed', 'late_crossing', 'external', 'incomplete', 'conflict', 'unreliable', 'solid', 'recent_solid', 'yellow', 'stale', 'duplicate',
  'clock_gap', 'weak_first', 'weak_second', 'narrowing', 'parallel_lane', 'radar', 'closing', 'blind', 'rear', 'driver', 'torque', 'disabled'
])
def test_prepared_ic_still_requires_current_clear_inputs(drive, fault):
  def interrupt(d, distance):
    if fault == 'late_crossing' and distance in (75, 74, 73):
      d.md.laneLines[2].y[0] = {75: .3, 74: 2.1, 73: 1.8}[distance]

  _prepared_ic(drive, crossed=fault not in ('not_crossed', 'late_crossing'), interrupt=interrupt)
  h, cs, md = drive.h, drive.cs, drive.md
  for distance in range(32, 26, -1):
    assert _ramp_frame(drive, distance) == LCS.preLaneChange
  assert _ramp_frame(drive, 26, wide=True, std=.85 if fault == 'weak_first' else .65) == LCS.preLaneChange
  if fault == 'external':
    drive.nav.externalRouteActive = True
  elif fault == 'incomplete':
    h.freeway_pre_lane_crossing.since = -1.
  elif fault in ('conflict', 'unreliable'):
    h.lane_estimator.update = lambda *a, **kw: NS(current_lane=1, total_lanes=2 if fault == 'conflict' else 1,
                                                  source='sensor', confidence=.9 if fault == 'conflict' else .74)
  elif fault == 'recent_solid':
    h.atc_solid_time[2] = drive.now - .2
  elif fault == 'stale':
    drive.stale_line = True
  elif fault == 'clock_gap':
    drive.now += .2
  elif fault == 'parallel_lane':
    md.laneLineProbs = [0., .9, .5, .8]
  elif fault == 'radar':
    drive.radar.radarErrors.radarFault = True
  elif fault == 'closing':
    drive.radar.leadsRight = [{'status': True, 'dRel': 18., 'vRel': -6.}]
  elif fault == 'blind':
    cs.rightBlindspotOem = True
  elif fault == 'rear':
    cs.tbtRightRearBlocked = True
  elif fault == 'driver':
    cs.steeringPressed = True
  elif fault == 'torque':
    h.laneChangeNeedTorque = 1
  elif fault == 'disabled':
    drive.lateral = False
  if fault in ('solid', 'yellow', 'narrowing'):
    cs.rightLaneLine = {'solid': 11, 'yellow': 22, 'narrowing': 12}[fault]
    if fault == 'narrowing':
      md.roadEdges[1].y = [y - .04 for y in md.roadEdges[1].y]
      md.roadEdgeStds = [.3, .85]
    result = drive.step()
  else:
    result = _ramp_frame(drive, 25, wide=True, std=.9 if fault == 'weak_second' else .65, repeat_line=fault == 'duplicate')
  assert result != LCS.laneChangeStarting and not h.atc_lane_change


def test_isolated_ev4_ic_opening_before_parallel_lane(drive):
  _ic_split(drive)
  assert drive.step() == LCS.laneChangeStarting
  assert drive.h.atc_lane_change and not drive.h.right.edge_available and not drive.h.right.lane_available


@pytest.mark.parametrize('fault', ['second_exit', 'external', 'other_car', 'other_turn', 'too_far', 'stale', 'bsd',
                                   'rear', 'radar', 'object', 'driver', 'solid', 'yellow', 'recent_solid', 'torque',
                                   'wide_shoulder', 'uncertain', 'interior', 'cancel', 'no_cruise', 'delay', 'gap'])
def test_ev4_ic_opening_requires_current_clear_inputs(drive, fault):
  _ic_split(drive)
  h, cs, nav = drive.h, drive.cs, drive.nav
  if fault == 'second_exit':
    cs.vehicleNaviIsolatedRightFork = False
  elif fault == 'external':
    nav.vehicleNaviAtcActive = False
  elif fault == 'other_car':
    h.ev4_lane_checks = False
  elif fault == 'other_turn':
    nav.xDistToTurn = 80
  elif fault == 'too_far':
    cs.vehicleNaviJunctionDistance = nav.xDistToTurn = 50
  elif fault == 'stale':
    drive.stale_line = True
  elif fault == 'bsd':
    cs.rightBlindspotOem = True
  elif fault == 'rear':
    cs.tbtRightRearBlocked = True
  elif fault == 'radar':
    drive.radar.radarErrors.radarFault = True
  elif fault == 'object':
    drive.radar.leadsRight = [{'status': True, 'dRel': 18., 'vRel': -6.}]
  elif fault == 'driver':
    cs.steeringPressed, cs.steeringTorque = True, 300
  elif fault == 'solid':
    cs.rightLaneLine = 11
  elif fault == 'yellow':
    cs.rightLaneLine = 22
  elif fault == 'recent_solid':
    h.atc_solid_time[2] = drive.now - 0.5
  elif fault == 'torque':
    h.laneChangeNeedTorque = 1
  elif fault == 'wide_shoulder':
    drive.md.roadEdges[1].y = [4.6] * 33
  elif fault == 'uncertain':
    drive.md.roadEdgeStds = [.3, .9]
  elif fault == 'interior':
    cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 1, 2
  elif fault == 'cancel':
    nav.atcType = "fork right canceled"
  elif fault == 'no_cruise':
    cs.cruiseState.enabled = False
  elif fault == 'delay':
    h.lane_change_delay = 1.
  elif fault == 'gap':
    drive.now += .3
  assert drive.step() != LCS.laneChangeStarting


def arm_mainline_exit(d, left, *, expand=True):
  d.h.atcPreLaneChange = left  # Left ATC requires opt-in. Exercise right with the logged setting off.
  d.nav.atcType = ''
  d.step(4)
  d.h.ev4_lane_checks = True
  d.cs.vehicleNaviMainline = d.cs.vehicleNaviControlledAccessRoad = True
  d.cs.vehicleNaviLaneCount = 4
  d.cs.vehicleNaviCurrentLane = 1 if left else 4
  d.cs.leftLaneLine = d.cs.rightLaneLine = 11
  d.nav.atcType = 'fork left' if left else 'fork right'
  d.nav.vehicleNaviAtcActive = True
  d.nav.xTurnInfo, d.nav.xDistToTurn = (3 if left else 4), 180
  assert d.step(25) == LCS.preLaneChange
  if expand:
    d.cs.vehicleNaviLaneCount = 5
    d.cs.vehicleNaviCurrentLane = 2 if left else 4
  else:
    d.cs.vehicleNaviJunctionType = 1
    d.cs.vehicleNaviJunctionSide = 1 if left else 2
    d.cs.vehicleNaviJunctionDistance = 177
  assert d.step(6) == LCS.preLaneChange


@pytest.mark.parametrize('left', [False, True])
@pytest.mark.parametrize('expand', [False, True])
@pytest.mark.parametrize('line', [10, 15])
def test_mainline_exit_after_confirmed_dashes(drive, left, expand, line):
  arm_mainline_exit(drive, left, expand=expand)
  setattr(drive.cs, 'leftLaneLine' if left else 'rightLaneLine', line)
  assert drive.step(4) == LCS.preLaneChange
  assert drive.step(2) == LCS.laneChangeStarting


@pytest.mark.parametrize('block', ['bsd', 'rear', 'front', 'stale', 'earlier', 'position', 'route', 'mainline',
                                   'torque', 'yellow', 'unknown', 'flicker', 'gap', 'no_junction', 'other_side', 'conflict'])
def test_mainline_exit_keeps_guards(drive, block):
  d = drive
  arm_mainline_exit(d, False, expand=block not in ('no_junction', 'other_side'))
  d.cs.rightLaneLine = 15
  if block == 'bsd':
    d.cs.rightBlindspotOem = True
  elif block == 'rear':
    d.cs.tbtRightRearBlocked = True
  elif block == 'front':
    d.radar.leadsRight = [{'status': True, 'dRel': 3.0, 'vRel': -1.0, 'vLead': 19.0, 'dPath': 2.0, 'radarTrackId': 1}]
  elif block == 'stale':
    d.stale_line = True
  elif block == 'earlier':
    d.cs.vehicleNaviJunctionType, d.cs.vehicleNaviJunctionDistance = 1, 50
  elif block == 'position':
    d.cs.vehicleNaviCurrentLane = 3
  elif block == 'route':
    d.nav.xDistToTurn = 330
  elif block == 'mainline':
    d.cs.vehicleNaviMainline = False
  elif block == 'torque':
    d.h.laneChangeNeedTorque = 1
  elif block == 'yellow':
    d.cs.rightLaneLine = 25
  elif block == 'unknown':
    d.cs.rightLaneLine = 12
  elif block == 'flicker':
    d.step(3)
    d.cs.rightLaneLine = 11
    d.step()
    d.cs.rightLaneLine = 15
    assert d.step(4) == LCS.preLaneChange
    return
  elif block == 'gap':
    d.now += .3
  elif block == 'no_junction':
    d.cs.vehicleNaviJunctionType = 0
  else:
    d.cs.vehicleNaviJunctionType, d.cs.vehicleNaviJunctionDistance = 1, 175
    d.cs.vehicleNaviJunctionSide = 1
  assert all(d.step() != LCS.laneChangeStarting for _ in range(8))


def test_mainline_exit_left_still_requires_opt_in(drive):
  arm_mainline_exit(drive, True)
  drive.h.atcPreLaneChange = False
  drive.cs.leftLaneLine = 15
  assert all(drive.step() != LCS.laneChangeStarting for _ in range(30))


def test_mainline_exit_rechecks_after_brief_block(drive):
  arm_mainline_exit(drive, False)
  drive.cs.rightLaneLine = 15
  drive.step(3)
  drive.cs.tbtRightRearBlocked = True
  assert drive.step() == LCS.preLaneChange
  drive.cs.tbtRightRearBlocked = False
  assert drive.step(4) == LCS.preLaneChange
  assert drive.step(2) == LCS.laneChangeStarting


def _recommended(d, lane=3, *, turn=4, mask=0b1100, count=4):
  d.nav.externalRouteActive, d.nav.vehicleNaviAtcActive = True, False
  d.nav.xTurnInfo, d.nav.xDistToTurn = turn, 180
  d.nav.atcLaneCount, d.nav.atcRecommendedLaneMask = count, mask
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviLaneCount = lane, 4
  d.cs.leftLaneLine = d.cs.rightLaneLine = 15
  d.cs.vehicleNaviControlledAccessRoad = turn in (3, 4)
  d.h.ev4_lane_checks = True


@pytest.mark.parametrize('turn,phase,lane,mask,target,changes,start', [
  (4, 'fork right prepare', 2, 0b1100, 3, 1, 600),
  (4, 'fork right prepare', 1, 0b1100, 3, 2, 1100),
  (4, 'fork right prepare', 1, 0b1000, 4, 3, 1600),
  (3, 'fork left prepare', 4, 0b0011, 2, 2, 1100),
  (3, 'fork left prepare', 3, 0b1010, 2, 1, 600),
  (2, 'turn right prepare', 2, 0b1100, 3, 1, 410),
  (1, 'turn left prepare', 4, 0b0011, 2, 2, 500),
])
def test_atc_times_nearest_recommendation(drive, turn, phase, lane, mask, target, changes, start):
  d = drive
  _recommended(d, lane, turn=turn, mask=mask)
  d.h.atcPreLaneChange = True
  d.cs.vEgo = 25.
  d.nav.atcType, d.nav.xDistToTurn = phase, start + 1
  plan = atc_prep_plan(d.cs, d.nav, freeway=turn >= 3, max_distance=2000 if turn >= 3 else 500)
  assert (plan.target, plan.changes, plan.start_distance, plan.wait) == (target, changes, start, True)
  assert d.step(40) == LCS.off
  assert not d.h.atc_pre_lane_move and not d.h.auto_turn_signal_lane_change
  d.nav.xDistToTurn = start
  assert d.step(40) == LCS.laneChangeStarting
  assert d.h.atc_lane_change


@pytest.mark.parametrize('freeway,speed,delay,limit,start', [
  (True, 25., 2., 2000, 650), (True, 30., 2., 2000, 710), (True, 10., 0., 2000, 550),
  (True, 25., 0., 400, 400), (False, 15., 1., 500, 325), (False, 9., 0., 500, 260),
])
def test_prep_uses_speed_delay_and_road_limit(drive, freeway, speed, delay, limit, start):
  d = drive
  _recommended(d, 2, turn=4 if freeway else 2)
  d.cs.vEgo = speed
  d.nav.atcType = 'fork right prepare' if freeway else 'turn right prepare'
  plan = atc_prep_plan(d.cs, d.nav, freeway=freeway, max_distance=limit, delay=delay)
  assert plan.start_distance == start
  assert atc_prep_plan(d.cs, d.nav, freeway=freeway, max_distance=0) is None


@pytest.mark.parametrize('limit,start', [(30, 260), (50, 300), (80, 390), (100, 450)])
def test_city_move_budget_precedes_active_guidance(drive, limit, start):
  d = drive
  _recommended(d, 2, turn=2)
  d.cs.vEgo = 10.
  d.nav.atcType, d.nav.nRoadLimitSpeed = 'turn right prepare', limit
  assert atc_prep_plan(d.cs, d.nav, freeway=False, max_distance=500).start_distance == start


def test_timing_threshold_recrossing_cannot_bypass_countersteer_cooldown(drive):
  d = drive
  _recommended(d, 2)
  d.h.atcPreLaneChange, d.h.ev4_lane_checks = True, False
  d.h.laneChangeDelay = 1.
  d.cs.vEgo = 25.
  d.nav.atcType, d.nav.xDistToTurn = 'fork right prepare', 620
  assert d.step(8) == LCS.preLaneChange
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.
  assert d.step() == LCS.off
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.
  d.cs.vEgo = 23.
  d.step(10)
  d.nav.xDistToTurn = 600
  assert all(d.step() == LCS.off for _ in range(180))
  assert d.step(45) == LCS.laneChangeStarting


@pytest.mark.parametrize('city,ev4', [(True, True), (False, False), (False, True)])
def test_prep_wait_cannot_turn_unconfirmed_crossing_into_a_new_attempt(drive, city, ev4):
  d = drive
  _recommended(d, 1, turn=2 if city else 4)
  d.h.atcPreLaneChange, d.h.ev4_lane_checks = True, ev4
  d.cs.vEgo = 15. if city else 20.
  d.nav.atcType = 'turn right prepare' if city else 'fork right prepare'
  d.nav.xDistToTurn = 435 if city else 1000
  assert d.step(40) == LCS.laneChangeStarting
  # No physical crossing in the model. A lane index update alone must not rearm ATC.
  d.cs.vehicleNaviCurrentLane = 2
  d.step(50, probability=0.)
  assert not d.h.atc_repeat_crossed and d.h.auto_turn_signal == log.LaneChangeDirection.none
  d.nav.xDistToTurn = 310 if city else 550
  assert all(d.step() not in (LCS.laneChangeStarting, LCS.laneChangeFinishing) for _ in range(100))


def test_freeway_replans_only_after_finishing_and_stops_at_first_recommended_lane(drive):
  d = drive
  _recommended(d, 1)
  d.h.atcPreLaneChange = True
  d.nav.atcType, d.nav.xDistToTurn = 'fork right prepare', 1000
  assert d.step(35) == LCS.laneChangeStarting
  for lane in (2, 3):
    d.md.laneLines[2].y[0] = .3
    d.step()
    d.md.laneLines[2].y[0] = 2.1
    d.cs.vehicleNaviCurrentLane = lane
    assert d.step() == LCS.laneChangeStarting
    d.md.laneLines[2].y[0] = 1.8
    assert d.step(12, probability=0.) == LCS.laneChangeFinishing
    assert d.step(110, probability=0.) == LCS.off
    assert not d.h.atc_pre_lane_move
    if lane == 2:
      d.nav.xDistToTurn = 551
      assert d.step(30) == LCS.off
      d.nav.xDistToTurn = 550
      assert d.step(35) == LCS.laneChangeStarting
  d.nav.xDistToTurn = 400
  assert d.step(60) == LCS.off


@pytest.mark.parametrize('case', ['expired', 'conflict', 'no_lane', 'wrong_direction', 'cancelled', 'active', 'no_speed'])
def test_no_preparation_timing_with_uncertain_position_or_unrelated_cue(drive, case):
  d = drive
  _recommended(d, 2)
  d.nav.atcType, d.nav.xDistToTurn = 'fork right prepare', 900
  if case == 'expired':
    d.nav.atcRecommendedLaneMask = 0
  elif case == 'conflict':
    d.cs.vehicleNaviMappedLaneCount = 3
  elif case == 'no_lane':
    d.cs.vehicleNaviCurrentLane = d.cs.vehicleNaviLaneCount = 0
  elif case == 'wrong_direction':
    d.nav.xTurnInfo = 3
  elif case == 'cancelled':
    d.nav.atcType = 'fork right canceled'
  elif case == 'active':
    d.nav.atcType = 'fork right'
  else:
    d.cs.vEgo = float('nan')
  assert atc_prep_plan(d.cs, d.nav, freeway=True, max_distance=2000) is None


@pytest.mark.parametrize('block', ['cancel', 'solid', 'blindspot', 'disabled', 'delay'])
def test_timed_preparation_keeps_existing_blocks(drive, block):
  d = drive
  _recommended(d, 2)
  d.h.atcPreLaneChange = block != 'disabled'
  d.nav.atcType, d.nav.xDistToTurn = 'fork right prepare', 900
  if block == 'cancel':
    d.h.atc_active = 2
  elif block == 'solid':
    d.cs.rightLaneLine = 11
  elif block == 'blindspot':
    d.cs.rightBlindspotOem = True
  elif block == 'delay':
    d.h.laneChangeDelay = 2.
  d.step(25)
  d.nav.xDistToTurn = 590 if block == 'delay' else 550
  assert all(d.step() in (LCS.off, LCS.preLaneChange) for _ in range(25))
  if block == 'delay':
    assert d.h.atc_pre_lane_move
    assert d.step(30) == LCS.laneChangeStarting
  if block == 'cancel':
    assert d.h.atc_active == 2


@pytest.mark.parametrize('turn,phase,lane,mask', [
  (4, 'fork right prepare', 3, 0b1100), (3, 'fork left prepare', 2, 0b0011),
  (2, 'turn right prepare', 3, 0b1100), (1, 'turn left prepare', 2, 0b0011),
  (4, 'fork right', 3, 0b1100), (3, 'fork left', 2, 0b0011),
  (2, 'atc right', 3, 0b1100), (1, 'atc left', 2, 0b0011),
  (4, 'fork right', 3, 0b0010),  # Moving farther right would increase the gap.
])
def test_external_recommendation_stops_additional_automatic_changes(drive, turn, phase, lane, mask):
  _recommended(drive, lane, turn=turn, mask=mask)
  drive.h.atcPreLaneChange = True
  drive.nav.atcType = phase
  for _ in range(40):
    assert drive.step() not in (LCS.laneChangeStarting, LCS.laneChangeFinishing)
    assert not drive.h.atc_pre_lane_move
    assert not drive.h.atc_lane_change
    assert not drive.h.auto_turn_signal_lane_change


@pytest.mark.parametrize('change', ['not_there', 'no_mask', 'other_count', 'map_conflict', 'stock', 'disconnected', 'bad_mask'])
def test_external_lane_recommendation_fallback_keeps_regular_fork(drive, change):
  _recommended(drive)
  if change == 'not_there':
    drive.cs.vehicleNaviCurrentLane = 2
  elif change == 'no_mask':
    drive.nav.atcRecommendedLaneMask = 0
  elif change == 'other_count':
    drive.nav.atcLaneCount = 5
  elif change == 'map_conflict':
    drive.cs.vehicleNaviMappedLaneCount = 3
  elif change == 'stock':
    drive.nav.vehicleNaviAtcActive = True
  elif change == 'disconnected':
    drive.nav.externalRouteActive = False
  else:
    drive.nav.atcRecommendedLaneMask |= 1 << 4
  assert drive.step(40) == LCS.laneChangeStarting


def test_recommendation_only_stops_next_change_after_crossing(drive):
  d = drive
  _recommended(d, 2)
  assert d.step(30) == LCS.laneChangeStarting
  d.md.laneLines[2].y[0] = 0.3
  d.step()
  d.md.laneLines[2].y[0] = 2.1
  d.cs.vehicleNaviCurrentLane = 3
  assert d.step() == LCS.laneChangeStarting and d.h.crossing.since >= 0.
  d.md.laneLines[2].y[0] = 1.8
  assert d.step(12, probability=0.) == LCS.laneChangeFinishing
  assert d.step(50, probability=0.) == LCS.preLaneChange
  assert not d.h.atc_lane_change
  # Once the recommendation clears, recheck the dashed boundary from scratch.
  d.nav.atcRecommendedLaneMask = 0
  assert d.step(2) == LCS.preLaneChange
  assert d.step(8) == LCS.laneChangeStarting


def test_recommended_lane_keeps_manual_request(drive):
  _recommended(drive)
  drive.step(30)
  drive.cs.rightBlinker = drive.cs.turnSignalDriverValid = True
  drive.cs.turnSignalDriverDirection = 2
  assert drive.step(5) == LCS.laneChangeStarting
  assert not drive.h.atc_lane_change


def test_recommended_lane_preserves_intersection_turn(drive):
  _recommended(drive, turn=2)
  drive.h.atcPreLaneChange = drive.h.enable_turn_desires = True
  drive.nav.atcType, drive.nav.xDistToTurn = 'turn right', 50
  drive.step(35)
  assert drive.h.desire == log.Desire.none
  drive.nav.xDistToTurn = 35
  drive.step()
  assert drive.h.desire == log.Desire.turnRight
  assert not drive.h.atc_pre_lane_move


def test_turn_in_recommended_lane_cannot_use_pending_lane_change_on_line_edge(drive):
  d = drive
  _recommended(d, turn=2)
  d.h.atcPreLaneChange = d.h.enable_turn_desires = True
  d.nav.atcType, d.nav.xDistToTurn = 'turn right', 50
  d.cs.rightLaneLine = 11
  d.md.roadEdges[1].y = [5.2] * 33  # Classifier keeps the previous lane change while the turn is not open.
  d.step(5)
  d.cs.rightLaneLine = 15
  assert d.step() != LCS.laneChangeStarting
  d.nav.xDistToTurn = 35
  d.md.roadEdges[1].y = [8.0] * 33
  d.step()
  assert d.h.desire == log.Desire.turnRight


@pytest.mark.parametrize('blocked', [False, True])
def test_recommended_outer_lane_leaves_confirmed_exit_to_existing_admission(drive, blocked):
  d = drive
  _recommended(d, 4, mask=0b1000)
  d.cs.vehicleNaviJunctionType, d.cs.vehicleNaviJunctionSide = 1, 2
  d.cs.vehicleNaviJunctionDistance = 177.
  d.cs.rightBlindspot = blocked
  assert d.step(35) == (LCS.preLaneChange if blocked else LCS.laneChangeStarting)


def test_sensor_lane_only_holds_changes_when_count_and_confidence_match(drive):
  d = drive
  _recommended(d)
  d.cs.vehicleNaviCurrentLane = d.cs.vehicleNaviLaneCount = 0
  d.md.roadEdges[0].y = [-9.] * 33
  d.md.roadEdges[1].y = [5.4] * 33
  d.cs.rightBlindspot = True
  d.step(40)
  d.cs.rightBlindspot = False
  assert d.h.lane_position.label == '3/4' and d.h.lane_position.source == 'sensor'
  assert d.step(60) == LCS.preLaneChange
  d.nav.atcLaneCount = 5
  assert d.step(10) == LCS.laneChangeStarting


def test_recommendation_flicker_does_not_clear_cancel_for_same_preparation(drive):
  d = drive
  _recommended(d)
  d.h.atcPreLaneChange = True
  d.nav.atcType, d.nav.xDistToTurn = 'fork right prepare', 750
  d.h.atc_active = 2  # Driver cancelled this ATC request.
  d.step(5)
  d.nav.atcRecommendedLaneMask = 0
  assert d.step(50) == LCS.off
  assert d.h.atc_active == 2


@pytest.fixture
def stock_fork(drive, monkeypatch):
  d = drive
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.clock_gettime_ns', lambda clock: int(d.now * 1e9))
  d.h.ev4_lane_checks = True
  d.nav.vehicleNaviAtcActive, d.nav.externalRouteActive = True, False
  d.cs.vehicleNaviMainline = d.cs.vehicleNaviControlledAccessRoad = True
  d.cs.vehicleNaviTurnSource = 1
  d.cs.vehicleNaviTurnInfo = d.nav.xTurnInfo = 4
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 180
  d.cs.vehicleNaviCurrentLane = d.cs.vehicleNaviLaneCount = d.cs.vehicleNaviMappedLaneCount = 2
  d.cs.vehicleNaviForkLane, d.cs.vehicleNaviForkLaneHold = 3, True
  d.cs.leftLaneLine = d.cs.rightLaneLine = 15
  d.stock_tbt_age = .1
  return d


def test_stock_forecast_arriving_inside_the_configured_window(stock_fork):
  d = stock_fork
  d.h.atcPreLaneChange = True
  d.cs.vehicleNaviForkLane, d.cs.vehicleNaviForkLaneHold = 0, False
  d.cs.vehicleNaviCurveRouteState, d.cs.vehicleNaviCurrentLane = 1, 1
  d.nav.atcType, d.nav.xDistToTurn = 'fork right prepare', 2000
  d.cs.vehicleNaviTurnDistance = 2030
  assert d.step(30) == LCS.off
  plan = atc_prep_plan(d.cs, d.nav, freeway=True, max_distance=2000, stock_now_ns=int(d.now * 1e9))
  assert plan.target is None and plan.changes == 1 and plan.wait
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 1918
  d.cs.vehicleNaviForkPrepLane = 2
  assert d.step(30) == LCS.off
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 600
  assert d.step(30) == LCS.off
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 550
  assert d.step(30) == LCS.laneChangeStarting


@pytest.mark.parametrize('turn,lane,bound', [(4, 3, 700), (4, 2, 1050), (3, 4, 1550)])
def test_native_guidance_waits_for_late_forecast_without_losing_move_budget(stock_fork, turn, lane, bound):
  d = stock_fork
  d.h.atcPreLaneChange = True
  d.cs.vehicleNaviForkLane, d.cs.vehicleNaviForkLaneHold = 0, False
  d.cs.vehicleNaviCurveRouteState = 1
  d.cs.vehicleNaviCurrentLane = lane
  d.cs.vehicleNaviMappedLaneCount = d.cs.vehicleNaviLaneCount = 4
  d.cs.vehicleNaviTurnInfo = d.nav.xTurnInfo = turn
  d.nav.atcType = 'fork right prepare' if turn == 4 else 'fork left prepare'
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 1999
  assert d.step(60) == LCS.off
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = bound + 1
  assert d.step(25) == LCS.off
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = bound
  assert d.step(40) == LCS.laneChangeStarting


@pytest.mark.parametrize('turn,lane,target,threshold', [(4, 3, 4, 550), (4, 2, 4, 1050), (4, 1, 4, 1550), (3, 4, 2, 1050), (3, 2, 2, 0)])
def test_native_preparation_times_mainline_only(stock_fork, turn, lane, target, threshold):
  d = stock_fork
  d.h.atcPreLaneChange = True
  d.cs.vehicleNaviForkLane, d.cs.vehicleNaviForkLaneHold = 0, False
  d.cs.vehicleNaviCurveRouteState = 1
  d.cs.vehicleNaviCurrentLane = lane
  d.cs.vehicleNaviMappedLaneCount = d.cs.vehicleNaviLaneCount = 4
  d.cs.vehicleNaviForkPrepLane = target
  d.cs.vehicleNaviTurnInfo = d.nav.xTurnInfo = turn
  d.nav.atcType = 'fork right prepare' if turn == 4 else 'fork left prepare'
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = max(1200, threshold + 1)
  assert d.step(40) == LCS.off
  plan = atc_prep_plan(d.cs, d.nav, freeway=True, max_distance=2000, stock_now_ns=int(d.now * 1e9))
  assert (plan.target, plan.changes, plan.start_distance, plan.wait) == (target, abs(target - lane), threshold, True)
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = max(400, threshold)
  assert d.step(40) == (LCS.laneChangeStarting if threshold else LCS.off)


@pytest.mark.parametrize('fault', ['age', 'external', 'extra_lane', 'distance', 'direction', 'route', 'exit', 'projected'])
def test_native_timing_rejects_unmatched_or_future_lane(stock_fork, fault):
  d = stock_fork
  d.cs.vehicleNaviCurveRouteState = 1
  d.nav.atcType = 'fork right prepare'
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviForkPrepLane = 1, 2
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 1200
  d.cs.vehicleNaviStockTbtMonoTime = now = int(d.now * 1e9)
  if fault == 'age':
    now += 550_000_001
  elif fault == 'external':
    d.nav.externalRouteActive = True
  elif fault == 'extra_lane':
    d.cs.vehicleNaviLaneCount = 3
  elif fault == 'distance':
    d.nav.xDistToTurn += 31
  elif fault == 'direction':
    d.cs.vehicleNaviTurnInfo = 3
  elif fault == 'route':
    d.cs.vehicleNaviCurveRouteState = 0
  elif fault == 'exit':
    d.cs.vehicleNaviForkPrepLane = 3
  else:
    d.cs.vehicleNaviStockTbtMonoTime = 0
  assert atc_prep_plan(d.cs, d.nav, freeway=True, max_distance=2000, stock_now_ns=now) is None


def _left_after_right_cancel(d, *, gap=1, distance=341, cancel=True):
  d.h.fork_cancel = ForkCancel()
  d.h.atcPreLaneChange = True
  d.cs.vehicleNaviForkLaneHold = False
  d.cs.vehicleNaviCurrentLane = d.cs.vehicleNaviLaneCount = d.cs.vehicleNaviMappedLaneCount = 4
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 26
  d.nav.atcType = 'fork right canceled'
  d.cs.steeringPressed, d.cs.steeringTorque = cancel, 350 if cancel else 0
  d.step()
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0
  d.nav.atcType, d.nav.xTurnInfo, d.nav.xDistToTurn = 'none', -1, 0
  d.step(gap)
  d.nav.atcType = 'fork left'
  d.cs.vehicleNaviTurnInfo = d.nav.xTurnInfo = 3
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = distance


def test_ev4_near_left_merge_after_vetoed_right_exit_waits_for_driver(stock_fork):
  d = stock_fork
  _left_after_right_cancel(d)
  for _ in range(125):
    assert d.step() in (LCS.off, LCS.preLaneChange)
    assert not d.h.atc_pre_lane_move
  d.cs.steeringPressed, d.cs.steeringTorque = True, 300
  assert d.step(4) == LCS.laneChangeStarting
  assert d.h.lane_change_direction == log.LaneChangeDirection.left


@pytest.mark.parametrize('case', ['no_veto', 'far', 'late', 'external', 'reroute', 'inactive', 'right'])
def test_ev4_right_cancel_does_not_suppress_an_independent_next_fork(stock_fork, case):
  d = stock_fork
  _left_after_right_cancel(d, gap=12 if case == 'late' else 1, distance=600 if case == 'far' else 341, cancel=case != 'no_veto')
  if case == 'external':
    d.nav.externalRouteActive = True
  if case in ('reroute', 'inactive', 'right'):
    d.step(2)
    assert d.h.fork_cancel.confirm_left
    if case == 'reroute':
      d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 450
    elif case == 'inactive':
      d.lateral = False
      d.step()
      assert not d.h.fork_cancel.confirm_left
      d.nav.atcType, d.nav.xTurnInfo, d.nav.xDistToTurn = 'none', -1, 0
      d.lateral = True
      d.step(3)
      d.nav.atcType, d.nav.xTurnInfo, d.nav.xDistToTurn = 'fork left', 3, 341
    else:
      d.nav.atcType = 'fork right prepare'
      d.cs.vehicleNaviTurnInfo = d.nav.xTurnInfo = 4
      d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 1993
      d.cs.vehicleNaviCurrentLane = 3
      d.cs.vehicleNaviLaneCount = d.cs.vehicleNaviMappedLaneCount = 5
  assert d.step(35) == LCS.laneChangeStarting
  assert not d.h.fork_cancel.confirm_left
  assert d.h.atc_pre_lane_move
  expected = log.LaneChangeDirection.right if case == 'right' else log.LaneChangeDirection.left
  assert d.h.lane_change_direction == expected


@pytest.mark.parametrize('phase', ['fork left prepare', 'fork left'])
def test_ev4_stock_fork_stops_at_second_lane_on_left_split(stock_fork, phase):
  d = stock_fork
  d.h.atcPreLaneChange = True
  d.cs.vehicleNaviLaneCount = d.cs.vehicleNaviMappedLaneCount = 4
  d.cs.vehicleNaviTurnInfo = d.nav.xTurnInfo = 3
  d.cs.vehicleNaviForkLane = 2
  d.nav.atcType = phase
  for _ in range(40):
    assert d.step() in (LCS.off, LCS.preLaneChange)
    assert not d.h.atc_pre_lane_move and not d.h.atc_lane_change
  d.cs.vehicleNaviForkLaneHold = False
  assert d.step(30) == LCS.laneChangeStarting


def test_ev4_stock_fork_waits_for_new_lane_and_stops_only_after_crossing(stock_fork):
  d = stock_fork
  assert d.step(35) == LCS.preLaneChange
  assert d.h.atc_dashed_count == 0
  # The camera sees the new exit lane while the mainline map still has two.
  d.cs.vehicleNaviLaneCount, d.cs.vehicleNaviForkLaneHold = 3, False
  d.cs.tbtRightRearBlocked = True
  assert d.step(15) == LCS.preLaneChange
  d.cs.tbtRightRearBlocked = False
  assert d.step(2) == LCS.preLaneChange
  assert d.step(8) == LCS.laneChangeStarting and d.h.atc_lane_change
  d.md.laneLines[2].y[0] = .3
  d.step()
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviForkLaneHold = 3, True
  d.md.laneLines[2].y[0] = 2.1
  assert d.step() == LCS.laneChangeStarting and d.h.crossing.since >= 0.
  d.md.laneLines[2].y[0] = 1.8
  assert d.step(12, probability=0.) == LCS.laneChangeFinishing
  assert d.step(50, probability=0.) == LCS.preLaneChange
  assert d.h.atc_repeat_crossed and not d.h.atc_lane_change and d.h.atc_dashed_count == 0
  # A release must require new dashed-line confirmation.
  d.cs.vehicleNaviForkLaneHold = False
  assert d.step(2) == LCS.preLaneChange
  assert d.step(8) == LCS.laneChangeStarting


def test_ev4_stock_fork_preserves_driver_lever(stock_fork):
  d = stock_fork
  assert d.step(35) == LCS.preLaneChange
  d.cs.rightBlinker = d.cs.turnSignalDriverValid = True
  d.cs.turnSignalDriverDirection = 2
  assert d.step(5) == LCS.laneChangeStarting
  assert not d.h.atc_lane_change


@pytest.mark.parametrize('changing', [False, True])
def test_ev4_stock_fork_opening_keeps_countersteer_cancel(stock_fork, changing):
  d = stock_fork
  d.h.fork_cancel = ForkCancel()
  assert d.step(35) == LCS.preLaneChange
  if changing:
    d.cs.vehicleNaviLaneCount, d.cs.vehicleNaviForkLaneHold = 3, False
    assert d.step(10) == LCS.laneChangeStarting
    d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviForkLaneHold = 3, True
  d.cs.steeringPressed, d.cs.steeringTorque = True, 420
  assert d.step() == LCS.off
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.
  d.cs.vehicleNaviCurrentLane, d.cs.vehicleNaviLaneCount, d.cs.vehicleNaviForkLaneHold = 2, 3, False
  assert all(d.step() == LCS.off for _ in range(40))
  if changing:
    assert d.h.atc_active == 2
  else:
    assert d.h.fork_cancel.side == 2


@pytest.mark.parametrize('fault', ['stale', 'future', 'carplay', 'external', 'inactive', 'non_ev4'])
def test_ev4_stock_fork_without_fresh_native_route_keeps_existing_atc(stock_fork, fault):
  d = stock_fork
  if fault == 'stale':
    d.stock_tbt_age = .6
  elif fault == 'future':
    d.stock_tbt_age = -.1
  elif fault == 'carplay':
    d.stock_tbt_age = None  # Projected guidance has no native TBT receipt.
  elif fault == 'external':
    d.nav.externalRouteActive = True
  elif fault == 'inactive':
    d.nav.vehicleNaviAtcActive = False
  else:
    d.h.ev4_lane_checks = False
  assert d.step(35) == LCS.laneChangeStarting


@pytest.mark.parametrize('field,value', [
  ('canValid', False), ('vehicleNaviMainline', False), ('vehicleNaviTurnSource', 2),
  ('vehicleNaviTurnInfo', 3), ('vehicleNaviTurnDistance', 211.), ('vehicleNaviForkLane', 0),
  ('vehicleNaviTurnDistanceUnconfirmed', True), ('vehicleNaviForkLane', 2), ('vehicleNaviCurrentLane', 1),
  ('vehicleNaviCurrentLane', 0), ('vehicleNaviLaneCount', 15), ('vehicleNaviMappedLaneCount', 0),
])
def test_ev4_stock_fork_invalid_inputs_cannot_hold_atc(stock_fork, field, value):
  d = stock_fork
  d.step()
  now = int(d.now * 1e9)
  assert atc_lane_change_unneeded(d.cs, d.nav, stock_now_ns=now)
  setattr(d.cs, field, value)
  assert not atc_lane_change_unneeded(d.cs, d.nav, stock_now_ns=now)


@pytest.mark.parametrize('phase,hold', [
  ('fork right prepare', True), ('atc right', True), ('fork left', False), ('fork right canceled', False), ('turn right', False),
])
def test_ev4_stock_fork_only_holds_matching_lane_change_cue(stock_fork, phase, hold):
  d = stock_fork
  d.nav.atcType = phase
  d.step()
  assert atc_lane_change_unneeded(d.cs, d.nav, stock_now_ns=int(d.now * 1e9)) == hold


@pytest.mark.parametrize('distance', [29, 701])
def test_ev4_stock_fork_matching_distances_outside_approach_do_not_hold(stock_fork, distance):
  d = stock_fork
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = distance
  d.step()
  assert not atc_lane_change_unneeded(d.cs, d.nav, stock_now_ns=int(d.now * 1e9))


def arm_short_exit(d, *, solid=True, line=15):
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 52
  d.cs.vehicleNaviCurveRouteState = 1
  d.cs.rightLaneLine = 11 if solid else 15
  assert d.step(25) == LCS.preLaneChange
  d.cs.vehicleNaviLaneCount = 3
  d.cs.vehicleNaviForkLaneOpeningMonoTime = int(d.now * 1e9)
  d.cs.rightLaneLine = line


@pytest.mark.parametrize('solid', [False, True])
@pytest.mark.parametrize('line', [10, 15])
@pytest.mark.parametrize('pre_lane', [False, True])
def test_ev4_short_exit_overlaps_checks_but_waits_for_real_opening(stock_fork, solid, line, pre_lane):
  d = stock_fork
  d.h.atcPreLaneChange = pre_lane
  arm_short_exit(d, solid=solid, line=line)
  assert all(d.step() == LCS.preLaneChange for _ in range(6))
  assert d.h.atc_dashed_count == 0
  d.cs.vehicleNaviForkLaneHold = False
  assert d.step() == LCS.laneChangeStarting
  assert d.h.atc_lane_change


def test_ev4_short_exit_does_not_skip_sample_count(stock_fork):
  d = stock_fork
  arm_short_exit(d)
  assert d.step(3) == LCS.preLaneChange
  d.cs.vehicleNaviForkLaneHold = False
  assert d.step() == LCS.preLaneChange
  assert d.step(2) == LCS.laneChangeStarting


def test_ev4_short_exit_preserves_recent_solid_hold_without_confirmed_white_edge(stock_fork):
  d = stock_fork
  d.cs.rightLaneLine = 21
  assert d.step(25) == LCS.preLaneChange
  d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 52
  d.cs.vehicleNaviCurveRouteState = 1
  d.cs.vehicleNaviLaneCount = 3
  d.cs.vehicleNaviForkLaneOpeningMonoTime = int(d.now * 1e9)
  d.cs.rightLaneLine = 15
  assert d.step(6) == LCS.preLaneChange
  assert d.h.short_exit_dashes.ready() and d.h.mainline_exit is None
  d.cs.vehicleNaviForkLaneHold = False
  assert all(d.step() == LCS.preLaneChange for _ in range(12))


@pytest.mark.parametrize('line', [11, 12, 20, 21, 22, 25])
def test_ev4_short_exit_cannot_promote_nonpermitted_markings(stock_fork, line):
  d = stock_fork
  arm_short_exit(d, line=line)
  assert d.step(6) == LCS.preLaneChange
  d.cs.vehicleNaviForkLaneHold = False
  assert all(d.step() == LCS.preLaneChange for _ in range(25))


@pytest.mark.parametrize('fault', [
  'rear', 'oem', 'front', 'stale_line', 'stale_tbt', 'gap', 'missing_opening', 'new_opening', 'conflict',
  'external', 'earlier', 'tbt_jump', 'torque_required', 'bad_marking', 'driver', 'arrived', 'no_map', 'outside', 'route', 'future',
])
def test_ev4_short_exit_discards_held_evidence_on_interruption(stock_fork, fault):
  d = stock_fork
  arm_short_exit(d, solid=False)
  assert d.step(6) == LCS.preLaneChange
  assert d.h.short_exit_dashes is not None and d.h.short_exit_dashes.ready()
  if fault == 'rear':
    d.cs.tbtRightRearBlocked = True
  elif fault == 'oem':
    d.cs.rightBlindspotOem = True
  elif fault == 'front':
    d.radar.leadsRight = [{'status': True, 'dRel': 3.0, 'vRel': -1.0, 'vLead': 19.0, 'dPath': 2.0, 'radarTrackId': 1}]
  elif fault == 'stale_line':
    d.stale_line = True
  elif fault == 'stale_tbt':
    d.stock_tbt_age = .65
  elif fault == 'gap':
    d.now += .16
  elif fault == 'missing_opening':
    d.cs.vehicleNaviForkLaneOpeningMonoTime = 0
  elif fault == 'new_opening':
    d.cs.vehicleNaviForkLaneOpeningMonoTime = int(d.now * 1e9)
  elif fault == 'conflict':
    d.cs.vehicleNaviJunctionType, d.cs.vehicleNaviJunctionSide = 1, 1
  elif fault == 'external':
    d.nav.externalRouteActive = True
  elif fault == 'earlier':
    d.cs.vehicleNaviJunctionType, d.cs.vehicleNaviJunctionSide, d.cs.vehicleNaviJunctionDistance = 1, 2, 20
    d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 140
  elif fault == 'tbt_jump':
    d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 75
  elif fault == 'torque_required':
    d.h.laneChangeNeedTorque = 1
  elif fault == 'bad_marking':
    d.cs.rightLaneLine = 25
  elif fault == 'driver':
    d.cs.steeringPressed, d.cs.steeringTorque = True, 420
  elif fault == 'arrived':
    d.cs.vehicleNaviCurrentLane = 3
  elif fault == 'no_map':
    d.cs.vehicleNaviMappedLaneCount = 0
  elif fault == 'route':
    d.cs.vehicleNaviCurveRouteState = 2
  elif fault == 'future':
    d.cs.vehicleNaviForkLaneOpeningMonoTime = int((d.now + 1.) * 1e9)
  else:
    d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 29
  assert d.step() != LCS.laneChangeStarting
  assert d.h.short_exit_dashes is None or not d.h.short_exit_dashes.ready()
  if fault in ('rear', 'front', 'stale_line', 'bad_marking', 'new_opening', 'gap'):
    d.cs.tbtRightRearBlocked = d.stale_line = False
    d.cs.rightLaneLine = 15
    d.radar.leadsRight = []
    d.cs.vehicleNaviForkLaneHold = False
    assert d.step(3) == LCS.preLaneChange


def test_ev4_short_exit_repeated_timestamp_does_not_accumulate():
  dashes = ShortExitDashes(123, 50., 1., 1.)
  for t in (1.10, 1.10, 1.10, 1.21, 1.21):
    assert dashes.observe(123, 46., t)
  assert not dashes.ready()
  assert not dashes.observe(123, 46., 1.18)


@pytest.mark.parametrize('change', ['missing', 'replaced', 'stale', 'external', 'distance'])
def test_short_exit_loss_cannot_credit_held_dashes_to_recent_solid(stock_fork, change):
  d = stock_fork
  arm_short_exit(d)
  assert d.step(6) == LCS.preLaneChange
  d.cs.vehicleNaviForkLaneHold = False
  if change == 'missing':
    d.cs.vehicleNaviForkLaneOpeningMonoTime = 0
  elif change == 'replaced':
    d.cs.vehicleNaviForkLaneOpeningMonoTime = int(d.now * 1e9)
  elif change == 'stale':
    d.stock_tbt_age = .65
  elif change == 'external':
    d.nav.externalRouteActive = True
  else:
    d.cs.vehicleNaviTurnDistance = d.nav.xDistToTurn = 29
  # Five model frames, only three separate camera receipts after the release.
  for i in range(5):
    assert d.step(repeat_line=bool(i % 2)) == LCS.preLaneChange


@pytest.mark.parametrize("case, blocked", [
  ("unknown", True), ("passed", True), ("different_exit", True), ("matched", False), ("enough_time", False),
  ("known_lane", False), ("external", False), ("selected", False), ("other_car", False),
])
def test_ev4_close_right_fork_needs_corroboration(drive, case, blocked):
  cs, nav = drive.cs, drive.nav
  drive.h.ev4_lane_checks = case != "other_car"
  nav.vehicleNaviAtcActive = True
  nav.externalRouteActive = case == "external"
  nav.xTurnInfo = cs.vehicleNaviTurnInfo = 4
  cs.vehicleNaviTurnSource = 1
  cs.vehicleNaviTurnDisplayType = 0x93
  nav.xDistToTurn = cs.vehicleNaviTurnDistance = 150 if case == "enough_time" else 46
  cs.vehicleNaviMainline = True
  cs.vehicleNaviCurveRouteState = int(case == "selected")
  if case == "known_lane":
    cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = 3, 5
  if case in ("matched", "passed", "different_exit"):
    cs.vehicleNaviJunctionType, cs.vehicleNaviJunctionSide = 1, 2
    cs.vehicleNaviJunctionDistance = {"passed": 0, "matched": 45, "different_exit": 500}[case]
  cs.rightLaneLine = 15
  nav.nRoadLimitSpeed = 80
  assert drive.step(26) == (LCS.preLaneChange if blocked else LCS.laneChangeStarting)
  if blocked:
    cs.steeringPressed, cs.steeringTorque = True, -600
    assert drive.step(2) == LCS.laneChangeStarting


@pytest.mark.parametrize('repeat, distance, known, blocked', [
  (False, 60, False, False), (True, 60, False, True), (True, 100, False, False), (True, 60, True, False),
])
def test_ev4_city_second_move_requires_time_or_lane(repeat, distance, known, blocked):
  from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import ev4_late_atc_move
  cs = car.CarState.new_message(canValid=True, vEgo=13., vehicleNaviTurnSource=1, vehicleNaviTurnInfo=2,
                                vehicleNaviTurnDistance=distance, vehicleNaviCurrentLane=2 if known else 0,
                                vehicleNaviLaneCount=3 if known else 0)
  nav = NS(vehicleNaviAtcActive=True, atcType='atc right', xTurnInfo=2, xDistToTurn=distance)
  assert ev4_late_atc_move(cs, nav, repeat=repeat) == blocked


@pytest.mark.parametrize('equipped, fresh', [(False, True), (True, False)])
def test_oem_bsm_required_for_atc_and_torqueless_driver_change(drive, equipped, fresh):
  drive.h.has_rear_bsm = equipped
  drive.h.require_live_bsm = True
  drive.cs.tbtRearInputsAvailable = fresh
  drive.cs.rightLaneLine = 10
  assert drive.step(25) == LCS.off
  drive.cs.rightBlinker = True
  drive.cs.turnSignalDriverValid = True
  drive.cs.turnSignalDriverDirection = 2
  assert drive.step(20) == LCS.preLaneChange
  drive.cs.steeringPressed, drive.cs.steeringTorque = True, -500.
  assert drive.step(5) == LCS.laneChangeStarting
  assert not drive.h.atc_lane_change


def test_bsm_loss_does_not_interrupt_accepted_crossing(drive):
  drive.h.require_live_bsm = True
  drive.cs.rightLaneLine = 10
  assert drive.step(25) == LCS.laneChangeStarting
  drive.cs.tbtRearInputsAvailable = False
  assert drive.step(4) == LCS.laneChangeStarting


@pytest.mark.parametrize('block', ['none', 'bsd', 'front', 'rear', 'oem', 'stale'])
def test_pending_atc_turn_does_not_lock_into_lane_change(drive, block):
  drive.nav.atcType = 'turn right'
  drive.nav.xDistToTurn = 31
  drive.cs.vEgo = 16.8
  drive.md.roadEdges[1].y = [4.7] * 33
  drive.cs.rightLaneLine = 10
  assert drive.step(6) == LCS.preLaneChange
  assert drive.h.desire == log.Desire.none

  drive.md.roadEdges[1].y = [6.2] * 33
  drive.nav.xDistToTurn = 18
  if block == 'bsd':
    drive.cs.rightBlindspot = True
  elif block == 'front':
    drive.radar.leadsRight = [{'status': True, 'dRel': 3., 'vRel': -1.}]
  elif block == 'rear':
    drive.cs.tbtRightRearBlocked = True
  elif block == 'oem':
    drive.cs.rightBlindspotOem = True
  elif block == 'stale':
    drive.valid = False
  if block == 'none':
    assert drive.step() == LCS.off
    assert drive.h.desire == log.Desire.turnRight
  else:
    assert drive.step(4) == LCS.preLaneChange
    assert drive.h.desire == log.Desire.none


def test_atc_turn_does_not_redirect_executing_fork(drive):
  drive.cs.rightLaneLine = 10
  assert drive.step(8) == LCS.laneChangeStarting
  drive.nav.atcType = 'turn right'
  drive.nav.xDistToTurn = 20
  assert drive.step() == LCS.laneChangeStarting
  assert drive.h.desire == log.Desire.laneChangeRight



@pytest.mark.parametrize('manual', [False, True])
def test_atc_wait_distinguishes_neutral_kick_lamp_from_driver_tap(drive, manual):
  drive.indicator_valid = True
  drive.h.kick_supported = True
  drive.cs.turnSignalDriverValid = True
  drive.cs.rightBlinker = True
  drive.cs.turnSignalDriverDirection = 2 if manual else 0
  drive.nav.atcType = 'turn right'
  drive.nav.xDistToTurn = 33
  drive.md.roadEdges[1].y = [4.7] * 33
  assert drive.step() == LCS.preLaneChange
  drive.cs.turnSignalDriverDirection = 0
  drive.cs.rightLaneLine = 10
  assert drive.step(5) == (LCS.laneChangeStarting if manual else LCS.preLaneChange)


@pytest.mark.parametrize('lane,count,line,allowed', [
  (2, 4, 20, True),   # EV4 city right interior dusk dashed
  (2, 4, 25, True),   # EV4 city right interior dusk inner-dashed
  (4, 4, 20, False),  # EV4 city rightmost lane blocked
  (0, 0, 20, False),  # Unknown navi lane cannot promote 20
])
def test_ev4_city_pre_lane_uses_navi_interior_lane_for_dusk_20_25_dashes(drive, lane, count, line, allowed):
  drive.h.ev4_lane_checks = True
  drive.h.atcPreLaneChange = True
  drive.h.atcCityPreLaneChangeDistance = 400
  drive.cs.vehicleNaviControlledAccessRoad = False
  drive.cs.rightLaneLine = line
  drive.cs.vehicleNaviCurrentLane = lane
  drive.cs.vehicleNaviLaneCount = count
  drive.nav.atcType = ''
  drive.step(25)
  drive.nav.atcType = 'turn right prepare'
  drive.nav.xTurnInfo = 2
  drive.nav.xDistToTurn = 250.0
  result = drive.step(20)
  assert result == (LCS.laneChangeStarting if allowed else LCS.off)


def test_ev4_city_signal_uses_navi_interior_lane_for_right_dusk_dashes():
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib.desire_lib.city_lane_signal import CityLaneSignal
  signal = CityLaneSignal()
  cs = SimpleNamespace(
    vehicleNaviCurrentLane=2, vehicleNaviLaneCount=4,
    leftBlindspot=False, leftBlindspotOem=False,
    rightBlindspot=False, rightBlindspotOem=False, tbtRightRearBlocked=False,
    laneLineInfoMonoTime=int(9.95 * 1e9), canValid=True, vEgo=12.0, gearShifter='drive',
    citySignalInputsValid=True, turnSignalDriverValid=True, turnSignalDriverDirection=0,
    blinkerLever=0, steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
    cruiseCancelState=False, naviTunnel=False, naviRoundabout=False, tbtRearInputsAvailable=True,
  )
  side = SimpleNamespace(
    object_detected_count=0, lane_line_info_raw=20,
    lane_available=True, lane_change_available_geom=True,
    dist_to_edge=5.0, dist_to_edge_far=5.0,
  )
  assert not signal.candidate(cs, side, 2, 10.0, 120.0, True, True, native_ev4=True, allow_right_dusk=False)
  assert signal.candidate(cs, side, 2, 10.0, 120.0, True, True, native_ev4=True, allow_right_dusk=True)
  assert not signal.candidate(cs, side, 1, 10.0, 120.0, True, True, native_ev4=True, allow_right_dusk=True)
  cs.vehicleNaviCurrentLane = 4
  assert not signal.candidate(cs, side, 2, 10.0, 120.0, True, True, native_ev4=True, allow_right_dusk=True)


@pytest.mark.parametrize('lane,count,expected', [
  (3, 5, False),  # Navi confirms interior lane: vision dropout must not arm last-lane latch
  (5, 5, True),   # Navi confirms last lane
  (0, 0, True),   # No navi lane: retain vision last-lane fallback
])
def test_navi_interior_lane_prevents_false_last_lane_atc_arming(drive, lane, count, expected):
  drive.cs.vehicleNaviCurrentLane = lane
  drive.cs.vehicleNaviLaneCount = count
  drive.cs.rightLaneLine = 11
  drive.md.laneLineProbs[3] = 0.0
  drive.md.laneLines[3].y = drive.md.roadEdges[1].y = [2.8] * 33
  assert drive.step(30) == LCS.preLaneChange
  assert drive.h.auto_lane_change_enable == expected
