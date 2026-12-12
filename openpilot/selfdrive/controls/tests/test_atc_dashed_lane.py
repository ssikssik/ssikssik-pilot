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
  state = NS(h=helper, cs=cs, md=md, radar=radar, nav=nav, now=10.0, valid=True, indicator_valid=False, lateral=True, stale_line=False)

  def step(n=1, probability=0.5):
    for _ in range(n):
      state.now += 0.05
      cs.laneLineInfoMonoTime = int((state.now - (1.0 if state.stale_line else 0.01)) * 1e9)
      helper.update(cs, md, state.lateral, probability, nav, radar, atc_valid=state.valid, indicator_valid=state.indicator_valid)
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


@pytest.mark.parametrize(('speed', 'wait_ticks'), [(20., 39), (10., 59)])
@pytest.mark.parametrize(('atc_type', 'side'), [('atc right', 2), ('turn left prepare', 1)])
def test_city_waits_for_its_actual_lamp_time_and_distance(city_drive, speed, wait_ticks, atc_type, side):
  d = city_drive
  d.cs.vEgo = speed
  d.nav.atcType, d.nav.xTurnInfo = atc_type, side
  request = city_request(d, side)
  assert d.step(10) == LCS.preLaneChange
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


@pytest.mark.parametrize("fault", ["missing", "old", "stale", "no_light", "ok"])
def test_ev4_native_city_requires_sent_request_and_fresh_lamp(city_drive, fault):
  d = city_drive
  d.h.kick_supported = False
  d.h.kick_model = d.h.ev4_lane_checks = True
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
  values = dict(AtcPreLaneChange=True, VehicleNaviAtcPreLaneChange=True, VehicleNaviAtcSeparateSettings=separate,
                AtcPreLaneChangeDistance=1200, AtcCityPreLaneChangeDistance=250,
                VehicleNaviAtcPreLaneChangeDistance=3100, VehicleNaviAtcCityPreLaneChangeDistance=850)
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
