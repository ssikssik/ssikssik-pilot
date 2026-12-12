import time
from types import SimpleNamespace
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def clear_atc_radar():
  return log.RadarState.new_message()


def make_car_state(left_blinker=False):
  return SimpleNamespace(
    canValid=True, gearShifter="drive", steerFaultTemporary=False, steerFaultPermanent=False,
    leftBlindspot=False, tbtRightRearBlocked=False, tbtRearInputsAvailable=True,
    cruiseState=SimpleNamespace(enabled=False),
    leftBlinker=left_blinker,
    rightBlinker=False,
    rightBlindspot=False,
    vEgo=20.0,
    aEgo=0.0,
    trailerConnected=False,
    steeringTorque=0.0,
    steeringPressed=False,
  )


class TestDesireHelperDriverIntent:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0

    side = self.helper.left
    side.lane_available = True
    side.edge_available = False
    side.dist_to_edge_far = 2.0
    side.lane_change_available_geom = True
    side.lane_change_available = True
    side.side_object_detected = False
    side.bsd_hold_counter = 0
    side.lane_line_info_mod = 0
    side.lane_line_info_edge_detect = False
    side.lane_change_available_released = False
    side.lane_available_trigger = False
    side.lane_appeared = False
    side.lane_exist_count.counter = 10

    self.carrot_man = SimpleNamespace(
      atcType="fork left",
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
    )

  def update(self, left_blinker=False, lateral_active=True):
    self.helper.update(
      make_car_state(left_blinker),
      SimpleNamespace(),
      lateral_active,
      0.1,
      self.carrot_man,
      SimpleNamespace(),
    )

  def test_driver_blinker_rearms_lane_change_while_atc_desire_is_already_active(self):
    # The first ATC frame is intentionally ignored when its type changes.
    self.update()

    # ATC keeps the combined desire high while lateral control leaves the FSM off.
    self.update(lateral_active=False)
    assert self.helper.prev_desire_enabled
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # A new physical blinker request must be treated as fresh driver intent even
    # though the combined ATC/driver desire has no rising edge.
    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_atc_desire_alone_does_not_rearm_lane_change(self):
    self.update()
    self.update(lateral_active=False)

    self.update()

    assert self.helper.lane_change_state == log.LaneChangeState.off

  @pytest.mark.parametrize('block', ['inactive', 'can', 'speed', 'trailer'])
  def test_bluetooth_lane_request_rejected_by_existing_gates(self, block):
    state = make_car_state()
    state.canValid = block != 'can'
    state.vEgo = 0 if block == 'speed' else 20
    state.trailerConnected = block == 'trailer'
    self.carrot_man.atcType = ''
    seen = []
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: seen.append(allowed))
    self.helper.update(state, SimpleNamespace(), block != 'inactive', .1, self.carrot_man, SimpleNamespace())
    assert seen == [False]
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_bluetooth_lane_request_does_not_skip_blindspot(self):
    self.carrot_man.atcType = ''
    self.helper.laneChangeBsd = 1
    self.helper.left.bsd_hold_counter = 10
    self.helper.left.lane_change_available = False
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'laneLeft' if allowed else None)
    self.update()
    self.update()
    assert self.helper.lane_change_state != log.LaneChangeState.laneChangeStarting

  @pytest.mark.parametrize(("changes", "blocked"), [
    ({}, False), ({"vehicleNaviJunctionType": 2}, False),
    ({"vehicleNaviJunctionSide": 0, "vehicleNaviJunctionLane": 4}, False),
    ({"vehicleNaviMainline": False}, True), ({"canValid": False}, True),
    ({"vehicleNaviCurrentLane": 4}, True), ({"vehicleNaviCurrentLane": 1}, True),
    ({"vehicleNaviMappedLaneCount": 3}, True), ({"vehicleNaviMappedLaneCount": 4}, False),
    ({"vehicleNaviLaneCount": 0}, True), ({"vehicleNaviJunctionSide": 1}, True),
    ({"vehicleNaviJunctionSide": 0}, True), ({"vehicleNaviJunctionLane": 3}, True),
    ({"vehicleNaviJunctionLane": 5}, True), ({"vehicleNaviCurveIsRamp": True}, True),
    ({"vehicleNaviTurnInfo": 4}, True), ({"vehicleNaviTurnDistanceUnconfirmed": True}, True),
  ])
  def test_mainline_left_pass_requires_a_separate_right_junction(self, changes, blocked):
    self.helper.ev4_lane_checks = self.helper.vehicleNaviJunctionAssist = True
    state = dict(canValid=True, vehicleNaviMainline=True, vehicleNaviCurrentLane=3, vehicleNaviLaneCount=4,
                 vehicleNaviJunctionSide=2, vehicleNaviJunctionLane=0, vehicleNaviJunctionType=1,
                 vehicleNaviJunctionDistance=200., vehicleNaviTurnInfo=9, vehicleNaviCurveIsRamp=False,
                 vehicleNaviTurnDistanceUnconfirmed=False)
    cs = SimpleNamespace(**(state | changes))
    nav = SimpleNamespace(xTurnInfo=-1, atcType="none")
    gate = self.helper._vehicle_navi_junction_overtake_blocked
    assert gate(cs, nav, atc_valid=True) == blocked
    assert gate(cs, nav, atc_valid=False)
    assert gate(cs, SimpleNamespace(xTurnInfo=4, atcType="none"), atc_valid=True)
    assert gate(cs, SimpleNamespace(xTurnInfo=-1, atcType="fork right prepare"), atc_valid=True)
    self.helper.auto_overtake_return_pending = True
    assert gate(cs, nav, atc_valid=True)

  def test_vehicle_navi_junction_assist_blocks_auto_overtake_not_manual_blinker(self):
    self.helper.vehicleNaviJunctionAssist = True
    self.helper.autoOvertakeEnabled = True
    state = make_car_state(left_blinker=False)
    state.cruiseState = SimpleNamespace(enabled=True, speed=25.0)
    state.vEgo = 25.0
    carrot_man = SimpleNamespace(
      atcType="straight",
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
      vehicleNaviJunctionType=1,
      vehicleNaviJunctionDistance=320,
    )
    assert self.helper._vehicle_navi_junction_overtake_blocked(state, carrot_man)
    state.vehicleNaviFrwInfo = 2
    carrot_man.vehicleNaviJunctionType = 0
    assert self.helper._vehicle_navi_junction_overtake_blocked(state, carrot_man)

    self.helper.auto_overtake_slow_timer = 12.0
    self.helper._update_auto_overtake(
      state, lateral_active=True, below_lane_change_speed=False,
      trailer_maneuver_blocked=False, carrotMan=carrot_man, radarState=SimpleNamespace(),
      driver_enabled=False, stalk_press=0, remote=False,
    )
    assert self.helper.auto_overtake_slow_timer == 0.0

    # Manual blinker lane change remains completely unblocked inside junction zones.
    self.update(left_blinker=True)
    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting


class TestAtcPreLaneMove:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeDelay = 0.0
    self.helper.atcPreLaneChangeDistance = 2000
    self.helper.atcCityPreLaneChangeDistance = 500
    self.helper.atcPreLaneChange = True
    for side in (self.helper.left, self.helper.right):
      side.lane_available = True
      side.edge_available = False
      side.dist_to_edge_far = 2.0
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_raw = 15
      side.lane_line_info_mod = 5
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
      side.lane_available_trigger = False   # no newly appearing exit lane: an existing lane to move into
      side.lane_appeared = False
      side.lane_exist_count.counter = 10    # a lane exists on that side -> not the last lane

  def step(self, car, carrot_man):
    car.laneLineInfoMonoTime = int((time.monotonic() - 0.01) * 1e9)
    self.helper.update(car, SimpleNamespace(), True, 0.1, carrot_man, clear_atc_radar(), atc_valid=True)

  def run(self, atc_type, dist, *, highway=True, frames=10, stock_atc=False):
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = highway
    carrot_man = SimpleNamespace(atcType=atc_type, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    carrot_man.vehicleNaviAtcActive = stock_atc
    for _ in range(frames):
      self.step(car, carrot_man)
    return self.helper.lane_change_state, self.helper.lane_change_direction

  @pytest.mark.parametrize('atc_type,direction', [
    ('fork right prepare', log.LaneChangeDirection.right),   # 1.5 km before the exit, still in a middle lane
    ('fork left prepare', log.LaneChangeDirection.left),     # left forks move automatically too
    ('fork right', log.LaneChangeDirection.right),
    ('fork left', log.LaneChangeDirection.left),
  ])
  def test_moves_toward_fork_within_2km_on_freeway(self, atc_type, direction):
    state, lc_dir = self.run(atc_type, 1500)
    assert state == log.LaneChangeState.laneChangeStarting and lc_dir == direction

  @pytest.mark.parametrize('stock,separate,shared,stock_pre_move,expected', [
    (False, True, True, False, True),
    (False, True, False, True, False),
    (True, False, True, False, True),
    (True, False, False, True, False),
    (True, True, True, False, False),
    (True, True, False, True, True),
  ])
  def test_pre_lane_move_uses_settings_for_active_navigation(self, stock, separate, shared, stock_pre_move, expected):
    self.helper.atcPreLaneChange = shared
    self.helper.vehicleNaviAtcSeparateSettings = separate
    self.helper.vehicleNaviAtcPreLaneChange = stock_pre_move
    state, _ = self.run('fork left prepare', 1500, stock_atc=stock)
    assert (state == log.LaneChangeState.laneChangeStarting) == expected

  @pytest.mark.parametrize('kwargs', [
    {'atc_type': 'fork right prepare', 'dist': 2500},                    # beyond 2 km
    {'atc_type': 'fork right prepare', 'dist': 1500, 'highway': False},  # city road
  ])
  def test_no_pre_lane_move_outside_window(self, kwargs):
    state, _ = self.run(**kwargs)
    assert state == log.LaneChangeState.off

  @pytest.mark.parametrize("atc_type", ["fork right prepare", "fork left prepare"])
  @pytest.mark.parametrize("stock,separate,shared,stock_distance,dist,expected", [
    (True, True, 0, 1000, 1000, True),
    (True, True, 2000, 1000, 1001, False),
    (True, True, 2000, 0, 1, False),
    (True, False, 750, 0, 750, True),
    (False, True, 750, 2000, 751, False),
    (False, False, 0, 2000, 1, False),
    (False, False, 3000, 0, 2800, True),
  ])
  def test_freeway_preparation_obeys_active_distance(self, atc_type, stock, separate, shared, stock_distance, dist, expected):
    self.helper.vehicleNaviAtcSeparateSettings = separate
    self.helper.vehicleNaviAtcPreLaneChange = True
    self.helper.atcPreLaneChangeDistance = shared
    self.helper.vehicleNaviAtcPreLaneChangeDistance = stock_distance
    state, _ = self.run(atc_type, dist, stock_atc=stock)
    assert self.helper.atc_pre_lane_move == expected
    assert (state == log.LaneChangeState.laneChangeStarting) == expected

  @pytest.mark.parametrize("stock,separate,shared,stock_distance,dist,expected", [
    (False, False, 300, 0, 300, True),
    (False, False, 300, 0, 301, False),
    (False, False, 0, 500, 200, False),
    (True, True, 200, 700, 650, True),
    (True, True, 700, 300, 350, False),
    (True, False, 700, 200, 650, True),
  ])
  def test_city_preparation_obeys_active_distance(self, stock, separate, shared, stock_distance, dist, expected):
    self.helper.vehicleNaviAtcSeparateSettings = separate
    self.helper.vehicleNaviAtcPreLaneChange = True
    self.helper.atcCityPreLaneChangeDistance = shared
    self.helper.vehicleNaviAtcCityPreLaneChangeDistance = stock_distance
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = False
    car.vehicleNaviCurrentLane, car.vehicleNaviLaneCount = 2, 3
    car.naviTunnel = car.naviRoundabout = car.cruiseCancelState = False
    nav = SimpleNamespace(atcType="turn right prepare", xTurnInfo=2, xDistToTurn=dist,
                          carrotCmdIndex=0, carrotCmd="", carrotArg="", vehicleNaviAtcActive=stock)
    for _ in range(10):
      self.step(car, nav)
    assert (self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting) == expected

  def test_stops_in_last_lane_and_respects_blindspot(self):
    self.helper.right.lane_exist_count.counter = 0
    self.helper.right.lane_change_available_geom = False
    self.helper.right.lane_change_available = False
    assert self.run('fork right prepare', 1500)[0] == log.LaneChangeState.off   # already in the last lane
    self.setup_method()
    self.helper.right.bsd_hold_counter = 10
    self.helper.right.lane_change_available = False
    assert self.run('fork right prepare', 1500)[0] != log.LaneChangeState.laneChangeStarting

  @pytest.mark.parametrize("direction", ["left", "right"])
  def test_ev4_auto_atc_waits_for_oem_bsd_and_ignores_echoed_lamp(self, monkeypatch, direction):
    helper = self.helper
    helper.ev4_lane_checks = True
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = True
    car.vehicleNaviCurrentLane, car.vehicleNaviLaneCount = 2, 3
    car.vehicleNaviJunctionType = car.vehicleNaviJunctionSide = car.vehicleNaviJunctionDistance = 0
    car.leftBlinkerStalkCount = car.rightBlinkerStalkCount = 0
    nav = SimpleNamespace(atcType=f"fork {direction} prepare", xDistToTurn=835,
                          carrotCmdIndex=0, carrotCmd="", carrotArg="")
    now = 1000.0
    monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: now)

    def step(count):
      nonlocal now
      for _ in range(count):
        now += .05
        self.step(car, nav)
        assert helper.lane_change_state == log.LaneChangeState.preLaneChange

    # The receding-distance release may have cleared the shared BSD hold.
    setattr(car, f"{direction}BlindspotOem", True)
    self.step(car, nav)
    step(4)
    setattr(car, f"{direction}Blinker", True)
    step(2)
    opposite = "left" if direction == "right" else "right"
    setattr(car, f"{opposite}BlinkerStalkCount", 1)
    car.blinkerLever = 1
    step(1)  # an opposite lever press cannot confirm the same-side lamp
    car.blinkerLever = 0
    setattr(car, f"{direction}BlindspotOem", False)
    step(4)  # a transient clear is too short, even with the lamp lit
    setattr(car, f"{direction}BlindspotOem", True)
    step(1)
    setattr(car, f"{direction}BlindspotOem", False)
    step(5)  # restart the clear interval after the warning returns
    now += .10
    self.step(car, nav)
    assert helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert helper.atc_pre_lane_move  # clearance resumes navigation control, even while its lamp is still lit

  def test_disabled_setting_keeps_previous_behavior(self):
    self.helper.atcPreLaneChange = False
    assert self.run('fork right prepare', 1500)[0] == log.LaneChangeState.off
    assert self.run('fork left', 150)[0] != log.LaneChangeState.laneChangeStarting   # left stays manual-only


  def city_left(self, line, *, held=1.0, torque=0.0):
    # Left-turn pocket appearing on a city road with the given left line code (10 white dashed, 11 white solid, 20 yellow dashed)
    self.helper.left.lane_exist_count.counter = 0
    self.helper.left.lane_change_available_geom = False
    self.helper.left.lane_appeared = True
    self.helper.left.edge_available = True
    self.helper.left.lane_line_info_raw = line
    if held is not None:
      self.helper.city_dashed_since['left'] = time.monotonic() - held
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = False
    car.laneLineInfoMonoTime = time.monotonic_ns()
    carrot_man = SimpleNamespace(atcType="atc left", xDistToTurn=120, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(2):
      self.step(car, carrot_man)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    self.helper.left.lane_change_available_geom = True
    self.helper.left.lane_change_available = True
    if torque:
      car.steeringTorque, car.steeringPressed = torque, True
    car.laneLineInfoMonoTime = time.monotonic_ns()
    for _ in range(6):
      self.step(car, carrot_man)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    return self.helper.lane_change_state

  def test_city_left_atc_lane_change_is_automatic(self):
    # Steady white dashed line: same automatic gate as a right one, no driver blinker needed.
    assert self.city_left(10) == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left

  @pytest.mark.parametrize('line', [11, 21, 20, -1])
  def test_city_atc_does_not_enter_pocket_or_reversible_lane_on_its_own(self, line):
    # 000003c7 s35: a left pocket opened behind a solid white line (11) and ATC drove in by geometry alone.
    # Yellow dashed (20) is a reversible lane, solid/none is never crossed automatically.
    assert self.city_left(line) == log.LaneChangeState.preLaneChange

  def test_city_atc_waits_for_dashed_line_to_hold(self):
    # A single dashed frame where the line turns solid at the pocket mouth is not enough
    assert self.city_left(10, held=None) == log.LaneChangeState.preLaneChange

  def test_city_atc_driver_torque_still_crosses_solid_line(self):
    assert self.city_left(11, torque=1.0) == log.LaneChangeState.laneChangeStarting


class TestAtcPreLaneRetry:
  # A freeway pre-lane move that fell back to off while the ATC request stayed on used to keep its lane until the TBT
  # type changed near the exit. It now re-arms once the target side reads a fresh dashed line and is clear.
  setup_method = TestAtcPreLaneMove.setup_method

  def drive(self, monkeypatch, seconds, *, line=10, available=True, torque=0.0, v=20.0):
    self.clock = getattr(self, 'clock', 1000.0)
    monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: self.clock)
    right = self.helper.right
    right.lane_line_info_raw = line
    right.lane_change_available = right.lane_change_available_geom = available
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = True
    car.vehicleNaviCurrentLane, car.vehicleNaviLaneCount = 2, 3   # stock navi: one more lane to the right
    car.vEgo = v
    car.steeringTorque, car.steeringPressed = torque, torque != 0.0
    carrot_man = SimpleNamespace(atcType="fork right prepare", xDistToTurn=1500, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(max(1, round(seconds / 0.05))):
      self.clock += 0.05
      car.laneLineInfoMonoTime = int(self.clock * 1e9)
      self.helper.update(car, SimpleNamespace(), True, 0.1, carrot_man, clear_atc_radar(), atc_valid=True)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    return self.helper.lane_change_state

  def blocked_then_cancelled(self, monkeypatch):
    assert self.drive(monkeypatch, 1.0, line=11, available=False) == log.LaneChangeState.preLaneChange
    assert self.drive(monkeypatch, 0.05, line=11, available=False, torque=1.0) == log.LaneChangeState.off  # driver cancel

  def test_retries_after_driver_cancel_once_dashed_and_clear(self, monkeypatch):
    self.blocked_then_cancelled(monkeypatch)
    assert self.drive(monkeypatch, 9.0) == log.LaneChangeState.off          # respects the driver for 10 s
    assert self.drive(monkeypatch, 2.0) == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.right

  @pytest.mark.parametrize('line,available', [(11, True), (21, True), (10, False)])
  def test_no_retry_across_solid_line_or_into_blocked_side(self, monkeypatch, line, available):
    self.blocked_then_cancelled(monkeypatch)
    assert self.drive(monkeypatch, 15.0, line=line, available=available) == log.LaneChangeState.off

  def test_retries_after_slowdown(self, monkeypatch):
    assert self.drive(monkeypatch, 1.0, line=11, available=False) == log.LaneChangeState.preLaneChange
    assert self.drive(monkeypatch, 1.0, line=11, available=False, v=5.0) == log.LaneChangeState.off  # congestion
    assert self.drive(monkeypatch, 2.0) == log.LaneChangeState.off          # short pause before the retry
    assert self.drive(monkeypatch, 2.0) == log.LaneChangeState.laneChangeStarting

  def test_no_retry_on_city_roads(self, monkeypatch):
    self.blocked_then_cancelled(monkeypatch)
    monkeypatch.setattr(self.helper, '_controlled_access_road', lambda cs: False)
    assert self.drive(monkeypatch, 15.0) != log.LaneChangeState.laneChangeStarting



class TestEv4FreewayLaneProgress:
  setup_method = TestAtcPreLaneMove.setup_method

  def setup_car(self, direction="right"):
    self.helper.ev4_lane_checks = True
    self.car = make_car_state()
    self.car.vehicleNaviControlledAccessRoad = True
    self.car.vehicleNaviCurrentLane, self.car.vehicleNaviLaneCount = 2, 4
    self.car.vehicleNaviJunctionType = self.car.vehicleNaviJunctionSide = self.car.vehicleNaviJunctionDistance = 0
    self.nav = SimpleNamespace(atcType=f"fork {direction} prepare", xDistToTurn=1500, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.direction = direction
    self.side = getattr(self.helper, direction)
    self.side.lane_line_info_raw = 10
    self.now = 1000.0

  def drive(self, monkeypatch, frames=1, line_dist=1.8):
    monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: self.now)
    model = SimpleNamespace(laneLines=[SimpleNamespace(y=[line_dist])] * 4)
    starts = 0
    for _ in range(frames):
      self.now += 0.05
      self.car.laneLineInfoMonoTime = int(self.now * 1e9)
      state = self.helper.lane_change_state
      self.helper.update(self.car, model, True, 0.0, self.nav, clear_atc_radar(), atc_valid=True)
      starts += state != log.LaneChangeState.laneChangeStarting and self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    return starts

  def test_rechecks_lane_and_marking_after_cancel(self, monkeypatch):
    self.setup_car()
    self.side.lane_change_available = self.side.lane_change_available_geom = False
    self.drive(monkeypatch, 4)
    self.car.steeringPressed, self.car.steeringTorque = True, 1.0
    self.drive(monkeypatch)
    self.car.steeringPressed, self.car.steeringTorque = False, 0.0
    self.side.lane_change_available = self.side.lane_change_available_geom = True
    self.car.vehicleNaviCurrentLane = 0
    assert self.drive(monkeypatch, 230) == 0
    self.car.vehicleNaviCurrentLane = 4
    assert self.drive(monkeypatch, 5) == 0
    self.car.vehicleNaviCurrentLane = 2
    self.side.lane_line_info_raw = 11
    assert self.drive(monkeypatch, 5) == 0
    self.side.lane_line_info_raw = 10
    assert self.drive(monkeypatch, 40) == 1

  def test_frozen_guidance_and_unknown_lane_cannot_repeat_first_vision_move(self, monkeypatch):
    self.setup_car()
    self.car.vehicleNaviCurrentLane = self.car.vehicleNaviLaneCount = 0
    self.nav.xDistToTurn = 40
    assert self.drive(monkeypatch, 200) == 1  # odometry passed the fork, but its guidance is frozen
    self.nav.atcType = "none"
    self.drive(monkeypatch, 20)
    self.nav.atcType, self.nav.xDistToTurn = "fork right prepare", 1200
    self.car.vehicleNaviCurrentLane, self.car.vehicleNaviLaneCount = 2, 3
    assert self.drive(monkeypatch, 50) == 1

  @pytest.mark.parametrize("direction,start,next_lane", [("left", 3, 2), ("right", 2, 3)])
  def test_followup_needs_both_crossing_and_lane_progress(self, monkeypatch, direction, start, next_lane):
    self.setup_car(direction)
    self.car.vehicleNaviCurrentLane = start
    assert self.drive(monkeypatch, 50) == 1
    self.car.vehicleNaviCurrentLane = next_lane
    assert self.drive(monkeypatch, 20) == 0
    self.car.vehicleNaviCurrentLane = start
    self.drive(monkeypatch, line_dist=0.6)
    assert self.drive(monkeypatch, 20, line_dist=2.4) == 0
    self.car.vehicleNaviCurrentLane = next_lane
    assert self.drive(monkeypatch, 50) == 1


class TestAutoOvertakeAndReturn:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.autoOvertakeEnabled = True
    self.helper.autoOvertakeReturnEnabled = True
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeDelay = 0.8  # > old 0.2 s pulse bug
    for side in (self.helper.left, self.helper.right):
      side.lane_available = True
      side.edge_available = False
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_mod = 0
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False

  def _car(self, v_kph=82.0, v_cruise_kph=110.0, *, left_blinker=False):
    car = make_car_state(left_blinker=left_blinker)
    car.vEgo = v_kph / 3.6
    car.vCruise = v_cruise_kph
    car.cruiseState = SimpleNamespace(enabled=True, speed=v_cruise_kph / 3.6)
    return car

  def _radar(self, has_lead=True):
    return SimpleNamespace(leadOne=SimpleNamespace(status=has_lead, dRel=18.0))

  def test_distant_highway_fork_prepare_allows_overtake_and_return(self):
    # Real 000003ac seg 10/12 bug: highway navigation holds atcType='fork right prepare' 10-50 km ahead.
    far_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=14000.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    near_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=1500.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    active_cm = SimpleNamespace(atcType="fork right", xDistToTurn=250.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    assert not DesireHelper._atc_blocks_auto_overtake(far_cm)
    assert DesireHelper._atc_blocks_auto_overtake(near_cm)
    assert DesireHelper._atc_blocks_auto_overtake(active_cm)

    # 1. Trigger left overtake while cruising under distant 'fork right prepare' (even with LaneChangeDelay=0.8 s).
    car = self._car(98.0, 110.0)  # >10% below 110 kph cruise (99.0 kph threshold)
    radar = self._radar(True)
    self.helper.auto_overtake_slow_timer = 9.95
    for _ in range(25):  # 1.25 s > 0.8 s LaneChangeDelay
      self.helper.update(car, SimpleNamespace(), True, 0.1, far_cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left
    assert self.helper.auto_overtake_in_progress

    # 2. Same-side kicked left blinker echo during laneChangeStarting/Finishing must NOT cancel return scheduling.
    kicked_car = self._car(88.0, 110.0, left_blinker=True)
    self.helper.update(kicked_car, SimpleNamespace(), True, 0.1, far_cm, radar)
    assert self.helper.auto_overtake_in_progress

    # 3. Complete overtake -> arms auto_overtake_return_pending.
    self.helper.lane_change_state = log.LaneChangeState.laneChangeFinishing
    self.helper.lane_change_ll_prob = 0.995
    self.helper.update(self._car(92.0, 110.0), SimpleNamespace(), True, 0.0, far_cm, self._radar(False))
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.auto_overtake_in_progress
    assert self.helper.auto_overtake_return_pending

    # 4. Wait 5 s with right lane clear -> return lane change starts even with LaneChangeDelay=0.8 s.
    fast_car = self._car(105.0, 110.0)
    no_lead = self._radar(False)
    for _ in range(130):  # 6.5 s total (5 s wait + 0.8 s delay)
      self.helper.update(fast_car, SimpleNamespace(), True, 0.1, far_cm, no_lead)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.right
    assert self.helper.auto_overtake_return_in_progress

  @pytest.mark.parametrize(("lane", "distance", "valid", "blocked"), (
    (4, 2035, True, True), (4, 2300, True, False), (3, 2450, True, True), (4, 2035, False, False),
  ))
  def test_right_exit_accounts_for_the_lane_the_overtake_would_add(self, lane, distance, valid, blocked):
    car = self._car(93.0)
    car.vehicleNaviControlledAccessRoad = True
    car.vehicleNaviCurrentLane, car.vehicleNaviLaneCount = lane, 4
    nav = SimpleNamespace(atcType="fork right prepare", xDistToTurn=distance, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.helper.auto_overtake_slow_timer = 9.95

    for _ in range(25):
      self.helper.update(car, SimpleNamespace(), True, 0.1, nav, self._radar(), atc_valid=valid)

    assert self.helper.auto_overtake_in_progress == (not blocked)

  def test_mainline_pass_cancels_if_branch_moves_to_target_side_before_start(self):
    h = self.helper
    h.vehicleNaviJunctionAssist = h.ev4_lane_checks = True
    c = self._car(93.0)
    c.vehicleNaviMainline = c.vehicleNaviControlledAccessRoad = True
    c.leftLaneLine, c.rightLaneLine = 10, 10
    c.vehicleNaviCurrentLane, c.vehicleNaviLaneCount = 3, 4
    c.vehicleNaviJunctionType, c.vehicleNaviJunctionSide, c.vehicleNaviJunctionLane = 1, 2, 0
    c.vehicleNaviJunctionDistance, c.vehicleNaviTurnInfo = 200., 9
    c.vehicleNaviCurveIsRamp = c.vehicleNaviTurnDistanceUnconfirmed = False
    nav = SimpleNamespace(atcType="none", xTurnInfo=-1, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    h.auto_overtake_slow_timer = 9.95
    for _ in range(12):
      h.update(c, SimpleNamespace(), True, 0.1, nav, self._radar(), atc_valid=True)
      if h.lane_change_state == log.LaneChangeState.preLaneChange:
        break
    assert h.auto_overtake_near_junction and h.lane_change_state == log.LaneChangeState.preLaneChange
    c.vehicleNaviJunctionSide = 1
    h.update(c, SimpleNamespace(), True, 0.1, nav, self._radar(), atc_valid=True)
    assert not h.auto_overtake_in_progress and h.lane_change_state == log.LaneChangeState.off

  def test_right_exit_cancels_an_unstarted_overtake(self):
    car = self._car(93.0)
    car.vehicleNaviControlledAccessRoad = True
    car.vehicleNaviCurrentLane, car.vehicleNaviLaneCount = 4, 4
    nav = SimpleNamespace(atcType="fork right prepare", xDistToTurn=2300, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.helper.auto_overtake_slow_timer = 9.95
    for _ in range(12):
      self.helper.update(car, SimpleNamespace(), True, 0.1, nav, self._radar(), atc_valid=True)
      if self.helper.lane_change_state == log.LaneChangeState.preLaneChange:
        break
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

    nav.xDistToTurn = 2035
    self.helper.update(car, SimpleNamespace(), True, 0.1, nav, self._radar(), atc_valid=True)
    assert not self.helper.auto_overtake_in_progress
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_aborted_return_in_pre_lane_change_retries_automatically(self):
    far_cm = SimpleNamespace(atcType="fork right prepare", xDistToTurn=14000.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    car = self._car(105.0, 110.0)
    no_lead = self._radar(False)
    self.helper.laneChangeDelay = 0.0
    self.helper.auto_overtake_return_pending = True
    self.helper.auto_overtake_return_wait_timer = 5.0
    self.helper.auto_overtake_return_clear_timer = 3.0
    # Right side transiently blocks right as preLaneChange enters.
    self.helper.update(car, SimpleNamespace(), True, 0.1, far_cm, no_lead)
    assert self.helper.auto_overtake_return_in_progress
    self.helper.right.lane_change_available = False
    self.helper.right.lane_change_available_geom = False
    for _ in range(15):
      self.helper.update(car, SimpleNamespace(), True, 0.1, far_cm, no_lead)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.auto_overtake_return_in_progress
    assert self.helper.auto_overtake_return_pending  # preserved for retry once clear

  def test_auto_return_cancels_if_rear_car_approaches_before_steering(self, monkeypatch):
    helper = self.helper
    now = 1000.0
    monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: now)
    car = self._car(105.0, 110.0)
    nav = SimpleNamespace(atcType="none", xDistToTurn=0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    radar = self._radar(False)
    helper.auto_overtake_return_pending = True
    helper.auto_overtake_return_wait_timer = 5.0

    def step(distance):
      nonlocal now
      now += .05
      car.rightRearLongDist = distance
      helper.update(car, SimpleNamespace(), True, 0.1, nav, radar)

    for _ in range(61):
      step(24.8)
    assert helper.auto_overtake_return_in_progress
    assert helper.lane_change_state == log.LaneChangeState.preLaneChange

    helper.right.lane_change_available_geom = False
    for distance in (24.7, 24.6, 24.5, 24.4, 24.3, 24.2, 24.1, 24.0):
      step(distance)
    assert helper.lane_change_state == log.LaneChangeState.off
    assert not helper.auto_overtake_return_in_progress
    assert helper.auto_overtake_return_pending
    assert helper.auto_overtake_return_clear_timer == 0.0

    helper.right.lane_change_available_geom = True
    for _ in range(59):
      step(24.7)
    assert not helper.auto_overtake_return_in_progress
    for _ in range(60):
      step(24.8)
      if helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    assert helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert helper.lane_change_direction == log.LaneChangeDirection.right

  def test_overtake_threshold_requires_10_percent_drop_for_10_seconds(self):
    cm = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    radar = self._radar(True)
    self.helper.laneChangeDelay = 0.0

    # 9% drop (100.1 kph vs 110 kph cruise) must NOT accumulate timer.
    car_fast = self._car(100.1, 110.0)
    for _ in range(20):
      self.helper.update(car_fast, SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_slow_timer == 0.0
    assert not self.helper.auto_overtake_in_progress

    # Exactly 10% drop (99.0 kph vs 110 kph cruise): must wait full 10.0 s (200 frames at 20 Hz).
    car_slow = self._car(99.0, 110.0)
    for _ in range(199):
      self.helper.update(car_slow, SimpleNamespace(), True, 0.0, cm, radar)
    assert not self.helper.auto_overtake_in_progress
    self.helper.update(car_slow, SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_in_progress

  def test_slow_overtake_waits_for_clearance_and_rechecks_before_steering(self):
    helper = self.helper
    helper.laneChangeDelay = 0.0
    helper.autoOvertakeSlowTime = 1
    car = self._car()
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    model = SimpleNamespace(laneLineProbs=[.9, .9, .9, .9])
    radar = self._radar()
    other = SimpleNamespace(status=True, dRel=15.2, dPath=3.6, vRel=3.7)
    radar.leadsLeft2 = [other]  # only the extended track list sees this car (3d0/23)

    def step():
      helper.update(car, model, True, 0.0, nav, radar)

    for _ in range(25):
      step()
    assert not helper.auto_overtake_in_progress
    radar.leadsLeft2 = []
    for _ in range(5):
      step()
    assert not helper.auto_overtake_in_progress
    step()
    assert helper.lane_change_state == log.LaneChangeState.preLaneChange
    radar.leadsLeft2 = [other]
    helper.left.lane_change_available_geom = False
    step()  # losing clearance cancels even while steering is still waiting on geometry
    assert not helper.auto_overtake_in_progress
    assert helper.lane_change_state == log.LaneChangeState.off

  def test_overtake_blocks_rear_approach_below_corner_saturation(self, monkeypatch):
    helper = self.helper
    car = self._car()
    now = 1000.0
    monkeypatch.setattr('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', lambda: now)

    def observe(distance):
      car.leftRearLongDist = distance
      helper._update_auto_overtake_rear_clearance("left", distance, now)
      return helper._auto_overtake_left_safe(car, SimpleNamespace(), self._radar())

    observe(25.0)
    now += .2
    observe(24.6)
    now += .2
    assert not observe(24.2)  # only the distance trend blocks at 24.2 m (3d0/37)
    now += .1
    assert not observe(0.0)   # a brief dropout does not clear a closing vehicle
    now += .45
    assert observe(24.3)
    now += .4
    assert observe(24.7)     # a car falling back does not extend the hold

  def test_overtake_uses_configurable_conditions(self):
    cm = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    radar = self._radar(True)
    self.helper.laneChangeDelay = 0.0
    self.helper.autoOvertakeMinSpeedKph = 80
    self.helper.autoOvertakeSpeedDropPct = 20
    self.helper.autoOvertakeSlowTime = 5
    self.helper.autoOvertakeCooldown = 45

    # Cruise below configured min speed (75 < 80 kph) must NOT accumulate.
    for _ in range(10):
      self.helper.update(self._car(50.0, 75.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_slow_timer == 0.0

    # Cruise >= 80 kph, but 15% drop (< 20% configured) must NOT accumulate.
    for _ in range(10):
      self.helper.update(self._car(85.0, 100.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_slow_timer == 0.0

    # 20% drop (80.0 kph vs 100 kph) triggers after configured 5 s (100 frames) and sets 45 s cooldown.
    car_slow = self._car(80.0, 100.0)
    for _ in range(99):
      self.helper.update(car_slow, SimpleNamespace(), True, 0.0, cm, radar)
    assert not self.helper.auto_overtake_in_progress
    self.helper.update(car_slow, SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_in_progress
    assert self.helper.auto_overtake_cooldown == 45.0

    # Minimum cooldown of 5 s is supported.
    self.helper.auto_overtake_in_progress = False
    self.helper.auto_overtake_cooldown = 0.0
    self.helper.carrot_lane_change_count = 0
    self.helper.lane_change_state = log.LaneChangeState.off
    self.helper.autoOvertakeCooldown = 5
    for _ in range(100):
      self.helper.update(car_slow, SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_in_progress
    assert self.helper.auto_overtake_cooldown == 5.0

  def test_auto_overtake_disabled_when_speed_drop_exceeds_max_drop_pct(self):
    cm = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    radar = self._radar(True)
    self.helper.autoOvertakeMinSpeedKph = 60
    self.helper.autoOvertakeSpeedDropPct = 10
    self.helper.autoOvertakeMaxDropPct = 30
    self.helper.autoOvertakeSlowTime = 5

    # 25% drop (75 vs 100 kph): between 10% and 30% -> accumulates timer normally.
    for _ in range(20):
      self.helper.update(self._car(75.0, 100.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_slow_timer == pytest.approx(1.0)

    # 30% drop (70 vs 100 kph) and 45% drop (55 vs 100 kph): >= 30% -> disables overtake and resets timer.
    self.helper.update(self._car(70.0, 100.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_slow_timer == 0.0
    for _ in range(120):
      self.helper.update(self._car(55.0, 100.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_slow_timer == 0.0
    assert not self.helper.auto_overtake_in_progress

    # Setting AutoOvertakeMaxDropPct = 0 disables the lower guard -> 55 kph vs 100 kph can trigger again.
    self.helper.autoOvertakeMaxDropPct = 0
    for _ in range(100):
      self.helper.update(self._car(55.0, 100.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.auto_overtake_in_progress

  def test_preemptive_overtake_on_large_speed_diff_with_left_safety(self):
    cm = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")

    def _hw_car(v_kph=108.0, v_cruise_kph=110.0, *, highway=True, left_bsd=False):
      car = self._car(v_kph, v_cruise_kph)
      car.vehicleNaviControlledAccessRoad = highway
      car.leftBlindspot = left_bsd
      return car

    def _clear_model(lp0=0.95):
      return SimpleNamespace(
        laneLineProbs=[lp0, 0.98, 0.98, 0.05],
        laneLines=[
          SimpleNamespace(y=[-5.1]),
          SimpleNamespace(y=[-1.7]),
          SimpleNamespace(y=[1.7]),
          SimpleNamespace(y=[5.1]),
        ],
        leadsV3=[],
      )

    def _radar(v_lead_kph=85.0, d_rel=65.0, *, radar_ok=True, track_id=36, a_lead=0.0, leads_left=None):
      return SimpleNamespace(
        radarErrors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False),
        leadOne=SimpleNamespace(status=True, radar=radar_ok, radarTrackId=track_id, dRel=d_rel,
                                vLead=v_lead_kph / 3.6, aLeadK=a_lead),
        leadLeft=SimpleNamespace(status=False),
        leadsLeft=leads_left or [],
        leadsLeft2=[],
        leadsCutIn=[],
        leadCutInRisk=SimpleNamespace(status=False),
      )

    self.helper.autoOvertakeFastSpeedDiffKph = 20
    self.helper.autoOvertakeSlowTime = 10

    # 1. Blocked on city road, vision-only lead, out-of-range, stopped/hard-braking lead, or small speed diff.
    for car_arg, rad_arg in (
      (_hw_car(highway=False), _radar(80.0, 65.0)),
      (_hw_car(), _radar(80.0, 65.0, radar_ok=False)),
      (_hw_car(), _radar(80.0, 18.0)),
      (_hw_car(), _radar(80.0, 140.0)),
      (_hw_car(), _radar(20.0, 65.0)),
      (_hw_car(), _radar(80.0, 65.0, a_lead=-2.0)),
      (_hw_car(), _radar(95.0, 65.0)),  # 15 < 20 kph diff
    ):
      for _ in range(35):
        self.helper.update(car_arg, _clear_model(), True, 0.0, cm, rad_arg)
      assert not self.helper.auto_overtake_in_progress

    # 2. Blocked when left lane is unsafe (BSD, occluded outer-left line, solid line, or left radar car).
    for car_arg, mod_arg, rad_arg, lmod in (
      (_hw_car(left_bsd=True), _clear_model(), _radar(80.0, 65.0), 5),
      (_hw_car(), _clear_model(lp0=0.2), _radar(80.0, 65.0), 5),
      (_hw_car(), _clear_model(), _radar(80.0, 65.0), 1),
      (_hw_car(), _clear_model(), _radar(80.0, 65.0, leads_left=[
        SimpleNamespace(status=True, dRel=0.0, dPath=3.5, yRel=3.5, vRel=2.0, vLead=30.0)
      ]), 5),
    ):
      self.helper.left.lane_line_info_mod = lmod
      for _ in range(35):
        self.helper.update(car_arg, mod_arg, True, 0.0, cm, rad_arg)
      assert not self.helper.auto_overtake_in_progress
    self.helper.left.lane_line_info_mod = 5

    # 3. Safe highway approach (108/110 kph vs 85 kph lead @ 120 m): triggers in 0.8 s without waiting for laneChangeDelay!
    self.helper.laneChangeDelay = 1.5
    self.helper.auto_overtake_fast_timer = 0.0
    self.helper.auto_overtake_left_clear_timer = 0.0
    self.helper.auto_overtake_fast_track_id = -1
    for _ in range(15):
      self.helper.update(_hw_car(), _clear_model(), True, 0.0, cm, _radar(85.0, 120.0))
    assert not self.helper.auto_overtake_in_progress
    self.helper.update(_hw_car(), _clear_model(), True, 0.0, cm, _radar(85.0, 120.0))
    assert self.helper.auto_overtake_in_progress
    assert self.helper.auto_overtake_fast_triggered
    assert self.helper.carrot_blinker_state == 1  # left
    # Starts immediately without waiting for laneChangeDelay so LaneChangeIgnoreLead activates before braking.
    self.helper.update(_hw_car(), _clear_model(), True, 0.0, cm, _radar(85.0, 120.0))
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

    # 4. Setting AutoOvertakeFastSpeedDiff = 0 disables pre-emptive overtake.
    self.helper.auto_overtake_in_progress = False
    self.helper.auto_overtake_fast_triggered = False
    self.helper.auto_overtake_cooldown = 0.0
    self.helper.carrot_lane_change_count = 0
    self.helper.lane_change_state = log.LaneChangeState.off
    self.helper.autoOvertakeFastSpeedDiffKph = 0
    for _ in range(40):
      self.helper.update(_hw_car(), _clear_model(), True, 0.0, cm, _radar(80.0, 65.0))
    assert not self.helper.auto_overtake_in_progress

  def test_auto_overtake_return_requires_vision_and_radar_clear(self):
    def _clear_model():
      return SimpleNamespace(
        laneLineProbs=[0.9, 0.95, 0.96, 0.94],
        laneLines=[
          SimpleNamespace(y=[-5.2]),
          SimpleNamespace(y=[-1.7]),
          SimpleNamespace(y=[1.7]),
          SimpleNamespace(y=[5.1]),
        ],
        leadsV3=[],
      )

    def _clear_radar():
      return SimpleNamespace(
        radarErrors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False),
        leadOne=SimpleNamespace(status=False),
        leadRight=SimpleNamespace(status=False),
        leadsRight=[],
        leadsRight2=[],
        leadsCutIn=[],
        leadCutInRisk=SimpleNamespace(status=False),
      )

    car = self._car(105.0, 110.0)
    assert self.helper._auto_overtake_return_right_safe(car, _clear_model(), _clear_radar())

    # 1. Exact real-log bug: side-by-side car at dRel == 0.0 (with dPath == -3.8) MUST block.
    r_side = _clear_radar()
    r_side.leadsRight = [SimpleNamespace(status=True, dRel=0.0, dPath=-3.8, yRel=-3.8, vRel=-4.2, vLead=25.0)]
    assert not self.helper._auto_overtake_return_right_safe(car, _clear_model(), r_side)

    # 2. Car 18 m ahead in lane 2 (< 1.2s headway = 35 m at 105 kph) or slower closing car at 40 m MUST block.
    r_front = _clear_radar()
    r_front.leadsRight = [SimpleNamespace(status=True, dRel=18.0, dPath=-3.4, yRel=-3.4, vRel=-1.4, vLead=27.8)]
    assert not self.helper._auto_overtake_return_right_safe(car, _clear_model(), r_front)

    r_closing = _clear_radar()
    r_closing.leadsRight = [SimpleNamespace(status=True, dRel=40.0, dPath=-3.1, yRel=-3.1, vRel=-5.0, vLead=24.2)]
    assert not self.helper._auto_overtake_return_right_safe(car, _clear_model(), r_closing)

    # Distant car (73 m ahead, pulling away) IS safe.
    r_far = _clear_radar()
    r_far.leadsRight = [SimpleNamespace(status=True, dRel=73.0, dPath=-2.9, yRel=-2.9, vRel=0.7, vLead=29.9)]
    assert self.helper._auto_overtake_return_right_safe(car, _clear_model(), r_far)

    # 3. Rear vehicle (-10 m, or -20 m not receding) and radar errors MUST block.
    r_rear = _clear_radar()
    r_rear.leadsRight = [SimpleNamespace(status=True, dRel=-10.0, dPath=-3.2, yRel=-3.2, vRel=-3.0, vLead=26.2)]
    assert not self.helper._auto_overtake_return_right_safe(car, _clear_model(), r_rear)

    r_err = _clear_radar()
    r_err.radarErrors.radarFault = True
    assert not self.helper._auto_overtake_return_right_safe(car, _clear_model(), r_err)

    # 4. OEM rightBlindspot (even with bsd_hold_counter=0), vision BSD, corner distances, tbtRightRearBlocked MUST block.
    car_bsd = self._car(105.0, 110.0)
    car_bsd.rightBlindspot = True
    assert not self.helper._auto_overtake_return_right_safe(car_bsd, _clear_model(), _clear_radar())

    car_onnx = self._car(105.0, 110.0)
    car_onnx.rightBlindspotOnnx = True
    assert not self.helper._auto_overtake_return_right_safe(car_onnx, _clear_model(), _clear_radar())

    car_tbt = self._car(105.0, 110.0)
    car_tbt.tbtRearInputsAvailable = True
    car_tbt.tbtRightRearBlocked = True
    assert not self.helper._auto_overtake_return_right_safe(car_tbt, _clear_model(), _clear_radar())

    car_corner = self._car(105.0, 110.0)
    car_corner.rightRearLongDist = 14.0
    assert not self.helper._auto_overtake_return_right_safe(car_corner, _clear_model(), _clear_radar())

    # 5. Vision: occluded outer right lane line (prob < 0.5), road-edge-only (lane_available=False),
    #    solid right line, or vision lead in right lane MUST block.
    m_occluded = _clear_model()
    m_occluded.laneLineProbs[3] = 0.25
    assert not self.helper._auto_overtake_return_right_safe(car, m_occluded, _clear_radar())

    m_vlead = _clear_model()
    m_vlead.leadsV3 = [SimpleNamespace(prob=0.8, x=[22.0], y=[3.2], v=[25.0])]
    assert not self.helper._auto_overtake_return_right_safe(car, m_vlead, _clear_radar())

    self.helper.right.lane_available = False
    assert not self.helper._auto_overtake_return_right_safe(car, _clear_model(), _clear_radar())
    self.helper.right.lane_available = True

    self.helper.right.lane_line_info_mod = 1
    assert not self.helper._auto_overtake_return_right_safe(car, _clear_model(), _clear_radar())
    self.helper.right.lane_line_info_mod = 0

    # 6. Sudden right-lane car during preLaneChange aborts before starting and resets clear timer.
    cm = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.helper.atc_type = "none"
    self.helper.laneChangeDelay = 0.2
    self.helper.auto_overtake_return_pending = True
    self.helper.auto_overtake_return_wait_timer = 5.0
    self.helper.auto_overtake_return_clear_timer = 3.0
    self.helper.update(car, _clear_model(), True, 0.1, cm, _clear_radar())
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    assert self.helper.auto_overtake_return_in_progress
    # Next frame: car appears right beside us -> must abort preLaneChange and NOT enter laneChangeStarting.
    self.helper.lane_change_delay = 0.0
    self.helper.update(car, _clear_model(), True, 0.1, cm, r_side)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.auto_overtake_return_in_progress
    assert self.helper.auto_overtake_return_pending
    assert self.helper.auto_overtake_return_clear_timer == 0.0


class TestPostMergeLeftLaneChange:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda *args, **kwargs: None
    self.helper._check_desire_state = lambda *args, **kwargs: None
    self.helper.vehicleNaviJunctionAssist = True
    self.helper.autoOvertakeEnabled = False
    self.helper.centerlineReturnGuard = False
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeDelay = 0.0
    self.helper.laneChangeBsd = 1
    self.helper.laneLineCheck = 0
    self._set_sides(left_avail=True, left_mod=5, right_last=True)

  def _set_sides(self, *, left_avail=True, left_mod=5, right_last=True):
    self.helper.left.lane_available = left_avail
    self.helper.left.edge_available = False
    self.helper.left.lane_change_available_geom = left_avail
    self.helper.left.lane_change_available = left_avail
    self.helper.left.side_object_detected = False
    self.helper.left.bsd_hold_counter = 0
    self.helper.left.lane_line_info_mod = left_mod
    self.helper.left.lane_line_info_edge_detect = False
    self.helper.left.lane_change_available_released = False

    self.helper.right.lane_exist_count.counter = 0 if right_last else 10
    self.helper.right.lane_available = not right_last
    self.helper.right.edge_available = False
    self.helper.right.lane_change_available_geom = not right_last
    self.helper.right.lane_change_available = not right_last
    self.helper.right.side_object_detected = False
    self.helper.right.bsd_hold_counter = 0
    self.helper.right.lane_line_info_mod = 1

  def _car(self, *, v_kph=75.0, jtype=0, jside=0, jdist=0.0, controlled=True,
           left_blinker=False, left_bsd=False, steering_pressed=False, steering_torque=0.0):
    car = make_car_state(left_blinker=left_blinker)
    car.leftBlindspot = left_bsd
    car.steeringPressed = steering_pressed
    car.steeringTorque = steering_torque
    car.vEgo = v_kph / 3.6
    car.cruiseState = SimpleNamespace(enabled=True, speed=100.0 / 3.6)
    car.vehicleNaviJunctionType = jtype
    car.vehicleNaviJunctionSide = jside
    car.vehicleNaviJunctionDistance = jdist
    car.vehicleNaviControlledAccessRoad = controlled
    car.vehicleNaviCurveRoadAllowed = controlled
    return car

  def _cm(self, atc_type="fork right prepare", dist=4000.0):
    return SimpleNamespace(atcType=atc_type, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")

  def _radar(self):
    return SimpleNamespace(leadOne=SimpleNamespace(status=False))

  def test_merge_pass_triggers_strictly_one_left_lane_change(self):
    cm = self._cm("fork right prepare", 4000.0)
    radar = self._radar()
    # Approach ramp merge (mainline merges from our left: jtype=2, jside=1).
    for d in (120.0, 50.0, 10.0):
      self.helper.update(self._car(jtype=2, jside=1, jdist=d), SimpleNamespace(), True, 0.0, cm, radar)
      assert not self.helper.merge_left_pending
      assert self.helper.lane_change_state == log.LaneChangeState.off

    # Pass merge point (jdist == 0.0) -> arms pending and starts 1 left LC after 0.3 s safety confirm.
    started = False
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.1, cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        started = True
        break
    assert started
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left
    assert self.helper.merge_lane_change_in_progress
    assert self.helper.carrot_lane_change_count == 0

    # Kicked left blinker lamp echo during execution must NOT cancel or re-trigger.
    self.helper.update(self._car(jtype=2, jside=1, jdist=0.0, left_blinker=True), SimpleNamespace(), True, 0.1, cm, radar)
    assert self.helper.merge_lane_change_in_progress

    # Finish the 1 lane change -> cleanly returns to off and NEVER starts a 2nd left lane change.
    self.helper.lane_change_state = log.LaneChangeState.laneChangeFinishing
    self.helper.lane_change_ll_prob = 0.995
    self.helper.update(self._car(jtype=0, jside=0, jdist=0.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.merge_lane_change_in_progress
    assert not self.helper.merge_left_pending
    for _ in range(30):
      self.helper.update(self._car(jtype=0, jside=0, jdist=0.0), SimpleNamespace(), True, 0.0, cm, radar)
      assert self.helper.lane_change_state == log.LaneChangeState.off

  def _approach(self, cm, radar, start, *, left_mod_at=lambda d: 5, v_kph=75.0):
    d = start
    while d > 1.0:
      self._set_sides(left_avail=True, left_mod=left_mod_at(d), right_last=True)
      self.helper.update(self._car(v_kph=v_kph, jtype=2, jside=1, jdist=d), SimpleNamespace(), True, 0.1, cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        return d
      d -= v_kph / 3.6 * 0.05
    return None

  def test_merge_starts_before_the_junction_point_once_the_left_line_is_dashed(self):
    cm, radar = self._cm("none", 0.0), self._radar()
    started_at = self._approach(cm, radar, 150.0)
    # 75 km/h arms 73 m out, 0.8 s confirm + 0.5 s blinker pulse: starts ~25 m before the 0 m point (was at 0 m).
    assert started_at is not None and started_at > 10.0
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left
    assert self.helper.merge_lane_change_in_progress
    # Passing 0 m afterwards never adds a second move.
    self.helper.lane_change_state = log.LaneChangeState.off
    self.helper.merge_lane_change_in_progress = False
    for _ in range(30):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.0, cm, radar)
      assert self.helper.lane_change_state == log.LaneChangeState.off
      assert not self.helper.merge_left_pending

  def test_early_merge_waits_for_a_steady_dashed_line(self):
    cm, radar = self._cm("none", 0.0), self._radar()
    # Solid gore line until the 0 m point: no early move, the usual 0 m merge still follows.
    assert self._approach(cm, radar, 150.0, left_mod_at=lambda d: 1) is None
    self._set_sides(left_avail=True, left_mod=5, right_last=True)
    started = False
    for _ in range(20):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.1, cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        started = True
        break
    assert started
    # A 0.5 s dashed flicker inside the gore never starts it early.
    self.setup_method()
    flicker = lambda d: 5 if 30.0 < d <= 40.0 else 1
    assert self._approach(cm, radar, 150.0, left_mod_at=flicker) is None

  def test_waits_for_solid_line_and_bsd_then_fires_when_safe(self):
    cm = self._cm("none", 0.0)
    radar = self._radar()
    self._set_sides(left_avail=True, left_mod=1, right_last=True)  # solid white even with LaneLineCheck=0
    self.helper.update(self._car(jtype=2, jside=1, jdist=40.0), SimpleNamespace(), True, 0.0, cm, radar)
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.0, cm, radar)
      assert self.helper.merge_left_pending
      assert self.helper.lane_change_state == log.LaneChangeState.off

    # Line opens to dashed (5), but left BSD is active -> still waits.
    self._set_sides(left_avail=True, left_mod=5, right_last=True)
    for _ in range(15):
      self.helper.update(self._car(jtype=0, jside=0, jdist=0.0, left_bsd=True), SimpleNamespace(), True, 0.0, cm, radar)
      assert self.helper.merge_left_pending
      assert self.helper.lane_change_state == log.LaneChangeState.off

    # BSD clears -> fires cleanly after 0.3 s confirm.
    started = False
    for _ in range(15):
      self.helper.update(self._car(jtype=0, jside=0, jdist=0.0, left_bsd=False), SimpleNamespace(), True, 0.1, cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        started = True
        break
    assert started
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left

  def test_ignores_mainline_right_side_merge_and_non_rightmost_lane_and_near_exit(self):
    radar = self._radar()
    # 1. Mainline pass-by of right-hand on-ramp (side == 2) must NEVER arm.
    cm = self._cm("none", 0.0)
    for d in (120.0, 20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0):
      self.helper.update(self._car(jtype=2, jside=2, jdist=d), SimpleNamespace(), True, 0.0, cm, radar)
    assert not self.helper.merge_left_pending
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # 2. Already NOT in rightmost lane -> never fires.
    self._set_sides(left_avail=True, left_mod=5, right_last=False)
    self.helper.update(self._car(jtype=2, jside=1, jdist=30.0), SimpleNamespace(), True, 0.0, cm, radar)
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # 3. Near right exit (<= 2000 m) cancels pending merge LC.
    self._set_sides(left_avail=True, left_mod=5, right_last=True)
    self.helper._reset_merge_left_state()
    near_cm = self._cm("turn right prepare", 1180.0)
    self.helper.update(self._car(jtype=2, jside=1, jdist=30.0), SimpleNamespace(), True, 0.0, near_cm, radar)
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.0, near_cm, radar)
    assert not self.helper.merge_left_pending
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # 4. Approaching an IC exit tollgate (xTurnInfo == 6, <= 600 m, e.g. 000003bc s32 Dunnae TG) suppresses auto-left.
    self._set_sides(left_avail=True, left_mod=5, right_last=True)
    self.helper._reset_merge_left_state()
    tg_cm = self._cm("straight prepare", 181.0)
    tg_cm.xTurnInfo = 6
    self.helper.update(self._car(jtype=2, jside=1, jdist=30.0), SimpleNamespace(), True, 0.0, tg_cm, radar)
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.0, tg_cm, radar)
    assert not self.helper.merge_left_pending
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_driver_early_merge_suppresses_duplicate_auto_move(self):
    cm = self._cm("none", 0.0)
    radar = self._radar()
    self.helper.update(self._car(jtype=2, jside=1, jdist=60.0), SimpleNamespace(), True, 0.0, cm, radar)
    # Driver manually blinks left at 15 m before merge point.
    self.helper.update(self._car(jtype=2, jside=1, jdist=15.0, left_blinker=True), SimpleNamespace(), True, 0.0, cm, radar)
    self.helper.lane_change_state = log.LaneChangeState.off
    self.helper.prev_desire_enabled = False
    # Passing 0 m afterwards must NOT schedule a second automatic left lane change.
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert not self.helper.merge_left_pending
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_steering_cancel_stops_retry_and_disabled_param_blocks(self):
    cm = self._cm("none", 0.0)
    radar = self._radar()
    self.helper.update(self._car(jtype=2, jside=1, jdist=30.0), SimpleNamespace(), True, 0.0, cm, radar)
    for _ in range(10):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.1, cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    assert self.helper.merge_lane_change_in_progress
    # Opposite (rightward, negative torque) driver steering cancels and does NOT retry.
    self.helper.update(
      self._car(jtype=2, jside=1, jdist=0.0, steering_pressed=True, steering_torque=-5.0),
      SimpleNamespace(), True, 0.1, cm, radar,
    )
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.merge_lane_change_in_progress
    assert not self.helper.merge_left_pending

    # Disabled when VehicleNaviJunctionAssist is off.
    self.helper.vehicleNaviJunctionAssist = False
    self.helper.merge_left_cooldown = 0.0
    self.helper.update(self._car(jtype=2, jside=1, jdist=30.0), SimpleNamespace(), True, 0.0, cm, radar)
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.0, cm, radar)
    assert not self.helper.merge_left_pending
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_merge_left_allowed_with_upcoming_left_fork_and_blocked_for_right_fork(self):
    # 000003f4 s8: left fork ahead is same direction as merging left into mainline -> must NOT block merge_left.
    assert not DesireHelper._atc_blocks_merge_left(self._cm("fork left prepare", 480.0))
    assert not DesireHelper._atc_blocks_merge_left(self._cm("fork left", 335.0))
    assert DesireHelper._atc_blocks_merge_left(self._cm("fork right prepare", 480.0))
    assert DesireHelper._atc_blocks_merge_left(self._cm("fork right", 230.0))
    assert DesireHelper._atc_blocks_merge_left(self._cm("fork", 500.0))

    radar = self._radar()
    cm = self._cm("fork left prepare", 480.0)
    self.helper.atcPreLaneChange = True
    # Even when fork left prepare already kept prev_desire_enabled=True while FSM sat in off, merge_left fires.
    self.helper.prev_desire_enabled = True
    self.helper.update(self._car(jtype=2, jside=1, jdist=40.0), SimpleNamespace(), True, 0.0, cm, radar)
    started = False
    for _ in range(15):
      self.helper.update(self._car(jtype=2, jside=1, jdist=0.0), SimpleNamespace(), True, 0.1, cm, radar)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        started = True
        break
    assert started
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left
    assert self.helper.merge_lane_change_in_progress



class TestKeepRightFromLane1:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda *args, **kwargs: None
    self.helper._check_desire_state = lambda *args, **kwargs: None
    self.helper.keepRightLaneTime = 30
    self.helper.autoOvertakeEnabled = False
    self.helper.centerlineReturnGuard = False
    self.helper.vehicleNaviJunctionAssist = False
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeDelay = 0.0
    self.helper.laneChangeBsd = 1
    self.helper.laneLineCheck = 1
    self.helper.atc_type = "none"
    self._set_lane1(in_lane1=True, right_avail=True, right_mod=0)

  def _set_lane1(self, *, in_lane1=True, right_avail=True, right_mod=0):
    self.helper.left.lane_exist_count.counter = 0 if in_lane1 else 10
    self.helper.left.lane_available = not in_lane1
    self.helper.left.edge_available = False
    self.helper.left.lane_change_available_geom = not in_lane1
    self.helper.left.lane_change_available = not in_lane1
    self.helper.left.dist_to_edge = 1.2 if in_lane1 else 4.5

    self.helper.right.lane_exist_count.counter = 10 if right_avail else 0
    self.helper.right.lane_available = right_avail
    self.helper.right.edge_available = right_avail
    self.helper.right.lane_change_available_geom = right_avail
    self.helper.right.lane_change_available = right_avail
    self.helper.right.side_object_detected = False
    self.helper.right.bsd_hold_counter = 0
    self.helper.right.lane_line_info_mod = right_mod
    self.helper.right.lane_line_info_edge_detect = False
    self.helper.right.lane_change_available_released = False

  def _car(self, *, v_kph=100.0, controlled=True, right_blinker=False, left_blinker=False,
           right_bsd=False, steering_pressed=False, steering_torque=0.0, jtype=0, jdist=0.0):
    car = make_car_state(left_blinker=left_blinker)
    car.rightBlinker = right_blinker
    car.vEgo = v_kph / 3.6
    car.cruiseState = SimpleNamespace(enabled=True, speed=110.0 / 3.6)
    car.vehicleNaviControlledAccessRoad = controlled
    car.vehicleNaviCurveRoadAllowed = controlled
    car.rightBlindspot = right_bsd
    car.steeringPressed = steering_pressed
    car.steeringTorque = steering_torque
    car.vehicleNaviJunctionType = jtype
    car.vehicleNaviJunctionDistance = jdist
    return car

  def _model(self, *, lp0=0.01, lp3=0.95, leads_v3=()):
    return SimpleNamespace(
      laneLineProbs=[lp0, 0.98, 0.98, lp3],
      laneLines=[
        SimpleNamespace(y=[-5.2]),
        SimpleNamespace(y=[-1.7]),
        SimpleNamespace(y=[1.7]),
        SimpleNamespace(y=[5.1]),
      ],
      leadsV3=list(leads_v3),
    )

  def _radar(self, *, leads_right=()):
    return SimpleNamespace(
      radarErrors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False),
      leadOne=SimpleNamespace(status=False),
      leadRight=SimpleNamespace(status=False),
      leadsRight=list(leads_right),
      leadsRight2=[],
      leadsCutIn=[],
      leadCutInRisk=SimpleNamespace(status=False),
    )

  def _cm(self, atc_type="none", dist=0.0):
    return SimpleNamespace(atcType=atc_type, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")

  def test_prolonged_lane1_moves_right_once_after_vision_and_radar_confirm(self):
    car = self._car(v_kph=100.0)
    md = self._model()
    rs = self._radar()
    cm = self._cm("fork right prepare", 5000.0)
    self.helper.atc_type = "fork right prepare"

    # 29.9 s in Lane 1: must NOT start yet.
    for _ in range(598):
      self.helper.update(car, md, True, 0.0, cm, rs)
    assert not self.helper.keep_right_in_progress
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # Pass 30 s + 3.0 s continuous clear confirm -> starts 1 right lane change.
    started = False
    for _ in range(70):
      self.helper.update(car, md, True, 0.1, cm, rs)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        started = True
        break
    assert started
    assert self.helper.lane_change_direction == log.LaneChangeDirection.right
    assert self.helper.keep_right_in_progress
    assert self.helper.carrot_lane_change_count == 0

    # Kicked right blinker lamp echo must NOT cancel executing maneuver.
    self.helper.update(self._car(v_kph=100.0, right_blinker=True), md, True, 0.1, cm, rs)
    assert self.helper.keep_right_in_progress

    # Finish -> resets cleanly and does NOT chain a 2nd lane change.
    self.helper.lane_change_state = log.LaneChangeState.laneChangeFinishing
    self.helper.lane_change_ll_prob = 0.995
    self.helper.update(car, md, True, 0.0, cm, rs)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.keep_right_in_progress
    assert self.helper.keep_right_lane1_timer == 0.0

  def test_waits_while_lane2_occupied_and_aborts_on_sudden_prelane_car(self):
    car = self._car(v_kph=100.0)
    md = self._model()
    cm = self._cm("none", 0.0)
    busy_rs = self._radar(leads_right=[SimpleNamespace(status=True, dRel=0.0, dPath=-3.6, yRel=-3.6, vRel=-2.0, vLead=25.8)])
    clear_rs = self._radar()

    # Already past 30 s, but car is beside us in Lane 2 -> must NOT fire.
    self.helper.keep_right_lane1_timer = 30.5
    for _ in range(80):
      self.helper.update(car, md, True, 0.0, cm, busy_rs)
      assert not self.helper.keep_right_in_progress
      assert self.helper.keep_right_clear_timer == 0.0

    # Clear for 3.0 s with delay -> enters preLaneChange, then sudden car appears -> aborts before starting.
    self.helper.laneChangeDelay = 0.2
    for _ in range(65):
      self.helper.update(car, md, True, 0.0, cm, clear_rs)
      if self.helper.lane_change_state == log.LaneChangeState.preLaneChange:
        break
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    assert self.helper.keep_right_in_progress

    self.helper.lane_change_delay = 0.0
    self.helper.update(car, md, True, 0.1, cm, busy_rs)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.keep_right_in_progress
    assert self.helper.keep_right_clear_timer == 0.0
    assert self.helper.keep_right_lane1_timer >= 30.0

  def test_blocks_on_city_road_low_speed_lane2_left_fork_and_steering_cancel(self):
    md = self._model()
    rs = self._radar()
    cm = self._cm("none", 0.0)

    # 1. City road (controlled=False) resets timer.
    self.helper.keep_right_lane1_timer = 25.0
    self.helper.update(self._car(v_kph=80.0, controlled=False), md, True, 0.0, cm, rs)
    assert self.helper.keep_right_lane1_timer == 0.0

    # 2. Below 60 kph resets timer.
    self.helper.keep_right_lane1_timer = 25.0
    self.helper.update(self._car(v_kph=55.0, controlled=True), md, True, 0.0, cm, rs)
    assert self.helper.keep_right_lane1_timer == 0.0

    # 3. Not in Lane 1 (left lane exists) resets timer.
    self._set_lane1(in_lane1=False, right_avail=True)
    self.helper.keep_right_lane1_timer = 25.0
    self.helper.update(self._car(v_kph=100.0), self._model(lp0=0.85), True, 0.0, cm, rs)
    assert self.helper.keep_right_lane1_timer == 0.0
    self._set_lane1(in_lane1=True, right_avail=True)

    # 4. Near left fork (<= 2000 m) or junction (<= 500 m) blocks.
    self.helper.keep_right_lane1_timer = 25.0
    self.helper.update(self._car(v_kph=100.0), md, True, 0.0, self._cm("fork left prepare", 1500.0), rs)
    assert self.helper.keep_right_lane1_timer == 0.0

    self.helper.keep_right_lane1_timer = 25.0
    self.helper.update(self._car(v_kph=100.0, jtype=1, jdist=300.0), md, True, 0.0, cm, rs)
    assert self.helper.keep_right_lane1_timer == 0.0

    # 5. Disabled when KeepRightLaneTime == 0.
    self.helper.keepRightLaneTime = 0
    self.helper.update(self._car(v_kph=100.0), md, True, 0.0, cm, rs)
    assert self.helper.keep_right_lane1_timer == 0.0

    # 6. Opposite steering torque during execution cancels and applies >= 60 s cooldown.
    self.helper.keepRightLaneTime = 30
    self.helper.atc_type = "none"
    self.helper.keep_right_lane1_timer = 30.0
    self.helper.keep_right_clear_timer = 2.95
    for _ in range(5):
      self.helper.update(self._car(v_kph=100.0), md, True, 0.1, cm, rs)
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    assert self.helper.keep_right_in_progress
    self.helper.update(self._car(v_kph=100.0, steering_pressed=True, steering_torque=5.0), md, True, 0.1, cm, rs)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    assert not self.helper.keep_right_in_progress
    assert self.helper.keep_right_cooldown >= 59.0


class TestRearFarLaneChangeGuard:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper.laneChangeDelay = 0.0
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 1  # strict BSD mode: driver torque should still override far-rear (>=24.9m) when OEM BSD is off
    self.helper.autoOvertakeEnabled = True
    self.helper.autoOvertakeReturnEnabled = True
    self.helper.autoOvertakeMinSpeedKph = 60
    self.helper.autoOvertakeSpeedDropPct = 10
    self.helper.autoOvertakeFastSpeedDiffKph = 20
    self.helper.autoOvertakeSlowTime = 5
    self.helper.autoOvertakeCooldown = 5
    self.helper.left.lane_available = True
    self.helper.left.lane_line_info_mod = 5
    self.helper.left.lane_change_available_geom = True
    self.helper.left.lane_change_available = True
    self.helper.right.lane_available = True
    self.helper.right.lane_line_info_mod = 5
    self.helper.right.lane_change_available_geom = True
    self.helper.right.lane_change_available = True
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = self._stub_sides

  def _stub_sides(self, carstate, modeldata, radarState):
    ignore_bsd = self.helper.laneChangeBsd < 0
    for side, bsd, rear in (
      (self.helper.left, carstate.leftBlindspot, carstate.leftRearLongDist),
      (self.helper.right, carstate.rightBlindspot, carstate.rightRearLongDist),
    ):
      side.update_obstacles(carstate.vEgo, SimpleNamespace(status=False), bsd, ignore_bsd,
                            rear_dist=rear, raw_rear_dist=rear)
      side.compute_lane_change_available(True, ignore_bsd)
      side.update_triggers()
    self.helper.lane_change_available_left = self.helper.left.lane_change_available
    self.helper.lane_change_available_right = self.helper.right.lane_change_available

  @staticmethod
  def _car(*, v_kph=95.0, v_cruise_kph=110.0, left_rear=0.0, right_rear=0.0, left_blinker=False,
           steering_pressed=False, steering_torque=0.0):
    return SimpleNamespace(
      vEgo=v_kph / 3.6,
      aEgo=0.0,
      vCruise=v_cruise_kph,
      cruiseState=SimpleNamespace(enabled=True, speed=v_cruise_kph / 3.6),
      leftBlinker=left_blinker,
      rightBlinker=False,
      leftBlinkerStalkCount=0,
      rightBlinkerStalkCount=0,
      leftBlindspot=False,
      rightBlindspot=False,
      leftBlindspotOnnx=False,
      rightBlindspotOnnx=False,
      leftLongDist=0.0,
      rightLongDist=0.0,
      leftRearLongDist=left_rear,
      rightRearLongDist=right_rear,
      leftLaneLine=15,
      rightLaneLine=15,
      steeringPressed=steering_pressed,
      steeringTorque=steering_torque,
      steeringAngleDeg=0.0,
      trailerConnected=False,
      cruiseCancelState=False,
      canValid=True,
      vehicleNaviControlledAccessRoad=True,
      vehicleNaviCurrentLane=2,
      vehicleNaviLaneCount=3,
      vehicleNaviJunctionType=0,
      vehicleNaviJunctionSide=0,
      vehicleNaviJunctionDistance=0.0,
      vehicleNaviFrwInfo=0,
      naviTunnel=False,
      naviRoundabout=False,
      tbtRearInputsAvailable=False,
      tbtLeftRearBlocked=False,
      tbtRightRearBlocked=False,
    )

  @staticmethod
  def _model():
    return SimpleNamespace(
      meta=SimpleNamespace(desireState=[0.0] * 8),
      orientationRate=SimpleNamespace(z=[0.0] * 33),
      laneLineProbs=[0.95, 0.98, 0.98, 0.95],
      laneLines=[
        SimpleNamespace(y=[-5.1]),
        SimpleNamespace(y=[-1.7]),
        SimpleNamespace(y=[1.7]),
        SimpleNamespace(y=[5.1]),
      ],
      leadsV3=[],
    )

  @staticmethod
  def _radar(v_lead_kph=80.0, d_rel=55.0):
    return SimpleNamespace(
      radarErrors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False),
      leadOne=SimpleNamespace(status=True, radar=True, radarTrackId=35, dRel=d_rel, vLead=v_lead_kph / 3.6, aLeadK=0.0),
      leadLeft=SimpleNamespace(status=False),
      leadRight=SimpleNamespace(status=False),
      leadsLeft=[],
      leadsLeft2=[],
      leadsRight=[],
      leadsRight2=[],
      leadsCutIn=[],
      leadCutInRisk=SimpleNamespace(status=False),
    )

  def test_far_rear_25m_blocks_auto_overtake_and_allows_torque_on_manual_blinker(self):
    cm = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    md = self._model()
    rs = self._radar(v_lead_kph=80.0, d_rel=55.0)

    # 1. Both slow and pre-emptive auto-overtake MUST stay blocked while 25.0 m fresh far car approaches on left (3c7--7).
    for _ in range(120):
      self.helper.update(self._car(left_rear=25.0), md, True, 0.0, cm, rs)
    assert not self.helper.auto_overtake_in_progress
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # 2. Manual left blinker waits in preLaneChange while far car approaches, then starts on driver torque override.
    self.helper.update(self._car(left_rear=25.0, left_blinker=True), md, True, 0.0, cm, rs)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    self.helper.update(self._car(left_rear=25.0, left_blinker=True), md, True, 0.0, cm, rs)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    self.helper.update(
      self._car(left_rear=25.0, left_blinker=True, steering_pressed=True, steering_torque=1.0),
      md, True, 0.0, cm, rs,
    )
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_receding_overtaken_car_249m_does_not_block_right_return(self):
    md = self._model()
    rs = self._radar()
    for d in (20.0, 22.0, 24.0, 24.8, 24.9):
      car = self._car(v_kph=105.0, right_rear=d)
      self._stub_sides(car, md, rs)
    assert self.helper.right.rear_far_receded_out
    assert not self.helper.right.rear_far_blocked
    assert self.helper._auto_overtake_return_right_safe(self._car(v_kph=105.0, right_rear=24.9), md, rs)

    # Fresh far car appearing from 0 -> 25.0 m on the right DOES block right return.
    for _ in range(15):
      self._stub_sides(self._car(v_kph=105.0, right_rear=0.0), md, rs)
    car_far_r = self._car(v_kph=105.0, right_rear=25.0)
    self._stub_sides(car_far_r, md, rs)
    assert self.helper.right.rear_far_blocked
    assert not self.helper._auto_overtake_return_right_safe(car_far_r, md, rs)

