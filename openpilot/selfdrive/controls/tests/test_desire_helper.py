import time
from types import SimpleNamespace
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE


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
    self.helper = DesireHelper(has_rear_bsm=True)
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

    self.ssikssik_man = SimpleNamespace(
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
      self.ssikssik_man,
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

  def test_cached_lamp_cannot_start_lane_change_but_does_not_abort_crossing(self):
    def step(fresh):
      self.helper.update(make_car_state(True), SimpleNamespace(), True, .1, self.ssikssik_man, SimpleNamespace(),
                         indicator_valid=True, carstate_updated=fresh)
      return self.helper.lane_change_state

    self.update()
    assert step(True) == log.LaneChangeState.preLaneChange
    assert step(False) == log.LaneChangeState.preLaneChange
    assert step(True) == log.LaneChangeState.laneChangeStarting
    assert step(False) == log.LaneChangeState.laneChangeStarting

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
    self.ssikssik_man.atcType = ''
    seen = []
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: seen.append(allowed))
    self.helper.update(state, SimpleNamespace(), block != 'inactive', .1, self.ssikssik_man, SimpleNamespace())
    assert seen == [False]
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_bluetooth_lane_request_does_not_skip_blindspot(self):
    self.ssikssik_man.atcType = ''
    self.helper.laneChangeBsd = 1
    self.helper.left.bsd_hold_counter = 10
    self.helper.left.lane_change_available = False
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'laneLeft' if allowed else None)
    self.update()
    self.update()
    assert self.helper.lane_change_state != log.LaneChangeState.laneChangeStarting


class TestAtcNoPreLaneMove:
  def setup_method(self):
    self.helper = DesireHelper(has_rear_bsm=True)
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeDelay = 0.0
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
      side.lane_available_trigger = False
      side.lane_appeared = False
      side.lane_exist_count.counter = 10

  def run(self, atc_type, dist, *, highway=True, frames=10):
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = highway
    car.gearShifter = "drive"
    car.steerFaultTemporary = car.steerFaultPermanent = False
    car.leftBlindspot = car.rightBlindspot = car.tbtRightRearBlocked = False
    car.tbtRearInputsAvailable = True
    radar = SimpleNamespace(radarErrors=SimpleNamespace(canError=False, radarFault=False,
                            wrongConfig=False, radarUnavailableTemporary=False),
                            leadsLeft=[], leadsRight=[], leadLeft=SimpleNamespace(status=False),
                            leadRight=SimpleNamespace(status=False))
    ssikssik_man = SimpleNamespace(atcType=atc_type, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(frames):
      car.laneLineInfoMonoTime = int((time.monotonic() - 0.01) * 1e9)
      self.helper.update(car, SimpleNamespace(), True, 0.1, ssikssik_man, radar, atc_valid=True)
    return self.helper.lane_change_state, self.helper.lane_change_direction

  @pytest.mark.parametrize('atc_type,dist,highway', [
    ('fork right prepare', 1500, True),
    ('fork left prepare', 1500, True),
    ('turn right prepare', 400, False),
    ('turn left prepare', 400, False),
  ])
  def test_prepare_guidance_does_not_start_automatic_lane_change(self, atc_type, dist, highway):
    assert self.run(atc_type, dist, highway=highway)[0] == log.LaneChangeState.off

  def test_left_fork_remains_manual_only(self):
    assert self.run('fork left', 150, highway=True)[0] != log.LaneChangeState.laneChangeStarting


class TestAutoOvertakeAndReturn:
  def setup_method(self):
    self.helper = DesireHelper(has_rear_bsm=True)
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

  @pytest.mark.parametrize("returning", [True, False])
  def test_no_oem_bsm_blocks_pass_and_return_even_with_saved_settings(self, returning):
    h = self.helper
    h.has_rear_bsm = False
    h.auto_overtake_slow_timer = 10.
    h.auto_overtake_return_pending = returning
    h.auto_overtake_return_wait_timer, h.auto_overtake_return_clear_timer = 5., 3.
    nav = SimpleNamespace(atcType="none", xDistToTurn=0., carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(230):
      h.update(self._car(98.), SimpleNamespace(), True, 0.1, nav, self._radar())
      assert h.lane_change_state == log.LaneChangeState.off
      assert not (h.auto_overtake_in_progress or h.auto_overtake_return_pending or h.auto_overtake_return_in_progress)
      assert h.ssikssik_lane_change_count == 0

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
    assert self.helper.auto_overtake_direction == log.LaneChangeDirection.left

    # 3. Complete the pass after the model observed the lane crossing.
    self.helper.crossing.since = 0.2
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
    assert self.helper.auto_overtake_direction == log.LaneChangeDirection.right

  def _steer(self, v_kph, torque=0.0):
    car = self._car(v_kph, 110.0)
    car.steeringTorque, car.steeringPressed = torque, torque != 0.0
    return car

  @pytest.mark.parametrize("maneuver", ["pass", "return"])
  @pytest.mark.parametrize("phase", ["waiting", "starting", "finishing"])
  def test_driver_countersteer_vetoes_pass_and_return_without_retry(self, maneuver, phase):
    helper = self.helper
    helper.laneChangeDelay = 2.0 if phase == "waiting" else 0.0
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    passing = maneuver == "pass"
    v_kph, radar = (98.0, self._radar(True)) if passing else (105.0, self._radar(False))
    if passing:
      helper.auto_overtake_slow_timer = 9.95
    else:
      helper.auto_overtake_return_pending = True
      helper.auto_overtake_return_wait_timer, helper.auto_overtake_return_clear_timer = 5.0, 3.0
    target = log.LaneChangeState.preLaneChange if phase == "waiting" else log.LaneChangeState.laneChangeStarting
    for _ in range(40):
      helper.update(self._steer(v_kph), SimpleNamespace(), True, 0.1, nav, radar)
      if helper.lane_change_state == target:
        break
    for _ in range(20 if phase == "finishing" else 0):
      helper.update(self._steer(v_kph), SimpleNamespace(), True, 0.0, nav, radar)
      if helper.lane_change_state == log.LaneChangeState.laneChangeFinishing:
        break
    expected = log.LaneChangeState.laneChangeFinishing if phase == "finishing" else target
    assert helper.lane_change_state == expected
    assert helper.auto_overtake_in_progress if passing else helper.auto_overtake_return_in_progress

    # Leftward (positive) torque opposes a return, rightward (negative) torque opposes a pass.
    helper.update(self._steer(v_kph, 200.0 if not passing else -200.0), SimpleNamespace(), True, 0.0, nav, radar)
    assert helper.lane_change_state == log.LaneChangeState.off
    assert helper.desire == log.Desire.none
    assert not (helper.auto_overtake_in_progress or helper.auto_overtake_return_in_progress or
                helper.auto_overtake_return_pending)
    assert helper.auto_overtake_cooldown >= helper.autoOvertakeCooldown - 0.1

    for _ in range(400):  # 20 s: the vetoed maneuver is neither retried nor followed by a return
      helper.update(self._steer(v_kph), SimpleNamespace(), True, 0.1, nav, radar)
      assert helper.lane_change_state == log.LaneChangeState.off
    assert not (helper.auto_overtake_in_progress or helper.auto_overtake_return_pending or
                helper.auto_overtake_return_in_progress)

  def _queue_return(self, delay):
    helper = self.helper
    helper.laneChangeDelay = delay
    helper.auto_overtake_return_pending = True
    helper.auto_overtake_return_wait_timer, helper.auto_overtake_return_clear_timer = 5.0, 3.0
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(40):
      helper.update(self._steer(105.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
      if helper.lane_change_state == log.LaneChangeState.preLaneChange:
        break
    assert helper.auto_overtake_return_in_progress and helper.ssikssik_lane_change_count > 0
    return nav

  def test_countersteer_veto_runs_the_shared_cancel_cleanup(self, monkeypatch):
    helper = self.helper
    nav = self._queue_return(2.0)
    calls = []
    original = helper._cancel_lane_change_by_countersteer
    monkeypatch.setattr(helper, "_cancel_lane_change_by_countersteer", lambda *a: (calls.append(a), original(*a)))
    helper.update(self._steer(105.0, 200.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    # The ordinary countersteer cancel no longer runs once the FSM is off, so the veto must record the
    # ATC fork veto, the pre-lane retry limit and merge/keep-right cancellation through the same cleanup.
    assert len(calls) == 1
    for _ in range(40):
      helper.update(self._steer(105.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
      assert helper.lane_change_state == log.LaneChangeState.off

  def test_driver_lever_with_countersteer_vetoes_the_queued_return(self):
    helper = self.helper
    nav = self._queue_return(5.0)
    car = self._steer(105.0, 200.0)
    car.leftBlinker = True
    helper.update(car, SimpleNamespace(), True, 0.1, nav, self._radar(False))
    assert not (helper.auto_overtake_return_in_progress or helper.auto_overtake_return_pending)
    assert helper.ssikssik_lane_change_count == 0
    assert helper.auto_overtake_cooldown >= helper.autoOvertakeCooldown - 0.1
    for _ in range(200):  # the lamp goes dark: the old pulse must not start a right change
      helper.update(self._steer(105.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
      assert helper.lane_change_direction != log.LaneChangeDirection.right
      assert helper.lane_change_state != log.LaneChangeState.laneChangeStarting

  @pytest.mark.parametrize("maneuver", ["pass", "return"])
  @pytest.mark.parametrize("delay", [0.0, 2.0])
  @pytest.mark.parametrize("flicker", [False, True])
  @pytest.mark.parametrize("countersteer", [False, True])
  def test_unverified_opposite_lamp_still_needs_torque_after_cancelling(self, maneuver, delay, flicker, countersteer):
    helper = self.helper
    helper.laneChangeDelay = delay
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    passing = maneuver == "pass"
    v_kph, radar = (98.0, self._radar(True)) if passing else (105.0, self._radar(False))
    if passing:
      helper.auto_overtake_slow_timer = 9.95
    else:
      helper.auto_overtake_return_pending = True
      helper.auto_overtake_return_wait_timer, helper.auto_overtake_return_clear_timer = 5.0, 3.0
    for _ in range(40):
      helper.update(self._steer(v_kph), SimpleNamespace(), True, 0.1, nav, radar)
      if helper.ssikssik_lane_change_count > 0:
        break
    assert helper.auto_overtake_in_progress if passing else helper.auto_overtake_return_in_progress
    for i in range(60):  # a lamp opposite to the request, with no lever or stalk, and torque at most on the first frame
      car = self._steer(v_kph, (-200.0 if passing else 200.0) if countersteer and i == 0 else 0.0)
      car.leftBlinker, car.rightBlinker = (False, True) if passing else (True, False)
      if flicker and i in (3, 4):  # both lamps briefly seen together
        car.leftBlinker = car.rightBlinker = True
      helper.update(car, SimpleNamespace(), True, 0.1, nav, radar)
      assert helper.lane_change_state != log.LaneChangeState.laneChangeStarting
    assert not (helper.auto_overtake_in_progress or helper.auto_overtake_return_in_progress)

  def test_vetoed_request_does_not_hold_back_a_new_request(self):
    helper = self.helper
    nav = self._queue_return(5.0)
    helper.update(self._steer(105.0, 200.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    assert not helper.auto_overtake_return_in_progress
    commands = iter(["laneLeft"])
    helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: next(commands, None) if allowed else None)
    helper.update(self._steer(105.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    assert helper.ssikssik_lane_change_count > 0 and helper.ssikssik_blinker_state == BLINKER_LEFT

  def test_vetoed_pulse_lamp_conflict_does_not_block_later_atc_guidance(self):
    helper = self.helper
    nav = self._queue_return(5.0)
    helper.update(self._steer(105.0, 200.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    for _ in range(3):  # an unconfirmed left lamp while the cancelled right pulse would still be running
      car = self._steer(105.0)
      car.leftBlinker = True
      helper.update(car, SimpleNamespace(), True, 0.1, nav, self._radar(False))
      assert helper.atc_unverified_lamp == BLINKER_LEFT
    turn = SimpleNamespace(atcType="turn left", xDistToTurn=80.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(3):
      helper.update(self._steer(105.0), SimpleNamespace(), True, 0.1, turn, self._radar(False))
    assert helper.atc_active == 1

  @pytest.mark.parametrize("flicker", [False, True])
  def test_unverified_lamp_after_veto_still_needs_torque_for_matching_atc(self, flicker):
    helper = self.helper
    nav = self._queue_return(2.0)
    helper.update(self._steer(105.0, 200.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    fork = SimpleNamespace(atcType="fork left", xDistToTurn=300.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    lamps = [(True, False), (True, True), (True, False)] if flicker else [(True, False)]
    for i in range(80):  # an unconfirmed left lamp, then left fork guidance, with no lever or torque
      car = self._steer(105.0)
      car.leftBlinker, car.rightBlinker = lamps[min(i, len(lamps) - 1)]
      helper.update(car, SimpleNamespace(), True, 0.1, fork if i >= len(lamps) - 1 else nav, self._radar(False))
      assert helper.lane_change_state not in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)

  @pytest.mark.parametrize("solid", [False, True])
  @pytest.mark.parametrize("lever", ["none", "neutral", "cancelled_side"])
  def test_unverified_lamp_after_veto_does_not_count_as_driver_confirmation(self, solid, lever):
    helper = self.helper
    helper.laneLineCheck = 2
    nav = self._queue_return(2.0)
    if solid:
      helper.left.lane_change_available_geom = helper.left.lane_change_available = False

    def car(torque=0.0, lamp=False, right_presses=0):
      c = self._steer(105.0, torque)
      c.leftBlinker = lamp
      if lever == "neutral":  # a valid lever reading that stays neutral
        c.turnSignalDriverValid, c.turnSignalDriverDirection = True, 0
      elif lever == "cancelled_side":  # the driver presses toward the cancelled return
        c.leftBlinkerStalkCount, c.rightBlinkerStalkCount = 0, right_presses
      return c

    helper.update(car(200.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    helper.update(car(right_presses=1), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    helper.update(car(right_presses=1), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    fork = SimpleNamespace(atcType="fork left", xDistToTurn=300.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(80):  # an unconfirmed left lamp together with left fork guidance, with no lever or torque
      car_state = car(lamp=True, right_presses=1)
      helper.update(car_state, SimpleNamespace(), True, 0.1, fork, self._radar(False))
      assert helper.lane_change_state not in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)

  @pytest.mark.parametrize("scenario", ["right_lever_both_lamps", "right_press_on_left_lamp"])
  def test_lever_toward_the_cancelled_side_does_not_confirm_an_opposite_lamp(self, scenario):
    helper = self.helper
    helper.laneLineCheck = 2
    nav = self._queue_return(2.0)
    helper.left.lane_change_available_geom = helper.left.lane_change_available = False  # solid line on the left
    fork = SimpleNamespace(atcType="fork left", xDistToTurn=300.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")

    def step(guidance, torque=0.0, left=False, right=False, presses=0, direction=0):
      c = self._steer(105.0, torque)
      c.leftBlinker, c.rightBlinker = left, right
      c.leftBlinkerStalkCount, c.rightBlinkerStalkCount = 0, presses
      c.turnSignalDriverValid, c.turnSignalDriverDirection = True, direction
      helper.update(c, SimpleNamespace(), True, 0.1, guidance, self._radar(False))
      assert helper.lane_change_state not in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)

    step(nav)
    if scenario == "right_lever_both_lamps":
      step(nav, 200.0, presses=1, direction=2)  # cancel with countersteer while pressing right
      assert helper.vetoed_pulse_frames > 0
      step(nav, left=True, right=True, presses=1, direction=2)  # both lamps briefly, lever still right
      assert helper.vetoed_pulse_frames > 0
      step(nav, presses=1)
      step(nav, presses=1)
    else:
      step(nav, 200.0)
      step(fork, left=True)
      assert helper.atc_unverified_lamp == BLINKER_LEFT
      step(fork, left=True, presses=1)  # a right press does not confirm the left lamp
      assert helper.atc_unverified_lamp == BLINKER_LEFT
    for _ in range(80):  # then a left lamp with left fork guidance, with no left lever and no torque
      step(fork, left=True, presses=1)
    assert helper.atc_unverified_lamp == BLINKER_LEFT

  @pytest.mark.parametrize("direction_after_press", ["reported", "lost", "never_valid"])
  def test_held_lever_without_a_known_side_does_not_override_an_opposite_press(self, direction_after_press):
    helper = self.helper
    helper.kick_model, helper.kick_supported = True, False
    helper.laneLineCheck = 2
    nav = self._queue_return(2.0)
    helper.left.lane_change_available_geom = helper.left.lane_change_available = False  # solid line on the left
    turn = SimpleNamespace(atcType="turn right", xDistToTurn=80.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    fork = SimpleNamespace(atcType="fork left", xDistToTurn=300.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    frames = [  # guidance, left lamp, right lamp, torque, lever position, reported direction, right presses
      (nav, False, False, 0.0, 0, 0, 0),
      (nav, False, True, 200.0, 0, 0, 0),
      (turn, False, False, 0.0, 0, 0, 0),
      (nav, False, False, 0.0, 0, 0, 0),
      (fork, True, False, 0.0, 0, 0, 0),
    ] + [(fork, True, False, 0.0, 1, 2, 1)] + [(fork, True, False, 0.0, 1, None if direction_after_press == "lost" else 2, 1)] * 80
    for guidance, left, right, torque, lever, direction, presses in frames:
      c = self._steer(105.0, torque)
      c.leftBlinker, c.rightBlinker, c.blinkerLever = left, right, lever
      valid = direction is not None and direction_after_press != "never_valid"
      c.turnSignalDriverValid, c.turnSignalDriverDirection = valid, direction if valid else 0
      c.leftBlinkerStalkCount, c.rightBlinkerStalkCount = 0, presses
      helper.update(c, SimpleNamespace(), True, 0.1, guidance, self._radar(False))
      assert helper.lane_change_state not in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)

  @pytest.mark.parametrize("both_lamps_after", [False, True])
  @pytest.mark.parametrize("press_lamps", ["left", "left_then_both", "both"])
  def test_opposite_lever_withdraws_an_earlier_lamp_confirmation(self, both_lamps_after, press_lamps):
    helper = self.helper
    helper.kick_model, helper.kick_supported = True, False
    helper.laneLineCheck = 2
    nav = self._queue_return(2.0)
    helper.left.lane_change_available_geom = helper.left.lane_change_available = False  # solid line on the left
    fork = SimpleNamespace(atcType="fork left", xDistToTurn=300.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    frames = [  # guidance, left lamp, right lamp, torque, lever position, reported direction, left/right presses
      (nav, False, False, 0.0, 0, 0, (0, 0)),
      (nav, False, True, 200.0, 0, 0, (0, 0)),
      (nav, False, False, 0.0, 0, 0, (0, 0)),
      (nav, False, False, 0.0, 1, 1, (1, 0)),  # a genuine left press
    ] + [(nav, True, False, 0.0, 0, 0, (1, 0))] * 6 + \
        [(fork, True, press_lamps == "both", 0.0, 1, 2, (1, 1)), (fork, True, press_lamps != "left", 0.0, 1, 2, (1, 1))] + \
        [(nav, True, both_lamps_after, 0.0, 0, 0, (1, 1))] + \
        [(fork, True, False, 0.0, 0, 0, (1, 1))] * 80  # then a right press while the left lamp stays on
    for i, (guidance, left, right, torque, lever, direction, presses) in enumerate(frames):
      c = self._steer(105.0, torque)
      c.leftBlinker, c.rightBlinker, c.blinkerLever = left, right, lever
      c.turnSignalDriverValid, c.turnSignalDriverDirection = True, direction
      c.leftBlinkerStalkCount, c.rightBlinkerStalkCount = presses
      helper.update(c, SimpleNamespace(), True, 0.1, guidance, self._radar(False))
      if i >= 10:
        assert helper.lane_change_state not in (log.LaneChangeState.laneChangeStarting,
                                                log.LaneChangeState.laneChangeFinishing)
    assert helper.atc_unverified_lamp == BLINKER_LEFT

  @pytest.mark.parametrize("lamp_on_press", [True, False])
  def test_driver_lever_after_veto_is_not_treated_as_an_unverified_lamp(self, lamp_on_press):
    helper = self.helper
    nav = self._queue_return(2.0)

    def car(torque=0.0, lamp=False, presses=0):
      c = self._steer(105.0, torque)
      c.leftBlinker = lamp
      c.leftBlinkerStalkCount, c.rightBlinkerStalkCount = presses, 0
      return c

    helper.update(car(200.0), SimpleNamespace(), True, 0.1, nav, self._radar(False))
    helper.update(car(lamp=lamp_on_press, presses=1), SimpleNamespace(), True, 0.1, nav, self._radar(False))  # one-touch left
    started = False
    for _ in range(80):
      helper.update(car(lamp=True, presses=1), SimpleNamespace(), True, 0.1, nav, self._radar(False))
      started |= helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert helper.atc_unverified_lamp == BLINKER_NONE
    assert started

  def test_same_direction_torque_does_not_veto_an_executing_pass(self):
    helper = self.helper
    helper.laneChangeDelay = 0.0
    helper.auto_overtake_slow_timer = 9.95
    nav = SimpleNamespace(atcType="none", xDistToTurn=0.0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(40):
      helper.update(self._steer(98.0), SimpleNamespace(), True, 0.1, nav, self._radar(True))
      if helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        break
    helper.update(self._steer(98.0, 200.0), SimpleNamespace(), True, 0.1, nav, self._radar(True))
    assert helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert helper.auto_overtake_in_progress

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
    c.tbtRearInputsAvailable, c.leftRearLongDist = True, 23.
    c.vehicleNaviMainline = c.vehicleNaviControlledAccessRoad = True
    c.leftLaneLine, c.rightLaneLine = 10, 10
    c.vehicleNaviCurrentLane, c.vehicleNaviLaneCount = 3, 4
    c.vehicleNaviJunctionType, c.vehicleNaviJunctionSide, c.vehicleNaviJunctionLane = 1, 2, 0
    c.vehicleNaviJunctionDistance, c.vehicleNaviTurnInfo = 200., 9
    c.vehicleNaviCurveIsRamp = c.vehicleNaviTurnDistanceUnconfirmed = False
    nav = SimpleNamespace(atcType="none", xTurnInfo=-1, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    h.auto_overtake_slow_timer = 9.95
    for _ in range(20):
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
    assert self.helper.auto_overtake_direction == log.LaneChangeDirection.none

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
    self.helper.ssikssik_lane_change_count = 0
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
    assert self.helper.ssikssik_blinker_state == 1  # left
    # Starts immediately without waiting for laneChangeDelay so LaneChangeIgnoreLead activates before braking.
    self.helper.update(_hw_car(), _clear_model(), True, 0.0, cm, _radar(85.0, 120.0))
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

    # 4. Setting AutoOvertakeFastSpeedDiff = 0 disables pre-emptive overtake.
    self.helper.auto_overtake_in_progress = False
    self.helper.auto_overtake_fast_triggered = False
    self.helper.auto_overtake_cooldown = 0.0
    self.helper.ssikssik_lane_change_count = 0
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
    self.helper = DesireHelper(has_rear_bsm=True)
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
    assert self.helper.ssikssik_lane_change_count == 0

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
    self.helper = DesireHelper(has_rear_bsm=True)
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
    assert self.helper.auto_overtake_direction == log.LaneChangeDirection.none
    assert self.helper.ssikssik_lane_change_count == 0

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
    self.helper = DesireHelper(has_rear_bsm=True)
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
    assert self.helper.auto_overtake_direction == log.LaneChangeDirection.none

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



@pytest.mark.parametrize("source", ["route", "vturn", "hda_curve", "hda_ramp"])
@pytest.mark.parametrize("fast", [False, True])
def test_curve_slowing_alone_does_not_trigger_pass(source, fast):
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  h, nav = _helper(), _cm()
  car = _car(v_kph=108 if fast else 95)
  radar = _radar(v_lead_kph=85 if fast else 95)
  nav.desiredSource, nav.desiredSpeed = source, 87
  for _ in range(125):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    assert not h.auto_overtake_in_progress
  assert h.auto_overtake_fast_timer == h.auto_overtake_slow_timer == 0
  nav.desiredSpeed = 110
  for i in range(110):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    if h.auto_overtake_in_progress:
      break
  assert h.auto_overtake_in_progress and i >= (15 if fast else 99)


@pytest.mark.parametrize("source", ["route", "vturn", "hda_curve", "hda_ramp"])
@pytest.mark.parametrize("fast", [False, True])
def test_curve_allows_passing_slower_lead(source, fast):
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  h, nav = _helper(), _cm()
  car = _car(v_kph=98 if fast else 80)
  radar = _radar(v_lead_kph=68 if fast else 80)
  nav.desiredSource, nav.desiredSpeed = source, 90
  for i in range(120):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
      break
  assert h.auto_overtake_in_progress and h.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert (i < 50) == fast


@pytest.mark.parametrize("lead_kph", [90, 95])
def test_curve_does_not_start_pass_when_lead_already_at_cap(lead_kph):
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  h, nav = _helper(), _cm()
  car, radar = _car(v_kph=80), _radar(v_lead_kph=lead_kph)
  nav.desiredSource, nav.desiredSpeed = "route", 90
  for _ in range(120):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    assert not h.auto_overtake_in_progress
  assert h.auto_overtake_slow_timer == 0.


@pytest.mark.parametrize("phase", ["queued", "executing"])
def test_curve_limit_allows_queued_and_executing_pass(phase):
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  h, nav = _helper(), _cm()
  expected = log.LaneChangeState.preLaneChange if phase == "queued" else log.LaneChangeState.laneChangeStarting
  for _ in range(30):
    h.update(_car(), _model(), True, .1, nav, _radar(), atc_valid=True)
    if h.lane_change_state == expected:
      break
  assert h.auto_overtake_in_progress and h.lane_change_state == expected
  assert h.auto_overtake_direction == (log.LaneChangeDirection.none if phase == "queued" else log.LaneChangeDirection.left)
  nav.desiredSource, nav.desiredSpeed = "route", 87
  h.update(_car(), _model(), True, .1, nav, _radar(), atc_valid=True)
  assert h.auto_overtake_in_progress
  assert h.lane_change_state in (log.LaneChangeState.preLaneChange, log.LaneChangeState.laneChangeStarting)


@pytest.mark.parametrize("outcome", ["countersteer", "timeout", "no_crossing", "lane_count_changed", "confirmed", "disabled"])
def test_return_requires_completed_left_pass(outcome):
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  h, car, nav, radar = _helper(), _car(lane=2), _cm(), _radar()
  h.kick_model = True
  h.autoOvertakeReturnEnabled = outcome != "disabled"
  for _ in range(30):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
      break
  assert h.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert h.auto_overtake_direction == log.LaneChangeDirection.left
  car.leftBlinker = True
  if outcome == "countersteer":
    car.steeringPressed, car.steeringTorque = True, -2.
  elif outcome == "timeout":
    h.lane_change_timer = 100.
  else:
    h.lane_change_state = log.LaneChangeState.laneChangeFinishing
    h.lane_change_ll_prob = .995
    if outcome != "no_crossing":
      car.vehicleNaviCurrentLane = 1
    if outcome == "lane_count_changed":
      car.vehicleNaviLaneCount = 3
  h.update(car, _model(), True, 0., nav, radar, atc_valid=True)
  assert h.auto_overtake_return_pending == (outcome == "confirmed")
  assert h.auto_overtake_direction == log.LaneChangeDirection.none
  car.leftBlinker = car.steeringPressed = radar.leadOne.status = False
  car.steeringTorque = 0.
  for _ in range(150):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    if h.auto_overtake_return_in_progress:
      break
  assert h.auto_overtake_return_in_progress == (outcome == "confirmed")


@pytest.mark.parametrize("queued_frames", [0, 1, 2])
def test_curve_allows_confirmed_return(queued_frames):
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  h, nav = _helper(), _cm()
  h.auto_overtake_return_pending = True
  h.auto_overtake_return_wait_timer = 5.
  h.auto_overtake_return_clear_timer = 3.
  radar = _radar()
  radar.leadOne.status = False
  for _ in range(queued_frames):
    h.update(_car(), _model(), True, .1, nav, radar, atc_valid=True)
    assert h.auto_overtake_return_in_progress
  nav.desiredSource, nav.desiredSpeed = "route", 80
  for _ in range(10):
    h.update(_car(), _model(), True, .1, nav, radar, atc_valid=True)
    if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
      break
  assert h.auto_overtake_return_in_progress
  assert h.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert h.auto_overtake_direction == log.LaneChangeDirection.right


def test_b1_external_auto_overtake_echo_does_not_queue_double_lane_change_or_break_return(monkeypatch):
  """000000b7--16 제보 기반 모의 입력: B1 보드(kick_model=False)의 op=1 탭 + op=4 홀드 연속 펄스(50ms 간격)와
  차선변경 완료 후 약 1초간 남는 BCM 3회 점멸 램프 테일이 2연속 차선변경을 유발하거나 추월 후 자동복귀를 깨뜨리지 않아야 한다."""
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.desire_lib.auto_signal_echo.lane_command", lambda side, started, now: started)
  h, car, nav, radar = _helper("GENESIS_GV80"), _car(lane=2), _cm(), _radar()
  h.kick_model = False
  h.external_lane_signal = True
  h.autoOvertakeReturnEnabled = True
  car.leftBlinkerStalkCount = 4
  car.rightBlinkerStalkCount = 4
  car.blinkerLever = 0

  for _ in range(30):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
      break
  assert h.lane_change_state == log.LaneChangeState.laneChangeStarting
  assert h.auto_turn_signal == log.LaneChangeDirection.left
  assert h.auto_turn_signal_lane_change
  assert h.auto_overtake_in_progress

  # B1 op=1 초기 원터치 탭 (lCnt 4 -> 5, lv=1, L=1)
  car.leftBlinker = True
  car.blinkerLever = 1
  car.leftBlinkerStalkCount = 5
  h.update(car, _model(), True, .5, nav, radar, atc_valid=True)

  # 50ms 뒤 B1 op=4 홀드 진입 재펄스 (lCnt 5 -> 6, lv=1, DOUBLE_TAP_S=0.3s 이내)
  car.leftBlinkerStalkCount = 6
  h.update(car, _model(), True, .5, nav, radar, atc_valid=True)
  car.blinkerLever = 0

  assert h.double_tap_side == BLINKER_NONE
  assert h.queued_lane_change == BLINKER_NONE
  assert h.blinker_hold_direction == log.LaneChangeDirection.none
  assert h.auto_overtake_in_progress

  # 차선 중앙선 통과 이후(crossing.since >= 0) B1 홀드 갱신 펄스가 한 번 더 들어와도 다음 차선 예약이 걸리지 않아야 함
  h.crossing.since = 0.2
  car.blinkerLever = 1
  car.leftBlinkerStalkCount = 7
  h.update(car, _model(), True, .2, nav, radar, atc_valid=True)
  car.blinkerLever = 0
  assert h.queued_lane_change == BLINKER_NONE
  assert h.auto_overtake_in_progress

  # 차선변경 마무리(laneChangeFinishing 완료) 시점에도 BCM 3회 점멸 잔여 테일(L=1)이 1초간 유지됨
  h.lane_change_state = log.LaneChangeState.laneChangeFinishing
  h.lane_change_ll_prob = .995
  car.vehicleNaviCurrentLane = 1
  radar.leadOne.status = False
  for _ in range(20):  # 1.0 s 동안 L=1 유지
    h.update(car, _model(), True, 0., nav, radar, atc_valid=True)
    assert h.lane_change_state == log.LaneChangeState.off
    assert h.queued_lane_change == BLINKER_NONE

  # 추월 완료 후 우측 복귀 대기(auto_overtake_return_pending)가 정상 무장되어 있어야 함
  assert h.auto_overtake_return_pending

  # BCM 램프 소등(L=0) 후 정상 수동 레버 원터치 조작은 즉시 새 차선변경을 시작해야 함
  car.leftBlinker = False
  for _ in range(15):
    h.update(car, _model(), True, 0., nav, radar, atc_valid=True)
  car.leftBlinker = True
  car.blinkerLever = 1
  car.leftBlinkerStalkCount = 8
  h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
  assert h.lane_change_state == log.LaneChangeState.preLaneChange
  car.blinkerLever = 0
  h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
  assert h.lane_change_state == log.LaneChangeState.laneChangeStarting


def test_b1_echo_tail_allows_immediate_driver_tap_or_opposite_cancel(monkeypatch):
  """자동추월 종료 직후 B1 잔여 램프(L=1)가 아직 켜져 있더라도 운전자가 직접 레버를 한 번 더 치면 즉시 2차 차선변경이 시작되고,
  실행 중 반대 방향 레버 조작 시에는 즉시 자동추월이 취소되어야 한다."""
  from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar
  # 1) 완료 직후 잔여 테일 도중 운전자의 실제 추가 좌측 탭 -> 즉시 차선변경 허용
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.desire_lib.auto_signal_echo.lane_command", lambda side, started, now: started)
  h, car, nav, radar = _helper("GENESIS_GV80"), _car(lane=2), _cm(), _radar()
  h.kick_model = False
  h.external_lane_signal = True
  car.leftBlinkerStalkCount = 1
  car.rightBlinkerStalkCount = 1
  for _ in range(30):
    h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
    if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
      break
  car.leftBlinker = True
  for _ in range(15):  # > 0.5 s 경과
    h.update(car, _model(), True, .2, nav, radar, atc_valid=True)
  h.lane_change_state = log.LaneChangeState.laneChangeFinishing
  h.lane_change_ll_prob = .995
  car.vehicleNaviCurrentLane = 1
  radar.leadOne.status = False
  h.update(car, _model(), True, 0., nav, radar, atc_valid=True)
  assert h.lane_change_state == log.LaneChangeState.off

  # L=1이 아직 꺼지기 전이라도 운전자가 레버를 직접 탭(lCnt 1 -> 2)하면 즉시 preLaneChange 진입
  car.blinkerLever = 1
  car.leftBlinkerStalkCount = 2
  h.update(car, _model(), True, .1, nav, radar, atc_valid=True)
  assert h.lane_change_state == log.LaneChangeState.preLaneChange

  # 2) 실행 중 반대 방향(우측) 레버 탭 -> 에코 마스킹 즉시 해제 및 자동추월 취소
  h2, car2, nav2, radar2 = _helper("GENESIS_GV80"), _car(lane=2), _cm(), _radar()
  h2.kick_model = False
  h2.external_lane_signal = True
  car2.leftBlinkerStalkCount = 1
  car2.rightBlinkerStalkCount = 1
  for _ in range(30):
    h2.update(car2, _model(), True, .1, nav2, radar2, atc_valid=True)
    if h2.lane_change_state == log.LaneChangeState.laneChangeStarting:
      break
  car2.leftBlinker = True
  h2.update(car2, _model(), True, .3, nav2, radar2, atc_valid=True)
  assert h2.auto_overtake_in_progress

  car2.leftBlinker = False
  car2.rightBlinker = True
  car2.blinkerLever = 1
  car2.rightBlinkerStalkCount = 2
  h2.update(car2, _model(), True, .3, nav2, radar2, atc_valid=True)
  assert not h2.auto_overtake_in_progress
