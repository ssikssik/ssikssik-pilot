import time
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, STALK_QUEUE_GUARD_S
from openpilot.selfdrive.controls.lib.desire_lib.lever import LEVER_REQUEST_WAIT_S
from openpilot.selfdrive.controls.lib.desire_lib.constants import TurnDirection

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection


def test_manual_turn_signal_remains_isolated_during_acceleration_with_atc_off():
  from openpilot.cereal import car

  for lateral_active in (False, True):
    harness = TestDesireHelperStalkRequest()
    harness.setup_method()
    helper = harness.helper
    helper.boundary_indicator_supported = True
    helper.manual_turn_indicator_enabled = True
    cs = car.CarState.new_message(canValid=True, gearShifter='drive', vEgo=5.)
    md = log.ModelDataV2.new_message()
    md.laneLines = [{'x': [0., 5., 10., 15.], 'y': [y] * 4} for y in (-5., -1.8, 1.8, 5.)]
    md.laneLineProbs = [0.] * 4
    md.meta.desireState = [1., 0., 0., 0., 0., 0., 0., 0.]
    saw_request = False
    with patch('openpilot.selfdrive.controls.lib.desire_helper.read_json', return_value={}):
      for i in range(90):
        now = 10 + i * .05
        md.frameId = i
        cs.steeringPressed = 25 <= i < 55
        cs.steeringTorque = 400. if cs.steeringPressed else 0.
        cs.steeringAngleDeg = min(100., max(0, i - 25) * 8.)
        cs.vEgo = 12. if i >= 55 else 5.
        cs.leftBlinker = i >= 50
        with patch('openpilot.selfdrive.controls.lib.desire_helper.time.monotonic', return_value=now):
          helper.update(cs, md, lateral_active, 0., harness.ssikssik_man, SimpleNamespace(),
                        indicator_valid=True, indicator_yaw_rate=-.2 if i >= 29 else 0.)
        saw_request |= helper.model_indicator.active is not None
        assert helper.lane_change_state == LCS.off
        assert helper.desire == log.Desire.none
    assert saw_request and helper.model_indicator.active.source == 'manual_turn'


class TestDesireHelperStalkRequest:
  """Turn-signal lever presses (carState.*BlinkerStalkCount) as explicit next-lane-change requests."""

  def setup_method(self):
    # These FSM tests must not read workstation/device settings or Bluetooth IO.
    with patch('openpilot.selfdrive.controls.lib.desire_helper.Params'), \
         patch('openpilot.selfdrive.controls.lib.desire_helper.CommandReader') as reader:
      reader.return_value.read.return_value = None
      self.helper = DesireHelper(has_rear_bsm=True)
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    for side in (self.helper.left, self.helper.right):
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
    self.ssikssik_man = SimpleNamespace(atcType="", carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.left_count = 0

  def update(self, left_blinker=True, lane_change_prob=0.5, press=False, counters=True, lever=0, v_kph=90.0, lines=None,
             tunnel=False, torque=0.0, roundabout=False, driver_valid=False, driver_direction=0, indicator_fresh=True, pressed=False):
    if press:
      self.left_count = (self.left_count + 1) % 256
    car = SimpleNamespace(canValid=True, leftBlinker=left_blinker, rightBlinker=False, vEgo=v_kph / 3.6, aEgo=0.0,
                          trailerConnected=False, leftBlindspot=False, rightBlindspot=False, steeringTorque=torque, steeringPressed=pressed, blinkerLever=lever,
                          naviTunnel=tunnel, naviRoundabout=roundabout,
                          turnSignalDriverValid=driver_valid, turnSignalDriverDirection=driver_direction)
    if counters:
      car.leftBlinkerStalkCount, car.rightBlinkerStalkCount = self.left_count, 0
    if getattr(self, 'fresh_lines', False):
      car.laneLineInfoMonoTime = time.monotonic_ns()
    model = SimpleNamespace(laneLines=[SimpleNamespace(y=[y]) for y in (-5.0, *lines, 5.0)]) if lines else SimpleNamespace()
    radar, extra = SimpleNamespace(), {}
    if getattr(self, 'atc_ready', False):
      # Inputs for the stable dashed-line ATC admission (rear BSD, gear, faults, clear target front).
      car.tbtRearInputsAvailable, car.tbtRightRearBlocked, car.tbtLeftRearBlocked = True, False, False
      car.gearShifter, car.steerFaultTemporary, car.steerFaultPermanent, car.cruiseCancelState = 'drive', False, False, False
      none = SimpleNamespace(status=False)
      radar = SimpleNamespace(radarErrors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False),
                              leadsLeft=[], leadsRight=[], leadLeft=none, leadRight=none)
      extra['atc_valid'] = True
    self.helper.update(car, model, True, lane_change_prob, self.ssikssik_man, radar, indicator_valid=indicator_fresh, **extra)
    return self.helper.lane_change_state

  def start_and_cross(self, counters=True):
    """off -> pre -> starting with the left blinker, then hold starting until the model says done."""
    self.update(left_blinker=False, counters=counters)
    assert self.update(press=counters, counters=counters) == LCS.preLaneChange
    assert self.update(counters=counters) == LCS.laneChangeStarting
    for _ in range(5):
      self.update(counters=counters)

  def finish(self, press_at_s=None, counters=True):
    """laneChangeStarting -> finishing -> end; optionally press the lever press_at_s into finishing."""
    for _ in range(int(0.6 / DT_MDL)):                      # ll_prob decays at 2/s; model prob already low
      if self.update(lane_change_prob=0.0, counters=counters) == LCS.laneChangeFinishing:
        break
    assert self.helper.lane_change_state == LCS.laneChangeFinishing
    t = DT_MDL                                                # the transition frame counts as the first
    while self.helper.lane_change_state == LCS.laneChangeFinishing:
      press = press_at_s is not None and abs(t - press_at_s) < DT_MDL / 2
      self.update(lane_change_prob=0.0, press=press, counters=counters)
      t += DT_MDL
    return self.helper.lane_change_state

  def test_tunnel_needs_driver_torque(self):
    # 0x4A3 TunnelExist: lane changes are banned, so a lever request waits for the driver's own torque toward the side
    self.update(left_blinker=False, tunnel=True)
    assert self.update(press=True, tunnel=True) == LCS.preLaneChange
    assert self.update(tunnel=True) == LCS.preLaneChange
    assert self.update(tunnel=True, torque=300.0, pressed=True) == LCS.laneChangeStarting

  def test_roundabout_needs_driver_torque(self):
    # 20 s after a 0x162 SIGNS=24 roundabout sign below 60 km/h: same as a tunnel
    self.update(left_blinker=False, roundabout=True, v_kph=30)
    assert self.update(press=True, roundabout=True, v_kph=30) == LCS.preLaneChange
    assert self.update(roundabout=True, v_kph=30) == LCS.preLaneChange
    assert self.update(roundabout=True, v_kph=30, torque=300.0, pressed=True) == LCS.laneChangeStarting

  def test_wait_alert_direction_does_not_advance_control_or_survive_cancellation(self):
    self.update(left_blinker=False)
    assert self.update(press=True) == LCS.preLaneChange
    assert self.helper.lane_change_alert_direction == LCD.left
    assert self.helper.lane_change_direction == LCD.none
    assert self.helper.desire == log.Desire.none
    assert self.update() == LCS.laneChangeStarting
    assert self.helper.lane_change_alert_direction == LCD.none
    assert self.finish() == LCS.preLaneChange
    assert self.helper.lane_change_alert_direction == LCD.left
    assert self.helper.lane_change_direction == LCD.none
    assert self.helper.desire == log.Desire.none
    assert self.update(left_blinker=False) == LCS.off
    assert self.helper.lane_change_alert_direction == LCD.none

  def test_blinker_held_through_the_change_still_needs_torque(self):
    self.start_and_cross()
    assert self.finish() == LCS.preLaneChange
    assert self.helper.next_lane_change
    assert self.update() == LCS.preLaneChange              # no torque: no second lane change

  def double_tap(self, gap_s, lever=1):
    self.update(left_blinker=False)
    assert self.update(press=True, lever=1) == LCS.preLaneChange
    for _ in range(int(round(gap_s / DT_MDL)) - 1):
      self.update()
    self.update(press=True, lever=lever)
    for _ in range(5):
      self.update()

  def test_double_one_touch_asks_for_two_lane_changes(self):
    self.double_tap(0.2)
    assert self.helper.queued_lane_change == 1
    assert self.helper.blinker_hold_direction == LCD.left  # lamp kept for the second change
    assert self.helper.lane_change_double                  # cluster: "analyzing driving lane"
    assert self.finish() == LCS.preLaneChange
    assert not self.helper.next_lane_change                 # no torque needed for the second one
    assert self.update() == LCS.laneChangeStarting
    assert not self.helper.lane_change_double              # message ends when the second change starts

  def test_slow_second_press_before_the_crossing_is_not_a_double(self):
    self.double_tap(0.6)
    assert self.helper.queued_lane_change == 0
    assert not self.helper.lane_change_double
    assert self.finish() == LCS.preLaneChange
    assert self.helper.next_lane_change                     # one lane only: the next one needs torque

  def test_double_press_with_a_latched_lever_is_not_a_double(self):
    self.double_tap(0.2, lever=2)
    assert self.helper.queued_lane_change == 0

  def test_press_while_crossing_is_ignored(self):
    self.start_and_cross()
    self.update(press=True)                                 # re-lighting the lamp mid-change
    assert self.helper.lane_change_state == LCS.laneChangeStarting
    assert self.finish() == LCS.preLaneChange
    assert self.helper.next_lane_change
    assert self.update() == LCS.preLaneChange

  def test_press_during_finishing_queues_the_next_change_without_torque(self):
    self.start_and_cross()
    assert self.finish(press_at_s=STALK_QUEUE_GUARD_S + 0.2) == LCS.preLaneChange
    assert not self.helper.next_lane_change
    assert self.update() == LCS.laneChangeStarting          # one lane at a time: starts after the first ended

  # left change, 2026-10-05 drive: the left line closes in, the model relabels it, then the car settles in the new lane
  CROSSING = [(-1.3, 1.9), (-0.9, 2.2), (-0.5, 2.7), (-0.34, 2.84), (-0.41, 2.83), (-2.5, 0.47), (-2.94, 0.16)]

  def cross(self, press_after_s=None, press_before=False):
    """Still in laneChangeStarting: the car centre crosses the left line; optionally press before or after it."""
    for i, lines in enumerate(self.CROSSING):
      self.update(lines=lines, press=press_before and i == 1)
    t = DT_MDL
    for _ in range(int(1.2 / DT_MDL)):                      # the model keeps the change probability up after it
      press = press_after_s is not None and abs(t - press_after_s) < DT_MDL / 2
      self.update(lines=(-2.6, 0.6), press=press)
      t += DT_MDL
    assert self.helper.lane_change_state == LCS.laneChangeStarting

  def test_press_after_the_crossing_queues_the_next_change(self):
    self.start_and_cross()
    self.cross(press_after_s=0.1)                          # 2026-10-05 #1: pressed 0.1 s after the relabel
    assert self.helper.queued_lane_change == 1
    assert self.helper.blinker_hold_direction == LCD.left  # keep the lamp lit until the queued change starts
    assert self.finish() == LCS.preLaneChange
    assert not self.helper.next_lane_change
    assert self.update() == LCS.laneChangeStarting

  def test_queued_request_keeps_the_lamp_until_the_next_change_starts(self):
    self.start_and_cross()
    self.cross(press_after_s=0.5)
    side = self.helper.left
    side.bsd_hold_counter, side.lane_change_available = 40, False   # BSD when the next change becomes due
    assert self.finish() == LCS.preLaneChange
    assert self.helper.blinker_hold_direction == LCD.left
    for _ in range(int(2.0 / DT_MDL)):
      self.update()
    assert self.helper.blinker_hold_direction == LCD.left     # still waiting, lamp held
    side.bsd_hold_counter, side.lane_change_available = 0, True
    assert self.update() == LCS.laneChangeStarting
    assert self.helper.queued_lane_change == 0                # the queued change started
    self.update()
    assert self.helper.blinker_hold_direction == LCD.none

  def test_blocked_queued_request_is_dropped_after_five_flashes(self):
    self.start_and_cross()
    self.cross(press_after_s=0.5)
    side = self.helper.left
    side.bsd_hold_counter, side.lane_change_available = 40, False
    self.finish()
    for _ in range(int((LEVER_REQUEST_WAIT_S + 0.2) / DT_MDL)):
      self.update()
    assert self.helper.queued_lane_change == 0
    assert self.helper.blinker_hold_direction == LCD.none

  def test_press_before_the_crossing_is_ignored(self):
    self.start_and_cross()
    self.cross(press_before=True)
    assert self.helper.queued_lane_change == 0
    assert self.finish() == LCS.preLaneChange
    assert self.helper.next_lane_change

  def test_press_late_in_the_change_after_the_crossing_still_queues(self):
    self.start_and_cross()
    self.cross(press_after_s=1.1)
    assert self.helper.queued_lane_change == 1

  def test_press_right_after_the_crossing_is_still_the_same_change(self):
    self.start_and_cross()
    assert self.finish(press_at_s=STALK_QUEUE_GUARD_S / 2) == LCS.preLaneChange
    assert self.helper.next_lane_change

  def test_press_while_waiting_for_torque_releases_the_wait(self):
    self.start_and_cross()
    self.finish()
    assert self.helper.next_lane_change
    self.update(press=True)
    assert not self.helper.next_lane_change
    assert self.update() == LCS.laneChangeStarting

  def test_press_while_the_lamp_still_flashes_starts_a_request_from_off(self):
    self.update(left_blinker=True)                          # lamp already flashing: no lamp rising edge left
    self.helper.lane_change_state = LCS.off
    self.helper.prev_desire_enabled = True
    assert self.update() == LCS.off
    assert self.update(press=True) == LCS.preLaneChange

  def test_cars_without_lever_counters_keep_the_lamp_behaviour(self):
    self.start_and_cross(counters=False)
    assert self.finish(counters=False) == LCS.preLaneChange
    assert self.helper.next_lane_change
    assert self.update(counters=False) == LCS.preLaneChange


class TestBlinkerLatchedTurn:
  """BlinkerLatchedTurn (here 50 km/h): at or below it the turn gesture (one-touch, two lamp lightings, then latched)
  is a turn and any other lever input a lane change; above it every lever input is a lane change."""
  setup_method = TestDesireHelperStalkRequest.setup_method
  update = TestDesireHelperStalkRequest.update

  def lever_on(self, lever, v_kph=45.0, steps=1):
    self.update(left_blinker=False, v_kph=v_kph)
    for i in range(steps):
      state = self.update(press=(i == 0), lever=lever, v_kph=v_kph)
    return state

  def gesture(self):
    # LeverForcedTurn itself is covered by test_lever_forced_turn.py; here a latch counts as the finished gesture.
    self.helper.lever_forced_turn.update = lambda lever, lamp: lever == 2

  def test_off_keeps_the_classifier(self):
    self.lever_on(2, steps=3)
    assert self.helper.maneuver_type == "lane_change"       # 45 km/h, lanes visible: the classifier says lane change

  def test_plain_latch_is_a_lane_change_the_gesture_a_turn(self):
    self.helper.blinkerLatchedTurn = 50 / 3.6
    self.lever_on(2, steps=3)
    assert self.helper.maneuver_type == "lane_change"       # e.g. holding the signal for the next lane
    self.setup_method()
    self.helper.blinkerLatchedTurn = 50 / 3.6
    self.gesture()
    self.lever_on(2, steps=3)
    assert self.helper.maneuver_type == "turn"
    assert self.helper.lane_change_state == LCS.off
    assert self.helper.turn_direction == TurnDirection.turnLeft

  def test_latch_passing_the_one_touch_detent_does_not_start_a_lane_change(self):
    self.helper.blinkerLatchedTurn = 50 / 3.6
    self.gesture()
    assert self.lever_on(1, steps=3) == LCS.preLaneChange    # still in the detent: wait
    self.update(lever=2, v_kph=45.0)
    assert self.helper.maneuver_type == "turn"
    assert self.helper.lane_change_state == LCS.off

  def test_one_touch_is_a_lane_change_after_the_lever_returns(self):
    self.helper.blinkerLatchedTurn = 50 / 3.6
    assert self.lever_on(1, steps=2) == LCS.preLaneChange
    assert self.update(lever=0, v_kph=45.0) == LCS.laneChangeStarting
    assert self.helper.maneuver_type == "lane_change"

  def test_latched_lever_above_the_set_speed_is_a_lane_change(self):
    # At 80 km/h the classifier calls a navigation turn with a far road edge a turn; the lever setting overrides it.
    self.ssikssik_man.atcType = "turn left"
    self.helper.left.dist_to_edge_far = 5.0
    self.lever_on(2, v_kph=80.0, steps=3)
    assert self.helper.maneuver_type == "turn"               # off: the classifier's guess
    self.setup_method()
    self.ssikssik_man.atcType = "turn left"
    self.helper.left.dist_to_edge_far = 5.0
    self.helper.blinkerLatchedTurn = 50 / 3.6
    self.lever_on(2, v_kph=80.0, steps=3)
    assert self.helper.maneuver_type == "lane_change"
    assert self.helper.lane_change_state == LCS.laneChangeStarting

  def test_gesture_at_the_set_speed_is_a_turn(self):
    self.helper.blinkerLatchedTurn = 50 / 3.6
    self.gesture()
    self.lever_on(2, v_kph=50.0, steps=3)
    assert self.helper.maneuver_type == "turn"
    assert self.helper.lever_turn                           # cluster message: the lever made this turn

  def test_lever_turn_flag_only_for_a_lever_made_turn(self):
    # off: a navigation turn guessed by the classifier is a turn, but not the lever's
    self.ssikssik_man.atcType = "turn left"
    self.helper.left.dist_to_edge_far = 5.0
    self.lever_on(2, v_kph=80.0, steps=3)
    assert self.helper.maneuver_type == "turn" and not self.helper.lever_turn
    # on, one-touch at 45 km/h: a lane change, no message
    self.setup_method()
    self.helper.blinkerLatchedTurn = 50 / 3.6
    self.lever_on(1, steps=2)
    self.update(lever=0, v_kph=45.0)
    assert self.helper.maneuver_type == "lane_change" and not self.helper.lever_turn
    # the lever released: the message goes with the turn
    self.setup_method()
    self.helper.blinkerLatchedTurn = 50 / 3.6
    self.gesture()
    self.lever_on(2, steps=3)
    assert self.helper.lever_turn
    self.update(left_blinker=False, lever=0, v_kph=45.0)
    assert not self.helper.lever_turn


class TestLaneChangeLeverWait:
  """LaneChangeLeverWait: a blocked one-touch request holds the lamp for 5 flashes from the press, then gives up."""
  update = TestDesireHelperStalkRequest.update

  def setup_method(self):
    TestDesireHelperStalkRequest.setup_method(self)
    self.helper.laneChangeLeverWait = True
    self.block(True)

  def block(self, blocked):
    side = self.helper.left                                 # BSD on the left: the FSM waits for torque
    side.bsd_hold_counter = 40 if blocked else 0
    side.lane_change_available = not blocked

  def press(self, lever=0):
    self.update(left_blinker=False)
    assert self.update(press=True, lever=lever) == LCS.preLaneChange

  def wait(self, seconds, lever=0):
    for _ in range(round(seconds / DT_MDL)):
      self.update(lever=lever)
    return self.helper.lane_change_state

  def test_blocked_request_holds_the_lamp_then_gives_up(self):
    self.press()
    assert self.helper.blinker_hold_direction == LCD.left
    assert self.wait(LEVER_REQUEST_WAIT_S - 0.2) == LCS.preLaneChange
    assert self.helper.blinker_hold_direction == LCD.left
    assert self.wait(0.3) == LCS.off                        # 5 flashes after the press: dropped
    assert self.helper.blinker_hold_direction == LCD.none
    self.block(False)
    assert self.wait(1.0) == LCS.off                        # lamp still flashing: no restart from it
    self.update(left_blinker=False)                         # lamp dark: the next input is a new request
    assert self.update() == LCS.preLaneChange

  def test_clearing_within_the_wait_starts_the_change(self):
    self.press()
    self.wait(2.0)
    self.block(False)
    assert self.update() == LCS.laneChangeStarting
    self.update()
    assert self.helper.blinker_hold_direction == LCD.none  # the change itself holds the lamp from here

  def test_a_new_press_restarts_the_count(self):
    self.press()
    self.wait(3.0)
    self.update(press=True)
    assert self.wait(LEVER_REQUEST_WAIT_S - 0.5) == LCS.preLaneChange
    assert self.wait(0.6) == LCS.off

  def test_latched_lever_keeps_waiting(self):
    self.press(lever=2)
    assert self.wait(LEVER_REQUEST_WAIT_S + 1.0, lever=2) == LCS.preLaneChange
    assert self.helper.blinker_hold_direction == LCD.none

  def test_lane_change_delay_extends_the_wait(self):
    self.helper.laneChangeDelay = 5.0                       # longer than the 5 flashes: must not give up first
    self.block(False)
    self.press()
    assert self.wait(LEVER_REQUEST_WAIT_S + 0.5) == LCS.preLaneChange
    assert self.wait(1.0) == LCS.laneChangeStarting

  def test_off_keeps_waiting_on_the_lamp(self):
    self.helper.laneChangeLeverWait = False
    self.press()
    assert self.wait(LEVER_REQUEST_WAIT_S + 1.0) == LCS.preLaneChange
    assert self.helper.blinker_hold_direction == LCD.none


class TestAtcPhysicalIndicator:
  setup_method = TestDesireHelperStalkRequest.setup_method
  update = TestDesireHelperStalkRequest.update
  start_and_cross = TestDesireHelperStalkRequest.start_and_cross

  @pytest.mark.parametrize("cue, torque, pressed", [
    ("fork right canceled", 574., True), ("fork right canceled", 0., False),
    ("", 574., True), ("fork right", 574., True),
  ])
  @pytest.mark.parametrize("finishing", [False, True])
  def test_driver_veto_stops_atc_change_and_signal_even_if_fork_cue_already_cleared(self, cue, torque, pressed, finishing):
    self.ssikssik_man.atcType = "fork right"
    self.update(left_blinker=False)
    assert self.update(left_blinker=False) == LCS.preLaneChange
    self.helper.right.lane_line_info_edge_detect = True
    assert self.update(left_blinker=False) == LCS.laneChangeStarting
    assert self.helper.auto_turn_signal == LCD.right
    if finishing:
      for _ in range(12):
        self.update(left_blinker=False, lane_change_prob=0.)
      assert self.helper.lane_change_state == LCS.laneChangeFinishing
    self.ssikssik_man.atcType = cue
    for _ in range(5):
      assert self.update(left_blinker=False, torque=torque, pressed=pressed) == LCS.off
      assert self.helper.desire == log.Desire.none
      assert self.helper.lane_change_direction == self.helper.auto_turn_signal == LCD.none
      assert not self.helper.atc_lane_change
      torque, pressed = 0., False

  def test_fork_cancellation_does_not_cancel_driver_change(self):
    self.start_and_cross()
    self.ssikssik_man.atcType = "fork left canceled"
    assert self.update() == LCS.laneChangeStarting

  def test_cue_loss_alone_is_not_a_driver_veto(self):
    self.ssikssik_man.atcType = "fork right"
    self.update(left_blinker=False)
    self.update(left_blinker=False)
    self.helper.right.lane_line_info_edge_detect = True
    assert self.update(left_blinker=False) == LCS.laneChangeStarting
    self.ssikssik_man.atcType = ""
    assert self.update(left_blinker=False, torque=20.) == LCS.laneChangeStarting
    assert self.update(left_blinker=False, torque=-500., pressed=True) == LCS.laneChangeStarting

  def test_turn_origin_persists_through_lamp_feedback_and_ends_with_desire(self):
    self.ssikssik_man.atcType = "turn left"
    self.helper.left.dist_to_edge_far = 8.0
    self.update(left_blinker=False, v_kph=10)
    self.update(left_blinker=False, v_kph=10)
    assert self.helper.desire == log.Desire.turnLeft
    assert self.helper.auto_turn_signal == LCD.left
    assert not self.helper.auto_turn_signal_lane_change
    self.update(left_blinker=True, v_kph=10)
    assert self.helper.auto_turn_signal == LCD.left
    self.helper.turn_disable_count = 20
    self.update(left_blinker=True, v_kph=10)
    assert self.helper.desire != log.Desire.turnLeft
    assert self.helper.auto_turn_signal == LCD.none

  def test_driver_lane_change_does_not_become_atc_indicator(self):
    self.start_and_cross()
    assert self.helper.auto_turn_signal == LCD.none

  def test_atc_waits_until_actual_start_and_holds_through_finishing(self):
    self.ssikssik_man.atcType = "atc right"
    # City ATC starts on its own only across a steady white dashed line that passes the stable admission
    self.fresh_lines = True
    self.atc_ready = True
    self.helper.right.lane_line_info_raw = 10
    self.helper.city_dashed_since['right'] = time.monotonic() - 1.0
    self.update(left_blinker=False)
    self.update(left_blinker=False)
    assert self.helper.lane_change_state == LCS.preLaneChange
    # The lamp stays off through preparation; the stable admission then starts the change itself.
    for _ in range(20):
      if self.helper.lane_change_state == LCS.laneChangeStarting:
        break
      assert self.helper.auto_turn_signal == LCD.none
      self.update(left_blinker=False)
    assert self.helper.lane_change_state == LCS.laneChangeStarting
    assert self.helper.auto_turn_signal == LCD.right
    assert self.helper.auto_turn_signal_lane_change
    for _ in range(12):
      self.update(left_blinker=False,lane_change_prob=0.)
    assert self.helper.lane_change_state == LCS.laneChangeFinishing
    assert self.helper.auto_turn_signal == LCD.right
    for _ in range(24):
      self.update(left_blinker=False,lane_change_prob=0.)
    assert self.helper.auto_turn_signal == LCD.none


def test_kick_lamp_isolated_but_real_same_side_press_starts_without_twelve_second_wait():
  harness = TestDesireHelperStalkRequest()
  harness.setup_method()
  h = harness.helper
  h.kick_supported = True
  harness.update(left_blinker=False, driver_valid=True)
  h.boundary_indicator.own(time.monotonic(), 1)
  for _ in range(10):
    assert harness.update(driver_valid=True) == LCS.off
  assert harness.update(press=True, lever=1, driver_valid=True, driver_direction=1) == LCS.preLaneChange
  assert harness.update(driver_valid=True) == LCS.laneChangeStarting
  assert h.boundary_indicator.blocked == 1
  assert time.monotonic() < h.boundary_indicator.isolate_until


def test_kick_short_press_uses_verified_counter_and_preserves_lane_admission():
  harness = TestDesireHelperStalkRequest()
  harness.setup_method()
  h = harness.helper
  h.kick_supported = True
  harness.update(left_blinker=False, driver_valid=True)
  h.boundary_indicator.own(time.monotonic(), 1)
  harness.update(driver_valid=True)
  h.left.lane_change_available = False
  assert harness.update(press=True, driver_valid=True) == LCS.preLaneChange
  for _ in range(10):
    assert harness.update(driver_valid=True) == LCS.preLaneChange
  h.left.lane_change_available = True
  assert harness.update(driver_valid=True) == LCS.laneChangeStarting


def test_unverified_stalk_and_external_adapter_echo_remain_isolated():
  for kick_supported, driver_valid, fresh in ((True, False, True), (False, True, True), (True, True, False)):
    harness = TestDesireHelperStalkRequest()
    harness.setup_method()
    h = harness.helper
    h.kick_supported = kick_supported
    harness.update(left_blinker=False, driver_valid=driver_valid)
    h.boundary_indicator.own(time.monotonic(), 1)
    for _ in range(10):
      assert harness.update(press=True, lever=1, driver_valid=driver_valid, driver_direction=1, indicator_fresh=fresh) == LCS.off


def test_driver_can_request_next_lane_during_kick_isolation():
  harness = TestDesireHelperStalkRequest()
  harness.setup_method()
  harness.start_and_cross()
  h = harness.helper
  h.kick_supported = True
  h.boundary_indicator.own(time.monotonic(), 1)
  harness.update(driver_valid=True, driver_direction=1)
  for _ in range(20):
    if harness.update(lane_change_prob=0., driver_valid=True) == LCS.laneChangeFinishing:
      break
  assert h.lane_change_state == LCS.laneChangeFinishing
  for _ in range(int(STALK_QUEUE_GUARD_S / DT_MDL) + 2):
    harness.update(lane_change_prob=0., driver_valid=True)
  harness.update(lane_change_prob=0., press=True, driver_valid=True, driver_direction=1)
  assert h.queued_lane_change == 1


class TestKickModelOwnership:
  """CanfdBlinkerKickModelMode (not 1): a lane change the driver's lamp did not start owns its lamp side on the Starting frame
  (indicatorIsolationMask), so carcontroller.kick_pulse may light it without the lamp reading back as driver input."""
  def setup_method(self):
    TestDesireHelperStalkRequest.setup_method(self)
    self.cc = self.md = None
    self.seen = []  # (cc frame, laneChangeState the carcontroller saw)

  def step(self, cmd=None, left=False, right=False, prob=0.5, lateral=True):
    car = SimpleNamespace(canValid=True, leftBlinker=left, rightBlinker=right, vEgo=25., aEgo=0., trailerConnected=False, leftBlindspot=False, rightBlindspot=False,
                          steeringTorque=0., steeringPressed=False, blinkerLever=0, naviTunnel=False, naviRoundabout=False)
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: cmd if allowed else None)
    self.helper.update(car, SimpleNamespace(), lateral, prob, self.ssikssik_man, SimpleNamespace())
    return self.helper.lane_change_state

  def test_remote_start_owns_its_side(self):
    for cmd, bit in (('laneLeft', 1), ('laneRight', 2)):
      self.setup_method()
      self.helper.kick_model = True
      assert self.step(cmd) == LCS.preLaneChange and self.helper.boundary_indicator.blocked == 0
      assert self.step() == LCS.laneChangeStarting and self.helper.boundary_indicator.blocked == bit

  def test_driver_lamp_start_does_not_own(self):
    self.helper.kick_model = True
    self.step()
    assert self.step(left=True) == LCS.preLaneChange
    assert self.step(left=True) == LCS.laneChangeStarting and self.helper.boundary_indicator.blocked == 0

  def test_lamp_already_on_owns_nothing(self):
    # kick_pulse never kicks over a lit lamp: owning it would only block the same-side lever for nothing
    for lamp, refreshed in ((True, False), (False, True)):
      self.setup_method()
      self.helper.kick_model = True
      bi = self.helper.boundary_indicator
      bi.own(time.monotonic() - 5., 1)  # an earlier change still owns a lit left lamp: not driver input
      until = bi.isolate_until
      assert self.step('laneLeft', left=lamp) == LCS.preLaneChange
      assert self.step(left=lamp) == LCS.laneChangeStarting and (bi.isolate_until > until) == refreshed

  def test_key_off_owns_nothing(self):
    self.step('laneLeft')
    assert self.step() == LCS.laneChangeStarting and self.helper.boundary_indicator.blocked == 0

  def test_needs_kick_and_a_mode_other_than_off(self):
    # CanfdBlinkerKickModelMode: 0 hold, 1 off, 2/3/4 counted flashes
    for kick, mode, want in ((False, 0, False), (False, 2, False), (True, 1, False), (True, 0, True), (True, 2, True), (True, 4, True)):
      self.helper.params = SimpleNamespace(get_bool=lambda key, kick=kick: kick and key == 'CanfdBlinkerKick',
                                           get_int=lambda key, mode=mode: mode if key == 'CanfdBlinkerKickModelMode' else 0,
                                           get_float=lambda key: 0.)
      self.helper.frame = 100
      DesireHelper._update_params_periodic(self.helper)
      assert self.helper.kick_model == want

  def run(self, frames, lamp=lambda j: False, dh=lambda k: {}, cc_model=lambda j: True):
    """DesireHelper at 20 Hz feeding its modelV2 meta (seen by the next 100 Hz frame) into CarController.kick_pulse.
    Every kick must carry its side's ownership bit in that same modelV2. -> [(cc frame, side)]"""
    from opendbc.car import structs
    from opendbc.car.hyundai.carcontroller import CarController, BLINKER_PULSE_FRAMES
    from opendbc.car.hyundai.lane_crossing import LaneCrossing
    cc = self.cc = self.cc or SimpleNamespace(
      blinker_control=True, blinker_kick_model=True, lane_crossing=LaneCrossing(), blinker_side=0, blinker_pulse_end=0,
      frame=0, yellow_until=[0, 0], lane_change_prev='off', model_pulse=False, blinker_pulse_start=0, model_hold={}, model_flashes=0, remote_blinker=0, remote_pulse=False, cgw_kick=False, params=SimpleNamespace(STEER_THRESHOLD=250))
    md, kicks, start = self.md, [], cc.frame
    for j in range(start, start + frames):
      new = None
      if j % 5 == 0:
        opts = dh(j // 5)
        self.helper.kick_model = opts.pop('kick_model', self.helper.kick_model)
        self.step(left=lamp(j), **opts)
        new = log.ModelDataV2.new_message()
        new.meta.laneChangeState = self.helper.lane_change_state
        new.meta.laneChangeDirection = self.helper.lane_change_direction
        new.meta.indicatorIsolationMask = self.helper.boundary_indicator.blocked
        new = new.as_reader()
      cc.blinker_kick_model = cc_model(j)
      before = cc.blinker_pulse_end
      self.seen.append((j, md and md.meta.laneChangeState))
      CarController.kick_pulse(cc, SimpleNamespace(modelV2=md, out=SimpleNamespace(
        gearShifter=structs.CarState.GearShifter.drive, leftBlinker=lamp(j), rightBlinker=False, steeringTorque=0.,
        naviTunnel=False, naviRoundabout=False, leftLaneLine=10, rightLaneLine=10, cruiseCancelState=False)))
      if cc.blinker_pulse_end != before and cc.blinker_pulse_end == j + BLINKER_PULSE_FRAMES:
        assert md.meta.indicatorIsolationMask & (cc.blinker_side - 2), (j, cc.blinker_side)
        kicks.append((j, cc.blinker_side))
      md = new or md
      cc.frame += 1
    self.md = md
    return kicks

  def test_combined_kick_implies_ownership(self):
    # 1) the driver's one-touch lamp ends within +-100 ms of the Starting edge: never owned, never kicked
    self.helper.kick_model = True
    self.run(100, lambda j: j >= 10)
    edge = next(j for j, state in self.seen if state == 'laneChangeStarting')  # first CC frame that sees it
    for offset in range(-10, 11):
      self.setup_method()
      self.helper.kick_model = True
      assert self.run(300, lambda j, off=edge + offset: 10 <= j < off) == [], offset
      assert self.helper.boundary_indicator.blocked == 0

    # 2) the key just turned on: carcontroller has it, DesireHelper reads it mid-change -> no kick for this change;
    #    the next remote change is owned and kicked once; carcontroller turning it on after an edge does not kick late
    self.setup_method()
    remote = lambda k, cmd: {'cmd': cmd} if k == 2 else {'prob': 0.} if k > 10 else {}
    assert self.run(60, dh=lambda k: dict(remote(k, 'laneLeft'), **({'kick_model': True} if k == 6 else {}))) == []
    assert self.run(200, dh=lambda k: {'prob': 0.}) == [] and self.helper.lane_change_state == LCS.off
    kicks = self.run(300, dh=lambda k: remote(k - 52, 'laneRight'))
    assert [side for _, side in kicks] == [4] and self.helper.boundary_indicator.blocked == 2
    self.setup_method()
    self.helper.kick_model = True
    assert self.run(300, dh=lambda k: remote(k, 'laneLeft'), cc_model=lambda j: j >= 30) == []

    # 3) a remote change cancelled (disengaged) right after its kick, then the lamp rising: the kick stops with the
    #    change and the lamp is the owned side, so no new change starts from it
    self.setup_method()
    self.helper.kick_model = True
    kicks = self.run(40, dh=lambda k: {'cmd': 'laneLeft'} if k == 2 else {})
    assert [side for _, side in kicks] == [3] and self.helper.lane_change_state == LCS.laneChangeStarting
    assert self.run(10, dh=lambda k: {'lateral': False}) == [] and self.helper.lane_change_state == LCS.off
    assert self.cc.blinker_pulse_end <= self.cc.frame  # cut
    assert self.run(200, lamp=lambda j: True) == [] and self.helper.lane_change_state == LCS.off


class TestKickTbtTurnStandstillHold:
  setup_method = TestDesireHelperStalkRequest.setup_method

  def _step(self, *, atc_type="turn left", x_turn_info=1, x_dist=25.0, v_kph=0.0, standstill=True,
            lateral_active=True, lat_enabled=True, left_blinker=False, right_blinker=False,
            blinker_lever=0, cruise_cancel=False, gear="drive",
            steer_deg=0.0, steer_pressed=False, steer_torque=0.0, hold_allowed=False, can_valid=True, fault=False):
    self.ssikssik_man.atcType = atc_type
    self.ssikssik_man.xTurnInfo = x_turn_info
    self.ssikssik_man.xDistToTurn = x_dist
    cs = SimpleNamespace(
      vEgo=v_kph / 3.6, aEgo=0.0, standstill=standstill, latEnabled=lat_enabled,
      steerFaultTemporary=fault, steerFaultPermanent=False, gearShifter=gear,
      cruiseCancelState=cruise_cancel, blinkerLever=blinker_lever,
      leftBlinker=left_blinker, rightBlinker=right_blinker, blinkerLamp=0,
      leftBlinkerStalkCount=0, rightBlinkerStalkCount=0,
      steeringPressed=steer_pressed, steeringTorque=steer_torque, steeringAngleDeg=steer_deg,
      leftBlindspot=False, rightBlindspot=False, leftBlindspotOem=False, rightBlindspotOem=False,
      leftLaneLine=10, rightLaneLine=10, laneLineInfoMonoTime=0,
      trailerConnected=False, canValid=can_valid, naviTunnel=False, naviRoundabout=False,
      tbtRearInputsAvailable=False, tbtLeftRearBlocked=False, tbtRightRearBlocked=False,
      vehicleNaviControlledAccessRoad=False, vehicleNaviCurrentLane=0, vehicleNaviLaneCount=0,
    )
    md = SimpleNamespace(
      meta=SimpleNamespace(desireState=[0.0] * 8),
      orientationRate=SimpleNamespace(z=[0.0] * 33),
      laneLines=[SimpleNamespace(y=[-5.4, -1.8, 1.8, 5.4][i:i + 1] * 33) for i in range(4)],
      laneLineProbs=[0.9, 0.9, 0.9, 0.9],
      roadEdges=[SimpleNamespace(y=[-5.4] * 33), SimpleNamespace(y=[5.4] * 33)],
    )
    self.helper.update(cs, md, lateral_active, 0.0, self.ssikssik_man, SimpleNamespace(), turn_hold_allowed=hold_allowed)

  @pytest.mark.parametrize('phase,direction,distance', [('turn', 1, 39), ('turn', 2, 39), ('atc', 1, 58), ('atc', 2, 84)])
  def test_kick_keeps_owned_turn_across_stop_and_restart(self, phase, direction, distance):
    self.helper.kick_model = True
    cue = {'atc_type': phase + (' left' if direction == 1 else ' right'), 'x_turn_info': direction, 'x_dist': distance}
    self._step(**cue, standstill=False, v_kph=3.6)
    # Wheel standstill changes separately from latActive. The filtered speed
    # can pass 0.3 m/s one model frame before the controls message catches up.
    for v_ms, stopped, frames in [(.288, False, 21), (.10, True, 40), (.145, False, 5), (.408, False, 1)]:
      for i in range(frames):
        self._step(**cue, v_kph=v_ms*3.6, standstill=stopped, lateral_active=False, hold_allowed=not stopped,
                   left_blinker=direction == 1 and i < 10, right_blinker=direction == 2 and i < 10)
        assert self.helper.auto_turn_signal == direction
        assert self.helper.boundary_indicator.blocked & direction
        assert not self.helper.auto_turn_signal_lane_change and not self.helper.driver_blinker_state
        assert self.helper.desire == log.Desire.none and self.helper.lane_change_state == LCS.off
    self._step(**cue, standstill=False, v_kph=3.6)
    assert self.helper.auto_turn_signal == direction

  @pytest.mark.parametrize('override', [
    {'hold_allowed': False}, {'lat_enabled': False}, {'can_valid': False}, {'fault': True},
    {'v_kph': 2.}, {'v_kph': -.5}, {'gear': 'reverse'}, {'cruise_cancel': True}, {'blinker_lever': 1},
    {'left_blinker': True, 'right_blinker': True}, {'atc_type': 'none'}, {'atc_type': 'turn right', 'x_turn_info': 2}, {'x_turn_info': 2},
  ])
  def test_kick_rolling_hold_never_starts_or_redirects_and_releases_on_veto(self, override):
    self.helper.kick_model = True
    rolling = {'standstill': False, 'v_kph': .75, 'lateral_active': False, 'hold_allowed': True}
    self._step(**rolling)
    assert self.helper.auto_turn_signal == LCD.none
    self._step()
    assert self.helper.auto_turn_signal == LCD.left
    self._step(**(rolling | override))
    assert self.helper.auto_turn_signal == LCD.none
    assert not self.helper.tbt_turn_blinker_side

  def test_holds_blinker_through_red_light_standstill_and_brake_hold(self):
    self.helper.kick_model = True
    # 1) Stopped at red light right before left turn with lateral active
    self._step(atc_type="turn left", x_turn_info=1, x_dist=15.0, v_kph=0.0, standstill=True, lateral_active=True)
    assert self.helper.auto_turn_signal == LCD.left
    assert not self.helper.auto_turn_signal_lane_change
    assert self.helper.boundary_indicator.blocked & 1

    # 2) Our own kicked lamp lights up and driver presses brake (lateral_active=False while latEnabled=True): still held
    self._step(atc_type="turn left", x_turn_info=1, x_dist=15.0, v_kph=0.0, standstill=True,
               lateral_active=False, lat_enabled=True, left_blinker=True)
    assert self.helper.auto_turn_signal == LCD.left
    assert not self.helper.auto_turn_signal_lane_change
    assert self.helper.boundary_indicator.blocked & 1
    assert self.helper.driver_blinker_state == 0  # isolated: never misread as driver input

    # 3) Stopped further back in a red-light queue (80 m, atcType="atc right", xTurnInfo=2)
    self.helper.boundary_indicator.blocked = 0
    self._step(atc_type="atc right", x_turn_info=2, x_dist=80.0, v_kph=0.0, standstill=True,
               lateral_active=False, lat_enabled=True)
    assert self.helper.auto_turn_signal == LCD.right
    assert self.helper.boundary_indicator.blocked & 2

    # 4) Hazard lights or opposite manual blinker immediately releases hold
    self._step(atc_type="atc right", x_turn_info=2, x_dist=80.0, v_kph=0.0, standstill=True,
               lateral_active=True, left_blinker=True, right_blinker=True)
    assert self.helper.auto_turn_signal == LCD.none

  def test_never_hijacks_driver_lamp_or_runs_when_disengaged(self):
    self.helper.kick_model = True
    # Driver manually lit left blinker first (no isolation mask): do not own it
    self._step(atc_type="turn left", x_turn_info=1, x_dist=20.0, v_kph=0.0, standstill=True, left_blinker=True)
    assert self.helper.boundary_indicator.blocked == 0

    # Completely disengaged (lateral_active=False and latEnabled=False): stays off
    self._step(atc_type="turn left", x_turn_info=1, x_dist=20.0, v_kph=0.0, standstill=True,
               lateral_active=False, lat_enabled=False, left_blinker=False)
    assert self.helper.auto_turn_signal == LCD.none

  def test_holds_blinker_through_entire_turn_even_after_turn_disable_count(self):
    # Reproduces 000003f7--2 (+14.7s..+24.4s): turn_disable_count fires at >80 deg mid-turn,
    # blinker must stay on through 122 deg apex until wheel straightens, then stay off during residual -30 m hold.
    self.helper.kick_model = True
    # Approach & enter left turn
    self._step(atc_type="turn left", x_turn_info=1, x_dist=40.0, v_kph=40.0, standstill=False, steer_deg=-3.0)
    assert self.helper.auto_turn_signal == LCD.left and not self.helper.tbt_turn_blinker_entered
    self._step(atc_type="turn left", x_turn_info=1, x_dist=9.0, v_kph=30.0, standstill=False,
               left_blinker=True, steer_deg=55.0)
    assert self.helper.auto_turn_signal == LCD.left and self.helper.tbt_turn_blinker_entered

    # Mid-turn apex: turn_disable_count=200 (10 s) clears model turn desire, blinker stays continuously lit
    self.helper.turn_disable_count = 200
    for ang, dist in ((96.0, 1.0), (121.8, 0.0), (85.0, -12.0), (35.0, -22.0)):
      self._step(atc_type="turn left", x_turn_info=1, x_dist=dist, v_kph=25.0, standstill=False,
                 left_blinker=True, steer_deg=ang)
      assert self.helper.auto_turn_signal == LCD.left
      assert self.helper.boundary_indicator.blocked & 1

    # Wheel unwinds (<= 30 deg for 0.15 s / <= 20 deg): blinker request ends early for BCM tail
    self._step(atc_type="turn left", x_turn_info=1, x_dist=-26.0, v_kph=25.0, standstill=False,
               left_blinker=True, steer_deg=18.0)
    assert self.helper.auto_turn_signal == LCD.none

    # Residual "turn left" hold (-30 m .. -34 m): must NOT re-light
    for dist in (-30.0, -34.0):
      self._step(atc_type="turn left", x_turn_info=1, x_dist=dist, v_kph=27.0, standstill=False,
                 left_blinker=False, steer_deg=-2.0)
      assert self.helper.auto_turn_signal == LCD.none

    # Next maneuver clears suppression and re-arms cleanly
    self._step(atc_type="turn right prepare", x_turn_info=2, x_dist=300.0, v_kph=35.0, standstill=False, steer_deg=0.0)
    self._step(atc_type="turn left", x_turn_info=1, x_dist=40.0, v_kph=35.0, standstill=False, steer_deg=0.0)
    assert self.helper.auto_turn_signal == LCD.left

  def test_holds_through_early_atc_transition_until_steer_straightens_or_timeout(self):
    self.helper.kick_model = True
    # Enter right turn (negative steeringAngleDeg = right)
    self._step(atc_type="turn right", x_turn_info=2, x_dist=15.0, v_kph=25.0, standstill=False, steer_deg=-50.0)
    assert self.helper.auto_turn_signal == LCD.right and self.helper.tbt_turn_blinker_entered

    # ATC switches to "straight" right at apex while car is still at -90 deg -> keep blinking until unwinding
    for ang in (-90.0, -60.0, -35.0):
      self._step(atc_type="straight", x_turn_info=5, x_dist=200.0, v_kph=22.0, standstill=False,
                 right_blinker=True, steer_deg=ang)
      assert self.helper.auto_turn_signal == LCD.right
      assert self.helper.boundary_indicator.blocked & 2

    # Unwinding below 30 deg for 0.15 s (3 frames at 20 Hz) finishes cleanly
    self._step(atc_type="straight", x_turn_info=5, x_dist=200.0, v_kph=24.0, standstill=False,
               right_blinker=True, steer_deg=-28.0)
    assert self.helper.auto_turn_signal == LCD.right
    self._step(atc_type="straight", x_turn_info=5, x_dist=200.0, v_kph=24.0, standstill=False,
               right_blinker=True, steer_deg=-26.0)
    assert self.helper.auto_turn_signal == LCD.right
    self._step(atc_type="straight", x_turn_info=5, x_dist=200.0, v_kph=24.0, standstill=False,
               right_blinker=True, steer_deg=-24.0)
    assert self.helper.auto_turn_signal == LCD.none

    # Safety ceiling: if ATC cleared and wheel somehow stays curved, cuts after 5 s
    self._step(atc_type="turn right", x_turn_info=2, x_dist=10.0, v_kph=25.0, standstill=False, steer_deg=-55.0)
    assert self.helper.auto_turn_signal == LCD.right
    for _ in range(int(4.5 / DT_MDL)):
      self._step(atc_type="straight", x_turn_info=5, x_dist=200.0, v_kph=25.0, standstill=False,
                 right_blinker=True, steer_deg=-35.0)
    assert self.helper.auto_turn_signal == LCD.right
    for _ in range(int(1.0 / DT_MDL)):
      self._step(atc_type="straight", x_turn_info=5, x_dist=200.0, v_kph=25.0, standstill=False,
                 right_blinker=True, steer_deg=-35.0)
    assert self.helper.auto_turn_signal == LCD.none

  def test_approach_curve_queue_rollthrough_and_safety_aborts(self):
    self.helper.kick_model = True
    # 1) Standstill queue at 80 m keeps blinker continuously when rolling at 18 km/h toward 43 m turn zone
    self._step(atc_type="atc left", x_turn_info=1, x_dist=80.0, v_kph=0.0, standstill=True, steer_deg=0.0)
    assert self.helper.auto_turn_signal == LCD.left
    self._step(atc_type="atc left", x_turn_info=1, x_dist=60.0, v_kph=18.0, standstill=False,
               left_blinker=True, steer_deg=0.0)
    assert self.helper.auto_turn_signal == LCD.left

    # 2) Moderate 48 deg approach-road curve at 40 m before the intersection does NOT prematurely mark turn finished
    self._step(atc_type="turn left", x_turn_info=1, x_dist=40.0, v_kph=30.0, standstill=False,
               left_blinker=True, steer_deg=48.0)
    assert not self.helper.tbt_turn_blinker_entered
    self._step(atc_type="turn left", x_turn_info=1, x_dist=28.0, v_kph=28.0, standstill=False,
               left_blinker=True, steer_deg=2.0)
    assert self.helper.auto_turn_signal == LCD.left

    # 3) Gentle 50 deg turn (turn_disable_count stays 0, desire still turnLeft) still turns off once straight
    self._step(atc_type="turn left", x_turn_info=1, x_dist=10.0, v_kph=25.0, standstill=False,
               left_blinker=True, steer_deg=50.0)
    assert self.helper.tbt_turn_blinker_entered
    self._step(atc_type="turn left", x_turn_info=1, x_dist=-10.0, v_kph=25.0, standstill=False,
               left_blinker=True, steer_deg=2.0)
    assert self.helper.auto_turn_signal == LCD.none

    # 4) Back-to-back consecutive same-side turn (xDist jumps -10 m -> +40 m) re-arms cleanly
    self._step(atc_type="turn left", x_turn_info=1, x_dist=40.0, v_kph=25.0, standstill=False,
               left_blinker=False, steer_deg=0.0)
    assert self.helper.auto_turn_signal == LCD.left

    # 5) Driver opposite-steer abort mid-turn cancels immediately and does not re-light on same cue
    self._step(atc_type="turn left", x_turn_info=1, x_dist=8.0, v_kph=25.0, standstill=False,
               left_blinker=True, steer_deg=55.0)
    assert self.helper.tbt_turn_blinker_entered
    self._step(atc_type="turn left", x_turn_info=1, x_dist=2.0, v_kph=25.0, standstill=False,
               left_blinker=True, steer_deg=-15.0, steer_pressed=True, steer_torque=-200.0)
    assert self.helper.auto_turn_signal == LCD.none
    self._step(atc_type="turn left", x_turn_info=1, x_dist=0.0, v_kph=25.0, standstill=False,
               left_blinker=False, steer_deg=-5.0)
    assert self.helper.auto_turn_signal == LCD.none

    # 6) Driver lever touch yields for the rest of that TBT cue
    self._step(atc_type="turn right", x_turn_info=2, x_dist=35.0, v_kph=25.0, standstill=False, steer_deg=0.0)
    assert self.helper.auto_turn_signal == LCD.right
    self._step(atc_type="turn right", x_turn_info=2, x_dist=30.0, v_kph=25.0, standstill=False,
               right_blinker=True, blinker_lever=1, steer_deg=0.0)
    assert self.helper.auto_turn_signal == LCD.none
    self._step(atc_type="turn right", x_turn_info=2, x_dist=25.0, v_kph=25.0, standstill=False,
               right_blinker=False, blinker_lever=0, steer_deg=0.0)
    assert self.helper.auto_turn_signal == LCD.none
