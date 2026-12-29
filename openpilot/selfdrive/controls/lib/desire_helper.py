from collections import deque
from dataclasses import dataclass
from datetime import datetime
import math
import time

from opendbc.car.drive_profiles import drive_profile
from opendbc.car.rear_opening import SignedRearGap
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.params import Params
from openpilot.common.tbt_signal import lane_request, bluetooth_lane_direction, navigation_allowed
from openpilot.selfdrive.ssikssik.ssikssik_man_input import curve_speed_kph
from openpilot.selfdrive.ssikssik.bluetooth.model import CommandReader, RUNTIME, read_json
from openpilot.selfdrive.ssikssik.bluetooth.physical import HOLD_PATH
from openpilot.selfdrive.ssikssik.lane_type import marking as lane_marking
from openpilot.selfdrive.controls.lib.desire_lib.boundary_indicator import BoundaryIndicator
from openpilot.selfdrive.controls.lib.desire_lib.boundary_lane import MANUAL_INDICATOR_MIN_SPEED
from openpilot.selfdrive.controls.lib.desire_lib.indicator_observer import ModelIndicator
from openpilot.selfdrive.controls.lib.desire_lib.auto_signal_echo import AutoSignalEcho
from openpilot.selfdrive.controls.lib.desire_lib.assistant_lane import AssistantLane
from openpilot.selfdrive.controls.lib.desire_lib.fork_cancel import AtcCrossing, ForkCancel
from openpilot.selfdrive.controls.lib.desire_lib.ev4_ramp import PreparedRamp, right_ramp_opening, same_stock_fork
from openpilot.selfdrive.controls.lib.desire_lib.ev4_overtake import EV4OvertakeTraffic, ReturnGate, adjacent_tracks, radar_fault, vision_matches_current_lead
from openpilot.selfdrive.controls.lib.desire_lib.tesla_turn import TeslaTurnJourney

from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, TurnDirection,
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX,
  BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
  DESIRES, TURN_DESIRES
)
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SIDE_REAR_FAR_MIN_DIST, SideState
from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import (
  ATC_PRE_LANE_MAX_DIST_M, freeway_prep_distance, is_solid_lane_line,
  HybridLaneEstimator, LanePositionEstimate, atc_lane_change_unneeded, atc_prep_plan, ev4_late_atc_move, stock_fork_matches,
)
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane import (
  KST,
  external_sdi_bus_lane_active,
  extract_gps_position,
  gyeongbu_bus_lane_operating,
  gyeongbu_bus_lane_zone,
)
from openpilot.selfdrive.controls.lib.desire_lib.atc_gap import FRONT_GAP_MIN_M, FRONT_PREDICT_SEC, target_front_clear, target_front_clearance
from openpilot.selfdrive.controls.lib.desire_lib.city_lane_signal import CityLaneSignal, city_signal_direction
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
from openpilot.selfdrive.controls.lib.desire_lib.lever import (
  LEVER_LATCHED, LEVER_REQUEST_WAIT_S, LaneCrossing, LeverForcedTurn, LeverRequestWait, lever_maneuver,
)

# CcncLaneTypeDetection (HDA1 CCNC, user 11-18): a yellow the display recogniser confirmed this recently counts as the
# camera's yellow for LaneLineCheck 0. 5 s = the cluster's driving hold (ccnc_lane_marking.HOLD_S), but not the
# cluster's unlimited hold while a blinker is on: that restores a yellow seen any time before and would block the change.
RECOGNISED_YELLOW_HOLD_NS = 5_000_000_000

# Without a model-detected crossing, a lever press this early in laneChangeFinishing is still the driver
# re-lighting the lamp of the change that just crossed, not a request for the next one.
STALK_QUEUE_GUARD_S = 0.3
# Two one-touch presses on the same side this close together ask for two lane changes in a row. A slower second press
# stays the existing "re-light this change's lamp" (ignored before the crossing).
DOUBLE_TAP_S = 0.3
# An accepted App action may wait for interlocks, but must not start unexpectedly much later.
AUTO_APP_WAIT_S = 10.0
ATC_DASHED_CONFIRM_S = 0.2
ATC_SOLID_HOLD_S = 1.0  # EV4 default hold outside a confirmed exit
ATC_OEM_BSD_CLEAR_S = 0.3
BLINKER_DIRECTIONS = {BLINKER_LEFT: LaneChangeDirection.left, BLINKER_RIGHT: LaneChangeDirection.right}


EARLIER_EXIT_ROUTE_WINDOW_M = 250.0  # route exit stub may sit this far from the TBT point (logs: -109..+14 m)
EARLIER_EXIT_MIN_GAP_M = 100.0
EARLIER_EXIT_MARGIN_M = 30.0
EARLIER_EXIT_TAPER_SEARCH_M = 450.0

CITY_PRE_LANE_MIN_DIST_M = 40.0
CITY_PRE_LANE_MAX_DIST_M = 500.0
CITY_LANE_BOUNDARY_FRAMES = 4
ATC_LANE_CHANGE_TYPES = ("fork left", "fork right", "atc left", "atc right")
CITY_ATC_DASHED_LINES = (10, 15)
CITY_ATC_DASHED_HOLD_S = 0.3
ATC_PRE_LANE_EXIT_MARGIN_M = 100.0
ATC_PRE_LANE_RETRY_S = 3.0
ATC_PRE_LANE_CANCEL_RETRY_S = 10.0
MERGE_LEFT_APPROACH_MAX_DIST_M = 600.0
MERGE_LEFT_DRIVER_GUARD_DIST_M = 120.0
MERGE_LEFT_PASS_DIST_M = 1.0
MERGE_LEFT_DROP_PASS_DIST_M = 15.0
MERGE_LEFT_APPROACH_LOST_S = 3.0
MERGE_LEFT_WAIT_MAX_S = 20.0
MERGE_LEFT_CLEAR_CONFIRM_S = 0.3
MERGE_LEFT_COOLDOWN_S = 20.0
MERGE_LEFT_TOLLGATE_BLOCK_DIST_M = 600.0
MERGE_LEFT_EARLY_ARM_S = 3.5
MERGE_LEFT_EARLY_MIN_DIST_M = 30.0
MERGE_LEFT_EARLY_MAX_DIST_M = 110.0
MERGE_LEFT_EARLY_CONFIRM_S = 0.8
AUTO_OVERTAKE_RETURN_MIN_WAIT_S = 5.0
AUTO_OVERTAKE_RETURN_CLEAR_S = 3.0
AUTO_OVERTAKE_RETURN_MIN_LANE_PROB = 0.5
AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M = 25.0
AUTO_OVERTAKE_RETURN_FRONT_GAP_TIME_S = 1.2
AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S = 3.0
AUTO_OVERTAKE_RETURN_FRONT_TTC_S = 5.0
TBT_TURN_BLINKER_ENTER_DEG = 45.0
TBT_TURN_BLINKER_ENTER_FAR_DEG = 60.0
TBT_TURN_BLINKER_ENTER_DISABLE_DEG = 35.0
TBT_TURN_BLINKER_ENTER_DIST_M = 25.0
TBT_TURN_BLINKER_DONE_DEG = 30.0
TBT_TURN_BLINKER_DONE_FAST_DEG = 20.0
TBT_TURN_BLINKER_DONE_HOLD_S = 0.15
TBT_TURN_BLINKER_POST_ATC_MAX_S = 5.0
TBT_TURN_BLINKER_NEW_CUE_DIST_M = 15.0
TBT_TURN_BLINKER_NEW_CUE_JUMP_M = 20.0
TBT_TURN_BLINKER_ROLL_MAX_MPS = 0.5  # allow for message skew around the 0.3 m/s steering cutoff
AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M = 65.0
AUTO_OVERTAKE_RETURN_REAR_BLOCK_M = 15.0
AUTO_OVERTAKE_RETURN_REAR_CLOSING_M = 25.0
AUTO_OVERTAKE_RETURN_CORNER_FRONT_M = 15.0
AUTO_OVERTAKE_RETURN_CORNER_REAR_M = 20.0
AUTO_OVERTAKE_RETURN_MAX_DPATH_M = 5.2

# Pre-emptive fast-approach auto overtake (overtake before slowing down behind a much slower radar lead).
AUTO_OVERTAKE_FAST_CONFIRM_S = 0.8
AUTO_OVERTAKE_LEFT_CLEAR_S = 0.3
AUTO_OVERTAKE_REAR_SAMPLE_S = 0.5
AUTO_OVERTAKE_REAR_SAMPLE_MIN_S = 0.3
AUTO_OVERTAKE_REAR_MIN_CLOSURE_M = 0.4
AUTO_OVERTAKE_REAR_PROJECT_S = 2.5
AUTO_OVERTAKE_REAR_PROJECT_GAP_M = 22.0
AUTO_OVERTAKE_FAST_MIN_DIST_M = 25.0
AUTO_OVERTAKE_FAST_MAX_DIST_M = 130.0
AUTO_OVERTAKE_FAST_MIN_LEAD_SPEED_KPH = 30.0
AUTO_OVERTAKE_FAST_MIN_LEAD_ACCEL_MPS2 = -1.5
AUTO_OVERTAKE_BLUE_LANE_HOLD_S = 10.0
EV4_PASS_HEADWAY_S = 2.5
EV4_PASS_LOOKAHEAD_S = 8.0
EV4_PASS_LEFT_GAP_S = 1.7
EV4_PASS_SPEED_TOLERANCE_MS = 0.5
EV4_RETURN_HEADWAY_S = 2.75
EV4_RETURN_OPENING_HEADWAY_S = 2.0
EV4_RETURN_OPENING_MS = 2.0
EV4_RETURN_LOOKAHEAD_S = 10.0
EV4_MIN_CANCEL_HOLD_S = 10.0
EV4_LANE_VETO_HOLD_S = 2.0  # Match the side BSD hold while the cancelled lamp may still flash.
KEEP_RIGHT_MIN_SPEED_KPH = 60.0
KEEP_RIGHT_CLEAR_S = 3.0
KEEP_RIGHT_LEFT_MAX_PROB = 0.3
KEEP_RIGHT_LEFT_MAX_EDGE_M = 3.2
KEEP_RIGHT_COOLDOWN_S = 30.0
KEEP_RIGHT_CANCEL_COOLDOWN_S = 60.0


@dataclass
class ShortExitDashes:
  """Evidence from one uninterrupted right exit opening, never a request to change lanes."""
  opening: int
  distance: float
  first: float
  stamp: float
  samples: int = 1

  def observe(self, opening, distance, stamp):
    if opening != self.opening or distance > self.distance + 15 or not 0 <= stamp - self.stamp <= .15:
      return False
    self.distance = min(self.distance, distance)
    if stamp > self.stamp:
      self.samples += 1
      self.stamp = stamp
    return True

  def ready(self):
    return self.samples >= 5 and self.stamp - self.first >= ATC_DASHED_CONFIRM_S


@dataclass
class MainlineExit:
  left: bool
  lanes: int
  distance: float
  stamp: float
  edge_since: float
  armed: bool = False
  expanded: bool = False
  dashed_since: float | None = None
  dashed_samples: int = 0

  def observe(self, cs, side, lane, count, distance, stamp, clear):
    # Left-side expansion renumbers the original first lane to 2. On the
    # right, the old last lane keeps its index. Never follow a second move.
    at_edge = count == self.lanes and lane == (1 if self.left else count)
    expanded = count == self.lanes + 1 and lane == (2 if self.left else self.lanes)
    conflicting_fork = (cs.vehicleNaviJunctionType == 1 and cs.vehicleNaviJunctionSide == (2 if self.left else 1) and
                        0 < cs.vehicleNaviJunctionDistance <= distance + 15)
    if (conflicting_fork or stamp - self.edge_since > 25 or
        not 0 <= stamp - self.stamp <= .15 or distance > self.distance + 15 or
        not (at_edge or expanded) or (self.expanded and not expanded) or
        (not self.armed and (not at_edge or side.lane_line_info_raw != 11))):
      return False
    self.distance = min(self.distance, distance)
    new_sample = stamp > self.stamp
    self.stamp = stamp
    self.expanded = expanded
    self.armed |= stamp - self.edge_since >= ATC_DASHED_CONFIRM_S
    # If the lane count lags, require a matching stock diverge and both
    # visual lane and road-edge clearance. A wide shoulder alone is insufficient.
    junction = (cs.vehicleNaviJunctionType == 1 and cs.vehicleNaviJunctionSide == (1 if self.left else 2) and
                0 < cs.vehicleNaviJunctionDistance and abs(cs.vehicleNaviJunctionDistance - distance) <= 15)
    if not (self.armed and clear and (expanded or (junction and side.lane_available and side.edge_available))):
      self.dashed_since = None
      self.dashed_samples = 0
    elif new_sample:
      if self.dashed_since is None:
        self.dashed_since = stamp
      self.dashed_samples += 1
    return True

  def ready(self):
    return self.dashed_samples >= 5 and self.dashed_since is not None and self.stamp - self.dashed_since >= ATC_DASHED_CONFIRM_S


def _object_gap_ready(cs, left: bool) -> bool:
  if not getattr(cs, "rearGapCheckRequired", False):
    return True
  mask = getattr(cs, "ev4RearObjectClear", 0)
  return getattr(cs, "tbtRearInputsAvailable", False) and mask in ((1, 3) if left else (2, 3))


def _ev4_far_clear(cs, left: bool) -> bool:
  if not getattr(cs, "ev4RearDisplayActive", False):
    return False
  mask = getattr(cs, "ev4RearObjectClear", 0)
  return getattr(cs, "tbtRearInputsAvailable", False) and mask in ((1, 3) if left else (2, 3))


def _ev4_rear_gap_clear(distance: float, display_active: bool, receded_out: bool,
                        object_clear: bool = False, far_clear: bool = False) -> bool:
  if not math.isfinite(distance) or distance < 0.0:
    return False
  if distance == 0.0:
    return bool(display_active or object_clear)
  if distance < AUTO_OVERTAKE_RETURN_CORNER_REAR_M:
    return False
  if distance < SIDE_REAR_FAR_MIN_DIST:
    return True
  return bool(display_active and (receded_out or far_clear))


WaitReason = log.LaneChangeWaitReason


class DesireHelper:
  def __init__(self, tesla_auto_signals=False, boundary_indicator_supported=False, *, fingerprint='', native_voice_signal=False,
               kick_supported=False, has_rear_bsm=False, require_live_bsm=False):
    self.has_rear_bsm = has_rear_bsm
    self.require_live_bsm = require_live_bsm
    self.auto_lane_allowed = has_rear_bsm and not require_live_bsm
    self.params = Params()
    self.drive_profile = drive_profile(fingerprint)
    self.ev4_lane_checks = self.drive_profile.lane_clear_s > 0.
    self.ev4_pass_diagnostic = 0
    self.ev4_return_progress = (0, 0., 0.)
    self.ev4_cancel_reason = 0
    self._diagnostic_clear = 0.
    self._diagnostic_last = None
    self.ev4_lane_watch = False
    self.ev4_receding_at_start = False
    self.kick_supported = kick_supported
    self.atc_crossing = AtcCrossing()
    self.ev4_change_end = 0
    self.ev4_manual_bsd_start = False
    self.fork_cancel = ForkCancel() if self.ev4_lane_checks else None
    self.boundary_indicator_supported = boundary_indicator_supported
    self.tesla_wheel_supported = fingerprint in ("TESLA_MODEL_3", "TESLA_MODEL_Y")
    self.boundary_indicator_enabled = False
    self.manual_turn_indicator_enabled = False
    journal = read_json(RUNTIME/'boundary-indicator.json', {}) if fingerprint or boundary_indicator_supported else {}
    journal = journal if isinstance(journal, dict) else {}
    self.boundary_indicator = BoundaryIndicator(
      journal if boundary_indicator_supported or journal.get('voice_fingerprint') == fingerprint else None,
      minimum_speed=MANUAL_INDICATOR_MIN_SPEED)
    self.model_indicator = ModelIndicator()
    self.model_desire_indicator_enabled = False
    self.model_path_indicator_enabled = False
    self.indicator_journal_time = 0.
    self.bluetooth_commands = CommandReader('lane')
    self.assistant_lane = AssistantLane(fingerprint=fingerprint, native_signal=native_voice_signal)
    self.tbt_lane_signal = False
    self.tbt_lane_input = False
    self.bluetooth_lane_signal = BLINKER_NONE
    self.manual_indicator_minimum = 0.
    self.rear_gaps = [SignedRearGap(), SignedRearGap()]
    self.rear_gap_blocked = 0
    self.frame = 0

    # FSM core
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_alert_direction = LaneChangeDirection.none
    self.lane_change_wait_reason = WaitReason.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"  # "none" / "turn" / "lane_change"

    self.desire = log.Desire.none
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0

    # per-side states
    self.left = SideState("left")
    self.right = SideState("right")
    self.lane_estimator = HybridLaneEstimator()
    self.lane_position = LanePositionEstimate()

    # blinker/ATC state (원본 변수들 유지)
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.ssikssik_blinker_state = BLINKER_NONE
    self.ssikssik_lane_change_count = 0
    self.ssikssik_cmd_index_last = 0
    self.atc_type = ""
    self.atc_active = 0  # 0: 없음, 1: ATC 동작, 2: 충돌
    self.atc_lane_change = False
    self.auto_overtake_direction = LaneChangeDirection.none
    self.keep_right_lane_change = False
    self.city_lane_signal = CityLaneSignal()
    self.city_lane_signal_enabled = False
    self.waiting_driver_request = False
    self.atc_unverified_lamp = BLINKER_NONE
    self.atc_solid_time = {BLINKER_LEFT: -1e9, BLINKER_RIGHT: -1e9}

    # auto lane change
    self.auto_lane_change_enable = False
    self.next_lane_change = False
    self.atc_dashed_count = 0
    self.atc_dashed_time = 0.0
    self.mainline_exit: MainlineExit | None = None
    self.short_exit_dashes: ShortExitDashes | None = None
    self.prepared_ramp: PreparedRamp | None = None
    self.ramp_open_count = 0
    self.lane_change_busy_time = 0.0       # last time the FSM was out of off
    self.atc_pre_lane_cancel_time = -1e9   # last driver torque cancel of a pre-lane move
    self.atc_repeat_crossed = False

    # auto overtake & return (configurable min cruise speed, speed drop %, max drop %, slow duration, cooldown)
    self.autoOvertakeEnabled = True
    self.autoOvertakeReturnEnabled = True
    self.autoOvertakeMinSpeedKph = 60
    self.autoOvertakeSpeedDropPct = 10
    self.autoOvertakeMaxDropPct = 30
    self.autoOvertakeFastSpeedDiffKph = 20
    self.autoOvertakeSlowTime = 10
    self.autoOvertakeCooldown = 30
    self.auto_overtake_slow_timer = 0.0
    self.auto_overtake_fast_timer = 0.0
    self.auto_overtake_left_clear_timer = 0.0
    self.auto_overtake_rear_samples = {"left": deque(), "right": deque()}
    self.auto_overtake_rear_block_until = {"left": 0.0, "right": 0.0}
    self.auto_overtake_near_junction = False
    self.ev4_auto_lane_hold = 0.0
    self.ev4_traffic = EV4OvertakeTraffic()
    self.overtake_start_lane = (0, 0)
    self.ev4_pass_interrupted = False
    self.auto_overtake_fast_track_id = -1
    self.auto_overtake_fast_triggered = False
    self.auto_overtake_cooldown = 0.0
    self.auto_overtake_in_progress = False
    self.auto_overtake_return_pending = False
    self.auto_overtake_return_in_progress = False
    self.auto_overtake_return_wait_timer = 0.0
    self.auto_overtake_return_clear_timer = 0.0
    self.auto_overtake_blue_lane_hold = 0.0
    self.vetoed_pulse_side = BLINKER_NONE
    self.vetoed_pulse_frames = 0
    self.held_lever_press_side = BLINKER_NONE  # unfiltered side of the last press while the lever stays off neutral
    self._bus_lane_now_kst = None
    self._bus_lane_cached_kst = None
    self._bus_lane_kst_frame = -100
    self.vehicleNaviJunctionAssist = False

    # post-merge auto left 1-lane change (right-side ramp merge onto mainline -> 1 left lane change when safe)
    self.merge_left_approach_seen = False
    self.merge_left_last_dist = 9999.0
    self.merge_left_approach_lost_timer = 0.0
    self.merge_left_driver_handled = False
    self.merge_left_pending = False
    self.merge_lane_change_in_progress = False
    self.merge_left_wait_timer = 0.0
    self.merge_left_clear_timer = 0.0
    self.merge_left_early_timer = 0.0
    self.merge_left_cooldown = 0.0

    # The opt-in EV4 mainline policy shares the lane-1 return delay.
    self.second_lane_enabled = False
    self.second_lane_queued = False
    self.second_lane_origin = self.second_lane_expected = None
    self.second_lane_clear = None
    self.second_lane_last = self.second_lane_since = 0.
    self.second_lane_arrival = None
    self.keepRightLaneTime = 0
    self.keep_right_lane1_timer = 0.0
    self.keep_right_clear_timer = 0.0
    self.keep_right_cooldown = 0.0
    self.keep_right_in_progress = False

    # centerline wrong-way return guard (yellow line on right -> return right when safe)
    self.centerlineReturnGuard = True
    self.centerline_wrong_way_timer = 0.0
    self.centerline_return_active = False
    self.centerline_guard_cooldown = 0.0

    # turn-signal lever presses (carState.*BlinkerStalkCount): an explicit request for the next lane change
    self.stalk_counts = None
    self.queued_lane_change = BLINKER_NONE
    self.double_tap_side = BLINKER_NONE  # a double one-touch asked for a second lane change after this one
    self.queued_from_double = False
    self.lane_change_double = False  # modelV2.meta.laneChangeDouble: from the double press until the second change starts
    self.last_press_side = BLINKER_NONE
    self.last_press_frame = -1000
    self.finishing_timer = 0.0
    self.queued_wait = 0.0
    self.lever_wait = LeverRequestWait()
    self.lever_forced_turn = LeverForcedTurn()
    self.crossing = LaneCrossing()
    self.auto_turn_signal = LaneChangeDirection.none
    self.auto_turn_signal_lane_change = False
    self.external_lane_signal = False
    self.signal_echo = AutoSignalEcho()
    self.tbt_turn_blinker_side = BLINKER_NONE
    self.tbt_turn_blinker_entered = False
    self.tbt_turn_blinker_unwind_timer = 0.0
    self.tbt_turn_blinker_tail_timer = 0.0
    self.tbt_turn_blinker_done_side = BLINKER_NONE
    self.tbt_turn_blinker_done_atc_type = ""
    self.tbt_turn_blinker_done_dist = None
    self.blinker_hold_direction = LaneChangeDirection.none  # modelV2.meta.laneChangeBlinkerHold
    self.lever_turn = False  # modelV2.meta.leverTurn: the turn desire comes from a latched lever
    self.tesla_auto_signals = tesla_auto_signals
    self.auto_signal_direction = LaneChangeDirection.none
    self.auto_signal_request_id = 0
    self._auto_signal_counter = time.monotonic_ns()
    self._auto_lane_completed = False
    self._auto_lane_direction = LaneChangeDirection.none
    self._auto_app_direction = BLINKER_NONE
    self._auto_app_wait = 0.0
    self._auto_app_deadline = 0.0
    self._auto_atc_type = ""
    self._driver_signal_counts = None
    self._manual_signal_direction = BLINKER_NONE
    self._manual_signal_grace = 0.0
    self.auto_turn_journey = TeslaTurnJourney()

    # keep pulse
    self.keep_pulse_timer = 0.0

    # params
    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneLineCheck = 0
    self.city_dashed_since = {'left': None, 'right': None}
    self.lane_type_on = False   # CcncLaneTypeDetection 1..3
    self.lane_marking = None    # modeld: latest parsed recogniser packet (customReservedRawData2)
    self.recognised_yellow_ns = {'left': None, 'right': None}
    self.laneChangeDelay = 0.0
    self.blinkerLatchedTurn = 0.0  # m/s, 0 = off
    self.laneChangeLeverWait = False
    self.kick_model = False  # CanfdBlinkerKick + CanfdBlinkerKickModelMode != 1: carcontroller kicks the lamp on a model start

    # A lamp opposite to an active ATC request with no lever evidence (EV4 has no decoded lever): side, else none
    self.atc_unverified_lamp = BLINKER_NONE

    # misc
    self.prev_desire_enabled = False
    self.desireLog = ""

    # externally readable flags
    self.lane_change_available_left = False
    self.lane_change_available_right = False

    self.atcPreLaneChange = False
    self.atcPreLaneChangeDistance = int(ATC_PRE_LANE_MAX_DIST_M)
    self.atcCityPreLaneChangeDistance = int(CITY_PRE_LANE_MAX_DIST_M)
    self.atc_pre_lane_move = False
    self.atc_bsd_block_until = {BLINKER_LEFT: 0.0, BLINKER_RIGHT: 0.0}
    self.atc_bsd_echo_side = BLINKER_NONE
    self.freeway_pre_lane_side = BLINKER_NONE
    self.freeway_pre_lane_retry = False
    self.freeway_pre_lane_start = None
    self.freeway_pre_lane_crossing = LaneCrossing()
    self.freeway_pre_lane_remaining = 0.0
    self.freeway_pre_lane_closest = 0.0
    self.city_pre_lane_start = 0
    self.city_boundary_frames = [0, 0]
    self.city_no_line_frames = 0
    self.city_recovery = [0, 0]
    self.city_boundary_time = None

  def _update_params_periodic(self):
    refresh = self.frame == 1 or self.frame % 20 == 0
    if self.kick_supported or refresh:
      mode = self.params.get_int("AutoBlinkerControl")
      kick = self.params.get_bool("CanfdBlinkerKick")
      if refresh:
        self.external_lane_signal = mode == 2 and not kick and not self.params.get_bool("CanfdBlinkerControl")
    if self.kick_supported or self.boundary_indicator_supported and refresh:
      lamp_mode = (self.boundary_indicator_supported and mode in (1, 2) and
                   not self.params.get_bool("CanfdBlinkerControl") and not kick)
      self.city_lane_signal_enabled = ((self.kick_supported or (self.drive_profile.hyundai_city_signal and
                                        self.params.get_int("CanfdBlinkerKickModelMode") != 1)) and kick and mode == 2 and
                                       not self.params.get_bool("CanfdBlinkerControl"))
      self.boundary_indicator_enabled = lamp_mode and self.params.get_bool("ManualLaneChangeIndicator")
      self.manual_turn_indicator_enabled = lamp_mode and self.params.get_bool("ManualTurnIndicator")
      self.model_desire_indicator_enabled = lamp_mode and self.params.get_bool("ModelDesireIndicator")
      self.model_path_indicator_enabled = lamp_mode and self.params.get_bool("ModelPathIndicator")
      # Low-speed TBT source waits for this ownership acknowledgement BEFORE
      # sending a lamp-only command. Also restores masks after process restart.
      journal = read_json(RUNTIME/'boundary-indicator.json', {})
      stamp, direction = journal.get('time'), journal.get('mask', journal.get('direction'))
      now = time.monotonic()
      self.tbt_lane_signal = bool(self.kick_supported and kick and mode == 2 and lane_request(journal, now))
      self.bluetooth_lane_signal = bluetooth_lane_direction(journal, now) if self.kick_supported and kick else BLINKER_NONE
      if (type(stamp) in (int, float) and math.isfinite(stamp) and self.indicator_journal_time < stamp <= now and
          now-stamp < 20 and type(direction) is int and direction in (1, 2, 3)):
        self.boundary_indicator.own(now, direction)
        self.indicator_journal_time = stamp
    if self.frame == 1 or self.frame % 100 == 0:
      self.autoOvertakeEnabled = self.params.get_bool("AutoOvertakeEnabled")
      self.autoOvertakeReturnEnabled = self.params.get_bool("AutoOvertakeReturnEnabled")
      try:
        self.autoOvertakeMinSpeedKph = max(40, min(110, int(self.params.get_int("AutoOvertakeMinSpeed"))))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.autoOvertakeMinSpeedKph = 60
      try:
        self.autoOvertakeSpeedDropPct = max(5, min(30, int(self.params.get_int("AutoOvertakeSpeedDropPct"))))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.autoOvertakeSpeedDropPct = 10
      try:
        self.autoOvertakeMaxDropPct = max(0, min(70, int(self.params.get_int("AutoOvertakeMaxDropPct"))))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.autoOvertakeMaxDropPct = 30
      try:
        self.autoOvertakeFastSpeedDiffKph = max(0, min(50, int(self.params.get_int("AutoOvertakeFastSpeedDiff"))))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.autoOvertakeFastSpeedDiffKph = 20
      try:
        self.autoOvertakeSlowTime = max(3, min(30, int(self.params.get_int("AutoOvertakeSlowTime"))))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.autoOvertakeSlowTime = 10
      try:
        self.autoOvertakeCooldown = max(5, min(120, int(self.params.get_int("AutoOvertakeCooldown"))))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.autoOvertakeCooldown = 30
      self.second_lane_enabled = self.drive_profile.prefer_second_lane and self.params.get_bool("PreferSecondLane")
      self.centerlineReturnGuard = self.params.get_bool("CenterlineReturnGuard")
      try:
        self.vehicleNaviJunctionAssist = bool(self.params.get_bool("VehicleNaviJunctionAssist"))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.vehicleNaviJunctionAssist = False
      try:
        self.keepRightLaneTime = max(0, min(120, int(self.params.get_int("KeepRightLaneTime"))))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.keepRightLaneTime = 30
      self._read_pre_lane_settings()
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get_int("LaneChangeNeedTorque")
      self.laneChangeBsd = self.params.get_int("LaneChangeBsd")
      self.laneLineCheck = self.params.get_int("LaneLineCheck")
      self.lane_type_on = lane_marking.rate_of(self.params) > 0
      self.laneChangeDelay = self.params.get_float("LaneChangeDelay") * 0.1
      self.blinkerLatchedTurn = self.params.get_int("BlinkerLatchedTurn") * CV.KPH_TO_MS
      self.laneChangeLeverWait = self.params.get_bool("LaneChangeLeverWait")
      self.kick_model = self.params.get_bool("CanfdBlinkerKick") and self.params.get_int("CanfdBlinkerKickModelMode") != 1

  def _read_pre_lane_settings(self):
    self.atcPreLaneChange = self.params.get_bool("AtcPreLaneChange")
    self.atcPreLaneChangeDistance = self._get_clamped_int_param("AtcPreLaneChangeDistance", 2000, 0, 3500)
    self.atcCityPreLaneChangeDistance = self._get_clamped_int_param("AtcCityPreLaneChangeDistance", 500, 0, 1000)

  def _pre_lane_distances(self):
    if self.atcPreLaneChange:
      return self.atcPreLaneChangeDistance, self.atcCityPreLaneChangeDistance
    return 0, 0

  def _get_clamped_int_param(self, key: str, default: int, min_val: int, max_val: int) -> int:
    try:
      value = int(self.params.get_int(key))
    except Exception:
      return default
    return max(min_val, min(max_val, value))

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    desire_state = modeldata.meta.desireState
    orientation_rate = abs(modeldata.orientationRate.z[5])
    orientation_rate_future = abs(modeldata.orientationRate.z[15])

    self.turn_desire_state = (desire_state[1] + desire_state[2]) > 0.1

    if maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and orientation_rate_future < orientation_rate:
      self.turn_disable_count = int(10.0 / DT_MDL)
    else:
      self.turn_disable_count = max(0, self.turn_disable_count - 1)

  def _update_driver_blinker(self, carstate, *, valid=True, allow_tbt_lane=True):
    self.tbt_lane_input = False
    lamps = carstate.leftBlinker * 1 + carstate.rightBlinker * 2
    st = self.boundary_indicator.filter_lamp(lamps)
    if self.tesla_auto_signals or self.kick_supported and self.boundary_indicator.blocked:
      driver_lamps = lamps if self.kick_supported else st
      driver = int(getattr(carstate, "turnSignalDriverDirection", 0))
      driver_valid = valid and bool(getattr(carstate, "turnSignalDriverValid", False))
      counts = (getattr(carstate, "leftBlinkerStalkCount", 0), getattr(carstate, "rightBlinkerStalkCount", 0))
      last, self._driver_signal_counts = self._driver_signal_counts, counts
      left_press, right_press = (counts[0] != last[0], counts[1] != last[1]) if last else (False, False)
      press = (BLINKER_LEFT if left_press else BLINKER_RIGHT) if left_press != right_press else BLINKER_NONE
      if driver_lamps == 3:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
      elif not driver_valid:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
        st = BLINKER_NONE
      elif driver in (1, 2) or press:
        self._manual_signal_direction = driver or press
        self._manual_signal_grace = 1.0
        st = self._manual_signal_direction
      elif driver_lamps == self._manual_signal_direction and driver_lamps:
        st = self._manual_signal_direction
        self._manual_signal_grace = 0.5
      elif st != 3 and self._manual_signal_grace > DT_MDL:
        self._manual_signal_grace -= DT_MDL
        st = BLINKER_NONE
      else:
        self._manual_signal_direction = BLINKER_NONE
        self._manual_signal_grace = 0.0
        st = BLINKER_NONE
    elif self.kick_supported:
      self._manual_signal_direction = BLINKER_NONE
      self._manual_signal_grace = 0.0
      self._driver_signal_counts = (getattr(carstate, 'leftBlinkerStalkCount', 0),
                                    getattr(carstate, 'rightBlinkerStalkCount', 0))
    # An admitted native TBT signal or explicit remote tap is intentional input, unlike
    # manual/model/low-speed indication. Require the real lamp and a neutral,
    # valid driver lever; ordinary lane/BSD/torque/FSM admission still follows.
    requested = self.bluetooth_lane_signal or (BLINKER_RIGHT if allow_tbt_lane and self.tbt_lane_signal else BLINKER_NONE)
    if (self.auto_lane_allowed and requested and valid and lamps == requested and st == BLINKER_NONE and
        self._manual_signal_direction == BLINKER_NONE and carstate.vEgo >= LANE_CHANGE_SPEED_MIN and
        (self.bluetooth_lane_signal or not carstate.steeringPressed) and not getattr(carstate, 'blinkerLever', 0) and
        getattr(carstate, 'turnSignalDriverValid', False) and getattr(carstate, 'turnSignalDriverDirection', 0) == 0):
      st = requested
      self.tbt_lane_input = bool(self.tbt_lane_signal and not self.bluetooth_lane_signal)
    changed = st != self.driver_blinker_state
    self.driver_blinker_state = st

    enabled = st in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.laneChangeNeedTorque < 0:
      enabled = False
    return st, changed, enabled

  def _update_stalk(self, carstate, *, valid=True) -> int:
    """Side of a turn-signal lever press since the last update (BLINKER_LEFT/RIGHT), else BLINKER_NONE.

    The lamp-based blinker cannot show a press while the lamp is already flashing (one press flashes
    for ~4 s); the lever counters can, and a counter never misses a press between 20 Hz updates.
    """
    counts = (getattr(carstate, "leftBlinkerStalkCount", None), getattr(carstate, "rightBlinkerStalkCount", None))
    if counts[0] is None or counts[1] is None:
      return BLINKER_NONE
    last, self.stalk_counts = self.stalk_counts, counts
    if last is None:
      return BLINKER_NONE
    if self.tesla_auto_signals or self.kick_supported and self.boundary_indicator.blocked:
      left_press, right_press = counts[0] != last[0], counts[1] != last[1]
      if (carstate.leftBlinker and carstate.rightBlinker) or \
         not valid or not getattr(carstate, "turnSignalDriverValid", False) or left_press == right_press:
        return BLINKER_NONE
      direction = BLINKER_LEFT if left_press else BLINKER_RIGHT
      driver = getattr(carstate, "turnSignalDriverDirection", 0)
      return direction if driver in (0, direction) else BLINKER_NONE
    if counts[0] != last[0]:
      return BLINKER_LEFT
    if counts[1] != last[1]:
      return BLINKER_RIGHT
    return BLINKER_NONE

  def _mainline_pass_clear_of_junction(self, cs, nav) -> bool:
    if not self.ev4_lane_checks or not getattr(cs, "vehicleNaviMainline", False) or self.auto_overtake_return_pending:
      return False
    lane, count = self._navi_lane_position(cs)
    mapped_count = getattr(cs, "vehicleNaviMappedLaneCount", 0)
    if mapped_count:
      count = min(count, mapped_count)
    if not 1 < lane < count or cs.vehicleNaviJunctionType not in (1, 2) or cs.vehicleNaviCurveIsRamp:
      return False
    # A taper with unknown side needs a credible lane number to the right.
    # When both are available they must agree that a left pass moves away.
    side, junction_lane = cs.vehicleNaviJunctionSide, cs.vehicleNaviJunctionLane
    right_of_car = (side == 2 and junction_lane == 0) or (side in (0, 2) and lane < junction_lane <= count)
    return (right_of_car and cs.vehicleNaviTurnInfo in (-1, 9) and not cs.vehicleNaviTurnDistanceUnconfirmed
            and nav is not None and nav.xTurnInfo in (-1, 9)
            and nav.atcType in ("", "none", "none prepare", "straight", "straight prepare"))

  def _vehicle_navi_junction_overtake_blocked(self, carstate, carrotMan, *, atc_valid=False) -> bool:
    if not self.vehicleNaviJunctionAssist:
      return False
    frw_info = int(getattr(carstate, "vehicleNaviFrwInfo", 0))
    jtype = int(getattr(carstate, "vehicleNaviJunctionType", 0))
    jdist = float(getattr(carstate, "vehicleNaviJunctionDistance", 0.0))
    if jtype not in (1, 2) and carrotMan is not None:
      jtype = int(getattr(carrotMan, "vehicleNaviJunctionType", 0))
      jdist = float(getattr(carrotMan, "vehicleNaviJunctionDistance", 0.0))
    near_junction = frw_info > 0 or (jtype in (1, 2) and 0.0 <= jdist <= 500.0)
    return near_junction and not (atc_valid and self._mainline_pass_clear_of_junction(carstate, carrotMan))

  @staticmethod
  def _atc_blocks_auto_overtake(carrotMan, preparation_m=0) -> bool:
    atc_type = str(getattr(carrotMan, "atcType", "") or "")
    if atc_type in ("", "none", "none prepare", "straight", "straight prepare"):
      return False
    if atc_type.endswith(" prepare"):
      # Distant highway navigation ("fork right prepare" 10-50 km ahead) is ordinary cruising;
      # Keep the existing exit buffer even when preparation is shorter or disabled.
      dist = float(getattr(carrotMan, "xDistToTurn", 0.0) or 0.0)
      return not (dist > max(ATC_PRE_LANE_MAX_DIST_M, preparation_m))
    return True

  @classmethod
  def _atc_blocks_merge_left(cls, carrotMan, preparation_m=0) -> bool:
    # A left fork/turn ahead is in the same direction as merging left into the mainline (000003f4 s8);
    # only block automatic left merge for right/ambiguous exits or non-left maneuvers within 2 km.
    if not cls._atc_blocks_auto_overtake(carrotMan, preparation_m):
      return False
    atc_type = str(getattr(carrotMan, "atcType", "") or "")
    return atc_type.removesuffix(" prepare") not in ("fork left", "atc left", "turn left")

  @staticmethod
  def _ev4_pass_in_range(lead, v_ego):
    if not getattr(lead, "status", False):
      return False
    distance = getattr(lead, "dRel", 0.)
    relative = getattr(lead, "vRel", getattr(lead, "vLead", v_ego) - v_ego)
    # A distant track below cruise speed need not be slowing us down. Allow following a
    # steady lead, or a closing lead about to reach following distance.
    gap = max(AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M, v_ego * EV4_PASS_HEADWAY_S)
    return (math.isfinite(relative) and relative <= EV4_PASS_SPEED_TOLERANCE_MS and
            0. < distance <= gap + max(0., -relative) * EV4_PASS_LOOKAHEAD_S)

  @staticmethod
  def _pass_cruise_ms(cs):
    # card publishes km/h (255 means unset), stock cruise publishes m/s.
    kph = getattr(cs, "vCruise", 0.0)
    return kph * CV.KPH_TO_MS if 0.0 < kph <= 250.0 else cs.cruiseState.speed

  def _too_slow_to_pass(self, v_ego, cruise_ms):
    drop = int(getattr(self, "autoOvertakeMaxDropPct", 0))
    if self.ev4_lane_checks and not (math.isfinite(cruise_ms) and cruise_ms > 0. and math.isfinite(v_ego)):
      return True
    return drop > 0 and v_ego <= cruise_ms * (1.0 - drop * 0.01) + 1e-6

  def _ev4_queued_pass_valid(self, radar, cs):
    if self._too_slow_to_pass(cs.vEgo, self._pass_cruise_ms(cs)):
      return False
    lead = getattr(radar, "leadOne", None)
    if self.auto_overtake_fast_triggered and not (getattr(lead, "radar", False) and
                                                  getattr(lead, "radarTrackId", -1) == self.auto_overtake_fast_track_id):
      return False
    return self._ev4_pass_in_range(lead, cs.vEgo)

  def _ev4_return_would_catch_up(self, distance, relative, v_ego, obj=None):
    # A return needs more room than a pass so the same traffic cannot immediately
    # request another pass. Track IDs can change when the lead moves to the side list.
    # Require measured separation as well as Doppler before treating a right
    # vehicle as pulling away. Respect the faster closing estimate immediately.
    motion = self.ev4_traffic.right
    if motion.matches(obj) and motion.trend is not None:
      relative = min(relative, motion.trend, motion.opening(obj))
    else:
      relative = min(relative, 0.)
    headway = EV4_RETURN_OPENING_HEADWAY_S if relative >= EV4_RETURN_OPENING_MS else EV4_RETURN_HEADWAY_S
    gap = max(AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M, v_ego * headway)
    horizon = AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S if relative > 0. else EV4_RETURN_LOOKAHEAD_S
    return distance + relative * horizon < gap

  @staticmethod
  def _ev4_return_repass(lead, ego):
    # Project through the ordinary lane-change window and the first 5 s after
    # completion, then test the existing pass range. Do not lengthen cooldowns.
    if not (lead and lead.status and lead.radar and lead.radarTrackId >= 0 and 25. < lead.dRel <= 180.
            and -5.2 <= lead.dPath <= -2. and lead.vRel < -.5 and ego + lead.vRel >= 15. / 3.6):
      return False
    horizon = AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S + 5. + EV4_PASS_LOOKAHEAD_S
    return lead.dRel + lead.vRel * horizon <= max(AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M, ego * EV4_PASS_HEADWAY_S)

  def publish_ev4_lane_decision(self, meta, sm, sample_ns, valid):
    if not self.ev4_lane_checks:
      return
    cs, radar, ctrl = sm["carState"], sm["radarState"], sm["carControl"]
    lead, right = radar.leadOne, radar.ev4ReturnLead
    diag = meta.init("ev4LaneDecision")
    diag.carStateMonoTime = sm.logMonoTime["carState"]
    diag.radarStateMonoTime = sm.logMonoTime["radarState"]
    diag.sampleMonoTime = sample_ns
    diag.inputValid = bool(valid and cs.canValid)
    diag.blinkerLever = cs.blinkerLever
    diag.rearDisplayActive = cs.ev4RearDisplayActive
    diag.rearDiagnostic = cs.ev4RearDiagnostic
    diag.rearObservationMonoTime = cs.ev4RearObservationMonoTime
    diag.rearInputsAvailable = cs.tbtRearInputsAvailable
    diag.rearObjectClear = cs.ev4RearObjectClear
    diag.driverBlinker = int(self.driver_blinker_state)
    diag.commandedLamps = int(ctrl.leftBlinker) | (int(ctrl.rightBlinker) << 1)
    diag.remoteLane = int(self.bluetooth_lane_signal)
    diag.leadId = lead.radarTrackId if lead.status and lead.radar else -1
    diag.returnLeadId = right.radarTrackId if right.status and right.radar else -1
    diag.wouldRepass = self._ev4_return_repass(right, cs.vEgo)
    diag.crossed = self.crossing.since >= 0.
    diag.cancelReason = self.ev4_cancel_reason
    diag.passEnabled = self.autoOvertakeEnabled
    diag.returnEnabled = self.autoOvertakeReturnEnabled
    diag.minSpeedKph = self.autoOvertakeMinSpeedKph
    diag.dropPercent = self.autoOvertakeSpeedDropPct
    diag.maxDropPercent = self.autoOvertakeMaxDropPct
    diag.fastDiffKph = self.autoOvertakeFastSpeedDiffKph
    diag.slowTimeSec = self.autoOvertakeSlowTime
    diag.cooldownSec = self.autoOvertakeCooldown
    diag.keepRightSec = self.keepRightLaneTime
    diag.cooldownRemainingSec = self.auto_overtake_cooldown
    diag.returnPending = self.auto_overtake_return_pending
    diag.returnWaitReason, diag.returnWaitSec, diag.returnClearSec = self.ev4_return_progress
    diag.laneChangeEnd = self.ev4_change_end
    diag.manualBsdStart = self.ev4_manual_bsd_start
    diag.cityNoLineFrames = self.city_no_line_frames
    diag.cityRecoveryMask = int(self.city_recovery[0] > 0) | (int(self.city_recovery[1] > 0) << 1)

  def _update_rear_gaps(self, cs, radar):
    mask = getattr(cs, "rearGapBlocked", 0) | getattr(radar, "rearGapBlocked", 0)
    self.rear_gap_blocked = mask if mask in (0, 1, 2, 3) else 3
    stamp = getattr(radar, "mdMonoTime", 0)
    for side, name in enumerate(("Left", "Right")):
      gap = self.rear_gaps[side]
      if stamp and not radar_fault(radar) and 0 <= time.monotonic_ns() - stamp <= 200_000_000:
        objects = ((getattr(t, "radarTrackId", -1), t.dRel, abs(t.dPath), t.vRel)
                   for t in adjacent_tracks(radar, name) if getattr(t, "radar", False))
        blocked = gap.update(stamp, objects)
      else:
        blocked = gap.invalidate()
      if blocked:
        self.rear_gap_blocked |= 1 << side

  def _auto_lane_rear_blocked(self, distance, relative):
    if -AUTO_OVERTAKE_RETURN_REAR_BLOCK_M <= distance <= 5.0:
      return True
    if -AUTO_OVERTAKE_RETURN_REAR_CLOSING_M <= distance < -AUTO_OVERTAKE_RETURN_REAR_BLOCK_M:
      return relative > -1.0
    # A faster rear track outside the current 25 m window can enter it during the lane change.
    return (self.ev4_lane_checks and distance < -AUTO_OVERTAKE_RETURN_REAR_CLOSING_M and
            distance + relative * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S >= -AUTO_OVERTAKE_RETURN_REAR_BLOCK_M)

  def _auto_overtake_return_right_safe(self, carstate, modeldata, radarState, *, check_rear_approach=False) -> bool:
    return self._auto_overtake_return_gate(carstate, modeldata, radarState, check_rear_approach=check_rear_approach) == ReturnGate.CLEAR

  def _auto_overtake_return_gate(self, carstate, modeldata, radarState, *, check_rear_approach=False) -> ReturnGate:
    """Confirm the right adjacent lane is clear using both vision and radar before auto-return."""
    if self.rear_gap_blocked & 2:
      return ReturnGate.REAR
    if self.ev4_lane_checks and self.ev4_traffic.right_changed:
      return ReturnGate.CHANGED
    if self.ev4_lane_checks and self._navi_confirms_last_lane(carstate, self.right):
      return ReturnGate.LAST
    if self.right.lane_line_info_mod not in (0, 5):
      return ReturnGate.LINE
    if getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False):
      return ReturnGate.ROUTE
    if getattr(carstate, "steeringPressed", False):
      return ReturnGate.HOLD

    # Strict BSD & corner-radar checks (do not allow receding-rear BSD bypass on automatic return).
    if getattr(carstate, "rightBlindspot", False) or getattr(carstate, "rightBlindspotOnnx", False):
      return ReturnGate.BLINDSPOT
    if self.right.bsd_hold_counter > 0:
      return ReturnGate.BLINDSPOT
    if self.right.side_object_detected:
      return ReturnGate.SIDE
    if not self.right.lane_change_available or not self.right.lane_available:
      return ReturnGate.LANE
    if getattr(carstate, "tbtRearInputsAvailable", False) and getattr(carstate, "tbtRightRearBlocked", False):
      return ReturnGate.REAR
    right_front_dist = float(getattr(carstate, "rightLongDist", 0.0) or 0.0)
    if 0.0 < right_front_dist < AUTO_OVERTAKE_RETURN_CORNER_FRONT_M:
      return ReturnGate.FRONT
    right_rear_dist = float(getattr(carstate, "rightRearLongDist", 0.0) or 0.0)
    right_far_clear = _ev4_far_clear(carstate, left=False)
    # Require positive evidence also for timed keep-right and its queued
    # recheck. A zero rear slot with the display off is not a measured gap.
    if self.ev4_lane_checks and (
      not getattr(carstate, "tbtRearInputsAvailable", False)
      or not _object_gap_ready(carstate, left=False)
      or not _ev4_rear_gap_clear(right_rear_dist, getattr(carstate, "ev4RearDisplayActive", False),
                                 self.right.rear_far_receded_out, getattr(carstate, "ev4RearObjectClear", 0) in (2, 3),
                                 right_far_clear)
    ):
      return ReturnGate.REAR
    if 0.0 < right_rear_dist < AUTO_OVERTAKE_RETURN_CORNER_REAR_M:
      return ReturnGate.REAR
    if ((check_rear_approach or self.ev4_lane_checks) and time.monotonic() < self.auto_overtake_rear_block_until["right"] or
        self.right.rear_far_blocked or self.right.rear_ttc_blocked or
        (right_rear_dist >= SIDE_REAR_FAR_MIN_DIST and not (self.right.rear_far_receded_out or right_far_clear))):
      return ReturnGate.REAR

    v_ego = max(0.0, float(getattr(carstate, "vEgo", 0.0) or 0.0))
    if self.ev4_lane_checks and self._ev4_return_repass(getattr(radarState, "ev4ReturnLead", None), v_ego):
      return ReturnGate.REPASS
    min_front_gap = max(AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M, v_ego * AUTO_OVERTAKE_RETURN_FRONT_GAP_TIME_S)

    # Vision confirmation: right lane markings unoccluded and no vision lead occupying the right lane.
    if modeldata is not None:
      lane_probs = getattr(modeldata, "laneLineProbs", None)
      if lane_probs is not None and len(lane_probs) >= 4:
        if float(lane_probs[2]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB or \
           float(lane_probs[3]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB:
          return ReturnGate.LINE

      right_y_min, right_y_max = 1.2, 5.5
      lane_lines = getattr(modeldata, "laneLines", None)
      if lane_lines is not None and len(lane_lines) >= 4:
        try:
          y2 = float(lane_lines[2].y[0])
          y3 = float(lane_lines[3].y[0])
          if math.isfinite(y2) and math.isfinite(y3) and y3 > y2:
            right_y_min = max(1.0, y2 - 0.5)
            right_y_max = max(right_y_min + 2.5, y3 + 0.8)
        except (AttributeError, IndexError, TypeError, ValueError):
          pass

      leads_v3 = getattr(modeldata, "leadsV3", None)
      if leads_v3 is not None:
        for vlead in leads_v3:
          if float(getattr(vlead, "prob", 0.0) or 0.0) < 0.35:
            continue
          try:
            vx = float(vlead.x[0])
            vy = float(vlead.y[0])
            vv = float(vlead.v[0]) if len(vlead.v) > 0 else v_ego
          except (AttributeError, IndexError, TypeError, ValueError):
            continue
          if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vv)):
            return ReturnGate.INVALID
          if right_y_min <= vy <= right_y_max:
            v_rel_vis = vv - v_ego
            if vx <= min_front_gap:
              return ReturnGate.FRONT
            if vx + v_rel_vis * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
              return ReturnGate.FRONT
            if (self.ev4_lane_checks and self._ev4_return_would_catch_up(vx, v_rel_vis, v_ego) and
                not vision_matches_current_lead(modeldata, radarState, vx, vy)):
              return ReturnGate.FRONT
            if v_rel_vis < -0.5 and vx < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and \
               (vx / (-v_rel_vis)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
              return ReturnGate.FRONT

    # Radar confirmation: healthy radar and all right-lane tracks (side-by-side, rear, and front) clear.
    if radarState is not None:
      errors = getattr(radarState, "radarErrors", None)
      if errors is not None and any(
        bool(getattr(errors, name, False))
        for name in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")
      ):
        return ReturnGate.INVALID

      right_tracks = []
      for list_name in ("leadsRight", "leadsRight2"):
        tracks = getattr(radarState, list_name, None)
        if tracks is not None:
          right_tracks.extend((obj, False) for obj in tracks)
      lead_right = getattr(radarState, "leadRight", None)
      if lead_right is not None:
        right_tracks.append((lead_right, False))
      cutin_tracks = getattr(radarState, "leadsCutIn", None)
      if cutin_tracks is not None:
        right_tracks.extend((obj, True) for obj in cutin_tracks)
      cutin_risk = getattr(radarState, "leadCutInRisk", None)
      if cutin_risk is not None:
        right_tracks.append((cutin_risk, True))

      for obj, require_right_side in right_tracks:
        if obj is None or not bool(getattr(obj, "status", False)):
          continue
        try:
          d_rel = float(getattr(obj, "dRel", 255.0))
          d_path = float(getattr(obj, "dPath", -3.0))
          y_rel = float(getattr(obj, "yRel", d_path))
          v_lead = float(getattr(obj, "vLead", v_ego))
          v_rel = float(getattr(obj, "vRel", v_lead - v_ego))
        except (TypeError, ValueError):
          return ReturnGate.INVALID
        if not (math.isfinite(d_rel) and math.isfinite(v_rel)):
          return ReturnGate.INVALID
        if require_right_side and not (d_path < -1.0 or y_rel < -1.0):
          continue
        if math.isfinite(d_path) and abs(d_path) > AUTO_OVERTAKE_RETURN_MAX_DPATH_M:
          continue
        # Side-by-side (including dRel == 0.0) and close rear vehicles in the right lane.
        if self._auto_lane_rear_blocked(d_rel, v_rel):
          return ReturnGate.SIDE
        # Front vehicles in the right lane: require safe headway, 3 s projected gap, and 5 s TTC.
        if d_rel > 5.0:
          if self.ev4_lane_checks and self._ev4_return_would_catch_up(d_rel, v_rel, v_ego, None if require_right_side else obj):
            return ReturnGate.FRONT
          if d_rel < min_front_gap:
            return ReturnGate.FRONT
          if d_rel + v_rel * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
            return ReturnGate.FRONT
          if v_rel < -0.5 and d_rel < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and \
             (d_rel / (-v_rel)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
            return ReturnGate.FRONT

    return ReturnGate.CLEAR

  def _auto_overtake_left_safe(self, carstate, modeldata, radarState, *, passing=True) -> bool:
    """Confirm the target lane is clear before an automatic overtake."""
    if self.rear_gap_blocked & 1:
      return False
    left_rear_dist = float(getattr(carstate, "leftRearLongDist", 0.0) or 0.0)
    left_far_clear = _ev4_far_clear(carstate, left=True)
    # HDA-off object evidence applies only to zero slots on the observed side.
    # saturated (>=24.85 m) slots clear only on a confirmed receding track or ECAN far clearance while active.
    if self.ev4_lane_checks and (
      not getattr(carstate, "tbtRearInputsAvailable", False)
      or not _object_gap_ready(carstate, left=True)
      or not _ev4_rear_gap_clear(left_rear_dist, getattr(carstate, "ev4RearDisplayActive", False),
                                 self.left.rear_far_receded_out, (passing or getattr(carstate, "rearGapCheckRequired", False)) and
                                 getattr(carstate, "ev4RearObjectClear", 0) in (1, 3), left_far_clear)
    ):
      return False
    return self._left_traffic_clear(carstate, modeldata, radarState)

  def _left_traffic_clear(self, carstate, modeldata, radarState):
    if not self.left.lane_change_available or not self.left.lane_available:
      return False
    if self.left.lane_line_info_mod not in (0, 5):
      return False
    if getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False):
      return False
    if getattr(carstate, "steeringPressed", False):
      return False

    # Strict BSD & corner-radar checks.
    if getattr(carstate, "leftBlindspot", False) or getattr(carstate, "leftBlindspotOnnx", False):
      return False
    if self.left.bsd_hold_counter > 0 or self.left.side_object_detected:
      return False
    if getattr(carstate, "tbtRearInputsAvailable", False) and getattr(carstate, "tbtLeftRearBlocked", False):
      return False
    left_front_dist = float(getattr(carstate, "leftLongDist", 0.0) or 0.0)
    if 0.0 < left_front_dist < AUTO_OVERTAKE_RETURN_CORNER_FRONT_M:
      return False
    left_rear_dist = float(getattr(carstate, "leftRearLongDist", 0.0) or 0.0)
    left_far_clear = _ev4_far_clear(carstate, left=True)
    if 0.0 < left_rear_dist < AUTO_OVERTAKE_RETURN_CORNER_REAR_M:
      return False
    if (time.monotonic() < self.auto_overtake_rear_block_until["left"] or self.left.rear_far_blocked or
        self.left.rear_ttc_blocked or
        (left_rear_dist >= SIDE_REAR_FAR_MIN_DIST and not (self.left.rear_far_receded_out or left_far_clear))):
      return False

    v_ego = max(0.0, float(getattr(carstate, "vEgo", 0.0) or 0.0))
    min_front_gap = max(AUTO_OVERTAKE_RETURN_FRONT_MIN_GAP_M, v_ego * AUTO_OVERTAKE_RETURN_FRONT_GAP_TIME_S)

    # Vision confirmation: left lane markings unoccluded and no vision lead occupying the left lane.
    if modeldata is not None:
      lane_probs = getattr(modeldata, "laneLineProbs", None)
      if lane_probs is not None and len(lane_probs) >= 4:
        if float(lane_probs[0]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB or \
           float(lane_probs[1]) < AUTO_OVERTAKE_RETURN_MIN_LANE_PROB:
          return False

      left_y_min, left_y_max = -5.5, -1.2
      lane_lines = getattr(modeldata, "laneLines", None)
      if lane_lines is not None and len(lane_lines) >= 4:
        try:
          y0 = float(lane_lines[0].y[0])
          y1 = float(lane_lines[1].y[0])
          if math.isfinite(y0) and math.isfinite(y1) and y0 < y1:
            left_y_max = min(-1.0, y1 + 0.5)
            left_y_min = min(left_y_max - 2.5, y0 - 0.8)
        except (AttributeError, IndexError, TypeError, ValueError):
          pass

      leads_v3 = getattr(modeldata, "leadsV3", None)
      if leads_v3 is not None:
        for vlead in leads_v3:
          if float(getattr(vlead, "prob", 0.0) or 0.0) < 0.35:
            continue
          try:
            vx = float(vlead.x[0])
            vy = float(vlead.y[0])
            vv = float(vlead.v[0]) if len(vlead.v) > 0 else v_ego
          except (AttributeError, IndexError, TypeError, ValueError):
            continue
          if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vv)):
            return False
          if left_y_min <= vy <= left_y_max:
            v_rel_vis = vv - v_ego
            if vx <= min_front_gap:
              return False
            if vx + v_rel_vis * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
              return False
            if v_rel_vis < -0.5 and vx < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and \
               (vx / (-v_rel_vis)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
              return False

    # Radar confirmation: healthy radar and all left-lane tracks clear.
    if radarState is not None:
      errors = getattr(radarState, "radarErrors", None)
      if errors is not None and any(
        bool(getattr(errors, name, False))
        for name in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary")
      ):
        return False

      left_tracks = []
      for list_name in ("leadsLeft", "leadsLeft2"):
        tracks = getattr(radarState, list_name, None)
        if tracks is not None:
          left_tracks.extend((obj, False) for obj in tracks)
      lead_left = getattr(radarState, "leadLeft", None)
      if lead_left is not None:
        left_tracks.append((lead_left, False))
      cutin_tracks = getattr(radarState, "leadsCutIn", None)
      if cutin_tracks is not None:
        left_tracks.extend((obj, True) for obj in cutin_tracks)
      cutin_risk = getattr(radarState, "leadCutInRisk", None)
      if cutin_risk is not None:
        left_tracks.append((cutin_risk, True))

      for obj, require_left_side in left_tracks:
        if obj is None or not bool(getattr(obj, "status", False)):
          continue
        try:
          d_rel = float(getattr(obj, "dRel", 255.0))
          d_path = float(getattr(obj, "dPath", 3.0))
          y_rel = float(getattr(obj, "yRel", d_path))
          v_lead = float(getattr(obj, "vLead", v_ego))
          v_rel = float(getattr(obj, "vRel", v_lead - v_ego))
        except (TypeError, ValueError):
          return False
        if not (math.isfinite(d_rel) and math.isfinite(v_rel)):
          return False
        if require_left_side and not (d_path > 1.0 or y_rel > 1.0):
          continue
        if math.isfinite(d_path) and abs(d_path) > AUTO_OVERTAKE_RETURN_MAX_DPATH_M:
          continue
        if self._auto_lane_rear_blocked(d_rel, v_rel):
          return False
        if d_rel > 5.0:
          if self.ev4_lane_checks:
            margin = 0. if require_left_side else self.ev4_traffic.left_opening_margin(obj)
            if d_rel + min(margin, v_rel * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S) < v_ego * EV4_PASS_LEFT_GAP_S:
              return False
          if d_rel < min_front_gap:
            return False
          if d_rel + v_rel * AUTO_OVERTAKE_RETURN_FRONT_PROJECT_S < min_front_gap:
            return False
          if v_rel < -0.5 and d_rel < AUTO_OVERTAKE_RETURN_FRONT_TTC_MAX_DIST_M and \
             (d_rel / (-v_rel)) < AUTO_OVERTAKE_RETURN_FRONT_TTC_S:
            return False

    return True

  def _get_bus_lane_kst(self) -> datetime:
    if self._bus_lane_now_kst is not None:
      return self._bus_lane_now_kst
    if self._bus_lane_cached_kst is None or self.frame - self._bus_lane_kst_frame >= 20:
      self._bus_lane_cached_kst = datetime.now(KST)
      self._bus_lane_kst_frame = self.frame
    return self._bus_lane_cached_kst

  def _bus_lane_overtake_status(self, carstate, carrotMan, *, update_hold: bool = False) -> tuple[bool, bool]:
    """Return (blocked_by_bus_lane, gyeongbu_off_hours) for automatic left overtake.

    Option A policy:
    - Gyeongbu Expressway bus-lane corridor (Hannam-Anseong weekdays / Hannam-Sintanjin weekends & KR holidays,
      07:00-21:00 KST, Seollal/Chuseok 07:00-01:00 KST): blocks entering Lane 1 (lane <= 2 or unknown).
      During off-hours (21:00-07:00 non-holiday), allows Lane-1 overtake even over painted blue dashed lines.
    - Front-camera blue lane line (`leftLaneLine // 10 == 3`): blocks auto-overtake with a 10 s flicker hold
      except during Gyeongbu off-hours.
    - External navigation SDI (`xSpdType == 9` / bus-only lane zone): blocks entering Lane 1 except during
      Gyeongbu off-hours.
    """
    controlled = self._controlled_access_road(carstate)
    gps = extract_gps_position(carstate, carrotMan) if controlled else None
    zone = gyeongbu_bus_lane_zone(gps[0], gps[1], gps[2]) if gps is not None else ""
    gyeongbu_operating = gyeongbu_bus_lane_operating(zone, self._get_bus_lane_kst()) if zone else False
    gyeongbu_off_hours = bool(zone and not gyeongbu_operating)

    lane = int(getattr(carstate, "vehicleNaviCurrentLane", 0) or 0)
    count = int(getattr(carstate, "vehicleNaviLaneCount", 0) or 0)
    lane_valid = 1 <= lane <= count < 15
    moving_into_lane1 = (not lane_valid) or (lane <= 2)

    left_line = int(getattr(carstate, "leftLaneLine", 0) or 0)
    left_is_blue = (left_line // 10) == 3

    if update_hold:
      if self.crossing.since >= 0.0 and not left_is_blue:
        self.auto_overtake_blue_lane_hold = 0.0
      elif left_is_blue and not gyeongbu_off_hours:
        self.auto_overtake_blue_lane_hold = AUTO_OVERTAKE_BLUE_LANE_HOLD_S
      else:
        self.auto_overtake_blue_lane_hold = max(0.0, self.auto_overtake_blue_lane_hold - DT_MDL)

    if gyeongbu_operating and moving_into_lane1:
      return True, False
    if not gyeongbu_off_hours and (left_is_blue or self.auto_overtake_blue_lane_hold > 0.0):
      return True, False
    if not gyeongbu_off_hours and moving_into_lane1 and external_sdi_bus_lane_active(carrotMan):
      return True, False
    return False, gyeongbu_off_hours

  def _overtake_lane_confirmed(self, cs, *, allow_blue_dashed: bool = False):
    if not self.ev4_lane_checks:
      return True
    controlled = self._controlled_access_road(cs)
    lane, count = self._second_lane_position(cs)
    if self.drive_profile.lane_clear_s and not self.drive_profile.hyundai_wrapped_nav:
      if not count or cs.leftLaneLine not in (10, 15, 20, 25, 30, 35):
        return False
    # On ordinary roads require a confirmed white dashed left line (10/15) so yellow centerlines (20) are blocked.
    # On controlled-access highways EV4's camera frequently reads white dashed lane dividers as 20 at dusk/night
    # (000003c8 lane 2: 69,152 frames of 20 vs 13,214 of 10), while lane > 1 already guards the left median.
    # Blue bus-only lane lines (30/35) are blocked unless explicitly permitted (e.g. Gyeongbu off-hours).
    line_color = cs.leftLaneLine // 10
    if controlled:
      line_ok = (cs.leftLaneLine % 10 in (0, 5)) and (allow_blue_dashed or line_color != 3)
    else:
      line_ok = cs.leftLaneLine in (10, 15)
    if not cs.canValid or not line_ok:
      return False
    if 1 <= lane <= count < 15:
      return lane > 1
    return controlled

  @staticmethod
  def _earlier_exit_zones(points, xd, side):
    """Car-relative [start, end] zones of same-side exits that leave before the route exit, or None without stock data.

    Stubs carry the real branch point and side: the route exit is the stub nearest the TBT point and any same-side
    stub more than EARLIER_EXIT_MIN_GAP_M before it is an earlier exit, blocked from its taper start until just past
    its branch. Without stubs fall back to taper order (the taper ending nearest TBT is the route lane)."""
    stubs = [p for p in points if p.source == 1 and p.side in (0, side) and -60.0 < p.distance <= xd + EARLIER_EXIT_ROUTE_WINDOW_M]
    tapers = [p for p in points if p.source == 2 and p.distance + p.length > -60.0]

    def zone(branch):
      near = [t.distance for t in tapers if branch - EARLIER_EXIT_TAPER_SEARCH_M <= t.distance <= branch + 20.0]
      start = max(near) if near else branch - EARLIER_EXIT_TAPER_SEARCH_M
      return start - EARLIER_EXIT_MARGIN_M, branch + EARLIER_EXIT_MARGIN_M

    if stubs:
      route = min(stubs, key=lambda p: abs(p.distance - xd))
      earlier = [p.distance for p in stubs if p is not route and p.distance < route.distance - EARLIER_EXIT_MIN_GAP_M]
      # Route stub not received yet: an exit taper starting past this stub and ending near TBT is the route lane.
      if route.distance < xd - EARLIER_EXIT_ROUTE_WINDOW_M and any(
          t.distance > route.distance + EARLIER_EXIT_MARGIN_M and abs(t.distance + t.length - xd) < 300.0 for t in tapers):
        earlier.append(route.distance)
      return [zone(d) for d in earlier]
    if tapers:
      route = min(tapers, key=lambda t: abs(t.distance + t.length - xd))
      if abs(route.distance + route.length - xd) > 400.0:
        return None
      return [(t.distance - EARLIER_EXIT_MARGIN_M, min(t.distance + t.length + 150.0, route.distance - 10.0)) for t in tapers
              if t is not route and t.distance + t.length < route.distance + route.length - EARLIER_EXIT_MIN_GAP_M]
    return None

  @staticmethod
  def _into_exit_lane(cs, side):
    """Whether the move toward `side` targets the outermost (exit) lane; unknown lane data counts as yes."""
    line = int(cs.rightLaneLine if side == 2 else cs.leftLaneLine)
    if line in (15, 25):
      return True
    lane, count = int(cs.vehicleNaviCurrentLane or 0), int(cs.vehicleNaviLaneCount or 0)
    if not 1 <= lane <= count < 15:
      return True
    return lane + 1 >= count if side == 2 else lane - 1 <= 1

  def _earlier_exit(self, cs, nav):
    if not self.ev4_lane_checks or nav.atcType not in ("fork right prepare", "fork left prepare", "fork right", "fork left"):
      return False
    if not self._controlled_access_road(cs):
      return False
    side = 2 if "right" in nav.atcType else 1
    zones = self._earlier_exit_zones(list(getattr(cs, "vehicleNaviExitPoints", None) or []), float(nav.xDistToTurn), side)
    if zones is None:
      # No stock stub/taper positions: legacy pointer heuristic.
      blocked = (cs.vehicleNaviJunctionType == 1 and cs.vehicleNaviJunctionSide in (0, side) and
                 0 <= cs.vehicleNaviJunctionDistance <= 250 and nav.xDistToTurn - cs.vehicleNaviJunctionDistance > 100)
    else:
      blocked = any(start <= 0.0 <= end for start, end in zones)
    return blocked and self._into_exit_lane(cs, side)

  def _update_auto_overtake_rear_clearance(self, side, distance, now):
    samples = self.auto_overtake_rear_samples[side]
    while samples and now - samples[0][0] > AUTO_OVERTAKE_REAR_SAMPLE_S:
      samples.popleft()
    if not math.isfinite(distance) or distance <= 0.0:
      samples.clear()
      return
    if samples and now - samples[-1][0] > AUTO_OVERTAKE_REAR_SAMPLE_MIN_S:
      samples.clear()
    if samples and 0.0 < distance < SIDE_REAR_FAR_MIN_DIST:
      then, previous = samples[0]
      elapsed = now - then
      closure = previous - distance
      # The corner distance saturates near 25 m; once it falls below saturation,
      # do not treat the approaching vehicle as newly clear.
      if elapsed >= AUTO_OVERTAKE_REAR_SAMPLE_MIN_S and closure >= AUTO_OVERTAKE_REAR_MIN_CLOSURE_M:
        projected = distance - closure / elapsed * AUTO_OVERTAKE_REAR_PROJECT_S
        if projected < AUTO_OVERTAKE_REAR_PROJECT_GAP_M:
          self.auto_overtake_rear_block_until[side] = now + AUTO_OVERTAKE_REAR_SAMPLE_S
    samples.append((now, distance))

  def _guard_ev4_auto_lane(self, cs, radar, inputs_valid, driver_request, vetoed_side=BLINKER_NONE):
    """Inhibit only autonomous passing and keep-right, without interrupting an executing lateral move."""
    self.ev4_auto_lane_hold = max(0., self.ev4_auto_lane_hold - DT_MDL)
    traffic = self.ev4_traffic
    traffic.update(cs, radar, inputs_valid and cs.canValid and (self.autoOvertakeEnabled or self.keepRightLaneTime > 0))
    executing = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    left = self.auto_overtake_in_progress
    right = self.auto_overtake_return_in_progress or self.keep_right_in_progress
    # Respect a driver holding left while either rightward function is waiting. A
    # cancellation of one must not be retried immediately by the other.
    waiting_right = not executing and (self.auto_overtake_return_pending or self.keep_right_lane1_timer > 0.)
    # Once moving, honor countersteer even when the original request is no longer
    # identifiable (e.g. a lamp without a lever edge).
    moving_left = self.lane_change_direction == LaneChangeDirection.left if executing else left
    moving_right = self.lane_change_direction == LaneChangeDirection.right if executing else right or waiting_right
    opposed = cs.steeringPressed and ((moving_left and cs.steeringTorque < 0) or (moving_right and cs.steeringTorque > 0))
    if opposed or vetoed_side or (driver_request and (left or right or waiting_right)):
      self.ev4_auto_lane_hold = KEEP_RIGHT_CANCEL_COOLDOWN_S
      # A countersteer veto already cleared the request flags, so it supplies the cancelled side itself.
      side = vetoed_side or (BLINKER_LEFT if moving_left else BLINKER_RIGHT)
      countersteered = opposed or vetoed_side != BLINKER_NONE
      traffic.record_cancellation(side if countersteered and not driver_request and traffic.stamp is not None else BLINKER_NONE)
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_wait_timer = 0.
    if traffic.cancel_side and (driver_request or self.ev4_auto_lane_hold == 0.):
      traffic.record_cancellation(BLINKER_NONE)
    lost_input = not inputs_valid or not cs.canValid or radar is None
    if lost_input:
      # Keep an executing maneuver and its cooldown, never a future return across an input gap.
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_wait_timer = self.auto_overtake_return_clear_timer = 0.
      if executing and left:
        self.ev4_pass_interrupted = True
    if executing:
      return

    driver_active = cs.steeringPressed or driver_request or getattr(cs, "brakePressed", False) or getattr(cs, "gasPressed", False)
    if (0. < self.ev4_auto_lane_hold <= KEEP_RIGHT_CANCEL_COOLDOWN_S - EV4_MIN_CANCEL_HOLD_S and
        not driver_active and traffic.changed_since_cancel(cs)):
      # Re-arm from zero, never resume the cancelled pulse. Keep-right must
      # still wait for the configured lane-1 interval and fresh clearance.
      if traffic.cancel_side == BLINKER_RIGHT:
        self.keep_right_cooldown = 0.
      self.ev4_auto_lane_hold = 0.
      traffic.record_cancellation(BLINKER_NONE)
    if lost_input or not getattr(getattr(cs, "cruiseState", None), "enabled", False) or driver_active:
      self.ev4_auto_lane_hold = max(self.ev4_auto_lane_hold, DT_MDL)
    if self.ev4_auto_lane_hold > 0. and (left or right):
      # A queued pulse must not survive as an unowned lane request or re-arm a cancelled return.
      self.ssikssik_lane_change_count = 0
      self.auto_overtake_in_progress = self.auto_overtake_fast_triggered = False
      self.auto_overtake_return_in_progress = self.keep_right_in_progress = False
      if self.lane_change_state == LaneChangeState.preLaneChange:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none

  def _update_auto_overtake(self, carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                            carrotMan, radarState, driver_enabled, stalk_press, remote, driver_st=BLINKER_NONE,
                            modeldata=None, route_blocks_overtake=False, atc_valid=False):
    previous_diagnostic = self._diagnostic_clear
    self._diagnostic_clear = 0.
    self.ev4_pass_diagnostic = 1 if self.ev4_lane_checks else 0
    self.ev4_return_progress = (0, 0., 0.)
    self.auto_overtake_cooldown = max(0.0, self.auto_overtake_cooldown - DT_MDL)

    now = time.monotonic()
    if self.autoOvertakeEnabled or (self.ev4_lane_checks and self.keepRightLaneTime > 0):
      self._update_auto_overtake_rear_clearance("right", getattr(carstate, "rightRearLongDist", 0.0), now)
    else:
      self.auto_overtake_rear_samples["right"].clear()
      self.auto_overtake_rear_block_until["right"] = 0.0
    if not self.auto_lane_allowed or not self.autoOvertakeEnabled:
      if self.second_lane_enabled and self.auto_lane_allowed:
        self._update_auto_overtake_rear_clearance("left", getattr(carstate, "leftRearLongDist", 0.0), now)
        self._bus_lane_overtake_status(carstate, carrotMan, update_hold=True)
      else:
        self.auto_overtake_rear_samples["left"].clear()
        self.auto_overtake_rear_block_until["left"] = 0.0
        self.auto_overtake_blue_lane_hold = 0.0
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      self.auto_overtake_fast_triggered = False
      self.auto_overtake_return_clear_timer = 0.0
      self.auto_overtake_return_wait_timer = 0.0
      self.auto_overtake_in_progress = False
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_in_progress = False
      return

    self._update_auto_overtake_rear_clearance("left", getattr(carstate, "leftRearLongDist", 0.0), now)
    bus_lane_blocked, gyeongbu_off_hours = self._bus_lane_overtake_status(carstate, carrotMan, update_hold=True)

    executing_lc = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    expected_echo = (BLINKER_LEFT if self.auto_overtake_in_progress else
                     BLINKER_RIGHT if self.auto_overtake_return_in_progress else BLINKER_NONE)
    same_side_lamp_echo = (executing_lc and expected_echo != BLINKER_NONE and
                           stalk_press == BLINKER_NONE and driver_st == expected_echo)
    driver_cancel = (driver_enabled and not same_side_lamp_echo) or stalk_press != BLINKER_NONE

    if driver_cancel or not lateral_active or trailer_maneuver_blocked or \
       not getattr(getattr(carstate, "cruiseState", None), "enabled", False):
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      self.auto_overtake_fast_triggered = False
      self.auto_overtake_return_clear_timer = 0.0
      self.auto_overtake_return_wait_timer = 0.0
      self.auto_overtake_in_progress = False
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_in_progress = False
      return

    hold = self.ev4_auto_lane_hold > 0. or below_lane_change_speed or remote or self.turn_desire_state
    if hold or self._vehicle_navi_junction_overtake_blocked(carstate, carrotMan, atc_valid=atc_valid) or \
       self._atc_blocks_auto_overtake(carrotMan, self._pre_lane_distances()[0]):
      if self.auto_overtake_return_pending or self.auto_overtake_return_in_progress:
        self.ev4_return_progress = (int(ReturnGate.HOLD if hold else ReturnGate.ROUTE), self.auto_overtake_return_wait_timer, 0.)
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      self.auto_overtake_return_clear_timer = 0.0
      return

    if self.lane_change_state != LaneChangeState.off or self.ssikssik_lane_change_count > 0:
      return

    pulse_frames = max(int(0.5 / DT_MDL), int((self.laneChangeDelay + 0.5) / DT_MDL))

    if self.auto_overtake_return_pending:
      lane, count = self._second_lane_position(carstate)
      # A completed pass from lane 3 should not immediately move us back out of lane 2.
      if not self.autoOvertakeReturnEnabled or (lane >= 2 and self._second_lane_road(carstate, count)):
        self.auto_overtake_return_pending = False
        self.auto_overtake_return_wait_timer = 0.0
        self.auto_overtake_return_clear_timer = 0.0
        return
      self.auto_overtake_return_wait_timer += DT_MDL
      gate = self._auto_overtake_return_gate(carstate, modeldata, radarState, check_rear_approach=True)
      if gate == ReturnGate.CLEAR:
        self.auto_overtake_return_clear_timer += DT_MDL
      else:
        self.auto_overtake_return_clear_timer = 0.0

      waited = self.auto_overtake_return_wait_timer >= AUTO_OVERTAKE_RETURN_MIN_WAIT_S
      ready = waited and self.auto_overtake_return_clear_timer >= AUTO_OVERTAKE_RETURN_CLEAR_S
      if gate == ReturnGate.CLEAR:
        gate = ReturnGate.QUEUED if ready else ReturnGate.DWELL if waited else ReturnGate.MINIMUM
      self.ev4_return_progress = (int(gate), self.auto_overtake_return_wait_timer, self.auto_overtake_return_clear_timer)
      if ready:
        self.ssikssik_lane_change_count = pulse_frames
        self.ssikssik_blinker_state = BLINKER_RIGHT
        self.auto_overtake_return_pending = False
        self.auto_overtake_return_in_progress = True
        self.auto_overtake_return_wait_timer = 0.0
        self.auto_overtake_return_clear_timer = 0.0
      return

    if route_blocks_overtake or bus_lane_blocked or not self._overtake_lane_confirmed(carstate, allow_blue_dashed=gyeongbu_off_hours):
      self.auto_overtake_slow_timer = self.auto_overtake_fast_timer = self.auto_overtake_left_clear_timer = 0.0
      self.auto_overtake_fast_track_id = -1
      return

    if self.auto_overtake_cooldown > 0.0 or self.auto_overtake_in_progress or self.auto_overtake_return_in_progress:
      return

    v_cruise_ms = self._pass_cruise_ms(carstate)
    # Keep configured cruise eligibility, but account for active speed caps when judging a slow lead.
    pass_speed = min(v_cruise_ms, curve_speed_kph(carrotMan) * CV.KPH_TO_MS)
    lead_one = getattr(radarState, "leadOne", None)
    lead_active = bool(lead_one is not None and getattr(lead_one, "status", False))
    if self.ev4_lane_checks:
      lead_active = self._ev4_pass_in_range(lead_one, carstate.vEgo)
      if getattr(carrotMan, "desiredSource", "") in ("hda", "cam", "hda_section", "section", "school"):
        cap = getattr(carrotMan, "desiredSpeed", 0)
        if 0 < cap <= 250:
          pass_speed = min(pass_speed, cap * CV.KPH_TO_MS)

    min_cruise_ms = float(self.autoOvertakeMinSpeedKph) * CV.KPH_TO_MS
    speed_ratio = max(0.5, min(0.98, 1.0 - float(self.autoOvertakeSpeedDropPct) * 0.01))
    slow_time_s = float(self.autoOvertakeSlowTime)
    cooldown_s = float(self.autoOvertakeCooldown)

    too_slow_for_overtake = self._too_slow_to_pass(carstate.vEgo, v_cruise_ms)
    # A lead already at or above the curve cap cannot be passed under that cap.
    lead_passable = pass_speed >= v_cruise_ms or getattr(lead_one, "vLead", math.inf) < pass_speed
    slow_candidate = (v_cruise_ms >= min_cruise_ms and lead_active and lead_passable and not too_slow_for_overtake and
                      carstate.vEgo <= pass_speed * speed_ratio + 1e-6)
    if slow_candidate:
      self.auto_overtake_slow_timer += DT_MDL
    else:
      self.auto_overtake_slow_timer = 0.0

    # Pre-emptive overtake: when approaching a radar-confirmed lead much slower than cruise on a highway,
    # overtake immediately after brief confirmation and vision+radar left-lane safety verification.
    fast_diff_kph = int(getattr(self, "autoOvertakeFastSpeedDiffKph", 0))
    fast_candidate = False
    if fast_diff_kph > 0 and self._controlled_access_road(carstate) and \
       v_cruise_ms >= min_cruise_ms and not too_slow_for_overtake and \
       lead_active and bool(getattr(lead_one, "radar", False)):
      track_id = int(getattr(lead_one, "radarTrackId", -1))
      d_rel = float(getattr(lead_one, "dRel", 0.0) or 0.0)
      v_lead = float(getattr(lead_one, "vLead", 0.0) or 0.0)
      a_lead = float(getattr(lead_one, "aLeadK", 0.0) or 0.0)
      fast_diff_ms = float(fast_diff_kph) * CV.KPH_TO_MS
      min_lead_ms = AUTO_OVERTAKE_FAST_MIN_LEAD_SPEED_KPH * CV.KPH_TO_MS
      fast_candidate = (
        track_id >= 0 and math.isfinite(d_rel) and math.isfinite(v_lead) and math.isfinite(a_lead) and
        AUTO_OVERTAKE_FAST_MIN_DIST_M <= d_rel <= AUTO_OVERTAKE_FAST_MAX_DIST_M and
        v_lead >= min_lead_ms and a_lead >= AUTO_OVERTAKE_FAST_MIN_LEAD_ACCEL_MPS2 and
        (pass_speed - v_lead) >= fast_diff_ms - 1e-6 and
        carstate.vEgo >= v_lead - 5.0 * CV.KPH_TO_MS
      )
      if fast_candidate:
        if track_id != self.auto_overtake_fast_track_id:
          self.auto_overtake_fast_track_id = track_id
          self.auto_overtake_fast_timer = 0.0
        self.auto_overtake_fast_timer += DT_MDL
      else:
        self.auto_overtake_fast_timer = 0.0
        self.auto_overtake_fast_track_id = -1
    else:
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_fast_track_id = -1

    if (slow_candidate or fast_candidate) and self._auto_overtake_left_safe(carstate, modeldata, radarState):
      self.auto_overtake_left_clear_timer += DT_MDL
    else:
      self.auto_overtake_left_clear_timer = 0.0

    left_clear = self.auto_overtake_left_clear_timer + 1e-6 >= (self.drive_profile.lane_clear_s if self.ev4_lane_checks else AUTO_OVERTAKE_LEFT_CLEAR_S)
    fast_ready = left_clear and self.auto_overtake_fast_timer + 1e-6 >= AUTO_OVERTAKE_FAST_CONFIRM_S
    slow_ready = left_clear and self.auto_overtake_slow_timer + 1e-6 >= slow_time_s
    if self.ev4_lane_checks:
      if fast_ready or slow_ready:
        self.ev4_pass_diagnostic = 6
      elif not (slow_candidate or fast_candidate):
        self.ev4_pass_diagnostic = 2
      elif self.auto_overtake_left_clear_timer > 0:
        self.ev4_pass_diagnostic = 4
      elif (getattr(carstate, "ev4RearDiagnostic", 0) == 5 and getattr(carstate, "ev4RearObjectClear", 0) == 0 and
            not getattr(carstate, "ev4RearDisplayActive", False) and getattr(carstate, "leftRearLongDist", None) == 0 and
            getattr(carstate, "tbtRearInputsAvailable", False) and self._left_traffic_clear(carstate, modeldata, radarState)):
        continuous = self._diagnostic_last is not None and 0 <= now - self._diagnostic_last <= .15
        self._diagnostic_last = now
        self._diagnostic_clear = (previous_diagnostic if continuous else 0.) + DT_MDL
        timed = self.auto_overtake_fast_timer + 1e-6 >= AUTO_OVERTAKE_FAST_CONFIRM_S or self.auto_overtake_slow_timer + 1e-6 >= slow_time_s
        self.ev4_pass_diagnostic = 5 if self._diagnostic_clear + 1e-6 >= .8 and timed else 4
      else:
        self.ev4_pass_diagnostic = 3
    if fast_ready or slow_ready:
      self.ssikssik_lane_change_count = pulse_frames
      self.ssikssik_blinker_state = BLINKER_LEFT
      self.auto_overtake_slow_timer = 0.0
      self.auto_overtake_fast_timer = 0.0
      self.auto_overtake_left_clear_timer = 0.0
      if not self.ev4_lane_checks or slow_ready:
        self.auto_overtake_fast_track_id = -1
      self.auto_overtake_near_junction = self._vehicle_navi_junction_overtake_blocked(carstate, carrotMan)
      self.auto_overtake_fast_triggered = fast_ready and not slow_ready
      self.auto_overtake_in_progress = True
      self.auto_overtake_return_pending = False
      self.auto_overtake_return_in_progress = False
      self.auto_overtake_cooldown = cooldown_s

  def _ev4_lane_risk(self, cs, radar, left, radar_valid):
    """Recheck the executing side even after the initiating lamp or route cue drops."""
    side = self.left if left else self.right
    name = "left" if left else "right"
    # Retain the ordinary lever's confirmed receding-car release only while that evidence is continuous.
    self.ev4_receding_at_start &= side.bsd_rear_receding
    blind = getattr(cs, name + "Blindspot", False) or getattr(cs, name + "BlindspotOem", False)
    if ((blind and not self.ev4_receding_at_start) or getattr(cs, name + "BlindspotOnnx", False) or
        side.rear_ttc_approaching or
        (getattr(cs, "tbtRearInputsAvailable", False) and getattr(cs, "tbt" + name.title() + "RearBlocked", False))):
      return True
    if not radar_valid or radar_fault(radar):
      return False
    for track in adjacent_tracks(radar, name.title()):
      distance, relative = getattr(track, "dRel", math.nan), getattr(track, "vRel", math.nan)
      if not (math.isfinite(distance) and math.isfinite(relative)):
        continue
      if distance < 0.:
        if relative > 0. and self._auto_lane_rear_blocked(distance, relative):
          return True
      elif distance + min(0., relative) * FRONT_PREDICT_SEC < FRONT_GAP_MIN_M:
        return True
    return False

  @staticmethod
  def _inside_original_lane(model):
    lines = getattr(model, "laneLines", ())
    if len(lines) < 3 or not len(lines[1].y) or not len(lines[2].y):
      return False
    left, right = lines[1].y[0], lines[2].y[0]
    return math.isfinite(left) and math.isfinite(right) and left < -LaneCrossing.NEAR_M and right > LaneCrossing.NEAR_M

  def _ev4_lane_veto(self, cs, radar, model, radar_valid):
    if self.lane_change_state != LaneChangeState.laneChangeStarting or not self.ev4_lane_watch:
      return BLINKER_NONE
    left = self.lane_change_direction == LaneChangeDirection.left
    # Once near the boundary the model may relabel the lines on the next frame.
    # Never re-arm mid-move, even if the line moves back or the driver releases.
    if cs.steeringPressed or self.crossing.since >= 0. or not self._inside_original_lane(model):
      self.ev4_lane_watch = False
    elif cs.canValid and self._ev4_lane_risk(cs, radar, left, radar_valid):
      return BLINKER_LEFT if left else BLINKER_RIGHT
    return BLINKER_NONE

  def _cancel_lane_change_by_countersteer(self, carstate, atc_valid, atc_now):
    """Driver countersteer ends the lane change and every automatic request that would restart it."""
    if self.fork_cancel is not None and atc_valid and self.fork_cancel.opposed(carstate, self.fork_cancel.fork):
      self.fork_cancel.cancel(self.fork_cancel.fork, self.driver_blinker_state)
    self._cancel_lane_change(atc_now)

  def _cancel_lane_change(self, atc_now):
    if self.atc_pre_lane_move:
      self.atc_pre_lane_cancel_time = atc_now
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_state = LaneChangeState.off
    self.blinker_ignore = True
    if self.merge_lane_change_in_progress or self.merge_left_pending:
      self.merge_lane_change_in_progress = False
      self.merge_left_pending = False
      self.merge_left_driver_handled = True
      self.merge_left_wait_timer = 0.0
      self.merge_left_clear_timer = 0.0
      self.ssikssik_lane_change_count = 0
    if self.keep_right_in_progress:
      self.keep_right_in_progress = False
      self.keep_right_lane1_timer = 0.0
      self.keep_right_clear_timer = 0.0
      self.keep_right_cooldown = max(self.keep_right_cooldown, float(self.keepRightLaneTime), KEEP_RIGHT_CANCEL_COOLDOWN_S)
      self.ssikssik_lane_change_count = 0

  def _auto_overtake_driver_veto(self, carstate) -> int:
    """Driver countersteer against a requested or executing automatic pass/return; returns the vetoed side.

    Like the ATC veto, it applies from the queued request through the end of the change. The side is
    known before the FSM sets a direction, and a vetoed pass or return is not retried by itself.
    """
    if self.lane_change_state == LaneChangeState.off and self.ssikssik_lane_change_count <= 0:
      return BLINKER_NONE
    if self.auto_overtake_in_progress:
      side, opposed = BLINKER_LEFT, carstate.steeringTorque < 0
    elif self.auto_overtake_return_in_progress:
      side, opposed = BLINKER_RIGHT, carstate.steeringTorque > 0
    else:
      return BLINKER_NONE
    if not (carstate.steeringPressed and opposed):
      return BLINKER_NONE
    self._cancel_auto_overtake()
    return side

  def _cancel_auto_overtake(self):
    self.auto_overtake_in_progress = False
    self.auto_overtake_fast_triggered = False
    self.auto_overtake_return_pending = False
    self.auto_overtake_return_in_progress = False
    self.auto_overtake_return_wait_timer = 0.0
    self.auto_overtake_return_clear_timer = 0.0
    self.overtake_start_lane = (0, 0)
    if not self.ev4_lane_checks:
      # EV4 instead holds automatic lanes for 60 s and re-arms early once the traffic has changed.
      self.auto_overtake_cooldown = float(self.autoOvertakeCooldown)
    # Free the shared pulse for new requests, but keep checking an opposite lamp against the vetoed side
    # for the rest of its lifetime, as before the veto (an unverified lamp then still needs torque).
    if self.ssikssik_lane_change_count > 0:
      self.vetoed_pulse_side = self.ssikssik_blinker_state
      self.vetoed_pulse_frames = self.ssikssik_lane_change_count
    self.ssikssik_lane_change_count = 0

  def _update_centerline_return_guard(self, carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                                      carrotMan, driver_enabled, stalk_press, remote):
    self.centerline_guard_cooldown = max(0.0, self.centerline_guard_cooldown - DT_MDL)

    if not self.auto_lane_allowed or not self.centerlineReturnGuard or driver_enabled or stalk_press != BLINKER_NONE or \
       not lateral_active or trailer_maneuver_blocked or below_lane_change_speed or \
       remote or self.turn_desire_state or \
       getattr(carrotMan, "atcType", "") not in ("", "none", "none prepare", "straight", "straight prepare"):
      self.centerline_wrong_way_timer = 0.0
      self.centerline_return_active = False
      return

    left_yellow = (int(getattr(carstate, "leftLaneLine", 0)) // 10) == 2
    right_yellow = (int(getattr(carstate, "rightLaneLine", 0)) // 10) == 2

    if self.lane_change_state != LaneChangeState.off:
      if not right_yellow:
        self.centerline_return_active = False
      return

    self.centerline_return_active = False
    if right_yellow and not left_yellow:
      self.centerline_wrong_way_timer += DT_MDL
    else:
      self.centerline_wrong_way_timer = 0.0

    right_clear = (not self.right.side_object_detected) and (self.right.bsd_hold_counter == 0) and \
                  (not carstate.rightBlindspot) and (getattr(self.right, "lane_width", 0.0) >= 2.2)
    if self.centerline_wrong_way_timer >= 1.5 and self.centerline_guard_cooldown <= 0.0 and \
       self.ssikssik_lane_change_count == 0 and right_clear:
      self.ssikssik_lane_change_count = int(0.2 / DT_MDL)
      self.ssikssik_blinker_state = BLINKER_RIGHT
      self.centerline_wrong_way_timer = 0.0
      self.centerline_return_active = True
      self.centerline_guard_cooldown = 10.0

  def _reset_merge_left_state(self, *, keep_driver_handled=False):
    self.merge_left_approach_seen = False
    self.merge_left_last_dist = 9999.0
    self.merge_left_approach_lost_timer = 0.0
    if not keep_driver_handled:
      self.merge_left_driver_handled = False
    self.merge_left_pending = False
    self.merge_lane_change_in_progress = False
    self.merge_left_wait_timer = 0.0
    self.merge_left_clear_timer = 0.0
    self.merge_left_early_timer = 0.0

  def _update_merge_left_lane_change(self, carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                                     carrotMan, driver_enabled, stalk_press, remote, driver_st=BLINKER_NONE):
    self.merge_left_cooldown = max(0.0, self.merge_left_cooldown - DT_MDL)

    if not self.auto_lane_allowed or not self.vehicleNaviJunctionAssist:
      self._reset_merge_left_state()
      return

    executing_lc = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    same_side_lamp_echo = (executing_lc and self.merge_lane_change_in_progress and
                           stalk_press == BLINKER_NONE and driver_st == BLINKER_LEFT)
    driver_cancel = (driver_enabled and not same_side_lamp_echo) or stalk_press != BLINKER_NONE

    controlled_access = self._controlled_access_road(carstate)
    cruise_enabled = bool(getattr(getattr(carstate, "cruiseState", None), "enabled", False))
    if not lateral_active or trailer_maneuver_blocked or not cruise_enabled:
      self._reset_merge_left_state()
      return

    jtype = int(getattr(carstate, "vehicleNaviJunctionType", 0))
    jside = int(getattr(carstate, "vehicleNaviJunctionSide", 0))
    jdist = float(getattr(carstate, "vehicleNaviJunctionDistance", 0.0))
    merge_from_left = (jtype == 2 and jside == 1)
    approaching_tollgate = (
      int(getattr(carrotMan, "xTurnInfo", -1) or -1) == 6 and
      0.0 < float(getattr(carrotMan, "xDistToTurn", 0.0) or 0.0) <= MERGE_LEFT_TOLLGATE_BLOCK_DIST_M
    )

    if driver_cancel:
      # Driver manually intervened during the merge approach or pending window: never stack an automatic move.
      near_or_pending = (
        self.merge_left_pending or self.merge_lane_change_in_progress or
        (merge_from_left and jdist <= MERGE_LEFT_DRIVER_GUARD_DIST_M) or
        (self.merge_left_approach_seen and self.merge_left_last_dist <= MERGE_LEFT_DRIVER_GUARD_DIST_M)
      )
      self.merge_left_pending = False
      self.merge_lane_change_in_progress = False
      self.merge_left_wait_timer = 0.0
      self.merge_left_clear_timer = 0.0
      if near_or_pending:
        self.merge_left_driver_handled = True
        self.merge_left_approach_seen = False
        self.merge_left_last_dist = 9999.0
      return

    # Track approaching a right-side ramp merge onto the mainline (mainline merges from our left: side == 1).
    if merge_from_left and controlled_access:
      self.merge_left_approach_lost_timer = 0.0
      if MERGE_LEFT_PASS_DIST_M < jdist <= MERGE_LEFT_APPROACH_MAX_DIST_M:
        if jdist > MERGE_LEFT_DRIVER_GUARD_DIST_M + 30.0:
          self.merge_left_driver_handled = False
        self.merge_left_approach_seen = True
        self.merge_left_last_dist = min(self.merge_left_last_dist, jdist)
      elif jdist <= MERGE_LEFT_PASS_DIST_M:
        if self.merge_left_approach_seen and not self.merge_left_driver_handled and \
           not self.merge_left_pending and not self.merge_lane_change_in_progress and \
           self.merge_left_cooldown <= 0.0:
          self.merge_left_pending = True
          self.merge_left_wait_timer = 0.0
          self.merge_left_clear_timer = 0.0
        self.merge_left_approach_seen = False
        self.merge_left_last_dist = 9999.0
    elif self.merge_left_approach_seen:
      # Fast pass-through where junction disappears right after approaching <= 15 m without publishing 0 m.
      if self.merge_left_last_dist <= MERGE_LEFT_DROP_PASS_DIST_M and controlled_access:
        if not self.merge_left_driver_handled and not self.merge_left_pending and \
           not self.merge_lane_change_in_progress and self.merge_left_cooldown <= 0.0:
          self.merge_left_pending = True
          self.merge_left_wait_timer = 0.0
          self.merge_left_clear_timer = 0.0
        self.merge_left_approach_seen = False
        self.merge_left_last_dist = 9999.0
        self.merge_left_approach_lost_timer = 0.0
      else:
        self.merge_left_approach_lost_timer += DT_MDL
        if self.merge_left_approach_lost_timer >= MERGE_LEFT_APPROACH_LOST_S:
          self.merge_left_approach_seen = False
          self.merge_left_last_dist = 9999.0
          self.merge_left_approach_lost_timer = 0.0
          self.merge_left_driver_handled = False
    elif not self.merge_left_pending and not self.merge_lane_change_in_progress:
      self.merge_left_driver_handled = False

    v_kph = float(getattr(carstate, "vEgo", 0.0)) * 3.6
    early_dist = min(MERGE_LEFT_EARLY_MAX_DIST_M, max(MERGE_LEFT_EARLY_MIN_DIST_M, v_kph / 3.6 * MERGE_LEFT_EARLY_ARM_S))
    early = (
      not self.merge_left_pending and merge_from_left and controlled_access and self.merge_left_approach_seen and
      MERGE_LEFT_PASS_DIST_M < jdist <= early_dist and not self.merge_left_driver_handled and
      not self.merge_lane_change_in_progress and self.merge_left_cooldown <= 0.0
    )
    if not early:
      self.merge_left_early_timer = 0.0
    if not self.merge_left_pending and not early:
      return

    if self.merge_left_pending:
      self.merge_left_wait_timer += DT_MDL
    if (self.merge_left_pending and self.merge_left_wait_timer >= MERGE_LEFT_WAIT_MAX_S) or \
       not controlled_access or self.laneChangeNeedTorque != 0 or \
       approaching_tollgate or self._atc_blocks_merge_left(carrotMan, self._pre_lane_distances()[0]):
      self.merge_left_pending = False
      self.merge_left_wait_timer = 0.0
      self.merge_left_clear_timer = 0.0
      self.merge_left_early_timer = 0.0
      return

    in_tunnel = bool(getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False))
    waiting_atc_left_pre = (
      self.lane_change_state == LaneChangeState.preLaneChange and
      self.lane_change_direction == LaneChangeDirection.left and
      not driver_enabled
    )
    if below_lane_change_speed or remote or self.turn_desire_state or in_tunnel or \
       (self.lane_change_state != LaneChangeState.off and not waiting_atc_left_pre) or \
       self.ssikssik_lane_change_count > 0 or getattr(carstate, "steeringPressed", False):
      self.merge_left_clear_timer = 0.0
      self.merge_left_early_timer = 0.0
      return

    # Only move left from the rightmost/merge lane when left lane is open, dashed/allowed, and completely clear.
    in_rightmost_lane = self._is_last_lane(self.right)
    left_line_allowed = self.left.lane_line_info_mod in (0, 5)
    left_safe = (
      in_rightmost_lane and
      self.left.lane_change_available and
      left_line_allowed and
      not getattr(carstate, "leftBlindspot", False) and
      not self.left.rear_far_blocked and
      not self.left.rear_ttc_blocked
    )
    if early:
      self.merge_left_early_timer = self.merge_left_early_timer + DT_MDL if left_safe else 0.0
      fire = self.merge_left_early_timer >= MERGE_LEFT_EARLY_CONFIRM_S
    else:
      self.merge_left_clear_timer = self.merge_left_clear_timer + DT_MDL if left_safe else 0.0
      fire = self.merge_left_clear_timer >= MERGE_LEFT_CLEAR_CONFIRM_S

    if fire:
      self.merge_left_early_timer = 0.0
      self.merge_left_approach_seen = False
      self.merge_left_last_dist = 9999.0
      pulse_frames = max(int(0.5 / DT_MDL), int((self.laneChangeDelay + 0.5) / DT_MDL))
      self.ssikssik_lane_change_count = pulse_frames
      self.ssikssik_blinker_state = BLINKER_LEFT
      self.merge_left_pending = False
      self.merge_lane_change_in_progress = True
      self.merge_left_clear_timer = 0.0
      self.merge_left_cooldown = MERGE_LEFT_COOLDOWN_S

  def _junction_blocks_keep_right(self, carstate, carrotMan) -> bool:
    frw_info = int(getattr(carstate, "vehicleNaviFrwInfo", 0) or 0)
    jtype = int(getattr(carstate, "vehicleNaviJunctionType", 0) or 0)
    jdist = float(getattr(carstate, "vehicleNaviJunctionDistance", 0.0) or 0.0)
    if jtype not in (1, 2) and carrotMan is not None:
      jtype = int(getattr(carrotMan, "vehicleNaviJunctionType", 0) or 0)
      jdist = float(getattr(carrotMan, "vehicleNaviJunctionDistance", 0.0) or 0.0)
    return frw_info > 0 or (jtype in (1, 2) and 0.0 <= jdist <= 500.0)

  def _in_highway_lane1(self, carstate, modeldata) -> bool:
    """True when ego is confirmed in the leftmost lane (Lane 1) of a multi-lane highway."""
    if not (self.right.lane_available or self.right.edge_available):
      return False
    nav_lane, nav_count = self._navi_lane_position(carstate)
    if nav_count >= 2:
      return nav_lane == 1
    if not self._is_last_lane(self.left):
      return False
    if self.left.dist_to_edge > 0.0 and self.left.dist_to_edge >= KEEP_RIGHT_LEFT_MAX_EDGE_M:
      return False
    if modeldata is not None:
      lane_probs = getattr(modeldata, "laneLineProbs", None)
      if lane_probs is not None and len(lane_probs) >= 4 and float(lane_probs[0]) >= KEEP_RIGHT_LEFT_MAX_PROB:
        return False
    return True

  def _second_lane_road(self, cs, count, *, timed_return=False):
    if not self.second_lane_enabled or self.keepRightLaneTime <= 0:
      return False
    # Only the timed return may use a two-lane mainline. Require both lane counts, including on arrival.
    if count == 2:
      if not timed_return or cs.vehicleNaviMappedLaneCount != 2:
        return False
    elif count < 3 or cs.vehicleNaviMappedLaneCount not in (0, count):
      return False
    return (cs.vehicleNaviControlledAccessRoad and (cs.vehicleNaviMainline or cs.vehicleNaviExpresswayMainline) and
            not cs.vehicleNaviCurveIsRamp)

  def _second_lane_position(self, cs) -> tuple[int, int]:
    lane, count = self._navi_lane_position(cs)
    if count > 0:
      return lane, count
    if (not self.drive_profile.lane_clear_s or self.drive_profile.hyundai_wrapped_nav or
        not getattr(cs, "canValid", False) or getattr(cs, "vehicleNaviCurrentLane", 0) or
        getattr(cs, "vehicleNaviLaneCount", 0)):
      return 0, 0
    mapped = int(getattr(cs, "vehicleNaviMappedLaneCount", 0) or 0)
    est = self.lane_position
    if (2 <= mapped < 15 and est.source == "sensor" and 0.75 <= est.confidence <= 1.0 and
        est.total_lanes == mapped and 1 <= est.current_lane <= mapped):
      return est.current_lane, mapped
    return 0, 0

  def _update_second_lane(self, cs, model, nav, radar, enabled, driver_busy):
    """Queue just one step. Recheck its origin and clearance until the FSM actually starts."""
    lane, count = self._second_lane_position(cs)
    left = lane > 2
    direction = BLINKER_LEFT if left else BLINKER_RIGHT
    queued = self.second_lane_queued
    now = time.monotonic()
    road = self._second_lane_road(cs, count, timed_return=True)
    continuous = 0 <= now - self.second_lane_last <= .15
    # A single lane-index flicker must not unlock another step after crossing.
    if (not continuous or not enabled or not road or not self.second_lane_expected or
        self.lane_change_state != LaneChangeState.off or (lane != 2 and self.second_lane_expected != (lane, count))):
      self.second_lane_arrival = None
    elif self.second_lane_arrival is None:
      self.second_lane_arrival = now
    elif now - self.second_lane_arrival >= 1.:
      self.second_lane_expected = None
    eligible = (
      road and lane != 2 and self.auto_lane_allowed and enabled and not driver_busy and
      self.laneChangeNeedTorque == 0 and cs.cruiseState.enabled and not self.desire_disable_count and
      math.isfinite(cs.vEgo) and cs.vEgo >= KEEP_RIGHT_MIN_SPEED_KPH * CV.KPH_TO_MS and not self.ev4_auto_lane_hold and
      not self.keep_right_cooldown and not self.turn_desire_state and not self.next_lane_change and
      not (cs.steeringPressed or cs.brakePressed or cs.gasPressed or cs.cruiseCancelState or
           cs.steerFaultTemporary or cs.steerFaultPermanent or cs.vehicleSensorsInvalid) and
      str(cs.gearShifter) == 'drive' and not cs.naviTunnel and not cs.naviRoundabout and
      not self._junction_blocks_keep_right(cs, nav) and
      not self._atc_blocks_auto_overtake(nav, self._pre_lane_distances()[0]) and
      not self._right_exit_blocks_left_overtake(cs, nav) and not cs.vehicleNaviTurnDistanceUnconfirmed and
      not (0 < cs.vehicleNaviTurnDistance <= ATC_PRE_LANE_MAX_DIST_M and cs.vehicleNaviTurnInfo not in (-1, 9)) and
      not (self.auto_overtake_return_pending or self.auto_overtake_return_in_progress or self.auto_overtake_in_progress or
           self.merge_lane_change_in_progress or self.merge_left_pending or self.keep_right_in_progress) and
      (not self.second_lane_expected or self.second_lane_expected == (lane, count)) and
      (self.lane_change_state == LaneChangeState.off or (queued and self.lane_change_state == LaneChangeState.preLaneChange)) and
      (self.ssikssik_lane_change_count == 0 if not queued else
       self.ssikssik_lane_change_count > 0 and self.ssikssik_blinker_state == direction)
    )
    if not eligible or self.second_lane_origin != (lane, count) or not continuous:
      self.second_lane_since = now
      self.second_lane_clear = None
    self.second_lane_last = now
    self.second_lane_origin = (lane, count) if eligible else None
    stamp = getattr(cs, 'laneLineInfoMonoTime', 0) * 1e-9
    indices = (0, 1) if left else (2, 3)
    clear = (
      eligible and not self.second_lane_expected and now - self.second_lane_since >= self.keepRightLaneTime and
      stamp > 0 and 0 <= now - stamp < .35 and cs.tbtRearInputsAvailable and radar is not None and not radar_fault(radar) and
      len(model.laneLineProbs) == 4 and all(AUTO_OVERTAKE_RETURN_MIN_LANE_PROB <= model.laneLineProbs[i] <= 1. for i in indices) and
      (cs.leftLaneLine if left else cs.rightLaneLine) in (10, 15) and
      not (cs.leftBlindspotOem if left else cs.rightBlindspotOem) and target_front_clear(radar, left=left) and
      (not left or not self._bus_lane_overtake_status(cs, nav)[0]) and
      (self._auto_overtake_left_safe(cs, model, radar, passing=False) if left else self._auto_overtake_return_right_safe(cs, model, radar))
    )
    if not clear:
      self.second_lane_clear = None
    elif self.second_lane_clear is None:
      self.second_lane_clear = now
    ready = clear and now - self.second_lane_clear >= KEEP_RIGHT_CLEAR_S
    if queued and not ready:
      self.ssikssik_lane_change_count = 0
      self.second_lane_queued = False
      if self.lane_change_state == LaneChangeState.preLaneChange:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
    elif ready and not queued:
      self.ssikssik_lane_change_count = int((self.laneChangeDelay + .5) / DT_MDL)
      self.ssikssik_blinker_state = direction
      self.second_lane_queued = True

  def _update_keep_right_lane(self, carstate, modeldata, lateral_active, below_lane_change_speed,
                              trailer_maneuver_blocked, carrotMan, radarState, driver_enabled,
                              stalk_press, remote, driver_st=BLINKER_NONE):
    self.keep_right_cooldown = max(0.0, self.keep_right_cooldown - DT_MDL)

    if self.second_lane_enabled and not self.keep_right_in_progress:
      self.keep_right_lane1_timer = self.keep_right_clear_timer = 0.
      return
    if not self.auto_lane_allowed or self.keepRightLaneTime <= 0:
      self.keep_right_lane1_timer = 0.0
      self.keep_right_clear_timer = 0.0
      self.keep_right_in_progress = False
      return

    executing_lc = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    same_side_lamp_echo = (executing_lc and self.keep_right_in_progress and
                           stalk_press == BLINKER_NONE and driver_st == BLINKER_RIGHT)
    driver_cancel = (driver_enabled and not same_side_lamp_echo) or stalk_press != BLINKER_NONE

    cruise_enabled = bool(getattr(getattr(carstate, "cruiseState", None), "enabled", False))
    if driver_cancel:
      if self.keep_right_in_progress:
        self.keep_right_cooldown = max(self.keep_right_cooldown, float(self.keepRightLaneTime), KEEP_RIGHT_CANCEL_COOLDOWN_S)
      self.keep_right_lane1_timer = 0.0
      self.keep_right_clear_timer = 0.0
      self.keep_right_in_progress = False
      return

    if not lateral_active or trailer_maneuver_blocked or not cruise_enabled or \
       not self._controlled_access_road(carstate) or self.laneChangeNeedTorque != 0:
      self.keep_right_lane1_timer = 0.0
      self.keep_right_clear_timer = 0.0
      self.keep_right_in_progress = False
      return

    if self.ev4_auto_lane_hold > 0. or below_lane_change_speed or carstate.vEgo < KEEP_RIGHT_MIN_SPEED_KPH * CV.KPH_TO_MS or \
       remote or self.turn_desire_state or \
       self._junction_blocks_keep_right(carstate, carrotMan) or \
       self._atc_blocks_auto_overtake(carrotMan, self._pre_lane_distances()[0]):
      self.keep_right_lane1_timer = 0.0
      self.keep_right_clear_timer = 0.0
      return

    if self.lane_change_state != LaneChangeState.off or self.ssikssik_lane_change_count > 0 or \
       self.keep_right_in_progress or self.auto_overtake_in_progress or \
       self.auto_overtake_return_pending or self.auto_overtake_return_in_progress or \
       self.merge_lane_change_in_progress:
      self.keep_right_clear_timer = 0.0
      return

    if self.keep_right_cooldown > 0.0:
      self.keep_right_lane1_timer = 0.0
      self.keep_right_clear_timer = 0.0
      return

    if self._in_highway_lane1(carstate, modeldata):
      self.keep_right_lane1_timer += DT_MDL
    elif self.left.lane_available:
      # Clearly no longer in Lane 1 (a left lane exists).
      self.keep_right_lane1_timer = 0.0
      self.keep_right_clear_timer = 0.0
      return
    else:
      # Decay gently on transient perception flickers instead of losing accumulated time.
      self.keep_right_lane1_timer = max(0.0, self.keep_right_lane1_timer - 2.0 * DT_MDL)
      self.keep_right_clear_timer = 0.0
      return

    if self.keep_right_lane1_timer < float(self.keepRightLaneTime):
      self.keep_right_clear_timer = 0.0
      return

    if self._auto_overtake_return_right_safe(carstate, modeldata, radarState):
      self.keep_right_clear_timer += DT_MDL
    else:
      self.keep_right_clear_timer = 0.0

    if self.keep_right_clear_timer >= KEEP_RIGHT_CLEAR_S:
      pulse_frames = max(int(0.5 / DT_MDL), int((self.laneChangeDelay + 0.5) / DT_MDL))
      self.ssikssik_lane_change_count = pulse_frames
      self.ssikssik_blinker_state = BLINKER_RIGHT
      self.keep_right_in_progress = True
      self.keep_right_clear_timer = 0.0

  @staticmethod
  def _controlled_access_road(carstate):
    return bool(getattr(carstate, "vehicleNaviControlledAccessRoad", False) or getattr(carstate, "naviMotorway", False) or
                getattr(carstate, "vehicleNaviCurveRoadAllowed", False))

  @staticmethod
  def _navi_lane_position(cs) -> tuple[int, int]:
    """Return validated (current_lane, lane_count) from stock navi (1..count), else (0, 0)."""
    if not getattr(cs, "canValid", False):
      return 0, 0
    lane = int(getattr(cs, "vehicleNaviCurrentLane", 0) or 0)
    count = int(getattr(cs, "vehicleNaviLaneCount", 0) or 0)
    if 1 <= lane <= count < 15:
      return lane, count
    return 0, 0

  def _navi_confirms_last_lane(self, cs, side: SideState) -> bool:
    lane, count = self._navi_lane_position(cs)
    if count <= 0:
      return False
    return lane == (1 if side is self.left else count)

  def _effective_highway_lane_position(self, cs) -> tuple[int, int]:
    """Return stock navi (lane, count) first, else high-confidence multi-sensor fallback."""
    lane, count = self._navi_lane_position(cs)
    if count > 0:
      return lane, count
    est = self.lane_position
    if est.confidence >= 0.65 and est.total_lanes >= 2 and 1 <= est.current_lane <= est.total_lanes:
      return est.current_lane, est.total_lanes
    return 0, 0

  def _effective_city_lane_position(self, cs) -> tuple[int, int]:
    """Return stock navi (lane, count) first, else anchored sensor fallback (>= 0.75) when stock camera lane data is absent."""
    lane, count = self._navi_lane_position(cs)
    if count > 0:
      return lane, count
    if getattr(cs, "vehicleNaviCurrentLane", 0) or getattr(cs, "vehicleNaviLaneCount", 0):
      return 0, 0
    est = self.lane_position
    if est.source == "sensor" and est.confidence >= 0.75 and est.total_lanes >= 2 and 1 <= est.current_lane <= est.total_lanes:
      return est.current_lane, est.total_lanes
    return 0, 0

  _atc_pre_lane_distance = staticmethod(freeway_prep_distance)

  def _right_exit_blocks_left_overtake(self, cs, nav):
    if not self._controlled_access_road(cs):
      return False
    atc_type = str(getattr(nav, "atcType", "") or "").removesuffix(" prepare")
    if atc_type not in ("fork right", "atc right", "fork"):
      return False
    lane, count = self._effective_highway_lane_position(cs)
    configured_dist, _ = self._pre_lane_distances()
    # Reserve room to regain the exit lane after passing, plus time for the pass itself.
    prep_after_pass = self._atc_pre_lane_distance(
      count - lane + 1, base_distance=max(float(configured_dist), ATC_PRE_LANE_MAX_DIST_M))
    distance = float(getattr(nav, "xDistToTurn", 0.0) or 0.0)
    return 0 < distance <= prep_after_pass + max(0.0, cs.vEgo) * LANE_CHANGE_TIME_MAX

  def _atc_pre_lane_direction(self, carstate, carrotMan, lateral_active, pre_lane_enabled, max_distance=ATC_PRE_LANE_MAX_DIST_M):
    """Side to move toward ahead of a freeway fork/exit, or BLINKER_NONE once already in the last lane there."""
    if not pre_lane_enabled or not lateral_active or max_distance <= 0 or not self._controlled_access_road(carstate):
      return BLINKER_NONE
    atc_type = str(getattr(carrotMan, "atcType", ""))
    if atc_type.endswith(" canceled"):
      return BLINKER_NONE
    base = atc_type[:-len(" prepare")] if atc_type.endswith(" prepare") else atc_type
    if base not in ATC_LANE_CHANGE_TYPES:
      return BLINKER_NONE
    left = base in ("fork left", "atc left")
    lane, count = self._effective_highway_lane_position(carstate)
    if count and lane == (1 if left else count):
      return BLINKER_NONE
    if not count and self._is_last_lane(self.left if left else self.right):
      return BLINKER_NONE

    if not 0 < float(getattr(carrotMan, "xDistToTurn", 0) or 0) <= float(max_distance):
      return BLINKER_NONE
    return BLINKER_LEFT if left else BLINKER_RIGHT

  def _freeway_pre_lane_progress(self, carstate, modeldata, nav):
    # Observe the physical crossing even after the lane-change FSM finishes or drops to off.
    # Keep the evidence through brief gaps in navigation, lane numbers and dashed markings.
    if self.freeway_pre_lane_side == BLINKER_NONE:
      return
    self.freeway_pre_lane_remaining -= max(0.0, carstate.vEgo) * DT_MDL
    distance = nav.xDistToTurn
    fork_active = nav.atcType.removesuffix(" prepare") in ATC_LANE_CHANGE_TYPES
    if fork_active:
      self.freeway_pre_lane_closest = min(self.freeway_pre_lane_closest, max(0.0, distance))
    new_target = not fork_active or distance > self.freeway_pre_lane_closest + ATC_PRE_LANE_EXIT_MARGIN_M
    if self.freeway_pre_lane_remaining < -ATC_PRE_LANE_EXIT_MARGIN_M and new_target:
      self.freeway_pre_lane_side = BLINKER_NONE
      self.freeway_pre_lane_start = None
      self.freeway_pre_lane_retry = False
    elif self.freeway_pre_lane_start is not None:
      self.freeway_pre_lane_crossing.update(modeldata, self.freeway_pre_lane_side == BLINKER_LEFT)

  def _previous_freeway_lane_crossed(self, lane, direction):
    start = self.freeway_pre_lane_start
    if self.freeway_pre_lane_side != direction or start is None:
      return True
    if not lane or not start or self.freeway_pre_lane_crossing.since < 0.0:
      return False
    return lane < start if direction == BLINKER_LEFT else lane > start

  def _update_atc_bsd_block(self, carstate, nav_side, now):
    # Keep the veto through a short warning dropout or loss of the navigation request.
    oem_bsd = (False, getattr(carstate, "leftBlindspotOem", False), getattr(carstate, "rightBlindspotOem", False))
    for direction, until in self.atc_bsd_block_until.items():
      if oem_bsd[direction] and (direction == nav_side or now < until):
        self.atc_bsd_block_until[direction] = max(until, now + ATC_OEM_BSD_CLEAR_S)

  def _observe_city_boundaries(self, model, now, valid):
    # A parking strip may have a plausible width but only one visible line.
    continuous = self.city_boundary_time is not None and 0 < now - self.city_boundary_time <= 2 * DT_MDL
    self.city_boundary_time = now
    probs = getattr(model, "laneLineProbs", ())
    # On a crossing even the current lane can disappear. One weak outer
    # line alone must not disable ordinary direct city guidance.
    lost = valid and len(probs) == 4 and all(0. <= p < .5 for p in probs)
    count = self.city_no_line_frames if continuous else 0
    self.city_no_line_frames = min(count + 1, CITY_LANE_BOUNDARY_FRAMES) if lost else 0
    for side, i in enumerate((0, 2)):
      # After a crossing, one noisy frame or a line across the road
      # cannot establish that the divider on this side has returned.
      if self.city_no_line_frames == CITY_LANE_BOUNDARY_FRAMES:
        self.city_recovery[side] = CITY_LANE_BOUNDARY_FRAMES
      elif self.city_recovery[side]:
        remaining = self.city_recovery[side] if continuous else CITY_LANE_BOUNDARY_FRAMES
        divider = valid and len(probs) == 4 and 0.5 <= probs[side + 1] <= 1.0
        self.city_recovery[side] = remaining - 1 if divider else CITY_LANE_BOUNDARY_FRAMES
      count = self.city_boundary_frames[side] if continuous else 0
      seen = valid and len(probs) == 4 and 0.5 <= probs[i] <= 1.0 and 0.5 <= probs[i + 1] <= 1.0
      self.city_boundary_frames[side] = min(count + 1, CITY_LANE_BOUNDARY_FRAMES) if seen else 0

  def _city_pre_lane_direction(self, cs, nav, radar, enabled, max_distance=CITY_PRE_LANE_MAX_DIST_M):
    turn = getattr(nav, "atcType", "")
    if turn not in ("turn left prepare", "turn right prepare", "turn left", "turn right"):
      self.city_pre_lane_start = 0
      return BLINKER_NONE
    left = turn.startswith("turn left")
    direction = BLINKER_LEFT if left else BLINKER_RIGHT
    stock_lane, stock_count = self._navi_lane_position(cs)
    lane, count = self._effective_city_lane_position(cs)
    dist = float(getattr(nav, "xDistToTurn", 0) or 0)
    min_dist = 0.0 if turn.endswith(" prepare") else CITY_PRE_LANE_MIN_DIST_M
    if not (enabled and max_distance > 0 and count > 0 and not self._controlled_access_road(cs) and
            getattr(nav, "xTurnInfo", 0) == direction and min_dist < dist <= float(max_distance) and
            lane != (1 if left else count)):
      return BLINKER_NONE

    if (self.ev4_lane_checks and not stock_count and
        self.lane_change_state not in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) and
        self.city_boundary_frames[0 if left else 1] < CITY_LANE_BOUNDARY_FRAMES):
      return BLINKER_NONE

    # Another move in this direction requires progress beyond the lane that started the last one.
    if (left and self.city_pre_lane_start < 0 and lane >= -self.city_pre_lane_start or
        not left and self.city_pre_lane_start > 0 and lane <= self.city_pre_lane_start):
      return BLINKER_NONE
    side = self._get_selected_side(direction)
    line_time = cs.laneLineInfoMonoTime * 1e-9
    blindspot = cs.leftBlindspot if left else (cs.rightBlindspot or cs.tbtRightRearBlocked)
    # On EV4 city right turns where navi confirms another same-direction lane on the right (lane < count),
    # dusk/night dashed dividers (20/25) cannot be oncoming yellow centerlines.
    allowed_city_lines = (10, 15, 20, 25) if (self.ev4_lane_checks and not left and stock_count > 0 and stock_lane < stock_count) else (10, 15)
    if (not cs.tbtRearInputsAvailable or blindspot or side.bsd_hold_counter or side.side_object_detected or
        not side.lane_available or not side.lane_change_available or side.lane_line_info_raw not in allowed_city_lines or
        line_time <= 0 or not 0 <= time.monotonic() - line_time < .35 or not target_front_clear(radar, left=left) or
        cs.naviTunnel or cs.naviRoundabout or cs.steeringPressed or cs.cruiseCancelState or
        cs.steerFaultTemporary or cs.steerFaultPermanent or str(cs.gearShifter) != "drive"):
      return BLINKER_NONE
    return direction

  def _update_atc_blinker(self, carrotMan, driver_blinker_state, remote=None, pre_lane_direction=BLINKER_NONE, *, nav_allowed=True):
    atc_type = carrotMan.atcType if nav_allowed else "none"
    if not nav_allowed:
      pre_lane_direction = BLINKER_NONE
    atc_blinker_state = BLINKER_NONE

    # Consume rejected app commands so a fresh BSD frame cannot replay them. Keep turn guidance.
    if not self.auto_lane_allowed:
      if carrotMan.carrotCmd == "LANECHANGE":
        self.ssikssik_cmd_index_last = carrotMan.carrotCmdIndex
      remote = None
      pre_lane_direction = BLINKER_NONE
      if atc_type not in ("turn left", "turn right"):
        atc_type = ""

    if self.tesla_auto_signals and self._auto_app_direction:
      atc_blinker_state = self._auto_app_direction
    elif self.ssikssik_lane_change_count > 0:
      atc_blinker_state = self.ssikssik_blinker_state
    elif not self.tesla_auto_signals and remote in ('laneLeft', 'laneRight'):
      self.ssikssik_lane_change_count = int(0.2 / DT_MDL)
      self.ssikssik_blinker_state = BLINKER_LEFT if remote == 'laneLeft' else BLINKER_RIGHT
      atc_blinker_state = self.ssikssik_blinker_state
    elif not self.tesla_auto_signals and carrotMan.carrotCmdIndex != self.ssikssik_cmd_index_last and carrotMan.carrotCmd == "LANECHANGE":
      self.ssikssik_cmd_index_last = carrotMan.carrotCmdIndex
      self.ssikssik_lane_change_count = int(0.2 / DT_MDL)
      self.ssikssik_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
      atc_blinker_state = self.ssikssik_blinker_state
    elif atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ("fork left", "fork right", "atc left", "atc right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    elif pre_lane_direction != BLINKER_NONE:
      if self.atc_active != 2:
        atc_blinker_state = pre_lane_direction
        self.atc_active = 1
    else:
      self.atc_active = 0

    # 충돌 시 ATC 무효
    self.atc_lamp_conflict = BLINKER_NONE
    if driver_blinker_state != BLINKER_NONE and atc_blinker_state != BLINKER_NONE and driver_blinker_state != atc_blinker_state:
      atc_blinker_state = BLINKER_NONE
      self.atc_active = 2
      self.atc_lamp_conflict = driver_blinker_state
    if (driver_blinker_state != BLINKER_NONE and self.vetoed_pulse_frames > 0 and
        self.vetoed_pulse_side != BLINKER_NONE and driver_blinker_state != self.vetoed_pulse_side):
      # A countersteer-cancelled pass/return keeps its echo check even when new guidance points the same way as the lamp,
      # but must not latch atc_active and block that guidance.
      self.atc_lamp_conflict = driver_blinker_state

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.tesla_auto_signals and self._auto_app_direction and self.lane_change_state not in (
      LaneChangeState.off, LaneChangeState.preLaneChange
    ):
      # The FSM now owns execution. Keep the side for torque cancellation, not a second request.
      atc_desire_enabled = False

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # 타입 변경 1프레임 무시
    if self.atc_type != atc_type and not (self.tesla_auto_signals and self._auto_app_direction):
      atc_desire_enabled = False
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  def _update_auto_app_request(self, carstate, lateral_active, ssikssik_man, remote, driver_st, stalk_press):
    new_command = ssikssik_man.carrotCmdIndex != self.ssikssik_cmd_index_last and ssikssik_man.carrotCmd == "LANECHANGE"
    if new_command:
      # Consume even rejected commands: recovery must never execute an old App action.
      self.ssikssik_cmd_index_last = ssikssik_man.carrotCmdIndex
    requested = (BLINKER_LEFT if remote == "laneLeft" else BLINKER_RIGHT if remote == "laneRight" else
                 BLINKER_LEFT if new_command and ssikssik_man.carrotArg == "LEFT" else
                 BLINKER_RIGHT if new_command and ssikssik_man.carrotArg == "RIGHT" else BLINKER_NONE)
    waiting = self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
    now = time.clock_gettime(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
    permitted = (self.auto_lane_allowed and lateral_active and carstate.canValid and not carstate.trailerConnected and
                 not getattr(carstate, "vehicleSensorsInvalid", False) and
                 str(getattr(carstate, "gearShifter", "drive")) == "drive" and
                 carstate.turnSignalDriverValid and not driver_st and not stalk_press and
                 not self._manual_signal_direction and not (carstate.leftBlinker and carstate.rightBlinker) and
                 (not waiting or carstate.vEgo >= LANE_CHANGE_SPEED_MIN) and self.desire_disable_count == 0)
    self._auto_app_wait += DT_MDL if self._auto_app_direction and waiting else 0.0
    expired = waiting and self._auto_app_direction and (
      self._auto_app_wait >= AUTO_APP_WAIT_S or now >= self._auto_app_deadline)
    if not permitted or expired:
      if self._auto_app_direction and not driver_st:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
      self._auto_app_direction = BLINKER_NONE
    if (requested and permitted and not self._auto_app_direction and
        self.lane_change_state == LaneChangeState.off and not self.auto_signal_request_id):
      self._auto_app_direction, self._auto_app_wait = requested, 0.0
      self._auto_app_deadline = now + AUTO_APP_WAIT_S

  def _recognised_yellow(self, side, camera_raw, now_ns, changing=False):
    """HDA1 CCNC cameras send no lane colour (camera_raw // 10 == 0: 'no info', which LaneLineCheck 0 allows). With
    CcncLaneTypeDetection on, a yellow the recogniser confirmed in the last RECOGNISED_YELLOW_HOLD_NS blocks like the
    camera's yellow; a fresh white clears it. A camera colour (HDA2) always wins. Only the colour is used: feeding the
    recogniser's solid/dashed into lane_line_info would fire lane_line_info_edge_detect, a lane-change start trigger.
    While a blinker is on or a change is pending (``changing``) a live hold is kept alive, like the cluster's: the
    recogniser drops heads under 0.9 confidence then, and letting the hold run out would start the waiting change over
    the yellow line (review 11-18). An expired hold is never brought back."""
    _, color = lane_marking.current(self.lane_marking, side, now_ns)
    if color == 'yellow':
      self.recognised_yellow_ns[side] = now_ns
    elif color == 'white':
      self.recognised_yellow_ns[side] = None
    seen = self.recognised_yellow_ns[side]
    if changing and seen is not None and 0 <= now_ns - seen <= RECOGNISED_YELLOW_HOLD_NS:
      seen = self.recognised_yellow_ns[side] = now_ns
    return (self.lane_type_on and camera_raw // 10 == 0 and seen is not None and
            0 <= now_ns - seen <= RECOGNISED_YELLOW_HOLD_NS)

  def _process_sides(self, carstate, modeldata, radarState):
    # geometry (좌/우)
    # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
    self.left.update_lane_geometry(
      modeldata.laneLines[0], modeldata.laneLineProbs[0],
      modeldata.laneLines[1],
      modeldata.roadEdges[0],
      cur_prob=modeldata.laneLineProbs[1],
    )
    # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
    self.right.update_lane_geometry(
      modeldata.laneLines[3], modeldata.laneLineProbs[3],
      modeldata.laneLines[2],
      modeldata.roadEdges[1],
      cur_prob=modeldata.laneLineProbs[2],
    )

    # lane line info (HUD용 raw는 기존대로 leftLaneLine/rightLaneLine)
    self.left.update_lane_line_info(carstate.leftLaneLine)
    self.right.update_lane_line_info(carstate.rightLaneLine)

    # BSD 설정
    ignore_bsd = (self.laneChangeBsd < 0)

    # obstacles
    v_ego = carstate.vEgo
    left_rear = SideState.rear_release_distance(carstate.leftLongDist, carstate.leftRearLongDist, carstate.leftBlindspotOnnx)
    right_rear = SideState.rear_release_distance(carstate.rightLongDist, carstate.rightRearLongDist, carstate.rightBlindspotOnnx)
    left_far_clear = self.ev4_lane_checks and _ev4_far_clear(carstate, left=True)
    right_far_clear = self.ev4_lane_checks and _ev4_far_clear(carstate, left=False)
    self.left.update_obstacles(v_ego, radarState.leadLeft, carstate.leftBlindspot, ignore_bsd,
                               bsd_hold_sec=2.0, radar_objects=radarState.leadsLeft, rear_dist=left_rear,
                               raw_rear_dist=carstate.leftRearLongDist,
                               raw_rear_lat=getattr(carstate, "leftRearLatDist", 0.0),
                               far_clear=left_far_clear)
    self.right.update_obstacles(v_ego, radarState.leadRight, carstate.rightBlindspot, ignore_bsd,
                                bsd_hold_sec=2.0, radar_objects=radarState.leadsRight, rear_dist=right_rear,
                                raw_rear_dist=carstate.rightRearLongDist,
                                raw_rear_lat=getattr(carstate, "rightRearLatDist", 0.0),
                                far_clear=right_far_clear)

    # compute available (include BSD+object)
    if self.crossing.since >= 0.0:  # crossed: left/right now name other lines, a held yellow belonged to the old one
      self.recognised_yellow_ns = {'left': None, 'right': None}
    now_ns = time.monotonic_ns()
    changing = bool(getattr(carstate, 'leftBlinker', False) or getattr(carstate, 'rightBlinker', False) or
                    self.lane_change_state != LaneChangeState.off)
    left_yellow = self._recognised_yellow('left', self.left.lane_line_info_raw, now_ns, changing)
    right_yellow = self._recognised_yellow('right', self.right.lane_line_info_raw, now_ns, changing)
    if self.laneLineCheck >= 1:
      left_line_ok = self.left.lane_line_info_mod in (0, 5)
      right_line_ok = self.right.lane_line_info_mod in (0, 5)
    else:
      # Hyundai lane color: 0 none, 1 white, 2 yellow, 3 blue. Only yellow blocks a lane change.
      # On controlled-access highways at dusk/night, Hyundai/Kia/Genesis cameras frequently read
      # interior white dashed dividers as 20/25. Keep city roads strictly guarded (yellow curbs/centerlines).
      controlled = self._controlled_access_road(carstate)
      nav_lane, nav_count = self._navi_lane_position(carstate)
      left_dashed_interior = (
        controlled and self.left.lane_line_info_raw in (20, 25) and (
          (nav_count > 0 and nav_lane > 1) or
          (nav_count == 0 and self.left.lane_available and self.left.edge_available)
        )
      )
      right_dashed_interior = (
        self.right.lane_line_info_raw in (20, 25) and
        (controlled or (self.ev4_lane_checks and nav_count > 0 and nav_lane < nav_count))
      )
      left_line_ok = (self.left.lane_line_info_raw // 10 != 2 or left_dashed_interior) and not left_yellow
      right_line_ok = (self.right.lane_line_info_raw // 10 != 2 or right_dashed_interior) and not right_yellow
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)

    self.left.update_triggers()
    self.right.update_triggers()

    # externally readable
    self.lane_change_available_left = self.left.lane_change_available
    self.lane_change_available_right = self.right.lane_change_available
    self._update_lane_position(carstate, modeldata, radarState)

  def _update_lane_position(self, carstate, modeldata, radarState):
    nav_lane, nav_count = self._navi_lane_position(carstate)
    left_edge_m = 0.0
    right_edge_m = 0.0
    cur_lane_w = HybridLaneEstimator.DEFAULT_LANE_W
    try:
      road_edges = getattr(modeldata, "roadEdges", None)
      if road_edges and len(road_edges) >= 2:
        if road_edges[0] is not None and len(road_edges[0].y) > 0:
          left_edge_m = abs(float(road_edges[0].y[0]))
        if road_edges[1] is not None and len(road_edges[1].y) > 0:
          right_edge_m = abs(float(road_edges[1].y[0]))
      lane_lines = getattr(modeldata, "laneLines", None)
      lane_probs = getattr(modeldata, "laneLineProbs", None)
      if lane_lines and lane_probs and len(lane_lines) >= 3 and len(lane_probs) >= 3:
        if (lane_lines[1] is not None and lane_lines[2] is not None and
            float(lane_probs[1]) >= 0.4 and float(lane_probs[2]) >= 0.4 and
            len(lane_lines[1].y) > 0 and len(lane_lines[2].y) > 0):
          w = abs(float(lane_lines[2].y[0]) - float(lane_lines[1].y[0]))
          if 2.7 <= w <= 4.5:
            cur_lane_w = w
    except (AttributeError, IndexError, TypeError, ValueError):
      pass

    controlled = self._controlled_access_road(carstate)
    left_raw = self.left.lane_line_info_raw
    right_raw = self.right.lane_line_info_raw
    left_solid = is_solid_lane_line(left_raw)
    right_solid = is_solid_lane_line(right_raw)
    # Yellow dashed (20/25) is never a highway median; tunnel/dusk white solid lines can also
    # read as yellow solid (21) while vision clearly sees both an adjacent left lane and edge.
    left_line_yellow = (
      (left_raw // 10 == 2) and left_solid and
      not (controlled and self.left.lane_available and self.left.edge_available)
    )
    left_leads = list(getattr(radarState, "leadsLeft", ()) or ()) + list(getattr(radarState, "leadsLeft2", ()) or ())
    right_leads = list(getattr(radarState, "leadsRight", ()) or ()) + list(getattr(radarState, "leadsRight2", ()) or ())

    self.lane_position = self.lane_estimator.update(
        navi_current_lane=nav_lane,
        navi_lane_count=nav_count,
        mapped_lane_count=getattr(carstate, "vehicleNaviMappedLaneCount", 0),
        external_lane_count=getattr(self, "_external_lane_count", 0),
        controlled=controlled,
        lane_width_m=cur_lane_w,
        left_road_edge_m=left_edge_m,
        right_road_edge_m=right_edge_m,
        left_lane_available=bool(self.left.lane_available or self.left.edge_available),
        right_lane_available=bool(self.right.lane_available or self.right.edge_available),
        left_line_yellow=left_line_yellow,
        left_line_blue=controlled and (left_raw // 10 == 3),
        left_line_solid=left_solid,
        right_line_solid=right_solid,
        left_line_dashed=(left_raw in (10, 15, 30, 35)) or (controlled and left_raw in (20, 25)),
        right_line_dashed=(right_raw in (10, 15, 30, 35)) or (controlled and right_raw in (20, 25)),
        left_blindspot=bool(getattr(carstate, "leftBlindspot", False)),
        right_blindspot=bool(getattr(carstate, "rightBlindspot", False)),
        left_radar_leads=left_leads,
        right_radar_leads=right_leads,
        v_ego=float(getattr(carstate, "vEgo", 0.0)),
    )

  def _get_selected_side(self, blinker_state: int) -> SideState:
    return self.left if blinker_state == BLINKER_LEFT else self.right

  @staticmethod
  def _is_last_lane(side: SideState) -> bool:
    return side.lane_exist_count.counter <= 0 and not side.lane_change_available_geom

  def update(self, carstate, modeldata, lateral_active, lane_change_prob, carrotMan, radarState, *,
             indicator_valid=False, indicator_curvature=None, assistant_valid=False, turn_hold_allowed=False, turn_pose=None,
             indicator_yaw_rate=None, atc_valid=False, commanded_lamps=0, long_active=False, carstate_updated=True):
    self.frame += 1
    self.ev4_cancel_reason = 0
    self._update_params_periodic()
    # Keep masking our lamps, but never promote cached lamp feedback to a new driver request.
    if not carstate_updated or not indicator_valid:
      self.tbt_lane_signal = False
      self.bluetooth_lane_signal = BLINKER_NONE
    self._update_rear_gaps(carstate, radarState)
    # A transient BSD loss inhibits new requests, without interrupting an ongoing crossing.
    crossing = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    self.auto_lane_allowed = self.has_rear_bsm and (
      not self.require_live_bsm or crossing or (carstate.canValid and getattr(carstate, 'tbtRearInputsAvailable', False)))
    if not self.auto_lane_allowed:
      self.ssikssik_lane_change_count = 0
      self.ssikssik_blinker_state = BLINKER_NONE
      self.auto_lane_change_enable = False
    if self.boundary_indicator_supported:
      indicator_now = time.monotonic()
      # Reset parking maneuver evidence while CANCEL is latched. Keep updating
      # lamp isolation so an OEM one-touch tail cannot become a steering request.
      lamp_busy = getattr(carstate, 'cruiseCancelState', False) or self.lane_change_state in (
        LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      self.boundary_indicator.update(indicator_now, carstate, modeldata,
        enabled=self.boundary_indicator_enabled, valid=indicator_valid,
        # Navigation preparation is not driver intent. Reserve only an executing
        # lane-change maneuver; model desire probabilities also predict manual moves.
        busy=lamp_busy)
      if self.model_indicator.active and self.model_indicator.active.source == 'manual' and not self.boundary_indicator_enabled:
        self.model_indicator.active = None
      self.model_indicator.update(indicator_now, carstate, modeldata,
        valid=indicator_valid, lateral_active=lateral_active,
        desire_enabled=self.model_desire_indicator_enabled, path_enabled=self.model_path_indicator_enabled,
        busy=lamp_busy,
        isolation=self.boundary_indicator, manual_edge=self.boundary_indicator.request_direction, command_curvature=indicator_curvature,
        feedback=read_json(HOLD_PATH, {}) if self.model_indicator.active else None,
        manual_turn_enabled=self.manual_turn_indicator_enabled, yaw_rate=indicator_yaw_rate,
        manual_minimum=self.manual_indicator_minimum)

    elif self.boundary_indicator.blocked or not self.boundary_indicator.initialized:
      # Expire a voice-owned lamp mask without enabling PE-only geometry observation.
      self.boundary_indicator.update(time.monotonic(), carstate, modeldata, enabled=False, valid=assistant_valid, busy=False)

    # counts
    self.ssikssik_lane_change_count = max(0, self.ssikssik_lane_change_count - 1)
    if self.second_lane_queued and not self.ssikssik_lane_change_count:
      # Drop expired ownership before another automatic request can take the pulse.
      self.second_lane_queued = False
      self.second_lane_origin = self.second_lane_clear = None
      if self.lane_change_state == LaneChangeState.preLaneChange:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
    self.vetoed_pulse_frames = max(0, self.vetoed_pulse_frames - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    trailer_maneuver_blocked = carstate.trailerConnected

    previously_crossed = self.crossing.since >= 0.
    prev_lane_change_state = self.lane_change_state
    previous_direction = self.lane_change_direction
    normal_finish = self.ev4_manual_bsd_start = False
    self.ev4_change_end = 0
    wait_reason = WaitReason.none
    overtake_completed = False
    second_lane_admitted = False
    second_lane_right_admitted = False
    lever_decided_turn = False

    # per-side compute (좌/우 모두)
    self._external_lane_count = (
      int(getattr(carrotMan, "atcLaneCount", 0) or 0)
      if (atc_valid and getattr(carrotMan, "externalRouteActive", False) and
          not getattr(carrotMan, "vehicleNaviAtcActive", False))
      else 0
    )
    self._process_sides(carstate, modeldata, radarState)
    if trailer_maneuver_blocked:
      self.left.lane_change_available = False
      self.right.lane_change_available = False
      self.lane_change_available_left = False
      self.lane_change_available_right = False
      self.auto_lane_change_enable = False
      self.next_lane_change = False
      self.desireLog = "TRAILER:MANEUVER_BLOCKED"

    # desire state from model
    self._check_desire_state(modeldata, carstate, self.maneuver_type)

    # blinkers
    driver_input_valid = not self.kick_supported or indicator_valid and carstate.canValid
    nav_allowed = navigation_allowed(carrotMan, carstate, indicator_valid and long_active)
    highway_distance, city_distance = self._pre_lane_distances()
    freeway = self._controlled_access_road(carstate)
    prep_limit = highway_distance if freeway else city_distance
    pre_lane_enabled = nav_allowed and prep_limit > 0
    position = self.lane_position
    # Native CAN receipts use the system boot clock, including suspend time.
    opening_ns = getattr(carstate, 'vehicleNaviForkLaneOpeningMonoTime', 0) if self.ev4_lane_checks else 0
    stock_preparing = (pre_lane_enabled and freeway and atc_valid and getattr(carrotMan, 'vehicleNaviAtcActive', False) and
                       carrotMan.atcType in ('fork left prepare', 'fork right prepare'))
    stock_fork = self.ev4_lane_checks and (opening_ns or getattr(carstate, 'vehicleNaviForkLaneHold', False) or stock_preparing)
    stock_now_ns = time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)) if stock_fork else 0
    lane_satisfied = False
    keep_pending_prep = False
    if atc_valid and prev_lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      sensor_conf = position.confidence * 100 if position.source == 'sensor' else 0
      lane_satisfied = atc_lane_change_unneeded(carstate, carrotMan, sensor_lane=position.current_lane,
                                                sensor_count=position.total_lanes, stock_now_ns=stock_now_ns,
                                                confidence_percent=sensor_conf)
      if self.ev4_lane_checks:
        lane_satisfied |= ev4_late_atc_move(carstate, carrotMan, repeat=self.next_lane_change)
      if pre_lane_enabled and not lane_satisfied:
        plan = atc_prep_plan(carstate, carrotMan, freeway=freeway, max_distance=prep_limit,
                             stock_now_ns=stock_now_ns, delay=self.laneChangeDelay,
                             sensor_lane=position.current_lane, sensor_count=position.total_lanes,
                             confidence_percent=sensor_conf)
        lane_satisfied = plan is not None and plan.wait
        # A timing hold must not turn a pending request into a new first attempt.
        # Keep its crossing and cancellation history, but block admission below.
        keep_pending_prep = (plan is not None and plan.wait and plan.changes > 0 and self.atc_pre_lane_move and
                             self.prev_desire_enabled and self.atc_type == carrotMan.atcType and
                             not (self.next_lane_change and self.atc_repeat_crossed))
    city_eff_lane, city_eff_count = self._effective_city_lane_position(carstate)
    stock_city_side = (city_signal_direction(carstate, carrotMan, city_distance > 0, city_distance,
                                             effective_lane=city_eff_lane, effective_count=city_eff_count)
                       if nav_allowed and self.city_lane_signal_enabled else BLINKER_NONE)
    allow_tbt_lane = nav_allowed and not (lane_satisfied or stock_city_side or self.city_lane_signal.request_ns or
                                         self.city_lane_signal.blocked_direction)
    driver_st, driver_changed, driver_enabled = self._update_driver_blinker(
      carstate, valid=driver_input_valid, allow_tbt_lane=allow_tbt_lane)
    physical_stalk_press = self._update_stalk(carstate, valid=driver_input_valid)
    stalk_press = (physical_stalk_press if self.kick_supported and getattr(carstate, 'turnSignalDriverValid', False)
                   else self.boundary_indicator.filter_lamp(physical_stalk_press))
    lever = getattr(carstate, "blinkerLever", 0)
    (driver_st, driver_changed, driver_enabled,
     physical_stalk_press, stalk_press, lever) = self.signal_echo.filter(
      carstate, self.external_lane_signal and not self.kick_model and not self.tesla_auto_signals,
      driver_st, driver_changed, driver_enabled, physical_stalk_press, stalk_press, lever)
    if stalk_press != BLINKER_NONE:
      if (stalk_press == self.last_press_side and lever != LEVER_LATCHED and
          (self.frame - self.last_press_frame) * DT_MDL <= DOUBLE_TAP_S + 1e-6):
        self.double_tap_side = stalk_press
      self.last_press_side, self.last_press_frame = stalk_press, self.frame
    ev4_driver_stalk = False
    if self.ev4_lane_checks:
      ev4_driver_stalk = (
        driver_enabled and carstate.canValid and (
          physical_stalk_press == driver_st or (lever != 0 and self.last_press_side == driver_st) or
          (getattr(carstate, "turnSignalDriverValid", False) and
           getattr(carstate, "turnSignalDriverDirection", 0) == driver_st)
        )
      )
      # Filter a new, unconfirmed lamp during the BSD veto until that lamp
      # goes dark or the driver actually presses its lever.
      if self.atc_bsd_echo_side != driver_st or ev4_driver_stalk:
        self.atc_bsd_echo_side = BLINKER_NONE
      if driver_changed and driver_enabled and not ev4_driver_stalk and time.monotonic() < self.atc_bsd_block_until[driver_st]:
        self.atc_bsd_echo_side = driver_st
      if self.atc_bsd_echo_side != BLINKER_NONE:
        driver_st = BLINKER_NONE
        driver_changed = driver_enabled = False
    if self.fork_cancel is not None:
      self.fork_cancel.update(carrotMan, carstate, lateral_active, atc_valid, indicator_valid and carstate.canValid,
                              physical_stalk_press, driver_st, commanded_lamps, time.monotonic())
      if atc_valid and self.fork_cancel.confirm_left:
        pre_lane_enabled = False
      if driver_st and driver_st in (self.fork_cancel.side, self.fork_cancel.tail):
        driver_st = BLINKER_NONE
        driver_enabled = driver_changed = False
    forced_turn = self.lever_forced_turn.update(lever, getattr(carstate, "blinkerLamp", 0))
    if self.lever_wait.update(self.laneChangeLeverWait, stalk_press, lever, driver_st, self.lane_change_state,
                              self.laneChangeDelay):
      driver_enabled = driver_changed = False  # one-touch request timed out: ignore the lamp until it goes dark
    remote = self.bluetooth_commands.read(allowed=(self.auto_lane_allowed and lateral_active and carstate.canValid and
      not below_lane_change_speed and not trailer_maneuver_blocked))
    wheel_event = getattr(carstate, "teslaWheelLaneEvent", 0)
    if wheel_event and self.tesla_wheel_supported and abs(wheel_event) > getattr(self, "last_wheel_event", 0):
      self.last_wheel_event = abs(wheel_event)
      age = time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)) - abs(wheel_event)
      if (not remote and lateral_active and carstate.canValid and not below_lane_change_speed and not trailer_maneuver_blocked
          and not driver_enabled and not stalk_press and not lever and 0 <= age < 150_000_000):
        remote = "laneRight" if wheel_event > 0 else "laneLeft"
    # Separate authenticated voice intent; never synthesize physical remote events,
    # steering torque or turn-signal acknowledgement. All normal FSM gates remain.
    assistant_direction = None
    try:
      voice_side = self.assistant_lane.active.get('direction') if self.assistant_lane.active else None
      opposite_torque = carstate.steeringPressed and ((voice_side == 'left' and carstate.steeringTorque < 0) or
                                                     (voice_side == 'right' and carstate.steeringTorque > 0))
      owned_signal = self.assistant_lane.signal_id
      raw_lamps = int(carstate.leftBlinker) | (int(carstate.rightBlinker) << 1)
      expected_lamps = (BLINKER_LEFT if voice_side == 'left' else BLINKER_RIGHT) if owned_signal else BLINKER_NONE
      if owned_signal and raw_lamps and raw_lamps != expected_lamps and not (lever or physical_stalk_press):
        # Unexplained opposite/hazard feedback must not re-enter the FSM as a driver request.
        self.boundary_indicator.own(time.monotonic(), raw_lamps)
        driver_st = BLINKER_NONE
        driver_changed = driver_enabled = False
      signal_driver_busy = not self.tesla_auto_signals and (
        (raw_lamps and raw_lamps != expected_lamps) or
        ((lever or physical_stalk_press) and not self.assistant_lane.own_tap(carstate)))
      assistant_state = {
        'valid': self.auto_lane_allowed and assistant_valid and carstate.canValid and not getattr(carstate, 'vehicleSensorsInvalid', True),
        'lateral_active': lateral_active, 'drive': str(getattr(carstate, 'gearShifter', '')) == 'drive',
        'trailer': trailer_maneuver_blocked, 'speed': v_ego,
        'phase': {LaneChangeState.off: 'off', LaneChangeState.preLaneChange: 'preLaneChange',
                  LaneChangeState.laneChangeStarting: 'laneChangeStarting', LaneChangeState.laneChangeFinishing: 'laneChangeFinishing'
                  }.get(self.lane_change_state, 'unknown'),
        'driver_busy': bool(driver_enabled or stalk_press or opposite_torque),
        'indicator_driver_busy': signal_driver_busy,
        'driver_override': bool(stalk_press or opposite_torque or (owned_signal and signal_driver_busy)),
        'other_request': bool(remote or self.desire_disable_count or self.turn_desire_state or self.turn_direction != TurnDirection.none or
                              (nav_allowed and carrotMan.atcType not in ('', 'none', 'none prepare', 'straight', 'straight prepare')) or
                              (carrotMan.carrotCmd == 'LANECHANGE' and carrotMan.carrotCmdIndex != self.ssikssik_cmd_index_last)),
      }
      for side_name, side_value in (('left', self.left), ('right', self.right)):
        assistant_state[side_name] = {'available': side_value.lane_change_available and side_value.lane_change_available_geom,
                                     'blindspot': bool((getattr(carstate, side_name + 'Blindspot', True) and not side_value.bsd_rear_receding) or
                                                      side_value.bsd_hold_counter or
                                                      side_value.side_object_detected)}
      assistant_direction, cancel_voice = self.assistant_lane.before(assistant_state)
      if cancel_voice:
        self.ssikssik_lane_change_count = 0
        self._auto_app_direction = BLINKER_NONE
        if self.lane_change_state == LaneChangeState.preLaneChange:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
      if assistant_direction:
        remote = 'laneLeft' if assistant_direction == 'left' else 'laneRight'
    except (OSError, ValueError, TypeError, KeyError):
      # A failed intent/status channel cannot take down the model loop.
      assistant_direction = None
    if self.tesla_auto_signals:
      self._update_auto_app_request(carstate, lateral_active, carrotMan, remote, driver_st, stalk_press)
    # Before the EV4 guard and _update_auto_overtake, which would otherwise clear a request pressed
    # together with a lever, or a waiting one, without the countersteer cleanup and cooldown.
    cancel_auto_overtake = self._auto_overtake_driver_veto(carstate)
    risk_side = BLINKER_NONE
    if self.ev4_lane_checks:
      # Both modeld validity flags require fresh car controls and radar. ATC additionally needs navigation.
      risk_side = self._ev4_lane_veto(carstate, radarState, modeldata, assistant_valid or atc_valid)
      self._guard_ev4_auto_lane(carstate, radarState, assistant_valid or atc_valid,
                                ev4_driver_stalk or stalk_press != BLINKER_NONE or bool(remote),
                                vetoed_side=cancel_auto_overtake or risk_side)
    route_blocks_overtake = self.autoOvertakeEnabled and atc_valid and self._right_exit_blocks_left_overtake(carstate, carrotMan)
    self._update_auto_overtake(carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                               carrotMan, radarState, driver_enabled, stalk_press, remote, driver_st=driver_st,
                               modeldata=modeldata, route_blocks_overtake=route_blocks_overtake, atc_valid=atc_valid)
    self._update_merge_left_lane_change(carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                                        carrotMan, driver_enabled, stalk_press, remote, driver_st=driver_st)
    self._update_keep_right_lane(carstate, modeldata, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                                 carrotMan, radarState, driver_enabled, stalk_press, remote, driver_st=driver_st)
    if self.second_lane_enabled or self.second_lane_queued:
      self._update_second_lane(carstate, modeldata, carrotMan, radarState,
                               atc_valid and lateral_active and not below_lane_change_speed and not trailer_maneuver_blocked,
                               driver_enabled or physical_stalk_press or stalk_press != BLINKER_NONE or remote or lever)
    self._update_centerline_return_guard(carstate, lateral_active, below_lane_change_speed, trailer_maneuver_blocked,
                                         carrotMan, driver_enabled, stalk_press, remote)
    pre_lane_direction = self._atc_pre_lane_direction(carstate, carrotMan, lateral_active, pre_lane_enabled, highway_distance)
    if self.ev4_lane_checks:
      self._observe_city_boundaries(modeldata, time.monotonic(), atc_valid and getattr(carstate, "canValid", False))
    city_direction = self._city_pre_lane_direction(
      carstate, carrotMan, radarState, pre_lane_enabled and atc_valid and lateral_active and
      not below_lane_change_speed and not trailer_maneuver_blocked and not driver_enabled, max_distance=city_distance)
    if city_direction != BLINKER_NONE:
      pre_lane_direction = city_direction
    # Keep the city turn handoff. A cancelled request must still reach the
    # blinker state machine so a brief recommendation cannot clear its veto.
    if lane_satisfied and not keep_pending_prep and self.atc_active != 2 and carrotMan.atcType not in ('turn left', 'turn right'):
      pre_lane_direction = BLINKER_NONE
    earlier_exit = self._earlier_exit(carstate, carrotMan)
    if not self.auto_lane_allowed or earlier_exit or not atc_valid or trailer_maneuver_blocked or driver_enabled:
      pre_lane_direction = BLINKER_NONE
    now = time.monotonic()
    for direction, side_state in ((BLINKER_LEFT, self.left), (BLINKER_RIGHT, self.right)):
      if side_state.lane_line_info_mod == 1:
        self.atc_solid_time[direction] = now
    atc_st, atc_enabled = self._update_atc_blinker(carrotMan, driver_st, remote, pre_lane_direction, nav_allowed=nav_allowed)
    # An unconfirmed lamp opposite to ATC cancels ATC but still needs driver torque to change lanes.
    # Only lever input toward the lamp's own side confirms it (the lever position itself carries no side).
    reported_side = (getattr(carstate, "turnSignalDriverDirection", 0)
                     if getattr(carstate, "turnSignalDriverValid", False) else BLINKER_NONE)
    # last_press_side only follows lamp-filtered presses, so also remember the raw side until the lever is released.
    if not lever:
      self.held_lever_press_side = BLINKER_NONE
    if physical_stalk_press != BLINKER_NONE:
      self.held_lever_press_side = physical_stalk_press
    contrary_lever = any(side in (BLINKER_LEFT, BLINKER_RIGHT) and side != driver_st
                         for side in (physical_stalk_press, reported_side, self.held_lever_press_side))
    confirmed_driver = driver_st in (BLINKER_LEFT, BLINKER_RIGHT) and not contrary_lever and (
      physical_stalk_press == driver_st or reported_side == driver_st or
      (lever and self.last_press_side in (BLINKER_NONE, driver_st)))
    # The driver's own lever is not an echo of a cancelled pass/return pulse (the lever used to clear that pulse).
    # Only an actual lever side away from the cancelled one counts; lamps are what is being checked.
    lever_side = physical_stalk_press if physical_stalk_press != BLINKER_NONE else reported_side
    if lever_side in (BLINKER_LEFT, BLINKER_RIGHT) and lever_side != self.vetoed_pulse_side:
      self.vetoed_pulse_frames = 0
    # A tap can finish before the lamp does. Preserve physical driver
    # ownership for the entire wait, even with matching turn guidance.
    if prev_lane_change_state != LaneChangeState.preLaneChange:
      self.waiting_driver_request = False
    if driver_enabled and (confirmed_driver or self.bluetooth_lane_signal):
      self.waiting_driver_request = True
    # Both lamps briefly together are not the unverified lamp going dark.
    if driver_st != self.atc_unverified_lamp and not (carstate.leftBlinker and carstate.rightBlinker):
      self.atc_unverified_lamp = BLINKER_NONE
    if confirmed_driver:
      self.atc_unverified_lamp = BLINKER_NONE
    elif contrary_lever and driver_st in (BLINKER_LEFT, BLINKER_RIGHT):
      # Lever input the other way withdraws an earlier confirmation until the lamp goes dark or is confirmed again.
      self.atc_unverified_lamp = driver_st
    elif contrary_lever and carstate.leftBlinker and carstate.rightBlinker:
      # With both lamps on, a lever side still withdraws the confirmation of the other lamp.
      lever_dir = next(side for side in (physical_stalk_press, reported_side, self.held_lever_press_side)
                       if side in (BLINKER_LEFT, BLINKER_RIGHT))
      self.atc_unverified_lamp = BLINKER_LEFT if lever_dir == BLINKER_RIGHT else BLINKER_RIGHT
    elif self.atc_lamp_conflict in (BLINKER_LEFT, BLINKER_RIGHT):  # both lamps say nothing about the side
      self.atc_unverified_lamp = self.atc_lamp_conflict

    self.atc_pre_lane_move = bool(atc_enabled and not driver_enabled and not self._auto_app_direction and
                                  self.ssikssik_lane_change_count == 0 and pre_lane_direction != BLINKER_NONE and
                                  atc_st == pre_lane_direction)
    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st

    # 선택된 side (FSM은 이 side만 참고)
    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None
    atc_lane_change_requested = (
      atc_enabled and not self._auto_app_direction and
      self.atc_type in ("fork left", "fork right", "atc left", "atc right")
    )
    atc_lane_change_manual_only = (
      atc_lane_change_requested and
      not driver_enabled and
      self.atc_type in ("fork left", "atc left") and not pre_lane_enabled
    )
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    # An active fork/ATC cue can independently request another change after
    # preparation. Only a confirmed short exit can overlap the two checks.
    hold_atc_lane = (lane_satisfied and atc_enabled and not driver_enabled and
                     not self._auto_app_direction and self.ssikssik_lane_change_count == 0)
    signal = self.city_lane_signal
    pending_city_signal = bool(signal.request_ns)
    city_signal_checked = False
    guidance_side = {'atc left': BLINKER_LEFT, 'atc right': BLINKER_RIGHT, 'turn left prepare': BLINKER_LEFT,
                     'turn right prepare': BLINKER_RIGHT}.get(self.atc_type, BLINKER_NONE)
    if atc_valid and guidance_side != signal.blocked_direction and not pending_city_signal:
      signal.blocked_direction = BLINKER_NONE
    physical_driver = driver_enabled and (physical_stalk_press or lever or self._manual_signal_direction == driver_st or
                                          getattr(carstate, 'turnSignalDriverDirection', 0) == driver_st)
    explicit_remote = driver_enabled and self.bluetooth_lane_signal == driver_st
    # Re-evaluate the complete admission, not just the one-frame dashed edge.
    # A yellow dashed -> white dashed transition otherwise loses that edge, as
    # does a dashed line reached while BSD/geometry still blocks the maneuver.
    # Manual blinkers retain torque confirmation.
    right_atc_lane_change = (atc_lane_change_only and blinker_state == BLINKER_RIGHT and
                             self.atc_type in ("fork right", "atc right"))
    target_left = blinker_state == BLINKER_LEFT
    target_bsd = (getattr(carstate, 'leftBlindspot', True) if target_left else
                  getattr(carstate, 'rightBlindspot', True) or getattr(carstate, 'tbtRightRearBlocked', True))
    line_stamp = getattr(carstate, 'laneLineInfoMonoTime', 0) * 1e-9
    atc_now = time.monotonic()
    unconfirmed_side = self.atc_crossing.observe(carrotMan, atc_valid, atc_now) if self.ev4_lane_checks else 0
    atc_bsd_blocked = False
    if self.ev4_lane_checks:
      nav_lane_request = (atc_st != BLINKER_NONE and self.ssikssik_lane_change_count == 0 and
                          (atc_st == pre_lane_direction or self.atc_type in ATC_LANE_CHANGE_TYPES))
      self._update_atc_bsd_block(carstate, atc_st if nav_lane_request else BLINKER_NONE, atc_now)
      atc_bsd_blocked = side is not None and atc_now < self.atc_bsd_block_until[blinker_state] and not ev4_driver_stalk
      if atc_bsd_blocked and driver_changed and driver_st == blinker_state:
        self.atc_bsd_echo_side = driver_st
    atc_controlled = self._controlled_access_road(carstate)
    atc_nav_lane, atc_nav_count = self._navi_lane_position(carstate)
    self._freeway_pre_lane_progress(carstate, modeldata, carrotMan)
    freeway_pre_move = self.ev4_lane_checks and atc_controlled and self.atc_pre_lane_move
    same_pre_lane = self.freeway_pre_lane_side == blinker_state
    if atc_nav_lane > 0:
      lane_needed = atc_nav_lane != (1 if blinker_state == BLINKER_LEFT else atc_nav_count)
    else:
      # When stock navi sends no lane index (0/0), still allow retrying a pre-lane move that never started
      # and was not canceled by driver steering (e.g. brief vision lane-prob dip: 000003f4 s8).
      canceled_last = self.atc_pre_lane_cancel_time >= self.lane_change_busy_time
      lane_needed = (not canceled_last and self.freeway_pre_lane_start is None and
                     side is not None and not self._is_last_lane(side))
    freeway_pre_ready = True
    if self.ev4_lane_checks and atc_controlled and not driver_enabled and (freeway_pre_move or atc_lane_change_only):
      freeway_pre_ready = self._previous_freeway_lane_crossed(atc_nav_lane, blinker_state)
    line_fresh = line_stamp > 0 and 0 <= atc_now - line_stamp < .35
    ev4_right_interior = self.ev4_lane_checks and atc_nav_count > 0 and atc_nav_lane < atc_nav_count
    for name, s_ in (('left', self.left), ('right', self.right)):
      # On EV4 dusk/night roads where stock navi confirms another same-direction lane to the right (lane < count),
      # white dashed exit dividers frequently read as 20/25 even on LinkClass 5 expressways (000003f6 s66).
      city_dashed = (CITY_ATC_DASHED_LINES + (20, 25)) if (name == 'right' and ev4_right_interior) else CITY_ATC_DASHED_LINES
      if line_fresh and s_.lane_line_info_raw in city_dashed:
        if self.city_dashed_since[name] is None:
          self.city_dashed_since[name] = atc_now
      else:
        self.city_dashed_since[name] = None
    city_atc_auto = pre_lane_enabled and atc_lane_change_only and not atc_controlled and not self.atc_pre_lane_move
    city_dashed_ok = False
    if side is not None:
      since = self.city_dashed_since['left' if side is self.left else 'right']
      city_dashed_ok = since is not None and atc_now - since >= CITY_ATC_DASHED_HOLD_S
    new_automatic_move = self.atc_pre_lane_move or (atc_lane_change_only and blinker_state == BLINKER_LEFT and pre_lane_enabled)
    atc_is_right_dir = blinker_state == BLINKER_RIGHT and (self.atc_pre_lane_move or self.atc_type in ('fork right', 'atc right'))
    atc_eff_lane, atc_eff_count = self._effective_highway_lane_position(carstate)
    atc_confirmed_interior = (
      atc_eff_count > 0 and (
        (atc_is_right_dir and atc_eff_lane < atc_eff_count) or
        (not atc_is_right_dir and atc_eff_lane > 1)
      )
    )
    if atc_controlled and (self.ev4_lane_checks or atc_nav_count > 0 or atc_confirmed_interior):
      atc_allowed_dashed = (10, 15, 20, 25, 35) if atc_is_right_dir else (10, 15, 20, 25)
    elif atc_is_right_dir and ev4_right_interior:
      atc_allowed_dashed = (10, 15, 20, 25, 35)
    else:
      atc_allowed_dashed = (10, 15, 30, 35)
    if freeway_pre_move and same_pre_lane and (self.freeway_pre_lane_retry or self.freeway_pre_lane_start is not None):
      freeway_pre_ready &= (lane_needed and line_fresh and side is not None and
                            side.lane_line_info_raw in atc_allowed_dashed and side.lane_change_available)
    atc_side_bsd_clear = (
      (not getattr(carstate, 'rightBlindspot', True) and not getattr(carstate, 'tbtRightRearBlocked', True))
      if atc_is_right_dir else
      (not getattr(carstate, 'leftBlindspot', True) and not getattr(carstate, 'tbtLeftRearBlocked', False))
    )
    atc_inputs_clear = (
      (not hold_atc_lane or opening_ns > 0) and
      (right_atc_lane_change or new_automatic_move) and (not new_automatic_move or (not atc_bsd_blocked and freeway_pre_ready)) and
      self.lane_change_state == LaneChangeState.preLaneChange and self.laneChangeNeedTorque == 0 and
      (not self.next_lane_change or self.atc_repeat_crossed) and
      atc_valid and lateral_active and carstate.canValid and not trailer_maneuver_blocked and
      not (getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False)) and
      math.isfinite(v_ego) and not below_lane_change_speed and not carstate.steeringPressed and not self.desire_disable_count and
      not getattr(carstate, 'cruiseCancelState', False) and str(getattr(carstate, 'gearShifter', '')) == 'drive' and
      not getattr(carstate, 'steerFaultTemporary', True) and not getattr(carstate, 'steerFaultPermanent', True) and
      line_fresh and side.bsd_hold_counter == 0 and not side.side_object_detected and
      (not new_automatic_move or atc_side_bsd_clear) and not target_bsd and getattr(carstate, 'tbtRearInputsAvailable', False) and
      target_front_clear(radarState, left=target_left)
    )
    # Hyundai type 0 is ordinary dashed, type 5 is DLM inner-dashed. When EV4 stock navi confirms
    # an interior same-direction right lane (1 <= lane < count < 15), dusk/night 20/25 cannot be
    # oncoming yellow or a road edge. Keep short-exit openings strictly on white markings (10/15),
    # and keep highway/city edge lanes and unknown navi lanes blocked.
    ev4_right_dusk_interior = (
      ev4_right_interior and not target_left and (
        (self.atc_pre_lane_move and not atc_controlled) or (atc_controlled and not opening_ns)
      )
    )
    dashed_lines = (10, 15, 20, 25, 30, 35) if ev4_right_dusk_interior else (10, 15, 30, 35)
    dashed_observed = (atc_inputs_clear and side.lane_line_info_raw in dashed_lines and
                       side.lane_change_available)
    atc_dashed_clear = not hold_atc_lane and dashed_observed
    # Only a completed automatic preparation may lead into a separate, isolated
    # right branch without lane numbers. Never unlock a normal lane-change retry.
    if self.prepared_ramp is not None and not (
      self.ev4_lane_checks and atc_valid and lateral_active and carstate.canValid and carstate.cruiseState.enabled and
      str(carstate.gearShifter) == 'drive' and math.isfinite(v_ego) and
      not (carstate.vehicleSensorsInvalid or carstate.steerFaultTemporary or carstate.steerFaultPermanent or
           trailer_maneuver_blocked or below_lane_change_speed or carstate.steeringPressed or carstate.cruiseCancelState or
           driver_enabled or physical_stalk_press or lever or remote or self.ssikssik_lane_change_count or self.desire_disable_count) and
      0 < atc_now - self.atc_dashed_time <= .15 and self.freeway_pre_lane_side == BLINKER_RIGHT and self.freeway_pre_lane_start == 0 and
      (self.prepared_ramp.completed or self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)) and
      self.prepared_ramp.follows(carstate, carrotMan, self.freeway_pre_lane_remaining)
    ):
      self.prepared_ramp = None
    ramp_clear = (
      not hold_atc_lane and self.ev4_lane_checks and right_atc_lane_change and self.atc_type == "fork right" and atc_inputs_clear and
      getattr(carstate, "vehicleNaviIsolatedRightFork", False) and getattr(carrotMan, "vehicleNaviAtcActive", False) and
      carrotMan.xTurnInfo == 4 and 0 < carrotMan.nRoadLimitSpeed <= 60 and carstate.cruiseState.enabled and
      not carstate.vehicleNaviControlledAccessRoad and not carstate.naviMotorway and
      0 < carrotMan.xDistToTurn and abs(carrotMan.xDistToTurn - carstate.vehicleNaviJunctionDistance) <= 15 and
      0 < carstate.vehicleNaviJunctionDistance <= min(35., v_ego * 1.7) and not earlier_exit and
      self.auto_lane_change_enable and self._is_last_lane(side) and not ev4_right_interior and
      not self.next_lane_change and not self.atc_pre_lane_move and not self.ssikssik_lane_change_count and
      not physical_stalk_press and not lever and not atc_bsd_blocked and self.lane_change_delay == 0 and
      side.lane_line_info_raw == 12 and not carstate.rightBlindspotOem and not side.rear_far_blocked and
      not side.rear_ttc_blocked
    )
    if not 0 <= atc_now - self.atc_dashed_time <= .15:
      self.atc_dashed_count = 0
      self.ramp_open_count = 0
      self.short_exit_dashes = None
    ordinary_ramp = ramp_clear and self._previous_freeway_lane_crossed(atc_nav_lane, BLINKER_RIGHT)
    self.ramp_open_count = self.ramp_open_count + 1 if ordinary_ramp and right_ramp_opening(modeldata) else 0
    # Sustained widening ahead only prepares the turn. Wait for the normal near and far
    # clearance probes too, without waiting for a parallel lane to appear at the split.
    ramp_ready = (self.ramp_open_count > round(ATC_DASHED_CONFIRM_S / DT_MDL) and
                  side.edge_count.true_count >= 2 and side.dist_to_edge > 2.5 and side.dist_to_edge_far > 2.5)
    prepared_ready = False
    if self.prepared_ramp is not None and self.prepared_ramp.completed:
      pos = self.lane_position
      prepared_clear = (ramp_clear and atc_now - line_stamp < .15 and self.freeway_pre_lane_crossing.since >= 0 and
                        pos.source == "sensor" and pos.confidence >= .75 and 0 < pos.current_lane == pos.total_lanes)
      prepared_ready = self.prepared_ramp.observe(modeldata, side, prepared_clear, carstate.laneLineInfoMonoTime,
                                                  now - self.atc_solid_time[BLINKER_RIGHT])
      ramp_ready |= prepared_ready
    self.atc_dashed_time = atc_now
    self.atc_dashed_count = self.atc_dashed_count + 1 if atc_dashed_clear else 0
    atc_dashed_ready = self.atc_dashed_count > round(ATC_DASHED_CONFIRM_S / DT_MDL)
    # Remember the mainline edge before the exit lane gets its own lane number.
    # This only qualifies the recent-solid timer, never requests a maneuver.
    exit_distance = getattr(carrotMan, 'xDistToTurn', 0.)
    exit_tracking = (
      self.ev4_lane_checks and atc_controlled and getattr(carstate, 'vehicleNaviMainline', False) and
      atc_lane_change_only and not atc_lane_change_manual_only and not earlier_exit and
      self.atc_type == ('fork left' if target_left else 'fork right') and
      getattr(carrotMan, 'vehicleNaviAtcActive', False) and carrotMan.xTurnInfo == (3 if target_left else 4) and
      0 < exit_distance <= 500 and atc_nav_count >= 2 and atc_valid and lateral_active and
      not trailer_maneuver_blocked and not self.next_lane_change and not self.desire_disable_count and
      self.lane_change_state == LaneChangeState.preLaneChange and side is not None and
      line_fresh and atc_now - line_stamp <= .15 and
      not (carstate.steeringPressed and (carstate.steeringTorque <= 0 if target_left else carstate.steeringTorque >= 0))
    )
    if not exit_tracking or (self.mainline_exit and self.mainline_exit.left != target_left):
      self.mainline_exit = None
    short_clear = False
    if exit_tracking:
      if self.mainline_exit is None and atc_nav_lane == (1 if target_left else atc_nav_count) and side.lane_line_info_raw == 11:
        self.mainline_exit = MainlineExit(target_left, atc_nav_count, exit_distance, line_stamp, line_stamp)
      exit_clear = (dashed_observed and side.lane_line_info_raw in (10, 15) and
                    not atc_bsd_blocked and atc_side_bsd_clear and freeway_pre_ready and self.lane_change_delay == 0 and
                    not side.rear_far_blocked and not side.rear_ttc_blocked and
                    not (carstate.leftBlindspotOem if target_left else carstate.rightBlindspotOem))
      # Count fresh white dashes in parallel with the camera's 250 ms lane-count
      # check. Keep the general retry counter empty until the hold is released.
      short_clear = (exit_clear and 0 < opening_ns <= carstate.laneLineInfoMonoTime <= stock_now_ns and right_atc_lane_change and
                     not self.ssikssik_lane_change_count and not physical_stalk_press and not lever and
                     carrotMan.atcType == 'fork right' and stock_fork_matches(carstate, carrotMan, stock_now_ns) and
                     carstate.vehicleNaviCurveRouteState == 1 and carstate.vehicleNaviTurnDistance <= 150 and
                     not (carstate.vehicleNaviJunctionType == 1 and carstate.vehicleNaviJunctionSide == 1) and
                     atc_nav_lane == carstate.vehicleNaviMappedLaneCount and atc_nav_count == carstate.vehicleNaviForkLane)
      if self.mainline_exit and not self.mainline_exit.observe(
          carstate, side, atc_nav_lane, atc_nav_count, exit_distance, line_stamp, exit_clear and not hold_atc_lane):
        self.mainline_exit = None
    if not short_clear or (self.short_exit_dashes and not self.short_exit_dashes.observe(opening_ns, exit_distance, line_stamp)):
      self.short_exit_dashes = None
    if short_clear and hold_atc_lane and self.short_exit_dashes is None:
      self.short_exit_dashes = ShortExitDashes(opening_ns, exit_distance, line_stamp, line_stamp)
    # Held samples belong only to this opening. Never credit them to the
    # ordinary recent-solid timer on a dropout, reroute or source change.
    short_ready = (self.short_exit_dashes is not None and not hold_atc_lane and
                   not carstate.vehicleNaviForkLaneHold and self.short_exit_dashes.ready())
    atc_dashed_ready |= short_ready
    exit_ready = atc_dashed_ready and self.mainline_exit is not None and (
      self.mainline_exit.ready() or (short_ready and self.mainline_exit.armed and self.mainline_exit.expanded))
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    # Geometry-based ATC at the last lane still works when the lane/road edge opens up.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5)
    )

    # auto lane change trigger (기존 로직 유지하되 side 기반)
    auto_lane_change_trigger = False
    if desire_enabled and side is not None and not trailer_maneuver_blocked:
      # ssikssik_lane_change_count>0이면 강제 허용
      if self.ssikssik_lane_change_count > 0 or (self.tesla_auto_signals and self._auto_app_direction):
        auto_lane_change_trigger = side.lane_change_available
      elif self.atc_pre_lane_move:
        auto_lane_change_trigger = side.lane_change_available
      else:
        # 기존 조건: edge_available + (trigger or appeared) + not side_object_detected
        auto_lane_change_trigger = (
          self.auto_lane_change_enable and
          (not atc_lane_change_manual_only) and
          side.edge_available and
          (side.lane_available_trigger or side.lane_appeared) and
          (not side.side_object_detected) and
          (side.bsd_hold_counter == 0)
        )
      self.desireLog = (
        f"{side.name}:ALC={self.auto_lane_change_enable}, "
        #f"L={side.lane_available},E={side.edge_available}, "
        #f"T={side.lane_available_trigger},A={side.lane_appeared}, "
        #f"OBJ={side.side_object_detected},BSD={side.bsd_hold_counter>0}"
      )
      if self.lane_position.source == "camera/map":
        self.desireLog += f"lane={self.lane_position.label}, map={carstate.vehicleNaviMappedLaneCount}"
    else:
      self.auto_lane_change_enable = False
      self.next_lane_change = False

    # The fork cue may already say "canceled" when modeld samples the
    # driver's countersteer. The live blinker side is then gone. Use the
    # executing ATC maneuver's direction, never a new lamp, for this veto.
    cancel_atc_change = False
    if self.atc_lane_change and prev_lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      left = self.lane_change_direction == LaneChangeDirection.left
      right = self.lane_change_direction == LaneChangeDirection.right
      cancel_atc_change = (
        (left and self.atc_type == "fork left canceled") or (right and self.atc_type == "fork right canceled") or
        (carstate.steeringPressed and ((left and carstate.steeringTorque < 0) or (right and carstate.steeringTorque > 0)))
      )
    if risk_side or cancel_auto_overtake or cancel_atc_change:
      self.ev4_cancel_reason = 1 if risk_side else 2 if cancel_auto_overtake else 3
    elif self.lane_change_state != LaneChangeState.off:
      self.ev4_cancel_reason = 4 if not lateral_active else 5 if self.lane_change_timer > LANE_CHANGE_TIME_MAX else 0
    if risk_side:
      # Suppress the cancelled signal's tail and queued retries, without issuing an opposite request.
      self.atc_bsd_block_until[risk_side] = atc_now + EV4_LANE_VETO_HOLD_S
      if driver_st == risk_side and not ev4_driver_stalk:
        self.atc_bsd_echo_side = risk_side
      cancel_atc_change = self.atc_lane_change
      self._cancel_auto_overtake()
      self._cancel_lane_change(atc_now)
      self.lane_change_ll_prob = 1.0
      self.double_tap_side = BLINKER_NONE
    if cancel_atc_change:
      self.atc_active = 2
      self.blinker_ignore = True
      self.atc_dashed_count = 0
      self.atc_repeat_crossed = self.next_lane_change = False
      self.lane_change_ll_prob = 1.0

    if cancel_auto_overtake:
      # Same cleanup as the ordinary countersteer cancel below, which no longer runs once the FSM is off.
      self._cancel_lane_change_by_countersteer(carstate, atc_valid, atc_now)
      self.lane_change_ll_prob = 1.0

    # ───────────────────────── FSM ─────────────────────────
    if (risk_side or cancel_atc_change or cancel_auto_overtake or not lateral_active or
        self.lane_change_timer > LANE_CHANGE_TIME_MAX or trailer_maneuver_blocked):
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    elif self.desire_disable_count > 0:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    else:
      # classify maneuver type using selected side
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
          atc_dist=float(getattr(carrotMan, "xDistToTurn", 999.0)),
        )
      else:
        new_type = "none"
      if (self.tesla_auto_signals and self._auto_app_direction) or (city_direction and self.atc_pre_lane_move):
        new_type = "lane_change"
      if self.assistant_lane.active and not self.assistant_lane.active['began'] and new_type != 'lane_change':
        try:
          self.assistant_lane.publish('rejected', 'not_a_lane_change')
        except OSError:
          pass
        self.ssikssik_lane_change_count = 0
        self._auto_app_direction = BLINKER_NONE
        desire_enabled = False
        new_type = 'none'

      # BlinkerLatchedTurn: the driver's lever replaces the speed/lane-line guess (see lever_maneuver).
      lever_type, lever_undecided = (None, False)
      if driver_enabled and side is not None:
        lever_type, lever_undecided = lever_maneuver(lever, v_ego, self.blinkerLatchedTurn, forced_turn)
      if lever_type is not None:
        new_type = lever_type
      lever_decided_turn = lever_type == "turn"

      if trailer_maneuver_blocked and new_type in ("lane_change", "turn"):
        new_type = "none"

      # At an explicit turn, an opening can pass the 2.5 m lane gate
      # before it passes the turn classifier's 4 m gate. Keep waiting for
      # that classifier instead of latching a new automatic lane change.
      # Never interrupt a crossing, promote a fork, or reinterpret a lever.
      turn_distance = getattr(carrotMan, "xDistToTurn", 999.)
      neutral_lamp = (self.kick_supported and indicator_valid and getattr(carstate, "turnSignalDriverValid", False)
                      and not carstate.turnSignalDriverDirection and not confirmed_driver)
      pending_turn = (
        atc_enabled and not self.waiting_driver_request and (not driver_enabled or neutral_lamp) and
        not remote and not assistant_direction and
        not self.ssikssik_lane_change_count and not self._auto_app_direction and
        side is not None and self.lane_change_state == LaneChangeState.preLaneChange and
        self.atc_type == ("turn left" if target_left else "turn right") and 0. <= turn_distance <= 40.
      )
      if pending_turn and new_type == "turn":
        clear = (atc_valid and carstate.canValid and not earlier_exit and not target_bsd and
                 not getattr(carstate, "leftBlindspotOem" if target_left else "rightBlindspotOem", False) and
                 not side.side_object_detected and not side.bsd_hold_counter and
                 not (carstate.steeringPressed and ((carstate.steeringTorque < 0) if target_left else (carstate.steeringTorque > 0))) and
                 target_front_clear(radarState, left=target_left))
        if not clear:
          new_type = "lane_change"

      # switching rules
      # After an ATC lane change has already crossed into the turn lane, residual lane_change_prob (> 0.02)
      # can keep laneChangeStarting latched right through the intersection. Allow handing off to turn once
      # ATC switches to turn left/right and the lane-line blend has finished.
      atc_lc_handoff_to_turn = (
        self.lane_change_state == LaneChangeState.laneChangeStarting
        and self.atc_type in ("turn left", "turn right")
        and self.lane_change_ll_prob < 0.01
        and (self.crossing.since >= 0.0 or self.lane_change_timer >= 2.0)
      )
      if self.maneuver_type == "lane_change" and new_type == "turn" and (
        self.lane_change_state not in (LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting)
        or atc_lc_handoff_to_turn
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        if self.turn_disable_count > 0:
          self.turn_direction = TurnDirection.none
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TurnDirection.turnLeft if blinker_state == BLINKER_LEFT else TurnDirection.turnRight
          self.lane_change_direction = self.turn_direction

      # ─ Lane change FSM ─
      else:
        self.turn_direction = TurnDirection.none

        if self.lane_change_state == LaneChangeState.off:
          # A lever press while the lamp is still flashing has no lamp edge but is still a fresh request.
          driver_desire_started = driver_enabled and (driver_changed or stalk_press == blinker_state)
          pre_lane_retry = (
            self.atc_pre_lane_move and atc_controlled and freeway_pre_ready and (not freeway_pre_move or lane_needed) and
            not atc_bsd_blocked and
            not driver_enabled and side is not None and
            atc_now - self.lane_change_busy_time >= ATC_PRE_LANE_RETRY_S and
            atc_now - self.atc_pre_lane_cancel_time >= ATC_PRE_LANE_CANCEL_RETRY_S and
            line_fresh and side.lane_line_info_raw in atc_allowed_dashed and side.lane_change_available
          )
          merge_started = self.merge_lane_change_in_progress and self.ssikssik_lane_change_count > 0 and not driver_enabled
          start_requested = not self.prev_desire_enabled or driver_desire_started or pre_lane_retry or merge_started
          if freeway_pre_move and same_pre_lane:
            # A flickering lane number or ATC request is not a fresh first attempt.
            start_requested = pre_lane_retry
          if desire_enabled and start_requested and \
             not below_lane_change_speed and side is not None:
            if freeway_pre_move:
              self.freeway_pre_lane_retry = same_pre_lane or self.prev_desire_enabled
              if not same_pre_lane:
                self.freeway_pre_lane_start = None
                self.freeway_pre_lane_side = blinker_state
              self.freeway_pre_lane_remaining = self.freeway_pre_lane_closest = carrotMan.xDistToTurn
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            self.lane_change_delay = self.laneChangeDelay

            # 맨 끝 차선이 아니면, ATC 자동 차선변경 비활성
            # (순정·고신뢰 추정 차로가 내부 차로가 아닌 경우의 비전 끝차로 또는 끝차로 확인 시 진출차로 대기 무장)
            eff_lane, eff_count = self._effective_highway_lane_position(carstate)
            navi_confirms_interior = eff_count > 0 and (
              eff_lane > 1 if blinker_state == BLINKER_LEFT else eff_lane < eff_count
            )
            eff_confirms_last = eff_count > 0 and eff_lane == (1 if side is self.left else eff_count)
            self.auto_lane_change_enable = (
              (self._is_last_lane(side) and not navi_confirms_interior) or
              eff_confirms_last
            )
            self.next_lane_change = False

        elif self.lane_change_state == LaneChangeState.preLaneChange:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right
            # An explicit lever press asks for this change: no steering-torque confirmation needed.
            if self.next_lane_change and driver_enabled and stalk_press == blinker_state:
              self.next_lane_change = False

            # torque direction cond
            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = carstate.steeringPressed and torque_cond

            # BSD config
            ignore_bsd = (self.laneChangeBsd < 0)
            block_lanechange_bsd = (self.laneChangeBsd == 1)
            bsd_active = (side.bsd_hold_counter > 0) and (not ignore_bsd)
            rear_far_active = (side.rear_far_blocked or side.rear_ttc_blocked) and (not ignore_bsd)
            side_clear_without_line = (side.lane_available or side.edge_available) and \
                                      (not side.side_object_detected) and (not bsd_active) and (not rear_far_active)
            # An unconfirmed lamp (possibly our own echo) is not the driver confirming the ATC change.
            atc_driver_confirm = atc_lane_change_requested and driver_enabled and self.atc_unverified_lamp != blinker_state
            # A new lane can trigger ATC, but must pass the current LaneLineCheck policy.
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger and side.lane_change_available_geom
            atc_line_release = ramp_ready or ((atc_driver_confirm or atc_geometry_release) and side_clear_without_line)
            if city_atc_auto and not city_dashed_ok:
              atc_line_release = False
            # In a tunnel (lane changes banned) or just after a roundabout sign nothing starts without the driver's own
            # steering torque
            in_tunnel = bool(getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False))
            if in_tunnel:
              atc_line_release = False
            # A fresh opening can also admit a repeat after a confirmed crossing. Keep
            # dashed confirmation separate and never count a remote command as an opening.
            atc_repeat_ready = atc_dashed_ready or (
              right_atc_lane_change and not new_automatic_move and
              not (city_atc_auto and not city_dashed_ok) and
              atc_geometry_release and atc_inputs_clear and self.ssikssik_lane_change_count == 0 and
              side.lane_line_info_mod not in (0, 5)
            )

            # Arm automatic ATC only after this side has actually become the last lane.
            # Keep it latched so a newly appearing lane can start the maneuver later.
            eff_lane, eff_count = self._effective_highway_lane_position(carstate)
            navi_confirms_interior = eff_count > 0 and (
              eff_lane > 1 if blinker_state == BLINKER_LEFT else eff_lane < eff_count
            )
            eff_confirms_last = eff_count > 0 and eff_lane == (1 if side is self.left else eff_count)
            if atc_lane_change_only and (
              (self._is_last_lane(side) and not navi_confirms_interior) or
              (eff_confirms_last and
               not (self.next_lane_change and (side.lane_available_trigger or side.lane_appeared)))
            ):
              self.auto_lane_change_enable = True

            if not desire_enabled or below_lane_change_speed:
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            else:
              # 차선변경 시작 조건:
              # - side.lane_change_available는 BSD+object 포함(요구사항)
              # - 하지만 BSD 중에도 torque override 허용해야 하므로, BSD 분기를 별도로 둠(원본 동작 유지)
              # LaneLineCheck=2: 실선에서도 토크 override 허용
              solid_line_blocked = (self.laneLineCheck >= 2) and (not side.lane_change_available_geom) and \
                                   (side.lane_available or side.edge_available)
              block_released = side.lane_change_available_released
              # A BSD/radar release must not start pure ATC unless ATC was armed at a last lane.
              # Driver blinkers retain the existing retry behavior.
              block_released_auto = block_released and (driver_enabled or self.auto_lane_change_enable) and \
                                    not atc_lane_change_retry_line_blocked
              start_gate = (side.lane_change_available_geom and (self.lane_change_delay == 0 or self.auto_overtake_fast_triggered)) or \
                           side.lane_line_info_edge_detect or solid_line_blocked or block_released_auto or atc_line_release
              # Only automatic Tesla requests wait for their own echoed, physically confirmed lamp session.
              signal_ready = (not self.tesla_auto_signals or driver_enabled or
                              (self.auto_signal_request_id != 0 and
                               getattr(carstate, "autoTurnSignalReadyRequestId", 0) == self.auto_signal_request_id))
              can_start = False
              steering_wait = False
              # Admission needs a new vehicle sample. A missed frame must not
              # interrupt a crossing that has already started.
              if carstate_updated and start_gate and not lever_undecided and signal_ready:
                if solid_line_blocked:
                  if atc_line_release or (torque_applied and not (bsd_active and block_lanechange_bsd)):
                    can_start = True
                elif bsd_active:
                  if torque_applied and (not block_lanechange_bsd):
                    can_start = True
                elif rear_far_active:
                  if torque_applied:
                    can_start = True
                elif self.laneChangeNeedTorque > 0 or (self.next_lane_change and not atc_repeat_ready) or in_tunnel:
                  # An ATC repeat can still admit itself once its new boundary is confirmed.
                  steering_wait = self.laneChangeNeedTorque > 0 or not atc_lane_change_only
                  if torque_applied:
                    can_start = True
                elif driver_enabled and getattr(self, "atc_unverified_lamp", BLINKER_NONE) == blinker_state:
                  steering_wait = not torque_applied and (side.lane_change_available or atc_line_release)
                  # an unverified lamp opposite to ATC: only the driver's torque confirms this change
                  if torque_applied and (side.lane_change_available or atc_line_release):
                    can_start = True
                elif driver_enabled:
                  # driver blinker면 바로 시작(원본 유지)
                  # 단, object/bzd 막힘은 side.lane_change_available에서 걸림
                  if side.lane_change_available or atc_line_release:
                    can_start = True
                else:
                  if torque_applied or ((not atc_lane_change_manual_only) and (
                    auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto or atc_dashed_ready or ramp_ready
                  )):
                    # 여기서는 시작 직전 안전성 체크
                    if side.lane_change_available or atc_line_release:
                      can_start = True
              # Steering into the first change can outlast Finishing. It cannot
              # confirm a second navigation request before a boundary crossing.
              unconfirmed_repeat = (
                (atc_lane_change_only and self.next_lane_change and not self.atc_repeat_crossed) or
                (unconfirmed_side == blinker_state and not physical_driver and
                 (atc_lane_change_only or self.atc_pre_lane_move or self.tbt_lane_input)))
              if unconfirmed_repeat:
                can_start = False
              if pending_turn and not torque_applied:
                can_start = False
              if can_start and new_automatic_move and not driver_enabled and not torque_applied:
                can_start = atc_dashed_ready and self.lane_change_delay == 0
              # Keep strict 21-scan HDA-off object clearance on voluntary autonomous passes/returns;
              # driver blinkers and navigation ATC still use signed rear radar, OEM BSD and lane-risk checks.
              voluntary_rear_check = not driver_enabled and (
                self.auto_overtake_in_progress or self.auto_overtake_return_in_progress or
                self.keep_right_in_progress or self.second_lane_queued
              )
              if can_start and not torque_applied:
                can_start = (not (self.rear_gap_blocked & (1 if target_left else 2)) and
                             (not voluntary_rear_check or _object_gap_ready(carstate, target_left)))
              if can_start and (atc_lane_change_only or self.atc_pre_lane_move) and not driver_enabled and not torque_applied:
                oem_bsd = getattr(carstate, "leftBlindspotOem" if target_left else "rightBlindspotOem", False)
                solid_hold_clear = (not self.ev4_lane_checks or exit_ready or prepared_ready or
                                    now - self.atc_solid_time.get(blinker_state, -1e9) >= ATC_SOLID_HOLD_S)
                can_start = not earlier_exit and not oem_bsd and solid_hold_clear
                # Raw 0 also occurs on cars without OEM lane-type input. Retain their geometry path.
                if right_atc_lane_change and side.lane_line_info_raw != 0:
                  can_start = can_start and (
                    atc_dashed_ready if side.lane_line_info_mod in (0, 5) else
                    (atc_inputs_clear and (side.lane_change_available or ramp_ready))
                  )
              risk_wait = False
              if can_start and self.ev4_lane_checks and not torque_applied:
                # A fresh lever may replace the cancelled request, but still needs a safe target lane.
                self.ev4_receding_at_start = driver_enabled and side.bsd_rear_receding and (
                  carstate.leftBlindspot if target_left else carstate.rightBlindspot)
                can_start = ((driver_enabled or not atc_bsd_blocked) and
                             not self._ev4_lane_risk(carstate, radarState, target_left, assistant_valid or atc_valid))
                risk_wait = not can_start
              # Even a turn cue can retain a pending lane change on a line edge.
              if hold_atc_lane and not torque_applied:
                can_start = False
              if self.second_lane_queued:
                can_start = can_start and self.lane_change_delay == 0 and not driver_enabled and blinker_state == self.ssikssik_blinker_state
              if not self.auto_lane_allowed:
                can_start = can_start and driver_enabled and driver_st == blinker_state and torque_applied
              signal_wait = not signal_ready
              if can_start and assistant_direction and not self.tesla_auto_signals and self.assistant_lane.signal_route != 'ordinary':
                # Reserve our lamp before publishing its intent. A delayed blink must never become driver input.
                self.boundary_indicator.own(time.monotonic(), blinker_state)
                can_start = self.assistant_lane.request_signal(assistant_direction, carstate)
                signal_wait = not can_start
              elif self.assistant_lane.signal_id:
                # Once armed, losing admission cancels the attempt rather than rearming a delayed maneuver.
                can_start = False
                self.assistant_lane.publish('rejected', 'lane_conditions_changed')
                self.ssikssik_lane_change_count = 0
                self.lane_change_state = LaneChangeState.off
                self.lane_change_direction = LaneChangeDirection.none
              auto_return = self.auto_overtake_return_in_progress
              if not driver_enabled and (auto_return or ((can_start or self.ev4_lane_checks) and self.keep_right_in_progress)):
                gate = self._auto_overtake_return_gate(carstate, modeldata, radarState, check_rear_approach=auto_return)
                if auto_return and not self.ev4_return_progress[0]:
                  self.ev4_return_progress = (int(gate or ReturnGate.QUEUED), 0., 0.)
                if gate != ReturnGate.CLEAR:
                  can_start = False
                  self.ssikssik_lane_change_count = 0
                  self.lane_change_state = LaneChangeState.off
                  self.lane_change_direction = LaneChangeDirection.none
              # Cancel a queued overtake as soon as clearance is lost, even while still waiting for the start gate.
              if self.auto_overtake_in_progress and not driver_enabled:
                bus_blocked_now, gyeongbu_off_now = self._bus_lane_overtake_status(carstate, carrotMan, update_hold=False)
                if (
                  route_blocks_overtake or bus_blocked_now or
                  (self.auto_overtake_near_junction and not (atc_valid and self._mainline_pass_clear_of_junction(carstate, carrotMan))) or
                  (self.ev4_lane_checks and not self._ev4_queued_pass_valid(radarState, carstate)) or
                  not self._overtake_lane_confirmed(carstate, allow_blue_dashed=gyeongbu_off_now) or
                  not self._auto_overtake_left_safe(carstate, modeldata, radarState)
                ):
                  can_start = False
                  self.ssikssik_lane_change_count = 0
                  self.lane_change_state = LaneChangeState.off
                  self.lane_change_direction = LaneChangeDirection.none
                  self.auto_overtake_in_progress = False
                  self.auto_overtake_fast_triggered = False
                  self.auto_overtake_left_clear_timer = 0.0
                  self.auto_overtake_cooldown = 0.0
              city_lines_lost = (self.ev4_lane_checks and atc_lane_change_only and not atc_controlled and not atc_nav_count
                                 and self.atc_type in ("atc left", "atc right") and not torque_applied and not assistant_direction
                                 and self.city_recovery[int(blinker_state == 2)] > 0)
              if city_lines_lost:
                can_start = False
              if (not physical_driver and not explicit_remote and not (torque_applied and not pending_city_signal) and
                  (pending_city_signal or (guidance_side and guidance_side == signal.blocked_direction) or
                   (stock_city_side and not assistant_direction and
                    self.ssikssik_lane_change_count == 0))):
                # A native signal is display-only. Navigation can announce a near city move while waiting for
                # the side gap/delay, but the full can_start result above still decides whether steering may start.
                # Far preparation first needs affirmative admission, including the verified ego lane.
                city_automatic = ((atc_lane_change_only and not atc_lane_change_manual_only) or
                                  (city_direction and self.atc_pre_lane_move and can_start))
                front_clear = target_front_clearance(radarState, left=target_left)
                city_signal_checked = bool(
                  self.auto_lane_allowed and not city_lines_lost and stock_city_side == blinker_state and city_automatic and
                  atc_valid and indicator_valid and not below_lane_change_speed and self.laneChangeNeedTorque == 0 and
                  not driver_enabled and not physical_stalk_press and not assistant_direction and not self.ssikssik_lane_change_count and
                  (not self.next_lane_change or self.atc_repeat_crossed) and
                  front_clear is not None and signal.candidate(
                    carstate, side, blinker_state, now, getattr(carrotMan, 'xDistToTurn', 0.), front_clear, atc_lane_change_only,
                    native_ev4=self.drive_profile.hyundai_city_signal and not self.kick_supported,
                    allow_right_dusk=not atc_controlled and ev4_right_interior and not target_left,
                    effective_lane=city_eff_lane, effective_count=city_eff_count))
                ready = False
                if city_signal_checked:
                  feedback = read_json(HOLD_PATH, {}) if pending_city_signal and self.kick_supported else None
                  ready = signal.update(now, blinker_state, carstate, self.boundary_indicator.blocked, feedback,
                                        carrotMan.xDistToTurn, native_ev4=self.drive_profile.hyundai_city_signal and not self.kick_supported)
                  if signal.request_ns:
                    self.boundary_indicator.own(now, blinker_state)
                signal_wait |= city_signal_checked and not ready
                can_start = can_start and ready and front_clear and side.lane_available and not side.side_object_detected
                if can_start:
                  signal.end(cancelled=False)
              # Report one outstanding condition. Never suggest steering past a safety or route hold.
              if not can_start and self.lane_change_state == LaneChangeState.preLaneChange:
                auto_atc = atc_lane_change_only or self.atc_pre_lane_move
                front = True
                if auto_atc:
                  front = front_clear if city_signal_checked else target_front_clearance(radarState, left=target_left)
                if bsd_active or (not driver_enabled and atc_bsd_blocked) or (auto_atc and (
                    getattr(carstate, "leftBlindspot" if target_left else "rightBlindspot", False) or
                    getattr(carstate, "leftBlindspotOem" if target_left else "rightBlindspotOem", False))):
                  wait_reason = WaitReason.blindspot
                elif not carstate.canValid or (auto_atc and (not atc_valid or front is None or
                                                            not getattr(carstate, "tbtRearInputsAvailable", False))):
                  wait_reason = WaitReason.inputs
                elif rear_far_active or self.rear_gap_blocked & blinker_state or (
                    voluntary_rear_check and not _object_gap_ready(carstate, target_left)) or (
                    auto_atc and getattr(carstate, "tbtLeftRearBlocked" if target_left else "tbtRightRearBlocked", False)):
                  wait_reason = WaitReason.rear
                elif not front:
                  wait_reason = WaitReason.front
                elif side.side_object_detected:
                  wait_reason = WaitReason.side
                elif risk_wait:
                  wait_reason = WaitReason.clearance
                elif in_tunnel:
                  wait_reason = WaitReason.restricted
                elif hold_atc_lane or (auto_atc and earlier_exit):
                  wait_reason = WaitReason.route
                elif unconfirmed_repeat:
                  wait_reason = WaitReason.crossing
                elif lever_undecided:
                  wait_reason = WaitReason.lever
                elif not self.auto_lane_allowed and not (driver_enabled and driver_st == blinker_state):
                  wait_reason = WaitReason.driverSignal
                elif not (side.lane_available or side.edge_available):
                  wait_reason = WaitReason.lane
                elif city_lines_lost or (auto_atc and not line_fresh):
                  wait_reason = WaitReason.line
                elif ((city_atc_auto and not city_dashed_ok) or
                      (auto_atc and not atc_lane_change_manual_only and not ramp_ready and
                       (atc_lane_change_retry_line_blocked or side.lane_line_info_raw not in atc_allowed_dashed))):
                  wait_reason = WaitReason.dashed
                elif (auto_atc and self.ev4_lane_checks and not (exit_ready or prepared_ready) and
                      now - self.atc_solid_time.get(blinker_state, -1e9) < ATC_SOLID_HOLD_S):
                  wait_reason = WaitReason.line
                elif not side.lane_change_available_geom and not atc_line_release:
                  wait_reason = WaitReason.line
                elif self.lane_change_delay > 0 and not self.auto_overtake_fast_triggered:
                  wait_reason = WaitReason.delay
                elif signal_wait:
                  wait_reason = WaitReason.signal
                elif start_gate and not torque_applied and (steering_wait or atc_lane_change_manual_only or
                                                          pending_turn or not self.auto_lane_allowed):
                  wait_reason = WaitReason.steering
                elif auto_atc and self.atc_dashed_count > 0 and not atc_dashed_ready:
                  wait_reason = WaitReason.dashed
              if can_start:
                self.ev4_manual_bsd_start = bool(
                  driver_enabled and driver_st == blinker_state and not self.tbt_lane_input and torque_applied and
                  (bsd_active or getattr(carstate, 'leftBlindspot' if blinker_state == BLINKER_LEFT else 'rightBlindspot', False)))
                if self.second_lane_queued:
                  origin, count = self.second_lane_origin
                  second_lane_admitted = True
                  second_lane_right_admitted = origin == 1
                  self.second_lane_expected = (origin - 1 if origin > 2 else 2, count)
                  self.second_lane_origin = self.second_lane_clear = None
                  self.second_lane_queued = False
                  self.ssikssik_lane_change_count = 0
                self.prepared_ramp = None
                if freeway_pre_move:
                  if (blinker_state == BLINKER_RIGHT and not driver_enabled and not torque_applied and
                      carrotMan.atcType == 'fork right prepare' and same_stock_fork(carstate, carrotMan, carrotMan.xDistToTurn)):
                    self.prepared_ramp = PreparedRamp(carstate.vehicleNaviJunctionDistance)
                  self.freeway_pre_lane_side = blinker_state
                  self.freeway_pre_lane_start = atc_nav_lane
                  self.freeway_pre_lane_crossing = LaneCrossing()
                  self.freeway_pre_lane_remaining = self.freeway_pre_lane_closest = carrotMan.xDistToTurn
                if city_direction and self.atc_pre_lane_move:
                  city_start_lane, _ = self._effective_city_lane_position(carstate)
                  self.city_pre_lane_start = -city_start_lane if city_direction == BLINKER_LEFT else city_start_lane
                if (self.auto_overtake_in_progress or self.auto_overtake_return_in_progress or
                    self.merge_lane_change_in_progress or self.keep_right_in_progress):
                  self.ssikssik_lane_change_count = 0
                if self.auto_overtake_in_progress:
                  self.overtake_start_lane = self._navi_lane_position(carstate)
                  self.ev4_pass_interrupted = False
                  self.auto_overtake_fast_track_id = -1
                # Publish ownership on the same model frame as the start so a lamp echo cannot request another change.
                if self.kick_model and not driver_enabled and not (carstate.leftBlinker or carstate.rightBlinker):
                  self.boundary_indicator.own(time.monotonic(), blinker_state)
                self.ev4_lane_watch = self.ev4_lane_checks and not torque_applied and self._inside_original_lane(modeldata)
                self.lane_change_state = LaneChangeState.laneChangeStarting

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          # A press before the car centre crossed the line re-lights this change's lamp and is ignored (never a second
          # lane at once); one after it asks for the next change. The model keeps the lane-change probability up
          # ~1.5 s past the crossing, so waiting for laneChangeFinishing missed them (2026-10-05 drive: 4/4 next-lane
          # presses came 0.1-1.1 s after the crossing, all still in laneChangeStarting).
          since_crossing = self.crossing.update(modeldata, self.lane_change_direction == LaneChangeDirection.left)
          if stalk_press != BLINKER_NONE and since_crossing >= 0.0:
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing
            self.finishing_timer = 0.0

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.finishing_timer += DT_MDL
          crossed = self.crossing.since >= 0.0  # the crossing was seen during laneChangeStarting
          if stalk_press != BLINKER_NONE and (crossed or self.finishing_timer >= STALK_QUEUE_GUARD_S):
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99:
            normal_finish = True
            finished_dir = self.lane_change_direction
            if self.prepared_ramp is not None:
              self.prepared_ramp.completed = (self.atc_lane_change and crossed and finished_dir == LaneChangeDirection.right and
                                              carstate.vehicleNaviIsolatedRightFork)
            if finished_dir == LaneChangeDirection.left:
              if self.auto_overtake_in_progress:
                start_lane, start_count = self.overtake_start_lane
                lane, count = self._navi_lane_position(carstate)
                moved_left = count == start_count and lane > 0 and lane == start_lane - 1
                overtake_completed = (crossed or moved_left) and not carstate.steeringPressed and not self.ev4_pass_interrupted
              self.lane_estimator.notify_lane_change_completed("left")
            elif finished_dir == LaneChangeDirection.right:
              self.lane_estimator.notify_lane_change_completed("right")
              if self.ev4_lane_checks and self.autoOvertakeEnabled:
                # Respect a completed move right even if it came from the lever or keep-right.
                self.auto_overtake_cooldown = max(self.auto_overtake_cooldown, float(self.autoOvertakeCooldown))
                self.auto_overtake_return_pending = False
            self.lane_change_direction = LaneChangeDirection.none
            if desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              # Holding the blinker through the change still needs torque for the next one; a lever press
              # made during finishing (same side as the lamp) is an explicit request and does not.
              self.next_lane_change = not (driver_enabled and self.queued_lane_change == blinker_state)
              self.atc_repeat_crossed = crossed
              if right_atc_lane_change:
                # Re-arm only at the new last lane. The previous opening may still be visible.
                self.auto_lane_change_enable = False
              self.queued_wait = 0.0
            else:
              self.lane_change_state = LaneChangeState.off

    if self.lane_change_state != LaneChangeState.off:
      self.lane_change_busy_time = atc_now
    # Drop the display request on every exit, including invalid navigation, hazards and a genuine lever takeover.
    # A failed attempt cannot restart from a leftover lamp or from the same navigation instruction.
    if pending_city_signal and not city_signal_checked and signal.request_ns:
      signal.end(cancelled=True)
      self.auto_turn_signal = LaneChangeDirection.none
    if pending_city_signal and signal.blocked_direction and self.lane_change_state == LaneChangeState.preLaneChange and not physical_driver:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    # commit last per-side
    self.left.commit_last()
    self.right.commit_last()

    self.prev_desire_enabled = desire_enabled

    # 반대 방향 토크로 cancel (기존 유지 + 실행 중 blinker 소등 시에도 방향 기준 취소)
    cancel_left = blinker_state == BLINKER_LEFT or self.lane_change_direction == LaneChangeDirection.left
    cancel_right = blinker_state == BLINKER_RIGHT or self.lane_change_direction == LaneChangeDirection.right
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and cancel_left) or
      (carstate.steeringTorque > 0 and cancel_right)
    )
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      self.ev4_cancel_reason = 2
      self._cancel_lane_change_by_countersteer(carstate, atc_valid, atc_now)

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.crossing = LaneCrossing()
    # A queued request lives until the next change starts; waiting in preLaneChange (blocked) it gets the same
    # 5 flashes as a one-touch press, and it ends if the lamp side changes or everything goes off.
    if self.lane_change_state == LaneChangeState.preLaneChange and self.queued_lane_change != BLINKER_NONE:
      self.queued_wait += DT_MDL
    if self.lane_change_state == LaneChangeState.off or        (self.lane_change_state == LaneChangeState.laneChangeStarting and
        prev_lane_change_state == LaneChangeState.preLaneChange) or        (self.lane_change_state == LaneChangeState.preLaneChange and
        (self.queued_wait >= LEVER_REQUEST_WAIT_S or self.queued_lane_change != blinker_state)):
      self.queued_lane_change = BLINKER_NONE
    # A double one-touch becomes the queued next change once this change is under way (queued before the start
    # would be cleared by the start itself); the queue then keeps the lamp lit and skips the torque check.
    if self.double_tap_side != BLINKER_NONE:
      changing = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
      since_press = (self.frame - self.last_press_frame) * DT_MDL
      # the lamp (and so the FSM) can trail the presses by a few frames; the other side or no change at all ends it
      if (self.lane_change_state == LaneChangeState.off and since_press > 1.0) or \
         blinker_state not in (BLINKER_NONE, self.double_tap_side):
        self.double_tap_side = BLINKER_NONE
      elif changing and prev_lane_change_state != LaneChangeState.preLaneChange:
        self.queued_lane_change, self.double_tap_side = self.double_tap_side, BLINKER_NONE
        self.queued_from_double = True
    self.queued_from_double = self.queued_from_double and self.queued_lane_change != BLINKER_NONE
    self.lane_change_double = self.double_tap_side != BLINKER_NONE or self.queued_from_double

    hold = self.lever_wait.update_hold(self.lane_change_state, blinker_state)
    if self.queued_lane_change != BLINKER_NONE:
      # The lamp of a press made during a change may stop before that change ends (2026-10-05: ~2.5 s after the
      # press), which would drop the request just as it becomes due: keep it lit until the queued change starts.
      hold = self.queued_lane_change
    self.blinker_hold_direction = BLINKER_DIRECTIONS.get(hold, LaneChangeDirection.none)

    # On initial and repeat entry the control direction is still unset. The wait alert
    # can already use the selected request, including automatic changes without a lamp.
    self.lane_change_alert_direction = (BLINKER_DIRECTIONS.get(blinker_state, LaneChangeDirection.none)
                                        if self.lane_change_state == LaneChangeState.preLaneChange else LaneChangeDirection.none)

    self.lane_change_wait_reason = wait_reason if self.lane_change_alert_direction != LaneChangeDirection.none else WaitReason.none

    # final desire
    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]
    self.lever_turn = lever_decided_turn and self.turn_direction != TurnDirection.none
    if self.tesla_auto_signals:
      self._update_auto_signal(carstate, carrotMan, lateral_active, atc_enabled, atc_st, driver_st, prev_lane_change_state,
                               turn_hold_allowed, turn_pose, nav_allowed)
    if self.tesla_auto_signals and (self.lane_change_state == LaneChangeState.off or self._auto_lane_completed):
      self._auto_app_direction = BLINKER_NONE

    try:
      phase = {LaneChangeState.off: 'off', LaneChangeState.preLaneChange: 'preLaneChange',
               LaneChangeState.laneChangeStarting: 'laneChangeStarting', LaneChangeState.laneChangeFinishing: 'laneChangeFinishing'
               }.get(self.lane_change_state, 'unknown')
      direction = {LaneChangeDirection.left: 'left', LaneChangeDirection.right: 'right'}.get(self.lane_change_direction, 'none')
      self.assistant_lane.after(phase, direction, crossed=self.crossing.since >= 0)
    except (OSError, ValueError, TypeError, KeyError):
      pass  # Missing feedback is not completion; the caller must report unknown.

    # keep pulse
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    # Origin is latched before injected lamps can look like driver input.
    # An admitted city preparation owns its advance indication through the transition to actual steering.
    turning = self.desire in (log.Desire.turnLeft, log.Desire.turnRight)
    changing = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    if crossing and not changing:
      completed = normal_finish and not self.ev4_cancel_reason
      self.ev4_change_end = (1 if previously_crossed else 2) if completed else 3
      self.atc_crossing.finish(self.atc_lane_change, previous_direction, completed, previously_crossed)
    # Record the initiator once. A matching route or releasing the driver's
    # lever during a manual change must not turn it into an ATC announcement.
    if not changing:
      self.atc_lane_change = False
      self.ev4_manual_bsd_start = False
      self.auto_overtake_direction = LaneChangeDirection.none
      self.keep_right_lane_change = False
    elif prev_lane_change_state not in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      # Queued requests can still be vetoed. Latch only the admitted origin.
      self.auto_overtake_direction = LaneChangeDirection.none
      self.keep_right_lane_change = False
      if not (driver_enabled or physical_stalk_press or remote or self._auto_app_direction):
        if self.auto_overtake_in_progress and self.lane_change_direction == LaneChangeDirection.left:
          self.auto_overtake_direction = LaneChangeDirection.left
        elif self.auto_overtake_return_in_progress and self.lane_change_direction == LaneChangeDirection.right:
          self.auto_overtake_direction = LaneChangeDirection.right
        elif (self.keep_right_in_progress or second_lane_right_admitted) and self.lane_change_direction == LaneChangeDirection.right:
          self.keep_right_lane_change = True
      self.atc_lane_change = bool(
        not assistant_direction and not self._auto_app_direction and self.ssikssik_lane_change_count == 0 and
        ((atc_enabled and not driver_enabled and (atc_lane_change_only or self.atc_pre_lane_move)) or
         (self.tbt_lane_input and driver_enabled and not physical_stalk_press))
      )
      if self.ev4_lane_checks and self.atc_lane_change:
        self.atc_crossing.start(self.lane_change_direction, carrotMan, atc_now)
    city_waiting = signal.request_ns and self.lane_change_state == LaneChangeState.preLaneChange
    continuing = (changing or city_waiting) if self.auto_turn_signal_lane_change else turning
    if not nav_allowed or not continuing or self.lane_change_direction != self.auto_turn_signal:
      self.auto_turn_signal = LaneChangeDirection.none
    if self.auto_turn_signal == LaneChangeDirection.none and atc_enabled and not driver_enabled and self.atc_active == 1:
      if turning and self.atc_type in ("turn left", "turn right"):
        self.auto_turn_signal = self.lane_change_direction
        self.auto_turn_signal_lane_change = False
      elif city_waiting or (self.lane_change_state == LaneChangeState.laneChangeStarting and
                            (atc_lane_change_only or city_direction or self.atc_pre_lane_move)):
        self.auto_turn_signal = self.lane_change_direction
        self.auto_turn_signal_lane_change = True
    auto_lc_signal = (
      self.auto_turn_signal == LaneChangeDirection.none and
      self.lane_change_state == LaneChangeState.laneChangeStarting and
      self.lane_change_direction in (LaneChangeDirection.left, LaneChangeDirection.right) and
      not (driver_enabled or physical_stalk_press or remote or assistant_direction or self._auto_app_direction) and
      (self.auto_overtake_direction != LaneChangeDirection.none or
       self.keep_right_lane_change or second_lane_admitted or self.merge_lane_change_in_progress)
    )
    if auto_lc_signal:
      self.auto_turn_signal = self.lane_change_direction
      self.auto_turn_signal_lane_change = True

    self._update_kick_tbt_turn_blinker(
      carstate, carrotMan, v_ego, lateral_active, turn_hold_allowed, driver_enabled, trailer_maneuver_blocked, nav_allowed=nav_allowed
    )
    self.signal_echo.update(self.auto_turn_signal, self.auto_turn_signal_lane_change)

    lc_active_states = (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    if self.auto_overtake_in_progress and self.lane_change_state not in lc_active_states:
      if prev_lane_change_state in lc_active_states:
        self.auto_overtake_in_progress = False
        self.auto_overtake_fast_triggered = False
        # Exiting the FSM also happens on countersteer, timeout or disable.
        self.auto_overtake_return_pending = overtake_completed and self.autoOvertakeReturnEnabled
        self.overtake_start_lane = (0, 0)
        self.auto_overtake_return_wait_timer = 0.0
        self.auto_overtake_return_clear_timer = 0.0
        self.auto_overtake_cooldown = float(self.autoOvertakeCooldown)
      elif self.lane_change_state == LaneChangeState.off and (
        prev_lane_change_state == LaneChangeState.preLaneChange or self.ssikssik_lane_change_count <= 0
      ):
        self.auto_overtake_in_progress = False
        self.auto_overtake_fast_triggered = False

    if self.auto_overtake_return_in_progress and self.lane_change_state not in lc_active_states:
      if prev_lane_change_state in lc_active_states:
        self.auto_overtake_return_in_progress = False
        self.auto_overtake_cooldown = float(self.autoOvertakeCooldown)
      elif self.lane_change_state == LaneChangeState.off and (
        prev_lane_change_state == LaneChangeState.preLaneChange or self.ssikssik_lane_change_count <= 0
      ):
        # Return attempt aborted before starting (e.g. transient BSD/line flicker or disable window): retry.
        self.auto_overtake_return_in_progress = False
        self.auto_overtake_return_pending = True
        self.auto_overtake_return_clear_timer = 0.0

    if self.merge_lane_change_in_progress and self.lane_change_state not in lc_active_states:
      if prev_lane_change_state in lc_active_states:
        self.merge_lane_change_in_progress = False
        self.merge_left_pending = False
        self.merge_left_wait_timer = 0.0
        self.merge_left_clear_timer = 0.0
        self.merge_left_cooldown = MERGE_LEFT_COOLDOWN_S
      elif self.lane_change_state == LaneChangeState.off and (
        prev_lane_change_state == LaneChangeState.preLaneChange or self.ssikssik_lane_change_count <= 0
      ):
        self.merge_lane_change_in_progress = False
        if self.merge_left_wait_timer < MERGE_LEFT_WAIT_MAX_S:
          self.merge_left_pending = True
          self.merge_left_clear_timer = 0.0
          self.merge_left_cooldown = 0.0

    if self.keep_right_in_progress and self.lane_change_state not in lc_active_states:
      if prev_lane_change_state in lc_active_states:
        self.keep_right_in_progress = False
        self.keep_right_lane1_timer = 0.0
        self.keep_right_clear_timer = 0.0
        self.keep_right_cooldown = max(float(self.keepRightLaneTime), KEEP_RIGHT_COOLDOWN_S)
      elif self.lane_change_state == LaneChangeState.off and (
        prev_lane_change_state == LaneChangeState.preLaneChange or self.ssikssik_lane_change_count <= 0
      ):
        # Aborted in preLaneChange before starting (e.g. car appeared in lane 2): keep lane1_timer, re-confirm clear.
        self.keep_right_in_progress = False
        self.keep_right_clear_timer = 0.0

    return self.desire

  def _update_kick_tbt_turn_blinker(self, carstate, carrotMan, v_ego, lateral_active, turn_hold_allowed,
                                    driver_enabled, trailer_maneuver_blocked, *, nav_allowed=True):
    # CanfdBlinkerKick (EV4 etc.): keep the physical blinker lit before a TBT turn (including red-light standstill /
    # queue rolling) and continuously through the entire turn until steering straightens out, even after
    # turn_disable_count clears the model turn desire at ~80 deg or ATC advances past the apex.
    raw_dist = getattr(carrotMan, "xDistToTurn", None)
    x_dist = float(raw_dist) if isinstance(raw_dist, (int, float)) and math.isfinite(raw_dist) else None
    raw_steer = getattr(carstate, "steeringAngleDeg", 0.0)
    steer_deg = float(raw_steer) if isinstance(raw_steer, (int, float)) and math.isfinite(raw_steer) else 0.0

    nav_turn_side = BLINKER_LEFT if self.atc_type == "turn left" else BLINKER_RIGHT if self.atc_type == "turn right" else BLINKER_NONE
    nav_queue_side = BLINKER_NONE
    if (self.atc_type in ("atc left", "atc right") and
        getattr(carrotMan, "xTurnInfo", 0) in (1, 2) and
        x_dist is not None and 0.0 <= x_dist <= 120.0):
      cand = BLINKER_LEFT if self.atc_type == "atc left" else BLINKER_RIGHT
      if getattr(carstate, "standstill", False) or v_ego < 3.0 or self.tbt_turn_blinker_side == cand:
        nav_queue_side = cand
    nav_side = nav_turn_side or nav_queue_side

    if self.tbt_turn_blinker_done_side != BLINKER_NONE:
      same_cue = (nav_side == self.tbt_turn_blinker_done_side and self.atc_type == self.tbt_turn_blinker_done_atc_type)
      jumped_new_cue = (
        x_dist is not None and self.tbt_turn_blinker_done_dist is not None and
        x_dist >= TBT_TURN_BLINKER_NEW_CUE_DIST_M and
        x_dist > self.tbt_turn_blinker_done_dist + TBT_TURN_BLINKER_NEW_CUE_JUMP_M
      )
      if not same_cue or jumped_new_cue:
        self.tbt_turn_blinker_done_side = BLINKER_NONE
        self.tbt_turn_blinker_done_atc_type = ""
        self.tbt_turn_blinker_done_dist = None
      elif x_dist is not None:
        self.tbt_turn_blinker_done_dist = x_dist

    def reset_active():
      self.tbt_turn_blinker_side = BLINKER_NONE
      self.tbt_turn_blinker_entered = False
      self.tbt_turn_blinker_unwind_timer = 0.0
      self.tbt_turn_blinker_tail_timer = 0.0

    def mark_done(side):
      if nav_side == side:
        self.tbt_turn_blinker_done_side = side
        self.tbt_turn_blinker_done_atc_type = self.atc_type
        self.tbt_turn_blinker_done_dist = x_dist
      reset_active()

    def suppress_done_signal():
      if self.kick_model and self.tbt_turn_blinker_done_side != BLINKER_NONE and not self.auto_turn_signal_lane_change:
        done_dir = LaneChangeDirection.left if self.tbt_turn_blinker_done_side == BLINKER_LEFT else LaneChangeDirection.right
        if self.auto_turn_signal == done_dir:
          self.auto_turn_signal = LaneChangeDirection.none

    in_lc = self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    raw_lamps = (BLINKER_LEFT if carstate.leftBlinker else 0) | (BLINKER_RIGHT if carstate.rightBlinker else 0)
    hazard = raw_lamps == (BLINKER_LEFT | BLINKER_RIGHT)
    # Bridge the low-speed steering deadband only for our existing turn.
    # Never start a new lamp or transfer it to another side on this permission.
    rolling_hold = (turn_hold_allowed and nav_side != BLINKER_NONE and nav_side == self.tbt_turn_blinker_side and
                    getattr(carrotMan, "xTurnInfo", 0) == nav_side and carstate.canValid and
                    0. <= v_ego <= TBT_TURN_BLINKER_ROLL_MAX_MPS)
    tbt_lat_ok = lateral_active or (
      (getattr(carstate, "standstill", False) or rolling_hold) and
      getattr(carstate, "latEnabled", False) and
      not getattr(carstate, "steerFaultTemporary", False) and
      not getattr(carstate, "steerFaultPermanent", False)
    )
    lever_active = bool(getattr(carstate, "blinkerLever", False))
    tbt_drive_ok = (
      str(getattr(carstate, "gearShifter", "drive")) == "drive" and
      not getattr(carstate, "cruiseCancelState", False) and
      not lever_active and
      not trailer_maneuver_blocked and
      not (getattr(carstate, "naviTunnel", False) or getattr(carstate, "naviRoundabout", False))
    )
    if (not nav_allowed or not self.kick_model or in_lc or self.desire_disable_count != 0 or
        not tbt_lat_ok or not tbt_drive_ok or driver_enabled or self.blinker_ignore or
        self.atc_active == 2 or hazard):
      if lever_active and self.tbt_turn_blinker_side != BLINKER_NONE:
        mark_done(self.tbt_turn_blinker_side)
      else:
        reset_active()
      suppress_done_signal()
      return

    def check_entered(side):
      if nav_turn_side != side or v_ego < 1.0 / 3.6:
        return False
      sign = 1.0 if side == BLINKER_LEFT else -1.0
      signed = steer_deg * sign
      near_turn = x_dist is None or x_dist <= TBT_TURN_BLINKER_ENTER_DIST_M
      return (
        (near_turn and signed >= TBT_TURN_BLINKER_ENTER_DEG) or
        signed >= TBT_TURN_BLINKER_ENTER_FAR_DEG or
        (self.turn_disable_count > 0 and signed >= TBT_TURN_BLINKER_ENTER_DISABLE_DEG)
      )

    if self.tbt_turn_blinker_side != BLINKER_NONE:
      active = self.tbt_turn_blinker_side
      sign = 1.0 if active == BLINKER_LEFT else -1.0
      signed = steer_deg * sign
      if not self.tbt_turn_blinker_entered and check_entered(active):
        self.tbt_turn_blinker_entered = True
      if self.tbt_turn_blinker_entered:
        driver_abort = (
          bool(getattr(carstate, "steeringPressed", False)) and
          float(getattr(carstate, "steeringTorque", 0.0)) * sign < 0.0 and
          signed < -10.0
        )
        if signed <= TBT_TURN_BLINKER_DONE_DEG:
          self.tbt_turn_blinker_unwind_timer += DT_MDL
        else:
          self.tbt_turn_blinker_unwind_timer = 0.0
        if nav_side == active:
          self.tbt_turn_blinker_tail_timer = 0.0
        else:
          self.tbt_turn_blinker_tail_timer += DT_MDL
        finished = (
          driver_abort or
          signed <= TBT_TURN_BLINKER_DONE_FAST_DEG or
          self.tbt_turn_blinker_unwind_timer >= TBT_TURN_BLINKER_DONE_HOLD_S or
          self.tbt_turn_blinker_tail_timer >= TBT_TURN_BLINKER_POST_ATC_MAX_S
        )
        if finished:
          mark_done(active)
      elif nav_side != active:
        reset_active()

    if self.tbt_turn_blinker_side == BLINKER_NONE and nav_side != BLINKER_NONE and nav_side != self.tbt_turn_blinker_done_side:
      fork_ok = self.fork_cancel is None or self.fork_cancel.side != nav_side
      lamp_free_or_owned = (raw_lamps == 0) or (raw_lamps == nav_side and bool(self.boundary_indicator.blocked & nav_side))
      if fork_ok and lamp_free_or_owned:
        self.tbt_turn_blinker_side = nav_side
        self.tbt_turn_blinker_entered = check_entered(nav_side)
        self.tbt_turn_blinker_unwind_timer = 0.0
        self.tbt_turn_blinker_tail_timer = 0.0

    tbt_side = self.tbt_turn_blinker_side
    if tbt_side != BLINKER_NONE:
      fork_ok = self.fork_cancel is None or self.fork_cancel.side != tbt_side
      # Never hijack a driver-lit blinker (lamp already on without our isolation mask).
      lamp_free_or_owned = (raw_lamps == 0) or (raw_lamps == tbt_side and bool(self.boundary_indicator.blocked & tbt_side))
      if fork_ok and lamp_free_or_owned:
        self.boundary_indicator.own(time.monotonic(), tbt_side)
        self.auto_turn_signal = LaneChangeDirection.left if tbt_side == BLINKER_LEFT else LaneChangeDirection.right
        self.auto_turn_signal_lane_change = False
        return
      reset_active()

    suppress_done_signal()

  def _update_auto_signal(self, carstate, ssikssik_man, lateral_active, atc_enabled, atc_st, driver_st, previous,
                          turn_hold_allowed, turn_pose, nav_allowed=True):
    direction = LaneChangeDirection.none
    if self.atc_type != self._auto_atc_type:
      self._auto_lane_completed = False
    self._auto_atc_type = self.atc_type
    if previous == LaneChangeState.laneChangeFinishing and self.lane_change_state != previous:
      self._auto_lane_completed = True
    if self.lane_change_state == LaneChangeState.laneChangeStarting and previous != self.lane_change_state:
      self._auto_lane_completed = False
    if ((self.ssikssik_lane_change_count > 0 or self._auto_app_direction) and previous == LaneChangeState.off and
        self.lane_change_state == LaneChangeState.preLaneChange):
      self._auto_lane_completed = False
    common = (self.tesla_auto_signals and not getattr(carstate, "cruiseCancelState", False) and carstate.canValid and not carstate.trailerConnected and
                 not getattr(carstate, "vehicleSensorsInvalid", False) and
                 str(getattr(carstate, "gearShifter", "drive")) == "drive" and carstate.turnSignalDriverValid and
                 not driver_st and not self._manual_signal_direction and
                 not (carstate.leftBlinker and carstate.rightBlinker) and self.desire_disable_count == 0)
    stopped_hold = (self.auto_turn_journey.direction and turn_hold_allowed and getattr(carstate, "standstill", False) and
                    math.isfinite(carstate.vEgo) and abs(carstate.vEgo) < .1 and self.auto_signal_request_id and
                    getattr(carstate, "autoTurnSignalReadyRequestId", 0) == self.auto_signal_request_id)
    turn_desire = (1 if self.desire == log.Desire.turnLeft else 2 if self.desire == log.Desire.turnRight else 0) if atc_enabled else 0
    direction = self.auto_turn_journey.update(time.monotonic(), carstate, turn_pose, self.atc_type,
      getattr(ssikssik_man, "xDistToTurn", None), turn_desire, nav_allowed and common and (lateral_active or stopped_hold), lateral_active)
    permitted = common and lateral_active and (nav_allowed or self._auto_app_direction or self.ssikssik_lane_change_count)
    if not permitted or self.lane_change_state == LaneChangeState.off or self._auto_lane_completed:
      if not permitted and self._auto_lane_direction != LaneChangeDirection.none:
        self._auto_lane_completed = True
      self._auto_lane_direction = LaneChangeDirection.none
    elif (atc_enabled and self._auto_lane_direction == LaneChangeDirection.none and
          (self.lane_change_state == LaneChangeState.preLaneChange or previous == LaneChangeState.preLaneChange)):
      # The existing FSM owns the maneuver, including a bounded App preparation wait.
      self._auto_lane_direction = LaneChangeDirection.left if atc_st == BLINKER_LEFT else LaneChangeDirection.right
    if permitted and not direction and not self.auto_turn_journey.consumed:
      if self._auto_lane_direction != LaneChangeDirection.none:
        direction = self._auto_lane_direction
      elif (not self._auto_lane_completed and self.atc_active != 2 and not self.blinker_ignore and
            self.atc_type in ("atc left", "atc right") and getattr(ssikssik_man, "xTurnInfo", 0) in (1, 2) and
            0 < getattr(ssikssik_man, "xDistToTurn", 0) <= min(250, max(40, carstate.vEgo * 8 + 20))):
        direction = LaneChangeDirection.left if ssikssik_man.xTurnInfo == 1 else LaneChangeDirection.right
    if direction != LaneChangeDirection.none and direction != self.auto_signal_direction:
      self._auto_signal_counter += 1
    self.auto_signal_direction = direction
    self.auto_signal_request_id = self._auto_signal_counter if direction != LaneChangeDirection.none else 0
