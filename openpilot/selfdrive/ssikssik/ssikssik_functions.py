import time
from enum import Enum

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.ssikssik.drive_mode_profile import NEUTRAL_PROFILE, get_drive_mode_profile
import numpy as np
from openpilot.common.realtime import DT_MDL
from openpilot.common.constants import CV
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.selfdrive.ssikssik.ssikssik_man_input import LANE_CHANGE_BOOST_HOLD_S, get_ssikssik_man
from openpilot.selfdrive.ssikssik.t_follow import (
  get_t_follow_mode_factor, get_t_follow_mode_max, get_speed_t_follow_factor, ramp_t_follow,
  BASE_GAPS_CS, FOLLOW_BRAKE, ramp_mode_t_follow_factor, read_gap_times_cs,
)
from openpilot.selfdrive.ssikssik.radar_motion.lane_change_gap import LaneChangeGapPlan, LaneChangeGapTracker
from openpilot.selfdrive.ssikssik.driving_mode import DrivingMode, DrivingModeDetector, get_mode_lead_response
from openpilot.selfdrive.ssikssik.traffic_stop import TrafficStopModelLeadMatcher, is_traffic_stop_entry_allowed
from openpilot.selfdrive.controls.lib.desire_lib.ev4_overtake import radar_fault
from openpilot.selfdrive.controls.lib.longitudinal_fast_radar import FAST_RADAR_MAX_SELECTION_AGE_S
from openpilot.selfdrive.controls.radar_constants import RADAR_TO_CAMERA
from openpilot.selfdrive.selfdrived.events import Events

EventName = log.OnroadEvent.EventName
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
LANE_CHANGE_IGNORE_LEAD_MAX_S = 3.5
LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS = 8.3     # 30 km/h
LANE_CHANGE_IGNORE_LEAD_MIN_DREL_M = 14.0
LANE_CHANGE_IGNORE_LEAD_MIN_HEADWAY_S = 0.55
LANE_CHANGE_IGNORE_LEAD_MIN_VLEAD_MPS = 5.0    # 18 km/h
LANE_CHANGE_IGNORE_LEAD_MIN_ALEAD_MPS2 = -2.0
LANE_CHANGE_IGNORE_LEAD_MAX_CLOSING_MPS = 3.5
LANE_CHANGE_IGNORE_LEAD_MIN_TTC_S = 2.8
LANE_CHANGE_IGNORE_LEAD_FAR_MIN_DREL_M = 30.0
LANE_CHANGE_IGNORE_LEAD_FAR_MAX_CLOSING_MPS = 10.0  # 36 km/h when left-overtaking from >=30 m with >=3.5 s TTC
LANE_CHANGE_IGNORE_LEAD_FAR_MIN_TTC_S = 3.5
LANE_CHANGE_IGNORE_LEAD_COMFORT_BRAKE = 2.4
# LaneChangeFastAccel also lifts the cruise acceleration ceiling while the
# boost is active (EV4: base acceleration capped overtakes at 0.7-0.8 m/s^2).
# Never lowers a user ceiling above LANE_CHANGE_ACCEL_MAX; the scale ramps so
# neither entry nor exit steps the MPC limit.
LANE_CHANGE_ACCEL_SCALE = 1.5
LANE_CHANGE_ACCEL_MAX = 1.2  # m/s^2
LANE_CHANGE_ACCEL_RISE_S = 0.5
LANE_CHANGE_ACCEL_FALL_S = 1.5
CURVE_DECEL_MAX_KPH = 80.0
CURVE_DECEL_START_KPH = 3.0
CURVE_DECEL_END_KPH = 1.0

def ramp_lane_change_accel_scale(scale, boost, dt):
  if boost:
    return min(LANE_CHANGE_ACCEL_SCALE, scale + (LANE_CHANGE_ACCEL_SCALE - 1.0) * dt / LANE_CHANGE_ACCEL_RISE_S)
  return max(1.0, scale - (LANE_CHANGE_ACCEL_SCALE - 1.0) * dt / LANE_CHANGE_ACCEL_FALL_S)


def lane_change_accel_limit(accel, scale):
  if scale <= 1.0 or accel <= 0.0:
    return accel
  return max(accel, min(accel * scale, LANE_CHANGE_ACCEL_MAX))


class XState(Enum):
  lead = 0
  cruise = 1
  e2eCruise = 2
  e2eStop = 3
  e2ePrepare = 4
  e2eStopped = 5
  e2eStopPrepare = 6

  def __str__(self):
    return self.name

def get_driving_mode_factors(driving_mode: DrivingMode, eco_factor: float = 0.9,
                             safe_factor: float = 0.8) -> tuple[float, float]:
  """Return the accel/comfort and following-time factors for a drive mode."""
  if driving_mode == DrivingMode.Eco:
    return eco_factor, get_t_follow_mode_factor(eco_factor)
  if driving_mode == DrivingMode.Safe:
    return safe_factor, get_t_follow_mode_factor(safe_factor)
  return 1.0, 1.0


def get_driving_mode_comfort_brake_factor(driving_mode: DrivingMode) -> float:
  """Keep Eco efficient while giving Safe a modestly earlier braking profile."""
  return 0.9 if driving_mode == DrivingMode.Safe else 1.0


COMFORT_BRAKE_DEFAULT = 2.4
COMFORT_BRAKE_MIN = 1.0
COMFORT_BRAKE_MAX = 5.0


def read_cruise_max_accel(params):
  """속도별 최대 가속도(0.01 단위 정수)를 m/s²로 읽는다. 없거나 범위 밖인 값은 기본값을 쓴다."""
  values = []
  for i, default in enumerate(A_CRUISE_MAX_V_SSIKSSIK):
    try:
      raw = float(params.get_float(f"CruiseMaxVals{i}"))
    except Exception:
      raw = 0.
    values.append(raw / 100. if 1. <= raw <= 250. else default)
  return tuple(values)


def read_comfort_brake(params):
  """ej 탭 ComfortBrake 파라미터(0.1 단위 정수)를 m/s²로 읽는다.

  파일이 없거나(최초 설치) 구 빌드(미등록 키)에서는 기본값 2.4를 쓴다.
  0 이하 값은 v²/(2·CB) 안전거리 계산을 망가뜨리므로 1.0~5.0으로 클립한다.
  """
  try:
    value = params.get("ComfortBrake", return_default=True)
  except Exception:
    return COMFORT_BRAKE_DEFAULT
  if value is None:
    return COMFORT_BRAKE_DEFAULT
  try:
    brake = float(value) * 0.1
  except (TypeError, ValueError):
    return COMFORT_BRAKE_DEFAULT
  if not np.isfinite(brake):
    return COMFORT_BRAKE_DEFAULT
  return float(np.clip(brake, COMFORT_BRAKE_MIN, COMFORT_BRAKE_MAX))

class TrafficState(Enum):
  off = 0
  red = 1
  green = 2

  def __str__(self):
    return self.name

A_CRUISE_MAX_BP_SSIKSSIK = [0., 10 * CV.KPH_TO_MS, 40 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS, 80 * CV.KPH_TO_MS, 110 * CV.KPH_TO_MS, 140 * CV.KPH_TO_MS]
A_CRUISE_MAX_V_SSIKSSIK = (1.60, 1.60, 1.20, 1.00, 0.80, 0.70, 0.60)  # m/s² defaults (CruiseMaxVals0-6), before driving-mode adjustments

class SsikssikPlanner:
  cruise_max_accel = None  # defaults until CruiseMaxVals0-6 are read
  gap_times_cs = BASE_GAPS_CS
  PADDLE_HINT_DECEL = 0.6  # m/s^2, the model-planned light stops after a paddle ran -0.4..-0.6 (§47)
  PADDLE_HINT_MIN_SPEED = 30. * CV.KPH_TO_MS  # the light is picked up within ~105-120 m at this speed

  def __init__(self, signal_assist=None, start_guard=None, stop_prepare=None):
    # SignalAssistMode defaults OFF; injected helpers support offline comparison.
    self.signal_assist = signal_assist
    self._signal_runtime = None
    if signal_assist is None:
      from openpilot.selfdrive.ssikssik.signal_assist_runtime import SignalAssistRuntime
      runtime = SignalAssistRuntime()
      if runtime.assist is not None:
        self._signal_runtime = runtime
        self.signal_assist = runtime.assist
    self.signal_decision = None
    from openpilot.selfdrive.ssikssik.signal_start_guard import SignalStartRuntime
    self._start_runtime = SignalStartRuntime() if start_guard is None else None
    self.start_guard = start_guard if start_guard is not None else self._start_runtime.guard
    self.start_decision = None
    from openpilot.selfdrive.ssikssik.signal_red_stop import RedStop
    self._red_stop = RedStop()
    from openpilot.selfdrive.ssikssik.signal_paint_stop import PaintStop
    self.paint_stop = PaintStop()
    from openpilot.selfdrive.ssikssik.signal_stop_prepare_runtime import SignalPrepareRuntime
    self._prepare_runtime = SignalPrepareRuntime() if stop_prepare is None else None
    self.stop_prepare = stop_prepare if stop_prepare is not None else self._prepare_runtime.prepare
    self.prepare_decision = None
    self.prepare_control_active = False
    self.signal_detection_suspended = False
    self.signal_observation_color = 0
    self.signal_green_active = False
    self.signal_lead_present = False
    self._signal_stop_owned = False
    self._paddle_stop = False
    self.paddleSignalPriority = True
    self._paddle_hint_v = 1e3
    self.params = Params()
    # Take one snapshot per planner start so a web edit cannot shorten a live gap.
    self.gap_times_cs = read_gap_times_cs(self.params)
    self.params_count = 0
    self.frame = 0

    #self.log = ""

    #self.aChangeCost = 200
    #self.aChangeCostStart = 40
    #self.tFollowSpeedAdd = 0.0
    #self.tFollowSpeedAddM = 0.0
    #self.tFollowLeadCarSpeed = 0.0
    #self.tFollowLeadCarAccel = 0.0
    #self.lo_timer = 0
    #self.v_ego_prev = 0.0

    self.trafficState = TrafficState.off
    self.xStopFilter = MyMovingAverage(3)
    self.xStopFilter2 = MyMovingAverage(15)
    self.vFilter = MyMovingAverage(10)
    #self.t_follow_prev = self.get_T_FOLLOW()
    self.stop_distance = 6.0
    self.fakeCruiseDistance = 0.0
    self.xState = XState.cruise
    self.xStop = 0.0
    self.actual_stop_distance = 0.0
    #self.debugLongText = ""
    self.stopping_count = 0
    self.traffic_starting_count = 0
    self.user_stop_distance = -1

    self.t_follow_last = 1.5
    self._tf_base_last = 1.5
    self.lane_change_active = False
    self.lane_change_gap = LaneChangeGapPlan()
    self._lane_change_tracker = LaneChangeGapTracker()
    self._lane_change_model_ns = 0
    self.lane_change_fast_accel = False
    self.lane_change_ignore_lead = True
    self.lane_change_ignore_lead_active = False
    self._lc_ignore_active_session = False
    self._lc_ignore_started_s = 0.0
    self._lc_ignore_entry_id = None
    self._lc_ignore_last_drel = None
    self._lc_ignore_departed = False
    self.lane_change_accel_boost = False
    self.lane_change_restore_follow = False
    self.lane_change_closing = False
    self.lane_change_follow_margin = None
    self._lane_change_closing_track = None
    self._lane_change_boost_hold = 0.0
    self._lane_change_accel_scale = 1.0

    self.startSignCount = 0
    self.stopSignCount = 0

    self.stop_distance = 6.0
    self.trafficStopDistanceAdjust = 2.5 #params.get_float("TrafficStopDistanceAdjust") / 100.
    self.comfortBrake = read_comfort_brake(self.params)
    self.comfort_brake = self.comfortBrake

    self.soft_hold_active = 0
    self.events = Events()
    self.myDrivingMode = DrivingMode(self.params.get_int("MyDrivingMode"))
    self.myDrivingMode_last = self.myDrivingMode
    self.myDrivingModeAuto = self.params.get_int("MyDrivingModeAuto")
    try:
      self.vehicle_drive_mode_profile = bool(self.params.get_bool("VehicleDriveModeProfile"))
    except (AttributeError, KeyError, AssertionError, TypeError, ValueError):
      self.vehicle_drive_mode_profile = False
    self.drive_mode_profile = NEUTRAL_PROFILE
    self.myDrivingMode_disable_auto = False
    self.myEcoModeFactor = 0.9
    self.mySafeModeFactor = 0.8
    self.myHighModeFactor = 1.2
    self.drivingModeDetector = DrivingModeDetector()
    self.mySafeFactor = 1.0
    self.myTFollowFactor = 1.0

    self.leadAccelResponse = 0
    self.leadAccelResponseBase = 0
    self.dynamicTFollowLC = 1.0
    self.speedTFFactor = 10
    self.tFollowDecelBoost = 0.0
    self._tf_decel_extra = 0.0
    self._tf_decel_base = None
    self._tf_mode_factor = None
    self.personality = 1


    self.aChangeCostStarting = 10.0
    self.stopGoAssist = 0

    self.trafficLightDetectMode = 2 # 0: None, 1:Stop, 2:Stop&Go
    self.trafficState_ssikssik = 0
    self.ssikssik_stay_stop = False

    self.eco_over_speed = 2
    self.eco_target_speed = 0
    
    self.autoNaviSpeedDecelRate = 1.5

    self.desireState = 0.0
    self.desireStateCount = 0
    self.jerk_factor = 1.0

    self.activeCarrot = 0
    self.xDistToTurn = 0
    self.atcType = ""
    self.atc_active = False
    self.navi_decel_active = False
    self.curve_decel_active = False

    self._stop_x_rl = None
    self._traffic_stop_model_lead_matcher = TrafficStopModelLeadMatcher()
    self.trafficStopModelLeadOffset = 0.0
    self.last_event_time = 0.0
    self.vehicle_navi_junction_assist = False
    self.vehicle_navi_junction_accel_limited = False

  def _params_update(self):
    self.frame += 1
    self.params_count += 1
    if self.params_count % 10 == 0:
      myDrivingMode = DrivingMode(self.params.get_int("MyDrivingMode"))
      if myDrivingMode != self.myDrivingMode_last:
        self.myDrivingMode_disable_auto = True
      self.myDrivingMode_last = myDrivingMode
      
      self.myDrivingModeAuto = self.params.get_int("MyDrivingModeAuto")
      if self.myDrivingModeAuto > 0 and not self.myDrivingMode_disable_auto:
        self.myDrivingMode = self.drivingModeDetector.get_mode(self.myDrivingModeAuto)
      else:
        self.myDrivingMode = myDrivingMode

    if self.params_count == 10:
      self.myHighModeFactor = 1.2 #float(self.params.get_int("MyHighModeFactor")) / 100.
      self.trafficLightDetectMode = self.params.get_int("TrafficLightDetectMode") # 0: None, 1:Stop, 2:Stop&Go
    elif self.params_count == 20:
      self.leadAccelResponseBase = int(np.clip(self.params.get_int("LeadAccelResponse"), 0, 5))
      self.dynamicTFollowLC = self.params.get_float("DynamicTFollowLC") / 100.
      self.lane_change_fast_accel = self.params.get_bool("LaneChangeFastAccel")
      try:
        self.lane_change_ignore_lead = bool(self.params.get_bool("LaneChangeIgnoreLead"))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.lane_change_ignore_lead = True
      self.speedTFFactor = int(np.clip(self.params.get_int("SpeedTFFactor"), 10, 30))
      boost = self.params.get_float("TFollowDecelBoost")
      if np.isfinite(boost) and boost >= 0.:
        self.tFollowDecelBoost = boost / 100.
    elif self.params_count == 30:
      self.cruise_max_accel = read_cruise_max_accel(self.params)
    elif self.params_count == 40:
      self.comfortBrake = read_comfort_brake(self.params)
      self.stop_distance = self.params.get_float("StopDistanceSsikssik") / 100.
      self.eco_over_speed = self.params.get_int("CruiseEcoControl")
      self.autoNaviSpeedDecelRate = float(self.params.get_int("AutoNaviSpeedDecelRate")) * 0.01
      self.aChangeCostStarting = self.params.get_float("AChangeCostStarting")
      self.stopGoAssist = self.params.get_int("StopGoLongAssist")
      self.trafficStopDistanceAdjust = self.params.get_float("TrafficStopDistanceAdjust") / 100.
      self.paddleSignalPriority = self.params.get_int("PaddleSignalPriority") > 0
      try:
        self.vehicle_navi_junction_assist = bool(self.params.get_bool("VehicleNaviJunctionAssist"))
      except (KeyError, AssertionError, TypeError, ValueError):
        self.vehicle_navi_junction_assist = False
      try:
        self.vehicle_drive_mode_profile = bool(self.params.get_bool("VehicleDriveModeProfile"))
      except (AttributeError, KeyError, AssertionError, TypeError, ValueError):
        self.vehicle_drive_mode_profile = False
    elif self.params_count >= 100:

      self.params_count = 0

  def get_ssikssik_accel(self, v_ego):
    factor = (self.myHighModeFactor * self.drive_mode_profile.accel
              if self.myDrivingMode == DrivingMode.High else self.mySafeFactor)
    accel = np.interp(v_ego, A_CRUISE_MAX_BP_SSIKSSIK, self.cruise_max_accel or A_CRUISE_MAX_V_SSIKSSIK) * factor
    accel = lane_change_accel_limit(accel, getattr(self, '_lane_change_accel_scale', 1.0))
    if self.vehicle_navi_junction_accel_limited:
      accel = min(accel, 0.8)
    return accel

  def _update_vehicle_navi_junction_assist(self, sm, carstate):
    # SsikssikServ owns external-navigation priority. Raw carState intentionally
    # retains stock observations even while external navigation is connected.
    junction = get_ssikssik_man(sm)
    jtype = int(getattr(junction, "vehicleNaviJunctionType", 0))
    jdist = float(getattr(junction, "vehicleNaviJunctionDistance", -1.0))
    self.vehicle_navi_junction_accel_limited = bool(
      self.vehicle_navi_junction_assist and jtype in (1, 2) and 0.0 <= jdist <= 300.0 and
      carstate.vEgo > 10.0 and not carstate.gasPressed
    )

  def _get_base_t_follow(self, personality, v_ego):
    if personality == log.LongitudinalPersonality.moreRelaxed:
      self.jerk_factor = 1.0
      gap = 3
    elif personality == log.LongitudinalPersonality.relaxed:
      self.jerk_factor = 1.0
      gap = 2
    elif personality == log.LongitudinalPersonality.standard:
      self.jerk_factor = 0.7
      gap = 1
    elif personality == log.LongitudinalPersonality.aggressive:
      self.jerk_factor = 0.5
      gap = 0
    else:
      raise NotImplementedError("Longitudinal personality not supported")
    return self.gap_times_cs[gap] / 100.0

  def _apply_speed_t_follow_scale(self, tf_base, v_ego):
    return float(tf_base * get_speed_t_follow_factor(self.speedTFFactor, v_ego * CV.MS_TO_KPH))

  def _apply_decel_hold_and_boost_t_follow(self, tf_target, a_ego):
    # Hold only the unboosted baseline. Feeding the previous boosted target
    # back here would add the same margin on every planner cycle.
    previous_extra = self._tf_decel_extra
    previous_base = tf_target - previous_extra if self._tf_decel_base is None else self._tf_decel_base
    self._tf_decel_base = max(tf_target, previous_base) if a_ego <= -0.2 else tf_target
    requested_extra = float(np.interp(a_ego, [-2.5, -1.0, -0.3, 0.0], [0.50, 0.25, 0.06, 0.0])) * self.tFollowDecelBoost
    # Add braking margin promptly; release only the extra margin progressively
    # so its removal does not suddenly invite acceleration to a shorter gap.
    self._tf_decel_extra = max(requested_extra, previous_extra - 0.10 * DT_MDL)
    return float(self._tf_decel_base + self._tf_decel_extra)


  def _clip_t_follow(self, t_follow):
    # The selected, speed-scaled baseline can exceed every fixed base gap.
    # Preserve the deceleration hold when speed (and its multiplier) falls.
    tf_max = max(self._tf_mode_target, self._tf_decel_base)
    tf_max = get_t_follow_mode_max(tf_max, 1.0, self._tf_decel_extra)
    return float(np.clip(t_follow, 0.3, max(0.3, tf_max)))

  def get_T_FOLLOW(self, personality=log.LongitudinalPersonality.standard, v_ego=0.0, a_ego=0.0):
    tf_base = self._get_base_t_follow(personality, v_ego)
    tf_target = self._apply_speed_t_follow_scale(tf_base, v_ego)
    self._tf_mode_factor = ramp_mode_t_follow_factor(
      self.myTFollowFactor, self.myTFollowFactor if self._tf_mode_factor is None else self._tf_mode_factor, DT_MDL,
    )
    tf_mode_target = float(tf_target * self._tf_mode_factor)
    self._tf_mode_target = tf_mode_target
    tf_adjusted = self._apply_decel_hold_and_boost_t_follow(tf_mode_target, a_ego)
    tf_final = self._clip_t_follow(tf_adjusted)
    self._tf_applied = float(tf_final)
    # Apply the baseline increase ramp once per planner cycle.
    self._tf_base_last = ramp_t_follow(tf_final, self._tf_base_last, self._tf_decel_extra, DT_MDL)
    self.t_follow_last = float(self._tf_base_last)
    return self.t_follow_last


  def _update_model_desire(self, sm):
    meta = sm['modelV2'].meta
    carState = sm['carState']
    self.lane_change_active = meta.laneChangeState in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)

    if meta.laneChangeState == LaneChangeState.laneChangeStarting:
      self.desireState = meta.desireState[3] if carState.leftBlinker else meta.desireState[4]
      self.desireStateCount += 1
    else:
      self.desireState = 0.0
      self.desireStateCount = 0

    # Keep the faster MPC response for a moment after the manoeuvre so the
    # acceleration that started during the lane change is not re-smoothed.
    boost_enabled = self.lane_change_fast_accel or self.lane_change_ignore_lead
    if boost_enabled and self.lane_change_active:
      self._lane_change_boost_hold = LANE_CHANGE_BOOST_HOLD_S
    else:
      self._lane_change_boost_hold = max(0.0, self._lane_change_boost_hold - DT_MDL) if boost_enabled else 0.0
    self.lane_change_accel_boost = boost_enabled and (self.lane_change_active or self._lane_change_boost_hold > 0.0)
    self._lane_change_accel_scale = ramp_lane_change_accel_scale(self._lane_change_accel_scale, self.lane_change_accel_boost, DT_MDL)

    self._update_lane_change_gap(sm)
    self._update_lane_change_ignore_lead(sm)

  def protect_lane_change_follow(self, sm, enabled):
    """Recheck the selected lead during the manoeuvre and its acceleration tail."""
    previous = getattr(self, '_lane_change_closing_track', None)
    self._lane_change_closing_track = None
    self.lane_change_restore_follow = False
    self.lane_change_closing = False
    self.lane_change_follow_margin = None
    in_window = self.lane_change_accel_boost or self.lane_change_ignore_lead_active
    if not enabled or (not in_window and previous is None):
      return

    keys = ('carState', 'modelV2', 'radarState')
    valid = all(sm.valid[key] and sm.alive[key] for key in keys) and not radar_fault(sm['radarState'])
    # Model and radar can lag together while a new liveTracks frame triggers
    # planning. An expired selection can still be present in the fallback view.
    if valid:
      stamps = tuple(sm.logMonoTime[key] for key in keys)
      live_age = sm.logMonoTime.get('liveTracks', 0) - sm.logMonoTime['radarState']
      valid = (min(stamps) > 0 and max(stamps) - min(stamps) <= 200_000_000
               and live_age <= FAST_RADAR_MAX_SELECTION_AGE_S * 1e9)
    lead = sm['radarState'].leadOne
    v_ego = float(sm['carState'].vEgo)
    if valid and not lead.status:
      return
    # An early cancellation can expire the boost while still closing on the
    # same vehicle. Only carry protection across continuous radar updates.
    if not in_window and (not valid or previous[0] != lead.radarTrackId
                          or not 0 <= sm.logMonoTime['radarState'] - previous[1] <= 200_000_000):
      return
    if valid and np.isfinite((v_ego, lead.dRel, lead.vRel, lead.vLead, lead.aLeadK)).all() and lead.dRel > 0.0:
      # A gap that disappears within the boost hold is already too small to
      # drop leadOne. Do not assume a turn signal means ego has moved aside.
      closing = max(-lead.vRel, v_ego - lead.vLead)
      horizon = LANE_CHANGE_BOOST_HOLD_S
      gap = lead.dRel - max(0.0, closing) * horizon + 0.5 * min(0.0, lead.aLeadK) * horizon**2
      minimum = max(LANE_CHANGE_IGNORE_LEAD_MIN_DREL_M, LANE_CHANGE_IGNORE_LEAD_MIN_HEADWAY_S * v_ego)
      if gap > minimum:
        if (self.lane_change_accel_boost and self.lane_change_ignore_lead_active
            and lead.radar and lead.radarTrackId >= 0 and closing > 0.2 and v_ego >= LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS):
          self.lane_change_follow_margin = gap - minimum
        return
      # Only fresh, selected radar data can request additional deceleration.
      self.lane_change_closing = bool(lead.radar and lead.radarTrackId >= 0 and closing > 0.2
                                      and v_ego >= LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS)

    if self.lane_change_closing:
      self._lane_change_closing_track = (lead.radarTrackId, sm.logMonoTime['radarState'])
    elif not in_window:
      return

    # Stale or malformed data vetoes relief but cannot create a brake request.
    # Keep tracking the original entry ID so a handoff never restarts ignore.
    self.lane_change_restore_follow = True
    self.lane_change_ignore_lead_active = False
    self.lane_change_accel_boost = False
    self._lane_change_accel_scale = 1.0

  def _reset_lane_change_ignore_lead(self):
    self.lane_change_ignore_lead_active = False
    self._lc_ignore_active_session = False
    self._lc_ignore_started_s = 0.0
    self._lc_ignore_entry_id = None
    self._lc_ignore_last_drel = None
    self._lc_ignore_departed = False

  def _update_lane_change_ignore_lead(self, sm):
    """Temporarily ignore the departing leadOne during laneChangeStarting when safe."""
    if not getattr(self, 'lane_change_ignore_lead', False):
      self._reset_lane_change_ignore_lead()
      return

    meta = sm['modelV2'].meta
    if meta.laneChangeState != LaneChangeState.laneChangeStarting:
      self._reset_lane_change_ignore_lead()
      return

    valid = all(sm.valid[key] and sm.alive[key] for key in ('carState', 'modelV2', 'radarState'))
    if not valid:
      self.lane_change_ignore_lead_active = False
      return

    state, radar = sm['carState'], sm['radarState']
    now_s = float(sm.logMonoTime['modelV2']) * 1e-9
    v_ego = float(state.vEgo)
    lc_dir = getattr(meta, 'laneChangeDirection', LaneChangeDirection.none)
    if lc_dir == LaneChangeDirection.left:
      direction = -1
    elif lc_dir == LaneChangeDirection.right:
      direction = 1
    elif state.leftBlinker != state.rightBlinker:
      direction = -1 if state.leftBlinker else 1
    else:
      direction = 0

    if direction == 0 or state.brakePressed or v_ego < LANE_CHANGE_IGNORE_LEAD_MIN_VEGO_MPS:
      self.lane_change_ignore_lead_active = False
      return

    # Never accelerate past a slower lead while executing or preparing an ATC exit/turn maneuver
    # (000003c7 s12: accelerating into a slower lead during a right fork pre-lane move caused hard braking).
    if getattr(self, 'atc_active', False):
      self.lane_change_ignore_lead_active = False
      return
    ssikssik_man = sm['carrotMan'] if 'carrotMan' in sm.valid else None
    if ssikssik_man is not None:
      atc_type = str(getattr(ssikssik_man, 'atcType', '') or '')
      x_dist = float(getattr(ssikssik_man, 'xDistToTurn', 0.0) or 0.0)
      if direction == 1 and 'right' in atc_type and 0.0 < x_dist <= 2000.0:
        self.lane_change_ignore_lead_active = False
        return
      if atc_type and not atc_type.endswith(' prepare') and atc_type not in ('none', 'straight'):
        self.lane_change_ignore_lead_active = False
        return

    lead = radar.leadOne
    if not self._lc_ignore_active_session:
      self._lc_ignore_active_session = True
      self._lc_ignore_started_s = now_s
      if lead is not None and lead.status:
        self._lc_ignore_entry_id = int(lead.radarTrackId) if (lead.radar and lead.radarTrackId >= 0) else None
        self._lc_ignore_last_drel = float(lead.dRel)
        self._lc_ignore_departed = False
      else:
        self._lc_ignore_entry_id = None
        self._lc_ignore_last_drel = None
        self._lc_ignore_departed = True

    if self._lc_ignore_departed or (now_s - self._lc_ignore_started_s) > LANE_CHANGE_IGNORE_LEAD_MAX_S:
      self.lane_change_ignore_lead_active = False
      return

    if lead is None or not lead.status:
      self._lc_ignore_departed = True
      self.lane_change_ignore_lead_active = False
      return

    d_rel = float(lead.dRel)
    v_lead = float(lead.vLead)
    a_lead = float(lead.aLeadK)
    if not (np.isfinite(d_rel) and np.isfinite(v_lead) and np.isfinite(a_lead)):
      self.lane_change_ignore_lead_active = False
      return

    # Confirm leadOne is still the original departing lead; never ignore a new destination-lane lead.
    if self._lc_ignore_entry_id is not None:
      if not (lead.radar and int(lead.radarTrackId) == self._lc_ignore_entry_id):
        self._lc_ignore_departed = True
        self.lane_change_ignore_lead_active = False
        return
    else:
      if (lead.radar and lead.radarTrackId >= 0) or self._lc_ignore_last_drel is None or abs(d_rel - self._lc_ignore_last_drel) > 6.0:
        self._lc_ignore_departed = True
        self.lane_change_ignore_lead_active = False
        return
    self._lc_ignore_last_drel = d_rel

    # Hard collision-safety guards on the departing lead and target-side blindspot.
    blindspot = bool(state.leftBlindspot if direction == -1 else state.rightBlindspot)
    if blindspot:
      self.lane_change_ignore_lead_active = False
      return
    min_drel = max(LANE_CHANGE_IGNORE_LEAD_MIN_DREL_M, LANE_CHANGE_IGNORE_LEAD_MIN_HEADWAY_S * v_ego)
    if d_rel < min_drel or v_lead < LANE_CHANGE_IGNORE_LEAD_MIN_VLEAD_MPS or a_lead < LANE_CHANGE_IGNORE_LEAD_MIN_ALEAD_MPS2:
      self.lane_change_ignore_lead_active = False
      return
    closing = v_ego - v_lead
    far_left_overtake = (
      direction == -1 and d_rel >= LANE_CHANGE_IGNORE_LEAD_FAR_MIN_DREL_M and
      closing <= LANE_CHANGE_IGNORE_LEAD_FAR_MAX_CLOSING_MPS and
      (closing <= 0.2 or (d_rel / closing) >= LANE_CHANGE_IGNORE_LEAD_FAR_MIN_TTC_S)
    )
    if not far_left_overtake:
      if closing > LANE_CHANGE_IGNORE_LEAD_MAX_CLOSING_MPS:
        self.lane_change_ignore_lead_active = False
        return
      if closing > 0.2 and (d_rel / closing) < LANE_CHANGE_IGNORE_LEAD_MIN_TTC_S:
        self.lane_change_ignore_lead_active = False
        return

    # Destination-lane front obstacle check: never accelerate into a close or slower vehicle ahead in the target lane.
    t_follow = max(0.7, float(getattr(self, 't_follow_last', 1.2)))
    stop_dist = max(4.0, float(getattr(self, 'stop_distance', 6.0)))
    side_candidates = []
    primary_side = radar.leadLeft if direction == -1 else radar.leadRight
    if primary_side is not None:
      side_candidates.append(primary_side)
    extra_side = getattr(radar, 'leadsLeft' if direction == -1 else 'leadsRight', None)
    if extra_side is not None:
      side_candidates.extend(extra_side)
    second = getattr(radar, 'leadTwo', None)
    if second is not None:
      side_candidates.append(second)

    for cand in side_candidates:
      if cand is None or not getattr(cand, 'status', False):
        continue
      cand_id = int(getattr(cand, 'radarTrackId', -1))
      if self._lc_ignore_entry_id is not None and cand_id == self._lc_ignore_entry_id:
        continue
      c_drel = float(getattr(cand, 'dRel', 0.0))
      c_vlead = float(getattr(cand, 'vLead', 0.0))
      if not (np.isfinite(c_drel) and np.isfinite(c_vlead)) or c_drel <= 0.0:
        continue
      if c_vlead > v_ego + 2.0:
        # Target-lane car pulling away rapidly (e.g. 000003c7 s05 at 128 kph): only require a basic clearance floor.
        if c_drel <= max(12.0, stop_dist + 4.0):
          self.lane_change_ignore_lead_active = False
          return
      else:
        safe_gap = stop_dist + t_follow * v_ego + max(0.0, v_ego**2 - max(0.0, c_vlead)**2) / (2.0 * LANE_CHANGE_IGNORE_LEAD_COMFORT_BRAKE)
        if c_drel <= safe_gap or (c_drel < 15.0 and c_vlead < v_ego + 1.0):
          self.lane_change_ignore_lead_active = False
          return

    self.lane_change_ignore_lead_active = True

  def _update_lane_change_gap(self, sm):
    state, model, radar = sm['carState'], sm['modelV2'], sm['radarState']
    fast = bool(getattr(self, 'lane_change_fast_accel', False))  # side candidates are read only in fast mode
    signal = state.leftBlinker != state.rightBlinker
    direction = ((-1 if state.leftBlinker else 1) if signal else self._lane_change_tracker.direction) if self.lane_change_active else 0
    now_ns = int(sm.logMonoTime['modelV2'])
    valid = all(sm.valid[key] and sm.alive[key] for key in ('carState', 'modelV2', 'radarState'))
    valid = valid and abs(now_ns - int(sm.logMonoTime['radarState'])) <= 200_000_000
    if not valid or direction == 0:
      self._lane_change_tracker.reset()
      self.lane_change_gap = LaneChangeGapPlan(active=self.lane_change_active, reason='invalid-input' if self.lane_change_active else 'inactive')
      self._lane_change_model_ns = 0
      return
    if now_ns == self._lane_change_model_ns:
      return  # fast radar must not count the same model/pose twice
    self._lane_change_model_ns = now_ns
    pose = sm['livePose']
    angular = pose.angularVelocityDevice
    pose_valid = (sm.valid['livePose'] and sm.alive['livePose'] and pose.inputsOK and pose.sensorsOK and angular.valid
                  and abs(now_ns - int(sm.logMonoTime['livePose'])) <= 150_000_000)
    self.lane_change_gap = self._lane_change_tracker.update(
      now=now_ns * 1e-9, direction=direction, v_ego=float(state.vEgo),
      yaw_rate=float(angular.z) if pose_valid else float('nan'),
      path_t=tuple(model.position.t), path_x=tuple(model.position.x), path_y=tuple(model.position.y),
      primary=radar.leadOne, secondary=radar.leadTwo,
      blindspot=not signal or bool(state.leftBlindspot if direction == -1 else state.rightBlindspot), valid=valid,
      side_lead=(radar.leadLeft if direction == -1 else radar.leadRight) if fast else None,
      fast=fast,
    )


  def update_stop_dist(self, stop_x):
    stop_x = self.xStopFilter.process(stop_x, median = True)
    stop_x = self.xStopFilter2.process(stop_x)
    return stop_x

  def check_model_stopping(self, v_cruise, v, v_ego, a_ego, model_x, y, d_rel):
    v_ego_kph = v_ego * CV.MS_TO_KPH
    model_v = self.vFilter.process(v[-1])
    startSign = model_v > 5.0 or model_v > (v[0] + 2)

    if v_ego_kph < 1.0:
      stopSign = model_x < 20.0 and model_v < 10.0
    elif v_ego_kph < 82.0:
      stopSign = (model_x < d_rel - 3.0 and
                  model_x < np.interp(v[0] * 3.6, [60, 80], [120.0, 150]) and
                  ((model_v < 3.0) or (model_v < v[0] * 0.7)) and
                  abs(y[-1]) < 5.0)
      # 정상 주행 중 감속하는 경우(카메라 감속 등)에는 오감지가 많음.
      # 회생 감속으로 v_cruise가 0인 경우에는 신호를 감지하도록 함.
      if v_cruise != 0 and (self.xState == XState.e2eCruise and a_ego < -1.0):
        stopSign = False
    else:
      stopSign = False

    # self.stopSignCount = (
    #   self.stopSignCount + 1
    #   if (
    #     stopSign
    #     and (
    #       model_x > get_safe_obstacle_distance(
    #         v_ego,
    #         t_follow=0,
    #         comfort_brake=COMFORT_BRAKE,
    #         stop_distance=-1.0,
    #       )
    #     )
    #   )
    #   else 0
    # )
    self.stopSignCount = self.stopSignCount + 1 if stopSign else 0
    self.startSignCount = self.startSignCount + 1 if startSign and not stopSign else 0

    if self.stopSignCount * DT_MDL > 0.0:
      self.trafficState = TrafficState.red
    elif self.startSignCount * DT_MDL > 0.2:
      self.trafficState = TrafficState.green
    else:
      self.trafficState = TrafficState.off

  def _curve_decel(self, cs, v_ego_kph, desired_kph, v_cruise_kph):
    """Vision curve slowing uses the quicker cap response only for a clear
    excess before a tight curve. Fast, gentle curves keep the ordinary one."""
    # The planner converts displayed targets with the same cluster ratio.
    ratio = getattr(cs, "vCluRatio", 0.0)
    excess = v_ego_kph - desired_kph * (ratio if ratio > 0.5 else 1.0)
    active = getattr(self, "curve_decel_active", False)
    return bool(desired_kph <= min(v_cruise_kph, CURVE_DECEL_MAX_KPH)
                and excess > (CURVE_DECEL_END_KPH if active else CURVE_DECEL_START_KPH)
                and not cs.gasPressed
                and not cs.standstill)

  def _update_ssikssik_man(self, sm, v_ego_kph, v_cruise_kph):
    atc_active = False
    ssikssik_man = get_ssikssik_man(sm)
    if ssikssik_man is not None:
      traffic_state = 0 if self.signal_detection_suspended else ssikssik_man.trafficState
      atc_turn_left = ssikssik_man.atcType in ["turn left", "atc left"]
      trigger_start = self.ssikssik_stay_stop = False
      if atc_turn_left or sm['carState'].leftBlinker:
        if self.trafficState_ssikssik == 1 and traffic_state == 3: # red -> left triggered
          trigger_start = True
        elif traffic_state in [1, 2]:
          self.ssikssik_stay_stop = True
      elif self.trafficState_ssikssik == 1 and traffic_state == 2:  # red -> green triggered
        trigger_start = True
      else:
        trigger_start = False
      self.trafficState_ssikssik = traffic_state

      if trigger_start:
        if self.soft_hold_active > 0:
          self.add_signal_event(EventName.trafficSignChanged)
        elif self.xState in [XState.e2eStop, XState.e2eStopped]:
          self.xState = XState.e2eCruise
          self.traffic_starting_count = 10.0 / DT_MDL

      self.activeCarrot = ssikssik_man.activeCarrot
      self.xDistToTurn = ssikssik_man.xDistToTurn
      atc_active = (self.activeCarrot > 1 or int(getattr(ssikssik_man, "xTurnInfo", -1)) > 0) and 0 < self.xDistToTurn < 100
      self.atcType = ssikssik_man.atcType

      desired_source = getattr(ssikssik_man, "desiredSource", "")
      cs = sm['carState']
      self.navi_decel_active = bool(
        desired_source in ("hda", "hda_bump", "cam", "bump", "hda_section", "section", "school")
        and ssikssik_man.desiredSpeed <= v_cruise_kph
        and not cs.gasPressed
        and not cs.standstill
      )
      self.curve_decel_active = desired_source == "vturn" and self._curve_decel(cs, v_ego_kph, ssikssik_man.desiredSpeed, v_cruise_kph)
      self.navi_decel_active = self.navi_decel_active or self.curve_decel_active
      v_cruise_kph = min(v_cruise_kph, ssikssik_man.desiredSpeed)
    else:
      self.trafficState_ssikssik = 0
      self.ssikssik_stay_stop = False
      self.activeCarrot = 0
      self.xDistToTurn = 0
      self.atcType = ""
      self.navi_decel_active = False
      self.curve_decel_active = False

    return v_cruise_kph, atc_active

  def cruise_eco_control(self, v_ego_kph, v_cruise_kph):
    v_cruise_kph_apply = v_cruise_kph
    if self.eco_over_speed > 0:
      if self.eco_target_speed > 0:
        if self.eco_target_speed < v_cruise_kph:
          self.eco_target_speed = v_cruise_kph
        elif self.eco_target_speed > v_cruise_kph:
          self.eco_target_speed = 0
      elif self.eco_target_speed == 0 and v_ego_kph + 3 < v_cruise_kph and v_cruise_kph > 20.0:  # 주행중 속도가 떨어지면 다시 크루즈연비제어 시작.
        self.eco_target_speed = v_cruise_kph

      if self.eco_target_speed != 0:  ## 크루즈 연비 제어모드 작동중일때: 연비제어 종료지점
        if v_ego_kph > self.eco_target_speed: # 설정속도를 초과하면..
          self.eco_target_speed = 0
        else:
          v_cruise_kph_apply = self.eco_target_speed + self.eco_over_speed  # + 설정 속도로 설정함.
    else:
      self.eco_target_speed = 0

    return v_cruise_kph_apply

  def add_event(self, event_name):
    now = time.time()
    if now - self.last_event_time > 5.0:
      self.events.add(event_name)
      self.last_event_time = now

  @staticmethod
  def _is_forward_driving(carstate):
    if getattr(carstate, 'parkingBrake', False):
      return False
    gear = getattr(carstate, 'gearShifter', None)
    if gear is None:
      return True
    return str(gear).rsplit('.', 1)[-1].lower() in ('drive', 'sport', 'low', 'brake', 'eco', 'manumatic')

  def add_signal_event(self, event_name, *, immediate=False):
    # A lead at any distance mutes signal notices, independently of control.
    if self.signal_lead_present:
      return
    if immediate:
      self.events.add(event_name)
    else:
      self.add_event(event_name)

  def _update_driving_mode(self, sm):
    self.drivingModeDetector.update_data(
      sm['carState'], sm['radarState'].leadOne, valid=sm.all_checks(['carState', 'radarState']),
    )
    if self.myDrivingModeAuto > 0 and not self.myDrivingMode_disable_auto:
      self.myDrivingMode = self.drivingModeDetector.get_mode(self.myDrivingModeAuto)

  def update(self, sm, v_cruise_kph, mode, *, signal_observation=None, signal_context=None,
             start_observation=None, start_context=None, prepare_observation=None, prepare_context=None):
    from openpilot.selfdrive.ssikssik.signal_road_policy import signal_detection_suspended
    from openpilot.selfdrive.ssikssik.signal_assist import departed_signal_stop
    suspended = signal_detection_suspended(sm)
    if suspended != self.signal_detection_suspended:
      self.vFilter = MyMovingAverage(10)
      self.stopSignCount = self.startSignCount = 0
    self.signal_detection_suspended = suspended
    if suspended and sm['carState'].softHoldActive == 0 and self.user_stop_distance < 0:
      if self.xState in (XState.e2eStop, XState.e2eStopped, XState.e2ePrepare, XState.e2eStopPrepare):
        self.xState = XState.e2eCruise
        self.actual_stop_distance = 0.0
        self.stopping_count = 0
    self._params_update()
    self._update_driving_mode(sm)
    self.leadAccelResponse = get_mode_lead_response(self.leadAccelResponseBase, self.myDrivingMode)
    self._update_model_desire(sm)

    self.events = Events()
    carstate = sm['carState']
    vCluRatio = carstate.vCluRatio
    #controlsState = sm['controlsState']
    radarstate = sm['radarState']
    self.signal_lead_present = bool(radarstate.leadOne.status)
    model = sm['modelV2']

    #self.soft_hold_active = sm['carControl'].hudControl.softHoldActive # carrot 1
    self.soft_hold_active = sm['carState'].softHoldActive # carrot 2

    # Share the lead assumption before applying drive-mode and red-light limits.
    comfort_brake = FOLLOW_BRAKE
    self.drive_mode_profile = get_drive_mode_profile(
      getattr(carstate, "vehicleDriveMode", 0), enabled=self.vehicle_drive_mode_profile,
    )
    mode_comfort_brake = (comfort_brake * get_driving_mode_comfort_brake_factor(self.myDrivingMode)
                          * self.drive_mode_profile.comfort_brake)
    self.comfort_brake = mode_comfort_brake

    v_ego = carstate.vEgo
    a_ego = carstate.aEgo
    v_ego_kph = v_ego * CV.MS_TO_KPH
    self._update_vehicle_navi_junction_assist(sm, carstate)
    v_ego_cluster = carstate.vEgoCluster
    v_ego_cluster_kph = v_ego_cluster * CV.MS_TO_KPH

    # Both auxiliary guards may have injected e2eStopped on the previous cycle.
    # Retiring their latch must retire that injected state too, before the normal
    # model/lead state machine runs again. Explicit driver holds retain ownership.
    if self.xState != XState.e2eStopped:
      self._signal_stop_owned = False
    departed_hold = departed_signal_stop(v_ego) and (
      self._signal_stop_owned
      or (self.start_guard is not None and self.start_guard.hold)
      or (self.signal_assist is not None and self.signal_assist.hold))
    if (departed_hold and self.xState == XState.e2eStopped
        and self.soft_hold_active == 0 and self.user_stop_distance < 0 and not self.ssikssik_stay_stop):
      self.xState = XState.e2eCruise
      self.actual_stop_distance = 0.0
      self.stopping_count = 0
      self._signal_stop_owned = False

    self.mySafeFactor, self.myTFollowFactor = get_driving_mode_factors(
      self.myDrivingMode, self.myEcoModeFactor, self.mySafeModeFactor,
    )
    self.mySafeFactor *= self.drive_mode_profile.accel
    self.myTFollowFactor *= self.drive_mode_profile.t_follow


    # Paddle stop request: card publishes vCruise 0 while it is active. Latch it until standstill or a pedal so the
    # stop the paddle asked for survives the hand-off to a light (cruise.py then restores vCruise).
    if self.paddleSignalPriority and v_cruise_kph == 0 and v_ego > 1.0:  # PaddleSignalPriority 0: previous behaviour
      self._paddle_stop = True
    elif (v_ego < 0.3 or carstate.gasPressed or carstate.brakePressed or self.xState not in (XState.e2eStop, XState.e2eStopped)
          or not getattr(carstate, "paddleStopActive", True)):  # card dropped the paddle stop (+ paddle cancel)
      self._paddle_stop = False
    # A moving lead is not a reason to skip the light during a paddle stop: without a lead gate the first red comes
    # ~78 m before the stop instead of ~3-26 m (02_logs/measurements.md §44). The MPC still keeps the lead.
    paddle_hint = self._paddle_stop and v_cruise_kph == 0  # card still asks for the stop (no hand-off yet)
    if paddle_hint:
      # A paddle after the gas is a fresh stop request: drop the 10 s red-ignore the gas started (§51 85 18:49:59).
      self.traffic_starting_count = 0
    paddle_moving_lead = self._paddle_stop and radarstate.leadOne.status and getattr(radarstate.leadOne, 'vLead', 0.) > 1.0
    # Rolling to the line under 3 m/s a red stop keeps its target through off/green like the paddle stop: on 11-09
    # 00:00:30.8 the night model planned go 2 m before a red line and the car went 1.4 -> 10 km/h (02_logs §55).
    stop_hold = self._paddle_stop or (self.xState == XState.e2eStop and v_ego < 3.0)

    v_cruise_kph = self.cruise_eco_control(v_ego_cluster_kph, v_cruise_kph)
    v_cruise_kph, atc_active = self._update_ssikssik_man(sm, v_ego_kph, v_cruise_kph)
    
    #if atc_active and not self.atc_active and self.xState not in [XState.e2eStop, XState.e2eStopped, XState.lead]:
    #  if self.atcType in ["turn left", "turn right", "atc left", "atc right"]:
    #    self.xState = XState.e2ePrepare
    self.atc_active = atc_active

    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if 0.5 < vCluRatio < np.inf:
      v_cruise *= vCluRatio

    x = model.position.x
    y = model.position.y
    v = model.velocity.x

    self.fakeCruiseDistance = 0.0
    lead_detected = radarstate.leadOne.status # & radarstate.leadOne.radar

    self.xStop = self.update_stop_dist(x[31])
    stop_model_x_raw = self.xStop
    if self._stop_x_rl is None:
      self._stop_x_rl = stop_model_x_raw
    else:
      max_close = v_ego * DT_MDL + 0.5
      if stop_model_x_raw > self._stop_x_rl:
        self._stop_x_rl = stop_model_x_raw
      else:
        self._stop_x_rl = max(self._stop_x_rl - max_close, stop_model_x_raw)

    stop_model_x = self._stop_x_rl
    stop_model_x_rl = self._stop_x_rl
    # Share the existing stop-to-lead boundary with auxiliary departure vetoes.
    # This is lead following, not evidence that the traffic light turned green.
    lead_in_stop_range = (lead_detected and np.isfinite(radarstate.leadOne.dRel)
                          and radarstate.leadOne.dRel > 0 and np.isfinite(stop_model_x_raw)
                          and (radarstate.leadOne.dRel - stop_model_x_raw) < 2.0)

    forward_driving = self._is_forward_driving(carstate)
    trafficState_last = self.trafficState
    #self.check_model_stopping(v, v_ego, self.xStop, y)
    if suspended or not forward_driving:
      self.trafficState = TrafficState.off
      self.stopSignCount = self.startSignCount = 0
    else:
      self.check_model_stopping(v_cruise, v, v_ego, a_ego, x[-1], y,
                                radarstate.leadOne.dRel if lead_detected and not paddle_moving_lead else 1000)

    if self.myDrivingMode == DrivingMode.High or self.trafficLightDetectMode == 0:
      self.trafficState = TrafficState.off

    start_hold = False
    self.signal_observation_color = 0
    self.signal_green_active = False
    if self.start_guard is not None:
      if start_context is None and self._start_runtime is not None:
        start_observation, start_context = self._start_runtime.read(sm)
      context = start_context or {'now': time.monotonic(), 'enabled': False, 'valid': False, 'drive': False}
      from openpilot.selfdrive.ssikssik.signal_start_guard import observation_color
      self.signal_observation_color = observation_color(
        start_observation, context['now'], enabled=context['enabled'] and not suspended,
        valid=context['valid'], drive=context['drive'])
      can_use_green = (self.xState in (XState.e2eStop, XState.e2eStopped, XState.e2eCruise)
                       and self.soft_hold_active == 0 and not self.ssikssik_stay_stop and self.user_stop_distance < 0
                       and not (carstate.brakePressed or carstate.gasPressed or carstate.leftBlinker or carstate.rightBlinker)
                       and self.trafficLightDetectMode == 2 and self.myDrivingMode != DrivingMode.High)
      self.start_decision = self.start_guard.update(
        context['now'], start_observation,
        enabled=context['enabled'] and not suspended, valid=context['valid'],
        drive=context['drive'], gas=carstate.gasPressed, speed=v_ego,
        model_go=bool(can_use_green and self.trafficState == TrafficState.green
                      and (getattr(carstate, 'standstill', False) or not self.start_guard.hold)
                      and not lead_detected and not radarstate.leadTwo.status and 20 < x[-1] < np.inf and 5 < v[-1] < np.inf
                      and abs(y[-1]) < 2),
        departure=self.trafficState == TrafficState.green or lead_detected or
                  self.xState not in (XState.e2eStop, XState.e2eStopped))
      if lead_in_stop_range and self.start_decision.hold:
        from dataclasses import replace
        self.start_guard.warned = False  # no refusal was emitted while following
        # Preserve red memory during stop/creep only. The guard retires it above
        # that scope, so lead loss after departure cannot resurrect this stop.
        self.start_decision = replace(self.start_decision, hold=False, warn=False,
                                      released=False, green_confirmed=False, reason='lead_follow')
      start_hold = self.start_decision.hold
      # A fresh transition from the same previously red signal supplies the
      # normal green input. It does not set acceleration or bypass driver holds.
      if (getattr(self.start_decision, 'green_confirmed', False) and v_ego < 5/3.6
          and can_use_green):
        self.trafficState = TrafficState.green
        self.signal_green_active = True
        if (self.start_decision.released and self.xState == XState.e2eStopped
            and getattr(carstate, 'standstill', False) and abs(v_ego) < .1):
          # The stopped red guard already confirmed >=700ms of fresh green.
          # Do not add its repeatedly rearmed 0.5s stop timer after release.
          self.stopping_count = 0
      if self.start_decision.warn:
        # Bypass unrelated navigation-event cooldown. refuse.wav plays once.
        self.add_signal_event(EventName.audioRefuse, immediate=True)
      if self._start_runtime is not None:
        self._start_runtime.record(self.start_decision, v_ego, stop_model_x_rl)

    signal_hold = False
    if self.signal_assist is not None:
      if signal_context is None and self._signal_runtime is not None:
        signal_observation, signal_context = self._signal_runtime.read(sm)
      context = signal_context or {'now': time.monotonic(), 'enabled': False, 'valid': False, 'drive': False}
      self.signal_decision = self.signal_assist.update(
        context['now'], signal_observation,
        enabled=context['enabled'] and not suspended and self.myDrivingMode != DrivingMode.High and self.trafficLightDetectMode != 0,
        valid=context['valid'], drive=context['drive'],
        gas=carstate.gasPressed, speed=v_ego, model_distance=stop_model_x_rl,
        model_y=y[-1], comfort_brake=mode_comfort_brake, lead=lead_detected,
        entry_allowed=is_traffic_stop_entry_allowed(carstate.steeringAngleDeg) and self.traffic_starting_count == 0,
        turning=carstate.leftBlinker or carstate.rightBlinker)
      if lead_in_stop_range:
        from dataclasses import replace
        self.signal_decision = replace(self.signal_decision, hold=False, red_sign=False,
                                       released=False, reason='lead_follow')
      signal_hold = self.signal_decision.hold
      if self.signal_decision.red_sign:
        self.trafficState = TrafficState.red
      if self._signal_runtime is not None:
        self._signal_runtime.record(self.signal_decision, v_ego, stop_model_x_rl)

    if self.stop_prepare is not None and prepare_context is None and self._prepare_runtime is not None:
      prepare_observation, prepare_context = self._prepare_runtime.read(sm)
    prep = prepare_context or {}
    # A blinker alone need not discard a confirmed stop before the car turns.
    # Use only the remaining model distance, never the predicted turn endpoint.
    transition = self.trafficState in (TrafficState.red, TrafficState.off) and self._red_stop.approaching_turn(
      v_ego, self.actual_stop_distance, x[-1], y[-1], v[0], v[-1], carstate.leftBlinker, carstate.rightBlinker)
    # Only a stop carried through the narrow indicated bend needs this
    # direction check. A normal indicator cancellation after 5 m is fine.
    model_stop = self.trafficState == TrafficState.red and abs(y[-1]) < 5 and v[-1] < max(3., .7*v[0])
    right = self._red_stop.bridge_right
    agrees = right is None or ((y[-1] > 0) == right and not (carstate.leftBlinker if right else carstate.rightBlinker))
    retain_stop = self._red_stop.update(
      prepare_observation, prep.get('now', -1),
      eligible=((model_stop or agrees) and self.xState == XState.e2eStop
                and 0 < self.actual_stop_distance <= 60 and 0.3 <= v_ego < 82/3.6
                and prep.get('actuate') and prep.get('enabled') and prep.get('valid') and prep.get('drive')
                and not prep.get('turning', True) and forward_driving and not suspended and mode == 'acc'
                and self.myDrivingMode != DrivingMode.High and self.trafficLightDetectMode != 0
                and not (lead_detected or radarstate.leadTwo.status or carstate.gasPressed or carstate.brakePressed)
                and not self._paddle_stop and self.soft_hold_active == 0 and self.user_stop_distance < 0
                and self.traffic_starting_count == 0 and is_traffic_stop_entry_allowed(carstate.steeringAngleDeg)
                and 0 < x[-1] < 120 and np.isfinite(y[-1]) and np.isfinite(v[-1]) and np.isfinite(v[0])),
      model_stop=model_stop,
      turning_path=self.trafficState == TrafficState.off and (transition or (abs(y[-1]) >= 5 and v[-1] < max(5., .7*v[0]))),
      transition=transition)
    if retain_stop:
      if transition:
        self._red_stop.bridge_right = y[-1] > 0
      self.trafficState = TrafficState.red

    #self.update_user_control()
    if carstate.gasPressed or carstate.brakePressed:
      self.user_stop_distance = -1

    if signal_hold or start_hold:
      self._signal_stop_owned = True
      # Outside the existing lead-follow boundary, unknown retains the veto.
      # Radar obstacles remain in MPC, including during the lead exception.
      self.xState = XState.e2eStopped
      self.actual_stop_distance = 0.0
      stop_model_x = 0.0
      self.stopping_count = max(self.stopping_count, 0.5 / DT_MDL)
      v_cruise = 0.0
      if start_hold:
        self.trafficState = TrafficState.red
    elif self.soft_hold_active > 0:
      self._signal_stop_owned = False
      self.xState = XState.e2eStopped
      if trafficState_last in [TrafficState.off, TrafficState.red] and self.trafficState == TrafficState.green:
        self.add_signal_event(EventName.trafficSignChanged)
    elif self.xState == XState.e2eStopped:
      if carstate.gasPressed:
        self.xState = XState.e2eCruise #XState.e2ePrepare
      elif lead_in_stop_range:
        self.xState = XState.lead
      elif self.stopping_count == 0:
        if (forward_driving and self.trafficState == TrafficState.green and not self.ssikssik_stay_stop
            and not carstate.leftBlinker and self.trafficLightDetectMode != 1):
          #self.xState = XState.e2ePrepare
          self.xState = XState.e2eCruise  # 실험모드를 거치지 않고 바로 출발.
          self.add_signal_event(EventName.trafficSignGreen)
      self.stopping_count = max(0, self.stopping_count - 1)
      v_cruise = 0
    elif self.xState == XState.e2eStop:
      self.stopping_count = 0
      if carstate.gasPressed:  # Stop detecting traffic signal for 10 seconds
        #self.xState = XState.e2ePrepare
        self.xState = XState.e2eCruise
        self.traffic_starting_count = 10.0 / DT_MDL
      elif lead_in_stop_range and not paddle_moving_lead:
        self.xState = XState.lead
      else:
        # The early paddle red flickers to green in 18 of 34 stops (§44); the driver asked to stop, so only stop.
        if forward_driving and self.trafficState == TrafficState.green and not stop_hold:
          self.add_signal_event(EventName.trafficSignGreen)
          self.xState = XState.e2eCruise
        else:
          self.comfort_brake = min(mode_comfort_brake, self.comfortBrake * 0.9)
          #self.comfort_brake = COMFORT_BRAKE
          self.trafficStopAdjustRatio = np.interp(v_ego_kph, [0, 100], [1.0, 0.7])
          # 속도가 높을수록 먼 정지거리 추정값을 줄여 보정함.
          stop_dist = stop_model_x_rl * np.interp(stop_model_x_rl, [0, 50], [1.0, self.trafficStopAdjustRatio])
          if stop_hold or retain_stop:
            # A green/off flicker carries the model's go plan (~140 m) into xStopFilter and _stop_x_rl for ~1 s. Track
            # only frames that plan a stop, so the target dead-reckons through flickers and still converges on the line.
            if not retain_stop and self.actual_stop_distance > 10.0 and v[-1] < max(3.0, v[0] * 0.7):
              paddle_x = x[31] * np.interp(x[31], [0, 50], [1.0, self.trafficStopAdjustRatio])
              self.actual_stop_distance += 0.1 * (paddle_x - self.actual_stop_distance)
          elif stop_dist > 10.0:  # 10m 이상일 때만 실제 정지거리를 갱신함.
            self.actual_stop_distance = stop_dist
          stop_model_x = 0
          self.fakeCruiseDistance = 0 if self.actual_stop_distance > 10.0 else 10.0
          if v_ego < 0.3:
            v_cruise = 0.  # No residual speed request on the first stopped tick.
            self.stopping_count = 0.5 / DT_MDL
            self.xState = XState.e2eStopped
    elif self.xState == XState.e2ePrepare:
      if lead_detected:
        self.xState = XState.lead
      elif self.atc_active:
        if carstate.gasPressed:
          self.xState = XState.e2eCruise
      elif v_ego_kph < 5.0 and self.trafficState != TrafficState.green and not suspended:
        self.xState = XState.e2eStop
        self.actual_stop_distance = 5.0 #2.0
      elif v_ego_kph > 5.0: # and stop_model_x > 30.0:
        self.xState = XState.e2eCruise
    else: #XState.lead, XState.cruise, XState.e2eCruise
      self.traffic_starting_count = max(0, self.traffic_starting_count - 1)
      if lead_detected and not (paddle_moving_lead and self.trafficState == TrafficState.red):
        self.xState = XState.lead
      # A gas still held when the red appears is no answer to a stop yet: entering here let the next frame's gas arm the
      # 10 s red-ignore (11-09 00:11:29.5: red ignored at 50 km/h until the driver braked at -4 m/s2, 02_logs §55).
      elif (forward_driving and self.trafficState == TrafficState.red
            and is_traffic_stop_entry_allowed(carstate.steeringAngleDeg)
            and self.traffic_starting_count == 0 and not carstate.gasPressed):
        self.add_signal_event(EventName.trafficStopping)
        self.xState = XState.e2eStop
        self.actual_stop_distance = stop_model_x_rl
      else:
        self.xState = XState.e2eCruise

    # A paddle stop keeps its stop target through red off/green flickers (red share after first red is ~0.75, §44).
    if ((self.trafficState in [TrafficState.off, TrafficState.green] and not stop_hold)
        or self.xState not in [XState.e2eStop, XState.e2eStopped]):
      stop_model_x = 1000.0

    if self.user_stop_distance >= 0 and not start_hold:
      self._signal_stop_owned = False
      if suspended:
        stop_model_x = 0.0  # highway policy must not cancel an explicit user stop
      self.user_stop_distance = max(0, self.user_stop_distance - v_ego * DT_MDL)
      self.actual_stop_distance = self.user_stop_distance
      self.xState = XState.e2eStop if self.user_stop_distance > 0 else XState.e2eStopped

    if start_hold:
      mode = 'acc'  # The blended path otherwise ignores the traffic-stop obstacle.
    elif mode == 'acc':
      mode = 'blended' if self.xState in [XState.e2ePrepare] else 'acc'

    # Drive modes shape transient response through lead preview and preserve
    # steady-state spacing through tFollow.  Keep the MPC braking-distance model
    # independent of mode so its v^2 term does not create a large high-speed gap
    # jump (Safe/Eco max acceleration still uses mySafeFactor).
    self.actual_stop_distance = max(0, self.actual_stop_distance - (v_ego * DT_MDL))

    if stop_model_x == 1000.0:  # e2eCruise 또는 lead 상태
      self.actual_stop_distance = 0.0
    elif self.actual_stop_distance > 0:  # e2eStop 또는 e2eStopped 상태
      stop_model_x = 0.0

    stopping_active = self.xState not in [XState.e2eStop, XState.e2eStopped]
    if not stopping_active:
      self._stop_x_rl = stop_model_x_raw

    # self.debugLongText = (
    #   f"XState({str(self.xState)})," +
    #   f"stop_x={stop_x:.1f}," +
    #   f"stopDist={self.actual_stop_distance:.1f}," +
    #   f"Traffic={str(self.trafficState)}"
    # )
    stop_dist =  stop_model_x + self.actual_stop_distance
    stop_dist = max(stop_dist, 0.0)

    stopping_active = self.xState in [XState.e2eStop, XState.e2eStopped]
    model_lead = model.leadsV3[0] if stopping_active and not lead_detected and len(model.leadsV3) > 0 else None
    model_lead_x = float(model_lead.x[0]) - RADAR_TO_CAMERA if model_lead is not None and len(model_lead.x) > 0 else np.nan
    model_lead_v = float(model_lead.v[0]) if model_lead is not None and len(model_lead.v) > 0 else np.nan
    model_lead_x_std = float(model_lead.xStd[0]) if model_lead is not None and len(model_lead.xStd) > 0 else np.nan
    model_lead_y_std = float(model_lead.yStd[0]) if model_lead is not None and len(model_lead.yStd) > 0 else np.nan
    model_lead_v_std = float(model_lead.vStd[0]) if model_lead is not None and len(model_lead.vStd) > 0 else np.nan
    self.trafficStopModelLeadOffset = self._traffic_stop_model_lead_matcher.update(
      stop_active=stopping_active and stop_dist < 300.0,
      allow_confirmation=self.trafficState == TrafficState.red and v_ego > 0.3,
      active_lead=lead_detected,
      stop_distance=stop_dist,
      lead_probability=float(model_lead.prob) if model_lead is not None else np.nan,
      lead_distance=model_lead_x,
      lead_velocity=model_lead_v,
      lead_x_std=model_lead_x_std,
      lead_y_std=model_lead_y_std,
      lead_v_std=model_lead_v_std,
    )

    # Paddle = "red light ahead" hint, not a stop on the spot (02_logs/measurements.md §47): until the model plans the
    # stop, ease down at PADDLE_HINT_DECEL toward PADDLE_HINT_MIN_SPEED so the light comes into range; the light stop
    # above takes over once seen. vCruise 0 alone braked at the cruise limit and the driver overrode it (3 of 5).
    if paddle_hint and not stopping_active:
      hint = min(self._paddle_hint_v, v_ego)
      self._paddle_hint_v = max(hint - self.PADDLE_HINT_DECEL * DT_MDL, min(hint, self.PADDLE_HINT_MIN_SPEED))
      v_cruise = self._paddle_hint_v
    else:
      self._paddle_hint_v = 1e3

    if stopping_active and stop_dist < 300.0:
      stop_dist_soft = max(stop_dist - 1.0, 0.0)
      v_soft = float(np.sqrt(max(0.0, 2.0 * self.comfort_brake * stop_dist_soft)))
      v_cruise = min(v_cruise, v_soft)

    self.v_cruise = v_cruise
    self.stop_dist = stop_dist
    self.mode = mode
    self.paint_stop.update(
      prepare_observation, prep.get('now', -1.), v_ego,
      enabled=(prep.get('paint_enabled') and prep.get('actuate') and prep.get('enabled') and prep.get('drive')
               and forward_driving and not suspended and mode == 'acc' and self.myDrivingMode != DrivingMode.High
               and self.trafficLightDetectMode in (1, 2) and self.soft_hold_active == 0 and self.user_stop_distance < 0),
      override=carstate.gasPressed or carstate.brakePressed or self._paddle_stop,
      straight=(prep.get('valid') and not prep.get('turning', True) and not self.lane_change_active
                and not (carstate.leftBlinker or carstate.rightBlinker) and abs(carstate.steeringAngleDeg) <= 8.
                and self.signal_observation_color not in (2, 3) and not self.signal_green_active),
      entry=(self.xState in (XState.e2eCruise, XState.e2eStopPrepare) and self.traffic_starting_count == 0
             and not (lead_detected or radarstate.leadTwo.status)),
      calibration=prep.get('paint_camera'))
    if self.stop_prepare is not None:
      from openpilot.selfdrive.ssikssik.signal_stop_prepare import prepare_lead_blocked
      context = prepare_context or {'now': time.monotonic(), 'enabled': False, 'valid': False, 'drive': False}
      self.prepare_decision = self.stop_prepare.update(
        context['now'], prepare_observation,
        enabled=context['enabled'] and not suspended and self.myDrivingMode != DrivingMode.High and self.trafficLightDetectMode != 0,
        valid=context['valid'], drive=context['drive'],
        speed=v_ego, gas=carstate.gasPressed, brake=carstate.brakePressed,
        lead=prepare_lead_blocked(radarstate),
        turning=bool(context.get('turning', True)) or carstate.leftBlinker or carstate.rightBlinker,
        model_stopping=self.xState in (XState.e2eStop, XState.e2eStopped, XState.e2ePrepare),
        entry_allowed=self.traffic_starting_count == 0 and self.user_stop_distance < 0 and mode == 'acc' and self.soft_hold_active == 0,
        geometry=context.get('geometry', lambda box: None), alignment=context.get('alignment'),
        night_geometry=context.get('night_geometry'), night_follow=context.get('night_follow'))
      self.prepare_control_active = (self.prepare_decision.active or self.prepare_decision.ease_only) and context.get('actuate', True)
      if self.prepare_control_active and self.prepare_decision.active:
        self.xState = XState.e2eStopPrepare
      if self.prepare_decision.entered:
        self.add_signal_event(EventName.trafficSignChanged, immediate=True)
      if self._prepare_runtime is not None:
        self._prepare_runtime.record_prepare(self.prepare_decision)
    #return v_cruise, stop_dist, mode

    return v_cruise_kph
