#!/usr/bin/env python3
import time
import numpy as np

from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from opendbc.car.hyundai.values import SMOOTH_LEAD_STOP_CAR
from opendbc.car.tesla.dash_speed import DashSpeed
from opendbc.car.tesla.values import TeslaFlags
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.common.time_helpers import boottime_ns
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_transitions import AccelTransitions
from openpilot.selfdrive.controls.lib.lead_margin import LeadMargin
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_fast_radar import FAST_RADAR_MAX_SELECTION_AGE_S
from openpilot.selfdrive.controls.lib.longitudinal_stop_profile import stopped_lead_profile
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, N
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, is_volkswagen_meb
from openpilot.selfdrive.controls.lib.cutin_predecel import (
  apply_cutin_predecel_accel_limit,
  get_cutin_predecel_accel_limit,
)
from openpilot.selfdrive.controls.lib.lead2_predecel import (
  Lead2PreDecelDecision,
  Lead2PreDecelTracker,
  apply_lead2_predecel_accel_limit,
)
from openpilot.selfdrive.controls.lib.longitudinal_preview import (
  LEAD_ACCEL_MIN_TRACK_FRAMES,
  apply_preview_target,
  clip_preview_offset,
  get_lead_preview_request,
  rate_limit_preview,
)
from openpilot.selfdrive.controls.lib.stop_go_assist import DEPART_ACCEL, departure_go, soft_stop, stop_guard
from openpilot.selfdrive.controls.lib.queue_follow import QueueFollow
from openpilot.selfdrive.controls.lib.turn_accel import get_future_curvature, limit_accel_in_turns
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.stopping_params import get_stopping_speed
from openpilot.selfdrive.ssikssik.ssikssik_man_input import get_ssikssik_man
from openpilot.selfdrive.ssikssik.signal_stop_prepare import PrepareAccel
from openpilot.selfdrive.ssikssik.signal_model_course import CourseSession
from openpilot.selfdrive.controls.lib.cruise_coasting import CruiseCoastingPlan, coasting_percent, no_coasting_lead
from openpilot.selfdrive.controls.lib.tesla_traffic_stop import STOP_BUFFER, create_tesla_traffic_stop


LON_MPC_STEP = 0.2  # first step is 0.2s
A_CRUISE_MIN = -2.0 #-1.2
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.5
MIN_ALLOW_THROTTLE_SPEED = 2.5
RESET_DECEL_RAMP_TIME = 2.0
GAS_TOK_HOLD_TIME = 0.40  # matches cruise.py _gas_tok_timer (0.4 s)


def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

LEAD_TRACK_MAX_GAP_NS = 150_000_000


def fresh_recovery_sample(stamp_ns, now_ns, speed, accel):
  # A queued publication may be marked updated even after a scheduling delay.
  return (stamp_ns > 0 and 0 <= now_ns - stamp_ns < 100_000_000
          and np.isfinite(speed) and speed > 0. and np.isfinite(accel))


class NavigationLeadHistory:
  """Count radar selections, not repeated planner wakeups, for the navigation cost only."""
  def __init__(self):
    self.stamp = 0
    self.ids = (-1, -1)
    self.count = 0

  def observe(self, stamp, ids, valid):
    first, second = ids
    if (not valid or stamp <= 0 or stamp < self.stamp or (stamp == self.stamp and ids != self.ids)
        or (first >= 0 and first == second)):
      self.ids = (-1, -1)
      self.count = 0
    elif stamp > self.stamp:
      continuous = first == self.ids[0] and stamp - self.stamp <= FAST_RADAR_MAX_SELECTION_AGE_S * 1e9
      self.count = (self.count + 1 if continuous else 1) if first >= 0 else 0
      self.stamp, self.ids = stamp, ids


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.tesla_dash = (DashSpeed(str(CP.carFingerprint)) if getattr(CP, "brand", "") == "tesla"
                       and CP.openpilotLongitudinalControl and CP.flags & TeslaFlags.DASH_SPEED else None)
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    # VW MEB(ID.4/ID.5)에서만 True. 가속 오버라이드 중 출발 FCW 오탐을 끄기 위한 게이트.
    self.is_vw_meb = is_volkswagen_meb(CP)
    self.dt = dt
    self.allow_throttle = True

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.output_a_target = 0.0
    self.output_a_target_base = 0.0
    self._transitions = AccelTransitions()
    self._unshaped_target = 0.
    self._lane_change_accel_releasing = False
    self.smooth_lead_stop = False
    self.smooth_lead_track_id = -1
    self.smooth_lead_min_range = 0.0
    self.smooth_lead_accel = 0.0
    self.smooth_lead_jerk = 0.0
    self.output_v_target_now = 0.0
    self.output_j_target_now = 0.0
    self.output_should_stop = False
    self._signal_prepare_accel = PrepareAccel()
    self._signal_prepare_time = None
    self._signal_prepare_previous = None
    self.lead_preview = 0.0
    self.lead_preview_action_time = 0.0
    self.lead_preview_accel = 0.0
    self.lead_margin = LeadMargin() if drive_profile(CP.carFingerprint).lead_margin and CP.openpilotLongitudinalControl else None
    self.queue_follow = QueueFollow()
    self.lead_track_ids = [-1, -1]
    self.lead_track_frames = [0, 0]
    self.lead_track_stamp = 0
    self.navi_history = NavigationLeadHistory()
    self.since_standstill = 1e3

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.solverExecutionTime = 0.0

    self.vCluRatio = 1.0
    self.reset_decel_timer = 0
    self.reset_decel_start_a = 0.0
    self.gas_tok_hold_s = 0.0
    self.was_long_active = False

    self.v_cruise_kph = 0.0

    self.params = Params()
    self._model_course_active = False
    self._model_course = CourseSession.for_vehicle(CP, self.params, cloudlog.event)
    self.coasting = CruiseCoastingPlan()
    self.coasting_percent = 0
    self.coasting_param_time = 1.0
    self.coasting_target = 0.0
    self.lead2_predecel = Lead2PreDecelTracker()
    self.lead2_predecel_enabled = False
    # Refreshed with the coasting settings on the first update (coasting_param_time starts at 1.0).
    self.long_actuator_delay = self.params.get_float("LongActuatorDelay") * 0.01
    self.v_ego_stopping = get_stopping_speed(self.params)
    self.smooth_lead_stop_enabled = False
    self.lead2_predecel_decision = Lead2PreDecelDecision()
    self.tesla_traffic_stop = create_tesla_traffic_stop(CP)
    self.tesla_traffic_decision = None
    self.tesla_traffic_blended = False
    self._tesla_traffic_status = None
    self._tesla_traffic_log_ns = 0

  def update_gas_tok_hold(self, *, base_reset, openpilot_long, enabled, gas_pressed,
                          brake_pressed, standstill, force_slow_decel, soft_hold_active,
                          v_cruise_initialized):
    dt_valid = bool(np.isfinite(self.dt) and self.dt > 0.0)
    eligible = (
      openpilot_long
      and enabled
      and self.mpc.mode == 'acc'
      and not brake_pressed
      and not standstill
      and not force_slow_decel
      and not soft_hold_active
      and v_cruise_initialized
      and not self.output_should_stop
      and not self.fcw
      and dt_valid
    )
    if gas_pressed:
      if eligible and self.was_long_active and self.gas_tok_hold_s < GAS_TOK_HOLD_TIME - 1e-9:
        self.gas_tok_hold_s += self.dt
        return False
      self.was_long_active = False
      return base_reset
    self.gas_tok_hold_s = 0.0
    self.was_long_active = bool(not base_reset and eligible)
    return base_reset

  def update_tesla_traffic_stop(self, sm, ssikssik, reset_state, now=None):
    if self.tesla_traffic_stop is None:
      return
    now = time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)) if now is None else now
    decision = self.tesla_traffic_stop.update(
      sm['carState'], now, engaged=sm['selfdriveState'].enabled,
      control_active=(not reset_state and sm['carControl'].longActive and sm.all_checks(
        service_list=['carState', 'carControl', 'selfdriveState', 'controlsState', 'modelV2'])),
    )
    self.tesla_traffic_decision = decision
    if decision.fault:
      ssikssik.events.add(log.OnroadEvent.EventName.teslaTrafficStopTakeover)
    elif decision.warn:
      ssikssik.events.add(log.OnroadEvent.EventName.teslaTrafficStopWarning)
    if decision.reason != self._tesla_traffic_status or (decision.active and now - self._tesla_traffic_log_ns >= 1_000_000_000):
      cloudlog.event("tesla_can_traffic_stop", reason=decision.reason, active=decision.active,
                     distance=decision.distance, required_decel=decision.required_decel,
                     sample_ns=int(sm['carState'].teslaTrafficControl.sampleMonoTime))
      self._tesla_traffic_status, self._tesla_traffic_log_ns = decision.reason, now

  def apply_tesla_traffic_stop(self):
    decision = self.tesla_traffic_decision
    if decision is not None and decision.active:
      self.coasting_target = 0.0
      self.coasting.reset()
      if decision.hold:
        self.output_should_stop = True
        self.output_v_target_now = 0.0
        self.output_a_target = min(self.output_a_target, 0.0)
        self.a_desired = min(self.a_desired, 0.0)

  def update_lead_tracks(self, radar_state, stamp=None):
    track_ids = [int(lead.radarTrackId) if lead.status and lead.radar and lead.radarTrackId >= 0 else -1
                 for lead in (radar_state.leadOne, radar_state.leadTwo)]
    continuous = True
    if stamp is not None:
      last = self.lead_track_stamp
      if stamp <= 0 or stamp < last or (stamp == last and track_ids != self.lead_track_ids) or \
         (track_ids[0] >= 0 and track_ids[0] == track_ids[1]):
        self.lead_track_ids, self.lead_track_frames = [-1, -1], [0, 0]
        self.lead_track_stamp = max(stamp, 0)  # one bad future time must not reject every later message
        return (0, 0)
      if stamp == last:  # a message used again is not a new observation
        return tuple(self.lead_track_frames)
      continuous = last > 0 and stamp - last <= LEAD_TRACK_MAX_GAP_NS
      self.lead_track_stamp = stamp
    for index, track_id in enumerate(track_ids):
      if track_id >= 0 and continuous and track_id == self.lead_track_ids[index]:
        self.lead_track_frames[index] += 1
      elif track_id >= 0:
        self.lead_track_ids[index] = track_id
        self.lead_track_frames[index] = 1
      else:
        self.lead_track_ids[index] = -1
        self.lead_track_frames[index] = 0
    return tuple(self.lead_track_frames)

  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))
    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  def update(self, sm, ssikssik):
    previous_a_target = self._unshaped_target
    self.coasting_param_time += self.dt
    if self.coasting_param_time >= 1.0:
      self.coasting_param_time = 0.0
      self.coasting_percent = coasting_percent(self.params.get_int('CruiseCoastingPercent'))
      self.lead2_predecel_enabled = self.params.get_bool('Lead2PreDecelEnable')
      # Read once a second here instead of on every 20 Hz plan; get_stopping_speed still enforces its bound.
      self.long_actuator_delay = self.params.get_float("LongActuatorDelay") * 0.01
      self.v_ego_stopping = get_stopping_speed(self.params)
      self.smooth_lead_stop_enabled = self.params.get_bool("SmoothLeadStop")
    self.mpc.mode = 'blended' if sm['selfdriveState'].experimentalMode else 'acc'

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    requested_kph = sm['carState'].vCruise
    vCluRatio = sm['carState'].vCluRatio
    invalid_set_speed = not np.isfinite(requested_kph) or requested_kph < 0.
    invalid_cruise = invalid_set_speed or not np.isfinite(vCluRatio)
    # Sanitize before any stateful planner sees it. Zero at speed means a
    # paddle stop, and the 255 initialization sentinel has separate semantics.
    v_cruise_kph = min(max(0., v_ego) * CV.MS_TO_KPH if invalid_set_speed else requested_kph, V_CRUISE_MAX)

    self.v_cruise_kph = ssikssik.update(sm, v_cruise_kph, self.mpc.mode)
    self.mpc.mode = ssikssik.mode
    v_cruise = self.v_cruise_kph * CV.KPH_TO_MS

    if 0.5 < vCluRatio < np.inf:
      self.vCluRatio = vCluRatio
      v_cruise *= vCluRatio

    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    if getattr(self, "tesla_dash", None) is not None:
      cs = sm['carState']
      if sm.updated['carState'] and sm.valid['carState'] and cs.canValid and not cs.vehicleSensorsInvalid:
        self.tesla_dash.observe(cs.vEgo, cs.vEgoCluster, cs.aEgo, standstill=cs.standstill)
        self.tesla_dash.maybe_save(time.monotonic())
      if v_cruise_initialized and self.v_cruise_kph == v_cruise_kph and vCluRatio in (0, 1):
        v_cruise = self.tesla_dash.planner_target(v_cruise)

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized or ssikssik.soft_hold_active
    if getattr(self, 'tesla_traffic_stop', None) is not None:
      self.update_tesla_traffic_stop(sm, ssikssik, reset_state)
      self.tesla_traffic_blended = self.mpc.mode == 'blended' and self.tesla_traffic_decision.active
      if self.tesla_traffic_decision.active:
        self.mpc.mode = 'acc'

    # Independent ego endpoint in the same MPC column as the OEM line. Keep
    # the ordinary model and both physical lead constraints intact.
    paint = getattr(ssikssik, 'paint_stop', None)
    if paint is not None and (paint.target is not None or paint.count):
      if (reset_state or not self.CP.openpilotLongitudinalControl or self.mpc.mode != 'acc' or force_slow_decel
          or getattr(self, 'tesla_traffic_stop', None) is not None or not sm['carControl'].longActive
          or not sm.all_checks(service_list=['carState', 'carControl', 'selfdriveState', 'controlsState', 'modelV2'])):
        paint.clear()
    paint_target = paint.target if paint is not None else None

    # Keep the MPC warm across brief engaged gas taps (gas-tok speed steps).
    # Non-MPC safety/override guards continue to observe base reset_state.
    mpc_reset = self.update_gas_tok_hold(
      base_reset=reset_state,
      openpilot_long=self.CP.openpilotLongitudinalControl,
      enabled=sm['selfdriveState'].enabled,
      gas_pressed=sm['carState'].gasPressed,
      brake_pressed=sm['carState'].brakePressed,
      standstill=sm['carState'].standstill,
      force_slow_decel=force_slow_decel,
      soft_hold_active=bool(ssikssik.soft_hold_active),
      v_cruise_initialized=v_cruise_initialized,
    )

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (mpc_reset or sm['carState'].standstill)

    if drive_profile(getattr(self.CP, 'carFingerprint', '')).lane_change_rise_mps3:
      ssikssik.protect_lane_change_follow(
        sm, enabled=(self.CP.openpilotLongitudinalControl and self.mpc.mode == 'acc' and not reset_state and
                     sm['carControl'].longActive and not sm['carState'].gasPressed and not sm['carState'].brakePressed),
      )

    if self.mpc.mode == 'acc':
      #accel_limits = [A_CRUISE_MIN, get_max_accel(v_ego)]
      accel_limits = [A_CRUISE_MIN, ssikssik.get_ssikssik_accel(v_ego)]
      curvature_future = get_future_curvature(sm['modelV2'], sm['controlsState'].desiredCurvature)
      a_lat_max = 3.0
      accel_limits_turns = limit_accel_in_turns(
        v_ego, curvature_future, accel_limits, a_lat_max,
        model_msg=sm['modelV2'], v_cruise=v_cruise,
        current_curvature=sm['controlsState'].curvature,
      )
    else:
      accel_limits = [ACCEL_MIN, ACCEL_MAX]
      accel_limits_turns = [ACCEL_MIN, ACCEL_MAX]

    coasting_turn_blocked = accel_limits_turns[1] < accel_limits[1] - 0.05

    if mpc_reset:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_limits[0], accel_limits[1])

      self.mpc.prev_a = np.full(N+1, self.a_desired) ## carrot

      self.reset_decel_timer = int(RESET_DECEL_RAMP_TIME / self.dt)
      self.reset_decel_start_a = self.a_desired

    elif self.reset_decel_timer > 0:
      ramp_steps = max(1, int(RESET_DECEL_RAMP_TIME / self.dt))
      t = float(np.clip(self.reset_decel_timer / ramp_steps, 0.0, 1.0))
      self.reset_decel_timer -= 1

      # 2초 동안 감속 하한을 현재 가속도 근처에서 원래 limit으로 천천히 복귀
      soft_min_accel = min(0.0, self.reset_decel_start_a - 0.05)
      ramped_min_accel = soft_min_accel * t + accel_limits_turns[0] * (1.0 - t)

      accel_limits_turns[0] = max(
        accel_limits_turns[0],
        min(0.0, ramped_min_accel)
      )

    # A failed plan has zero trajectories. Restart from fresh vehicle motion
    # so accumulated speed error cannot undo braking on the first good solve.
    if self.mpc.solution_status and not mpc_reset:
      cs = sm['carState']
      if (sm['carControl'].longActive and sm.updated['carState'] and cs.canValid and not cs.canTimeout
          and not cs.vehicleSensorsInvalid and cs.gearShifter == 'drive' and not cs.standstill
          and not cs.brakePressed and not cs.gasPressed and not cs.paddlePause and not cs.paddleStopActive
          and fresh_recovery_sample(sm.logMonoTime['carState'], time.monotonic_ns(), v_ego, cs.aEgo)
          and sm.all_checks(service_list=['carState', 'carControl', 'selfdriveState', 'controlsState', 'modelV2'])):
        self.v_desired_filter.x = v_ego
        self.a_desired = max(ACCEL_MIN, min(cs.aEgo, 0.))
        self.mpc.prev_a.fill(self.a_desired)

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    x, v, a, j, throttle_prob = self.parse_model(sm['modelV2'])
    # Don't clip at low speeds since throttle_prob doesn't account for creep
    self.allow_throttle = True #throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_limits_turns[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_limits_turns[1], clipped_accel_coast])
      accel_limits_turns[1] = min(accel_limits_turns[1], clipped_accel_coast_interp)

    if force_slow_decel:
      v_cruise = 0.0
    cutin_predecel_limit = (
      get_cutin_predecel_accel_limit(sm['radarState'])
      if not reset_state and not sm['carState'].gasPressed
      else None
    )
    sm_data = getattr(sm, 'data', {})
    sm_seen = getattr(sm, 'seen', {})
    sm_valid = getattr(sm, 'valid', {})
    sm_alive = getattr(sm, 'alive', {})
    sm_mono = getattr(sm, 'logMonoTime', {})
    live_tracks_ready = (
      'liveTracks' in sm_data
      and sm_seen.get('liveTracks', False)
      and sm_valid.get('liveTracks', False)
      and sm_alive.get('liveTracks', False)
    )
    self.lead2_predecel_decision = self.lead2_predecel.update(
      enabled=self.lead2_predecel_enabled,
      reset_state=reset_state or force_slow_decel,
      dt=self.dt,
      v_ego=v_ego,
      a_ego=sm['carState'].aEgo,
      gas_pressed=sm['carState'].gasPressed,
      blinker_active=bool(sm['carState'].leftBlinker or sm['carState'].rightBlinker),
      lane_change_active=ssikssik.lane_change_active,
      lead_one=sm['radarState'].leadOne,
      live_tracks=sm['liveTracks'] if live_tracks_ready else None,
      live_tracks_ns=int(sm_mono.get('liveTracks', 0)) if live_tracks_ready else 0,
      model_msg=sm['modelV2'],
    )
    # clip limits, cannot init MPC outside of bounds
    accel_limits_turns[0] = min(accel_limits_turns[0], self.a_desired + 0.05)
    accel_limits_turns[1] = apply_cutin_predecel_accel_limit(
      accel_limits_turns[1],
      self.a_desired,
      cutin_predecel_limit,
    )
    accel_limits_turns[1] = apply_lead2_predecel_accel_limit(
      accel_limits_turns[1],
      self.a_desired,
      self.lead2_predecel_decision.accel_limit,
    )

    lead_track_frames = self.update_lead_tracks(sm['radarState'], sm.logMonoTime['radarState'])
    # Response strength is a driver preference at every following-distance level.
    lead_accel_response_enabled = (
      ssikssik.leadAccelResponse > 0
      and not ssikssik.lane_change_active
      and not reset_state
      and not sm['carState'].gasPressed
      and not sm['carState'].brakePressed
      and not force_slow_decel
      and accel_limits_turns[1] > 0.0
      and not self.output_should_stop
    )
    self.mpc.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1])
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    cs = sm['carState']
    self.navi_history.observe(sm.logMonoTime['radarState'], tuple(self.lead_track_ids),
                              cs.canValid and not cs.vehicleSensorsInvalid and sm.all_checks(service_list=['carState', 'radarState']))
    queue_enabled = (
      ssikssik.leadAccelResponse == 5 and sm['selfdriveState'].personality == log.LongitudinalPersonality.aggressive
      and self.mpc.mode == 'acc' and not reset_state and not force_slow_decel and not ssikssik.lane_change_active
      and sm['carControl'].longActive and not self.fcw and not self.mpc.solution_status and not ssikssik.soft_hold_active
      and not sm['radarState'].leadTwo.status and not sm['radarState'].leadCutInRisk.status
      and len(sm['radarState'].leadsCutIn) == 0 and cutin_predecel_limit is None and accel_limits_turns[1] > 0.
      and ssikssik.stop_dist >= 1000. and ssikssik.v_cruise > 0. and ssikssik.xState.name == 'lead'
      and not ssikssik.ssikssik_stay_stop and ssikssik.user_stop_distance < 0
      and not ssikssik.prepare_control_active and not (ssikssik.start_decision and ssikssik.start_decision.hold)
      and paint_target is None and ssikssik.signal_observation_color not in (1, 3) and not (self.tesla_traffic_decision and self.tesla_traffic_decision.active)
      and sm.all_checks(service_list=['carControl', 'carState', 'radarState', 'modelV2', 'controlsState', 'selfdriveState'])
      and abs(sm.logMonoTime['radarState'] - sm.logMonoTime['carState']) <= 150_000_000
    )
    rolling_relief = self.queue_follow.update(
      sm['carState'], sm['radarState'].leadOne, sm.logMonoTime['radarState'] * 1e-9, ssikssik.stop_distance,
      enabled=queue_enabled, stopping=self.output_should_stop,
    )
    self.mpc.update(
      ssikssik, mpc_reset, sm['radarState'], v_cruise, x, v, a, j,
      personality=sm['selfdriveState'].personality,
      prev_accel_constraint=prev_accel_constraint,
      jerk_factor=ssikssik.jerk_factor,
      a_change_cost_starting=ssikssik.aChangeCostStarting,
      lead_accel_response_enabled=lead_accel_response_enabled,
      rolling_relief=rolling_relief,
      lead_gap_enabled=(
        not reset_state and not sm['carState'].gasPressed
        and not force_slow_decel and not ssikssik.lane_change_active
      ),
      cutout_relief_enabled=(
        not reset_state and not sm['carState'].gasPressed
        and not force_slow_decel and not self.output_should_stop
      ),
      lead_track_frames=lead_track_frames,
      measured_a_ego=sm['carState'].aEgo,
      tesla_stop_distance=(
        max(0.0, self.tesla_traffic_decision.distance - STOP_BUFFER)
        if self.tesla_traffic_decision is not None and self.tesla_traffic_decision.active else paint_target
      ),
      t_follow_offset=self.lead2_predecel_decision.t_follow_offset,
      force_decel=force_slow_decel,
      # A substituted speed must never qualify a lead for the extra navigation cost.
      navi_boundary_allowed=(
        getattr(ssikssik, 'navi_decel_active', False)
        and self.navi_history.count >= LEAD_ACCEL_MIN_TRACK_FRAMES
        and not invalid_cruise and requested_kph > 0. and v_cruise_initialized
        and sm['carControl'].longActive and not sm['carState'].brakePressed and not sm['carState'].standstill
        and not sm['carState'].paddlePause and not sm['carState'].paddleStopActive
        and sm.all_checks(service_list=['modelV2'])
      ),
    )

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    # VW MEB: 운전자가 가속페달을 밟는 중(오버라이드)이면 출발 FCW 오탐을 억제. 정지 후 급출발 시
    # 레이더 dRel 지연(stale)·vLead 음수 아티팩트로 한 프레임 충돌예측이 떴음. gasPressed 동안엔
    # 운전자가 직접 가속 제어 중이라 경고 의미가 약하고, FCW는 경고표시일 뿐 제동에는 영향 없음.
    # 또 MEB는 crash_cnt 문턱을 높여(>15 ≈ 0.8s 지속) 잠깐 스치는 marginal 예측의 nuisance "삐"를
    # 줄인다. 실제 제동(MPC)은 fcw와 무관하게 동작하므로 안전성 저하 없음. 타 차종은 기존 >2 유지.
    # MEB 추가 억제: 차가 '가속 중'(aEgo>1.0)이면 충돌 임박 상태가 아니므로(임박하면 감속부터 함)
    # 출발/따라잡기 중 nuisance "삐"를 끈다. gasPressed가 순간 누락돼도 이걸로 커버. 진짜 위험은
    # 차가 감속(aEgo<0)으로 들어가면서 그때 FCW가 뜨고, 제동은 fcw와 무관하게 이미 작동한다.
    fcw_crash_thresh = 15 if self.is_vw_meb else 2
    meb_suppress = self.is_vw_meb and (sm['carState'].gasPressed or sm['carState'].aEgo > 1.0)
    self.fcw = (self.mpc.crash_cnt > fcw_crash_thresh and not sm['carState'].standstill and not reset_state
                and not meb_suppress)
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    longitudinalActuatorDelay = self.long_actuator_delay
    vEgoStopping = self.v_ego_stopping
    action_t =  longitudinalActuatorDelay + DT_MDL

    output_a_target_base, output_should_stop_mpc, output_v_target_mpc, _ = get_accel_from_plan(
      self.v_desired_trajectory,
      self.a_desired_trajectory,
      CONTROL_N_T_IDX,
      action_t=action_t,
      vEgoStopping=vEgoStopping,
    )

    lead_index = 1 if self.mpc.source == 'lead1' else 0
    leads = (sm['radarState'].leadOne, sm['radarState'].leadTwo)
    lead = leads[lead_index]
    preview_enabled = (
      paint_target is None and self.mpc.mode == 'acc'
      and not reset_state
      and not sm['carState'].gasPressed
      and not sm['carState'].brakePressed
      and not (getattr(self, 'tesla_traffic_decision', None) and self.tesla_traffic_decision.active)
    )
    preview_request = get_lead_preview_request(
      ssikssik.myDrivingMode,
      lead_status=(
        preview_enabled
        and lead.status
        and lead.radar
        and lead.radarTrackId >= 0
      ),
      a_lead=lead.aLeadK,
      a_ego=sm['carState'].aEgo,
    )
    if preview_enabled:
      # Losing radar support stops requesting preview; it must not erase an
      # existing braking correction in one frame. Release on the current MPC
      # trajectory, without retaining the old lead or delaying new braking.
      requested_preview = rate_limit_preview(
        preview_request.offset_s,
        self.lead_preview,
      )
      self.lead_preview = clip_preview_offset(action_t, requested_preview)
      self.lead_preview_accel = preview_request.lead_accel_signal
      self.lead_preview_action_time = action_t + self.lead_preview
    else:
      self.lead_preview = 0.0
      self.lead_preview_accel = 0.0
      self.lead_preview_action_time = action_t

    output_a_target_preview, _, _, _ = get_accel_from_plan(
      self.v_desired_trajectory,
      self.a_desired_trajectory,
      CONTROL_N_T_IDX,
      action_t=self.lead_preview_action_time,
      vEgoStopping=vEgoStopping,
    )
    output_a_target_mpc = apply_preview_target(
      output_a_target_base,
      output_a_target_preview,
      ssikssik.myDrivingMode,
    ) if preview_enabled else output_a_target_base
    if self.lead_margin is not None:
      # Keep the base trajectory, stopping, cut-in, queue relief and FCW decisions independent.
      margin_enabled = (
        preview_enabled and self.mpc.source == "lead0" and self.mpc.solution_status == 0
        and not self.fcw and not output_should_stop_mpc and not rolling_relief and not force_slow_decel
        and not self.reset_decel_timer and not ssikssik.soft_hold_active
        and not ssikssik.lane_change_active and not ssikssik.prepare_control_active
        and not (ssikssik.start_decision and ssikssik.start_decision.hold)
        and cutin_predecel_limit is None and self.lead2_predecel_decision.accel_limit is None
      )
      output_a_target_mpc = self.lead_margin.apply(sm, boottime_ns(), output_a_target_mpc, self.mpc.desired_distance,
                                                  margin_enabled, accel_limits_turns[0])
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    output_v_target_now_e2e = sm['modelV2'].action.desiredVelocity

    # A standstill override must not enter the controller's launch state.
    if (force_slow_decel or invalid_cruise) and sm['carState'].standstill and v_ego <= .1:
      output_should_stop_mpc = True

    if self.mpc.mode == 'acc' and not getattr(self, 'tesla_traffic_blended', False):
      output_a_target = output_a_target_mpc
      output_v_target_now = output_v_target_mpc
      self.output_should_stop = output_should_stop_mpc
    else:
      output_a_target = min(output_a_target_mpc, output_a_target_e2e)
      output_v_target_now = min(output_v_target_mpc, output_v_target_now_e2e)
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc

    #for idx in range(2):
    #  accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    #self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    #self.prev_accel_clip = accel_clip
    self.output_a_target_base = output_a_target_base
    self.output_a_target = output_a_target
    self.output_v_target_now = output_v_target_now
    self.output_j_target_now = self.j_desired_trajectory[0]

    self.smooth_lead_stop = False
    if (getattr(self.CP, "carFingerprint", "") in SMOOTH_LEAD_STOP_CAR and self.CP.openpilotLongitudinalControl
        and self.smooth_lead_stop_enabled and self.mpc.mode == "acc"
        and paint_target is None and self.mpc.source == "lead0" and self.mpc.solution_status == 0
        and not reset_state and not force_slow_decel and not self.fcw
        and cutin_predecel_limit is None and not ssikssik.lane_change_active and not ssikssik.prepare_control_active
        and not (ssikssik.start_decision and ssikssik.start_decision.hold)
        and sm.all_checks(["carState", "carControl", "radarState"])):
      cs = sm["carState"]
      orientation = sm["carControl"].orientationNED
      lead_one, lead_two = leads
      if (lead_one.status and lead_one.radar and lead_one.radarTrackId >= 0
          and len(lead_track_frames) > 0 and lead_track_frames[0] >= 10
          and abs(lead_one.vLead) <= 0.25 and abs(lead_one.aLeadK) <= 0.3
          and abs(lead_one.vRel + cs.vEgo) <= 0.3
          and (not lead_two.status or lead_two.radarTrackId == lead_one.radarTrackId
               or lead_two.dRel > lead_one.dRel + 2.0)
          and len(orientation) == 3 and abs(orientation[1]) <= 0.025
          and cs.gearShifter == "drive" and not cs.standstill and not cs.brakePressed and not cs.gasPressed
          and output_a_target >= -2.0 and ssikssik.stop_distance >= 3.2):
        distance = lead_one.dRel - ssikssik.stop_distance - 0.35
        profile = stopped_lead_profile(cs.vEgo, cs.aEgo, distance, action_t)
        if profile is not None:
          _, accel, jerk, duration = profile
          # Existing planner still owns a more urgent stop or appreciably stronger braking.
          relief = 0.25 if output_a_target >= -1.0 else 0.0
          if accel <= output_a_target + relief and (not self.output_should_stop or duration <= action_t + 1.0):
            self.smooth_lead_stop = True
            self.smooth_lead_track_id = lead_one.radarTrackId
            self.smooth_lead_min_range = max(ssikssik.stop_distance, lead_one.dRel - cs.vEgo * 0.15 - 0.25)
            self.smooth_lead_accel = accel
            self.smooth_lead_jerk = jerk

    self.update_coasting(sm, ssikssik, v_cruise_kph, v_cruise, reset_state,
                         force_slow_decel, coasting_turn_blocked, cutin_predecel_limit)
    self.apply_stop_go_assist(sm, ssikssik, reset_state, accel_limits_turns[1], lead_track_frames, v_cruise,
                              force_slow_decel or invalid_cruise)
    self.apply_signal_stop_prepare(sm, ssikssik, reset_state)
    self.apply_signal_start_guard(ssikssik, v_ego)
    if getattr(self, 'tesla_traffic_decision', None) is not None:
      self.apply_tesla_traffic_stop()

    self.limit_lane_change_acceleration(sm['carState'], ssikssik, previous_a_target, reset_state)
    self.apply_closing_merge_coast(sm, ssikssik, previous_a_target, reset_state)
    paint = getattr(ssikssik, 'paint_stop', None)
    if paint is not None and paint.target is not None:
      self.apply_paint_stop(paint.hold, v_ego)

    if force_slow_decel or invalid_cruise:
      # Do not restart or use residual positive speed feedback during the
      # override. Preserve any stronger deceleration for a lead or stop.
      self.output_a_target = min(0., self.output_a_target)
      self.output_v_target_now = min(max(0., v_ego), self.output_v_target_now)
      self.coasting_target = 0.

    # Keep the original plan for next-cycle MPC, merge and braking decisions.
    self._unshaped_target = self.output_a_target
    blocked = (reset_state or not self.CP.openpilotLongitudinalControl or paint_target is not None
               or (self.tesla_traffic_decision and self.tesla_traffic_decision.active))
    # Preserve a verified limit through a one-frame zero request. Driver,
    # freshness and stopping overrides still clear it.
    predecel = (force_slow_decel or invalid_cruise or cutin_predecel_limit is not None
                or self.lead2_predecel_decision.accel_limit is not None)
    transition_profile = drive_profile(self.CP.carFingerprint)
    stamp = self._transitions.clock.read(time.monotonic, boottime_ns) if transition_profile.accel_transitions else 0
    # Keep the boundary warning out of the planner's FCW-dependent acceleration limits.
    if (transition_profile.accel_transitions and transition_profile.propulsion_guard
        and self.CP.openpilotLongitudinalControl and not self.is_vw_meb
        and ssikssik.lane_change_ignore_lead_active and ssikssik.lane_change_active
        and not reset_state and not mpc_reset and not force_slow_decel and not invalid_cruise
        and not self.output_should_stop and self.mpc.solution_status == 0 and self.mpc.mode == 'acc'
        and sm['selfdriveState'].enabled and sm['carControl'].longActive
        and sm.all_checks(['carState', 'carControl', 'selfdriveState', 'controlsState', 'modelV2', 'radarState'])
        and sm.logMonoTime['carState'] > 0 and 0 <= stamp - sm.logMonoTime['carState'] <= 100_000_000
        and cs.canValid and not cs.canTimeout and not cs.vehicleSensorsInvalid and cs.gearShifter == 'drive'
        and not cs.parkingBrake and not cs.standstill and not cs.gasPressed and not cs.brakePressed
        and not cs.regenBraking and not cs.paddlePause and not cs.paddleStopActive and not cs.brakeHoldActive and not cs.softHoldActive):
      self.mpc.fcw_boundary.observe(stamp, sm.logMonoTime['modelV2'], sm.logMonoTime['radarState'],
                                    sm['radarState'], cs.vEgo, self.mpc.crash_cnt)
    else:
      self.mpc.fcw_boundary.clear()
    self.output_a_target, self.output_v_target_now = self._transitions.update(
      sm, transition_profile, self, ssikssik, blocked, stamp, predecel=predecel)

  def apply_paint_stop(self, hold, v_ego):
    self.coasting_target = 0.
    self.coasting.reset()
    self.output_a_target = min(self.output_a_target, 0.)
    self.a_desired = min(self.a_desired, 0.)
    self.output_v_target_now = min(self.output_v_target_now, v_ego)
    if hold:
      self.output_should_stop = True
      self.output_v_target_now = 0.

  def apply_closing_merge_coast(self, sm, ssikssik, previous_a_target, reset_state):
    cs = sm['carState']
    if (drive_profile(self.CP.carFingerprint).closing_merge_coast and self.CP.openpilotLongitudinalControl and self.mpc.mode == 'acc'
        and sm['radarState'].closingMerge and not reset_state and sm['carControl'].longActive
        and not cs.gasPressed and not cs.brakePressed and not cs.leftBlinker and not cs.rightBlinker
        and not ssikssik.lane_change_active and sm.all_checks(['radarState', 'carState', 'carControl'])):
      # Ease off propulsion ahead of lead selection; keep any stronger request.
      ceiling = max(-0.25, previous_a_target - 0.75 * self.dt)
      if self.output_a_target > ceiling:
        self.output_a_target = ceiling
        self.a_desired = min(self.a_desired, ceiling)
        self.output_v_target_now = min(self.output_v_target_now, max(0.0, cs.vEgo + ceiling * self.dt))
        self.output_j_target_now = min(self.output_j_target_now, (ceiling - previous_a_target) / self.dt)
        self.coasting_target = 0.0

  def limit_lane_change_acceleration(self, cs, ssikssik, previous_a_target, reset_state):
    # Smooth positive acceleration only. A returning lead, cut-in or brake request must take effect immediately.
    profile = drive_profile(self.CP.carFingerprint)
    if (not profile.lane_change_rise_mps3 or not self.CP.openpilotLongitudinalControl or self.mpc.mode != 'acc'
        or reset_state or cs.gasPressed or cs.brakePressed or self.output_should_stop or self.fcw):
      self._lane_change_accel_releasing = False
      return
    if getattr(ssikssik, 'lane_change_closing', False):
      # Cancel residual propulsion immediately. Ease into the same limited
      # deceleration as closing-merge coast while the full lead plan recovers.
      ceiling = min(0.0, max(-0.25, previous_a_target - 0.75 * self.dt))
      if self.output_a_target > ceiling:
        self.output_a_target = ceiling
        self.a_desired = min(self.a_desired, ceiling)
        self.output_v_target_now = min(self.output_v_target_now, max(0.0, cs.vEgo + ceiling * self.dt))
        self.output_j_target_now = min(self.output_j_target_now, (ceiling - previous_a_target) / self.dt)
        self.coasting_target = 0.0
      self._lane_change_accel_releasing = True
      return
    if not (ssikssik.lane_change_accel_boost or self._lane_change_accel_releasing):
      return

    previous_accel = max(0.0, previous_a_target)
    ceiling = previous_accel + profile.lane_change_rise_mps3 * self.dt
    if ssikssik.lane_change_ignore_lead_active and self.mpc.source == 'cruise':
      # While the departing lead is still being ignored, hold back extra acceleration.
      # Preserve acceleration that was already established before the manoeuvre.
      ceiling = min(ceiling, max(previous_accel, profile.ignored_lead_cap_mps2))
    self._lane_change_accel_releasing = self.output_a_target > ceiling
    if self._lane_change_accel_releasing:
      self.output_a_target = ceiling
      self.a_desired = min(self.a_desired, ceiling)
      self.output_v_target_now = min(self.output_v_target_now, cs.vEgo + ceiling * self.dt)
      self.output_j_target_now = min(self.output_j_target_now, (ceiling - previous_accel) / self.dt)

  def apply_stop_go_assist(self, sm, ssikssik, reset_state, accel_max, lead_track_frames, v_cruise, force_slow_decel=False):
    cs = sm['carState']
    self.since_standstill = 0.0 if cs.standstill else self.since_standstill + self.dt
    mode = ssikssik.stopGoAssist
    if (mode <= 0 or reset_state or self.mpc.mode != 'acc' or cs.gasPressed or cs.brakePressed
        or ssikssik.soft_hold_active or ssikssik.lane_change_active):
      return
    lead = sm['radarState'].leadOne
    # Relax only a plan constrained by this lead. Other obstacles and forced
    # deceleration must retain their braking and stopping decisions.
    allow_relax = not force_slow_decel and self.mpc.source == 'lead0' and not sm['radarState'].leadTwo.status
    a_target = self.output_a_target
    if mode >= 1:
      a_target = stop_guard(a_target, cs.vEgo, lead, ssikssik.stop_distance)
    if mode >= 3 and allow_relax:
      a_target = soft_stop(a_target, cs.vEgo, lead)
    # No go toward a red light / signal stop. A lead pulling away overrides the MPC's own shouldStop (it holds us while
    # the gap is under the stop distance, 10-28 drive). Only together with the stop guard: replays with the lead braking
    # hard after a boosted start stay at the baseline minimum gap only when the guard is on.
    if (mode >= 2 and allow_relax and v_cruise > cs.vEgo and accel_max > 0
        and ssikssik.xState.name not in ('e2eStop', 'e2eStopped') and ssikssik.trafficState.name != 'red'
        and departure_go(cs.vEgo, lead, self.since_standstill, lead_track_frames[0] >= LEAD_ACCEL_MIN_TRACK_FRAMES)):
      self.output_should_stop = False
      a_target = max(a_target, min(DEPART_ACCEL, accel_max, (v_cruise - cs.vEgo) / self.dt))
    if a_target != self.output_a_target:
      # Keep the PID speed term and the next MPC start from undoing the correction (as in signal stop prepare).
      v_next = max(0., cs.vEgo + a_target * self.dt)
      if a_target < self.output_a_target:
        self.output_v_target_now = min(self.output_v_target_now, v_next)
        self.a_desired = min(self.a_desired, a_target)
      else:
        self.output_v_target_now = max(self.output_v_target_now, v_next)
        self.a_desired = max(self.a_desired, a_target)
      self.output_a_target = a_target

  def apply_signal_stop_prepare(self, sm, ssikssik, reset_state, now=None):
    from openpilot.selfdrive.ssikssik.signal_stop_prepare import prepare_lead_blocked
    now = time.monotonic() if now is None else now
    elapsed = now-(now-self.dt) if self._signal_prepare_time is None else now-self._signal_prepare_time
    self._signal_prepare_time = now
    cs = sm['carState']
    ease_only = getattr(ssikssik.prepare_decision, 'ease_only', False)
    active = (ssikssik.prepare_decision is not None and (ssikssik.prepare_decision.active or ease_only)
              and ssikssik.prepare_control_active
              and not reset_state and not cs.gasPressed and not cs.brakePressed
              and 5/3.6 < cs.vEgo < 82/3.6 and cs.softHoldActive == 0
              and 0 < elapsed <= .2
              and not self.output_should_stop and self.mpc.mode == 'acc'
              and not prepare_lead_blocked(sm['radarState']))
    previous = cs.aEgo if self._signal_prepare_previous is None else self._signal_prepare_previous
    uncapped = self.output_a_target
    self.output_a_target = self._signal_prepare_accel.apply(
      self.output_a_target, previous, elapsed, active, ease_only=ease_only,
      recovering=getattr(ssikssik.prepare_decision, 'recovering', False),
      ease_entry=getattr(ssikssik.prepare_decision, 'ease_entry', False))
    self._model_course_active = False
    course = getattr(self, '_model_course', None)
    if course is not None:
      traffic = getattr(self, 'tesla_traffic_decision', None)
      blocked = (active or reset_state or self.output_should_stop or self.fcw or self.mpc.mode != 'acc'
                 or (traffic is not None and (traffic.active or traffic.warn or traffic.fault))
                 or self.mpc.solution_status != 0 or self.mpc.source != 'cruise' or self.coasting_target > 0
                 or not 0 < elapsed <= .16)
      self.output_a_target = course.limit(sm, ssikssik, self.output_a_target, previous, now, blocked)
      self._model_course_active = not active and self.output_a_target < uncapped
      active = active or self._model_course_active
    self._signal_prepare_previous = self.output_a_target
    if active:
      # Coasting must not cancel the requested gentle deceleration downstream.
      self.coasting_target = 0.0
      self.output_v_target_now = min(self.output_v_target_now, max(0., cs.vEgo+self.output_a_target*self.dt))
      self.a_desired = min(self.a_desired, self.output_a_target)
      if self.output_a_target < uncapped:
        self.output_j_target_now = min(self.output_j_target_now, (self.output_a_target-previous)/elapsed)
      # No shouldStop or go request: the existing model owns stopping/handover.

  def apply_signal_start_guard(self, ssikssik, v_ego):
    from openpilot.selfdrive.ssikssik.signal_assist import departed_signal_stop
    if (not departed_signal_stop(v_ego)
        and ssikssik.start_decision is not None and ssikssik.start_decision.hold):
      # Explicit departure veto, including the first constrained MPC cycle.
      # Preserve any stronger braking and normal longitudinal/Panda gating.
      self.output_should_stop = True
      self.output_v_target_now = 0.0
      self.output_a_target = min(self.output_a_target, 0.0)

  def update_coasting(self, sm, ssikssik, v_cruise_kph, v_cruise, reset_state,
                      force_slow_decel, coasting_turn_blocked, cutin_predecel_limit):
    self.coasting_target = 0.0
    # Reject cheap controller/driver states before walking subscriber health or
    # reading navigation. Every veto still clears the coasting stability history.
    if not self.coasting_percent > 0 or not self.CP.openpilotLongitudinalControl or reset_state or self.reset_decel_timer != 0:
      self.coasting.reset()
      return
    if self.mpc.mode != 'acc' or self.mpc.source != 'cruise' or self.mpc.solution_status != 0:
      self.coasting.reset()
      return
    if force_slow_decel or self.output_should_stop or self.fcw:
      self.coasting.reset()
      return
    cs = sm['carState']
    if cs.gasPressed or cs.brakePressed or cs.carrotCruise or cs.standstill or ssikssik.soft_hold_active:
      self.coasting.reset()
      return
    if cutin_predecel_limit is not None or coasting_turn_blocked or ssikssik.atc_active or ssikssik.lane_change_active:
      self.coasting.reset()
      return
    if (ssikssik.xState.name not in ('cruise', 'e2eCruise') or ssikssik.eco_target_speed != 0
        or not abs(self.v_cruise_kph - v_cruise_kph) < 0.001 or not abs(ssikssik.v_cruise - v_cruise) < 0.001):
      self.coasting.reset()
      return
    if not no_coasting_lead(sm['radarState']) or not sm.all_checks(
        service_list=('carState', 'controlsState', 'selfdriveState', 'radarState', 'modelV2')):
      self.coasting.reset()
      return
    ssikssik_man = get_ssikssik_man(sm)
    # An unseen publisher is optional; a seen but stale one still cancels relief.
    if sm.seen['carrotMan'] and ssikssik_man is None:
      self.coasting.reset()
      return
    ratio = cs.vCluRatio if 0.5 < cs.vCluRatio < np.inf else 1.0
    external_limit = ssikssik_man.desiredSpeed * CV.KPH_TO_MS * ratio if ssikssik_man is not None else 250 * CV.KPH_TO_MS
    self.coasting_target = self.coasting.update(
      enabled=True, percent=self.coasting_percent, set_speed=v_cruise_kph,
      target=v_cruise, external_limit=external_limit, dt=self.dt,
    )

  def publish(
    self,
    sm,
    pm,
    ssikssik,
    *,
    planner_execution_time=0.0,
    live_tracks_mono_time=0,
    fast_lead_mask=0,
    fast_lead_track_id=-1,
    planning_trigger="modelV2",
    fast_radar_execution_time=0.0,
    fast_lead_reason="inactive",
  ):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = self.mpc.solution_status == 0 and sm.all_checks(service_list=['carState', 'controlsState', 'selfdriveState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.deprecated.radarStateMonoTime = sm.logMonoTime['radarState']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time
    longitudinalPlan.plannerExecutionTime = float(planner_execution_time)
    longitudinalPlan.liveTracksMonoTime = int(live_tracks_mono_time)
    longitudinalPlan.fastLeadTrackId = int(fast_lead_track_id)
    longitudinalPlan.fastLeadMask = int(fast_lead_mask)
    longitudinalPlan.planningTrigger = planning_trigger
    longitudinalPlan.fastRadarExecutionTime = float(fast_radar_execution_time)
    longitudinalPlan.fastLeadReason = fast_lead_reason

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw or (plan_send.valid and self.mpc.fcw_boundary.warning(
      plan_send.logMonoTime, sm.logMonoTime['modelV2'], sm.logMonoTime['radarState']))
    if longitudinalPlan.fcw and not self.fcw:
      cloudlog.info("FCW triggered")

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.aTargetBase = float(self.output_a_target_base)
    longitudinalPlan.leadPreviewSeconds = float(self.lead_preview)
    longitudinalPlan.leadPreviewActionTime = float(self.lead_preview_action_time)
    longitudinalPlan.leadPreviewAccel = float(self.lead_preview_accel)
    longitudinalPlan.aChangeCost = float(self.mpc.a_change_cost)
    longitudinalPlan.trafficStopModelLeadOffset = float(ssikssik.trafficStopModelLeadOffset)
    longitudinalPlan.vTargetNow = float(self.output_v_target_now)
    longitudinalPlan.jTargetNow = float(self.output_j_target_now)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.smoothLeadStop = bool(self.smooth_lead_stop)
    if self.smooth_lead_stop:
      longitudinalPlan.smoothLeadTrackId = self.smooth_lead_track_id
      longitudinalPlan.smoothLeadMinRange = self.smooth_lead_min_range
      longitudinalPlan.smoothLeadAccel = self.smooth_lead_accel
      longitudinalPlan.smoothLeadJerk = self.smooth_lead_jerk
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    longitudinalPlan.xState = ssikssik.xState.value
    longitudinalPlan.trafficState = ssikssik.trafficState.value
    longitudinalPlan.signalDetectionSuspended = ssikssik.signal_detection_suspended
    longitudinalPlan.signalObservationColor = ssikssik.signal_observation_color
    longitudinalPlan.signalAssistAction = (1 if ssikssik.start_decision and ssikssik.start_decision.hold else
                                          2 if ssikssik.prepare_control_active or self._model_course_active else
                                          3 if ssikssik.signal_green_active else 0)
    longitudinalPlan.cruiseTarget = self.v_cruise_kph
    longitudinalPlan.cruiseCoastingTarget = self.coasting_target
    longitudinalPlan.cruiseCoastingPercent = self.coasting_percent
    longitudinalPlan.tFollow = float(self.mpc.t_follow)
    longitudinalPlan.desiredDistance = float(self.mpc.desired_distance)
    longitudinalPlan.events = ssikssik.events.to_msg()
    longitudinalPlan.myDrivingMode = ssikssik.myDrivingMode.value

    pm.send('longitudinalPlan', plan_send)
