import math
import numpy as np
from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import car
from openpilot.common.realtime import DT_CTRL
from openpilot.common.constants import CV
from openpilot.selfdrive.ssikssik.ssikssik_man_input import LANE_CHANGE_BOOST_HOLD_S
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.selfdrive.controls.lib.turn_decel import TurnDecel
from openpilot.selfdrive.controls.lib.brake_recovery import BrakeRecovery
from openpilot.selfdrive.ssikssik.lead_entry import MAX_ENTRY_BRAKE
from openpilot.selfdrive.controls.lib.carrot_cruise import brake_trim, decel_only, longitudinal_targets
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.common.params import Params
from opendbc.car.hyundai.values import is_ray_pedal_control
from openpilot.selfdrive.controls.lib.cruise_coasting import (
  CruiseCoastingControl, MAX_PLAN_AGE, coasting_relief, no_coasting_lead,
)

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

HYUNDAI_LONGITUDINAL_KP = 1.0
HYUNDAI_LONGITUDINAL_KI = 0.0
HYUNDAI_LONGITUDINAL_KF = 1.0
STOPPING_ACCEL_DEFAULT = -50  # Params use hundredths of m/s^2
STOPPING_ACCEL_MIN = -100
STOPPING_ACCEL_MAX = -50

EV4_RESPONSE_CLEAR_FRAMES = round(.25 / DT_CTRL)
GAS_RELEASE_ARM_FRAMES = round(0.5 / DT_CTRL)
GAS_RELEASE_CLEAR_FRAMES = round(0.25 / DT_CTRL)
GAS_RELEASE_MIN_SPEED = 8.3  # m/s
GAS_RELEASE_MIN_GAP = 6.0  # m
GAS_RELEASE_SHORT_HEADWAY = 0.50  # s
GAS_RELEASE_RECOVERY_HEADWAY = 0.65  # s
GAS_RELEASE_MAX_DPATH = 1.2  # m
GAS_RELEASE_CLOSING_HORIZON = 4.5  # s
GAS_RELEASE_PROJECTED_HEADWAY = 1.0  # s
GAS_RELEASE_MAX_RADAR_AGE = 0.20  # s

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP, active, long_control_state, v_ego,
                             should_stop, brake_pressed, cruise_standstill, a_ego, stopping_accel, radarState):
  stopping_condition = should_stop
  stopping_accel = stopping_accel if stopping_accel < 0.0 else -0.5
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)
  started_condition = v_ego > CP.vEgoStarting

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        if starting_condition and CP.startingState:
          long_control_state = LongCtrlState.starting
        else:
          long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition and CP.startingState:
        long_control_state = LongCtrlState.starting
      elif starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state in [LongCtrlState.starting, LongCtrlState.pid]:
      if stopping_condition:
        leadOne = radarState.leadOne
        fcw_stop = leadOne.status and leadOne.dRel < 4.0
        if a_ego > stopping_accel or fcw_stop:
          long_control_state = LongCtrlState.stopping
        elif long_control_state == LongCtrlState.starting:
          long_control_state = LongCtrlState.stopping
      elif started_condition:
        long_control_state = LongCtrlState.pid
  return long_control_state

class GasReleaseLeadGuard:
  """Inhibit propulsion on ACC handover when a measured in-path lead is very close."""

  def __init__(self):
    self.arm_frames = 0
    self.clear_frames = 0
    self.blocked = False

  def update(self, active, cs, lead, radar_valid):
    if cs.gasPressed or cs.brakePressed:
      self.arm_frames = GAS_RELEASE_ARM_FRAMES if cs.gasPressed and not cs.brakePressed else 0
      self.clear_frames = 0
      self.blocked = False
      return False

    armed = self.arm_frames > 0
    self.arm_frames = max(0, self.arm_frames - 1)
    if not active or cs.vEgo < GAS_RELEASE_MIN_SPEED:
      self.clear_frames = 0
      self.blocked = False
      return False
    if not (armed or self.blocked):
      return False

    headway = GAS_RELEASE_RECOVERY_HEADWAY if self.blocked else GAS_RELEASE_SHORT_HEADWAY
    close = (
      radar_valid and lead.status and (lead.radar or lead.modelProb >= 0.9)
      and math.isfinite(lead.dRel) and math.isfinite(lead.dPath) and math.isfinite(lead.vRel)
      and abs(lead.dPath) <= GAS_RELEASE_MAX_DPATH
      and 0.0 < lead.dRel and (
        (lead.dRel <= max(GAS_RELEASE_MIN_GAP, cs.vEgo * headway)
         and (lead.dRel <= GAS_RELEASE_MIN_GAP or lead.vRel < 1.0))
        or (lead.radar and lead.vRel <= -2.0
            and lead.dRel <= 3.0 * cs.vEgo
            and lead.dRel + lead.vRel * GAS_RELEASE_CLOSING_HORIZON <= cs.vEgo * GAS_RELEASE_PROJECTED_HEADWAY)
      )
    )
    if close:
      self.blocked = True
      self.clear_frames = 0
    elif self.blocked:
      self.clear_frames += 1
      if self.clear_frames >= GAS_RELEASE_CLEAR_FRAMES:
        self.blocked = False
    return self.blocked


class QueueApproachGuard:
  """Ease off propulsion while the primary lead consistently shows fast closure."""
  CONFIRM_FRAMES = round(0.25 / DT_CTRL)
  EASE_RATE = 1.0  # m/s³
  MAX_CLOSING_TIME = 14.0  # s

  def __init__(self):
    self.frames = 0

  def limit(self, active, cs, lead, radar_valid, last_accel):
    if (active and not cs.gasPressed and not cs.brakePressed and radar_valid
        and cs.vEgo >= 12.0 and lead.status and abs(lead.dPath) <= 1.2
        and 40.0 <= lead.dRel <= 150.0 and -cs.vEgo - 3.0 <= lead.vRel <= -0.45 * cs.vEgo
        and lead.dRel <= -self.MAX_CLOSING_TIME * lead.vRel
        and (lead.radar or lead.modelProb >= (0.50 if self.frames else 0.60))):
      self.frames = min(self.CONFIRM_FRAMES, self.frames + 1)
    else:
      self.frames = 0
    if self.frames == self.CONFIRM_FRAMES:
      return max(0.0, last_accel - self.EASE_RATE * DT_CTRL)
    return math.inf


def ev4_transition_inputs_fresh(plan, plan_ns, radar_ns, now_ns):
  # A newly received plan can itself be based on old sensor inputs.
  return (0 <= now_ns - plan_ns <= 100_000_000 and 0 <= now_ns - radar_ns <= 100_000_000 and
          0 < plan.modelMonoTime <= plan_ns and now_ns - plan.modelMonoTime <= 150_000_000 and
          0 < plan.deprecated.radarStateMonoTime <= plan_ns and now_ns - plan.deprecated.radarStateMonoTime <= 150_000_000)


def ev4_transition_error(error, cs, plan, radar, curve_kph, accel_ready):
  """Reduce only the part of speed feedback opposing a developing acceleration target."""
  target, jerk = plan.aTarget, plan.jTargetNow
  errors = radar.radarErrors
  if errors.radarFault or errors.canError or errors.radarUnavailableTemporary or errors.wrongConfig:
    return error
  if not (all(math.isfinite(v) for v in (error, target, jerk, cs.vEgo, cs.aEgo)) and
          cs.vEgo >= 5.0 and target * error < 0.0 and target * jerk > 0.0 and target * (target - cs.aEgo) > 0.0 and
          cs.canValid and cs.gearShifter == 'drive' and not (cs.standstill or cs.cruiseState.standstill or cs.brakeHoldActive or
          cs.parkingBrake or cs.paddlePause or cs.gasPressed or cs.brakePressed or cs.carrotCruise or
          plan.shouldStop or plan.fcw or plan.smoothLeadStop or plan.cruiseCoastingTarget > 0)):
    return error

  # The EV4 uses unit speed feedback and acceleration feedforward. Bound
  # the correction by 150 ms of the current ramp, never beyond the plan.
  delta = min(.12, .15 * abs(jerk), .75 * abs(error), abs(target), abs(target - cs.aEgo))
  if target < 0:
    return error - delta

  # Never unwind an existing brake command or accelerate into a falling cap,
  # a stop/turn intervention, or uncertain, close or approaching traffic.
  if not (accel_ready and target + error > 0 and plan.allowThrottle and plan.longitudinalPlanSource == 'cruise' and
          plan.xState in (0, 1, 2) and plan.trafficState in (0, 2) and plan.signalAssistAction == 0 and
          0 < plan.cruiseTarget <= cs.vCruise < 250 and curve_kph >= plan.cruiseTarget and
          .5 < cs.vCluRatio <= 1.05 and plan.cruiseTarget * CV.KPH_TO_MS * min(1., cs.vCluRatio) > cs.vEgo + 1.0 and
          not radar.closingMerge and not radar.leadCutInRisk.status and
          not radar.leadTwo.status and plan.hasLead == radar.leadOne.status):
    return error
  lead = radar.leadOne
  if lead.status and not (lead.radar and lead.radarTrackId >= 0 and math.isfinite(lead.dRel) and
                          lead.dRel >= max(12., 1.5 * cs.vEgo, plan.desiredDistance) and
                          1.0 <= lead.vRel <= 30. and cs.vEgo + .5 <= lead.vLead < 80. and 0.0 <= lead.aLeadK <= 4.0):
    return error
  return error + min(delta, target + error)


class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController((CP.longitudinalTuning.kpBP, CP.longitudinalTuning.kpV),
                             (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             k_f=CP.longitudinalTuning.kf, rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.smooth_lead_stop = False
    self.recent_gas_time = 0.0
    self.coasting = CruiseCoastingControl()
    profile = drive_profile(getattr(CP, "carFingerprint", ""))
    self.gas_release_lead_guard = GasReleaseLeadGuard() if profile.propulsion_guard and CP.openpilotLongitudinalControl else None
    self.turn_decel = TurnDecel() if self.gas_release_lead_guard is not None and profile.turn_brake_guard else None
    self._fcw_rise = profile.lane_change_rise_mps3 if self.gas_release_lead_guard is not None and profile.accel_transitions else 0.
    self._fcw_cap = math.inf
    self.brake_recovery = BrakeRecovery()
    self.queue_approach = QueueApproachGuard() if self.gas_release_lead_guard is not None else None
    self.parallax_trim = 0.


    self.params = Params()
    self._curve_hold_frames = 0
    self._response_clear_frames = 0
    self._response_cap = math.inf
    self._response_lead = None
    self.readParamCount = 0
    self._refresh_stopping_accel()
    self.j_lead = 0.0

    ray_pedal_control = is_ray_pedal_control(CP)
    self.hyundai_fixed_longitudinal_tuning = CP.brand == "hyundai" and not ray_pedal_control
    if self.hyundai_fixed_longitudinal_tuning:
      self._apply_hyundai_longitudinal_tuning()
    elif ray_pedal_control:
      self._refresh_longitudinal_tuning()
    elif CP.brand == "toyota":
      self._apply_toyota_longitudinal_tuning()

    self.use_accel_pid = False
    if CP.brand == "toyota":
      self.use_accel_pid = True

  def _refresh_stopping_accel(self):
    try:
      value = float(self.params.get_float("StoppingAccel"))
    except (TypeError, ValueError):
      value = STOPPING_ACCEL_DEFAULT
    if not math.isfinite(value):
      value = STOPPING_ACCEL_DEFAULT
    # Enforce the menu bounds even for stale Params or direct writes.
    self.stopping_accel = min(STOPPING_ACCEL_MAX, max(STOPPING_ACCEL_MIN, value)) * 0.01

  def _apply_hyundai_longitudinal_tuning(self):
    # Hyundai, Kia, and Genesis all use the opendbc "hyundai" brand. Keep the
    # complete acceleration/deceleration feedforward path intact instead of
    # allowing a stale or unsafe persistent tuning value to override it.
    self.pid._k_p = ([0.0], [HYUNDAI_LONGITUDINAL_KP])
    self.pid._k_i = ([0.0], [HYUNDAI_LONGITUDINAL_KI])
    self.pid.k_f = HYUNDAI_LONGITUDINAL_KF

  def _refresh_longitudinal_tuning(self):
    if self.hyundai_fixed_longitudinal_tuning:
      self._apply_hyundai_longitudinal_tuning()
    elif self.CP.brand == "toyota":
      self._apply_toyota_longitudinal_tuning()
    elif len(self.CP.longitudinalTuning.kpBP) == 1 and len(self.CP.longitudinalTuning.kiBP) == 1:
      longitudinalTuningKpV = self.params.get_float("LongTuningKpV") * 0.01
      longitudinalTuningKiV = self.params.get_float("LongTuningKiV") * 0.001
      self.pid._k_p = (self.CP.longitudinalTuning.kpBP, [longitudinalTuningKpV])
      self.pid._k_i = (self.CP.longitudinalTuning.kiBP, [longitudinalTuningKiV])
      self.pid.k_f = self.params.get_float("LongTuningKf") * 0.01

  def _apply_toyota_longitudinal_tuning(self):
    # Toyota's CarController closes the acceleration loop at the PCM send rate.
    # Pass the planner target through; a second acceleration PID here feeds
    # measured-acceleration noise and duplicate correction into that loop.
    self.pid._k_p = ([0.0], [0.0])
    self.pid._k_i = ([0.0], [0.0])
    self.pid.k_f = 1.0

  def reset(self):
    self.pid.reset()
    self.brake_recovery.reset()
    if self.turn_decel is not None:
      self.turn_decel.reset()
    self.coasting.reset()
    self._response_clear_frames = 0
    self.parallax_trim = 0.

  def update(self, active, CS, long_plan, accel_limits, t_since_plan, radarState, radar_valid=True, radar_age=0.0,
             *, lane_changing=False, curve_kph=math.inf, plan_valid=False, parallax=None, entry_accel=None, turn_cue=None,
             recovery_sample=None):

    # On re-entry the reset plan can still contain the driver's positive aEgo.
    # Never add propulsion toward a close, slowing lead during that handover.
    self.recent_gas_time = 1.0 if getattr(CS, "gasPressed", False) else max(0., self.recent_gas_time - DT_CTRL)
    soft_hold_active = CS.softHoldActive > 0
    a_target_ff = long_plan.aTarget
    v_target_now = long_plan.vTargetNow
    j_target_now = long_plan.jTargetNow
    a_target_ff, v_target_now, should_stop = longitudinal_targets(parallax, CS.vEgo, a_target_ff, v_target_now, long_plan.shouldStop)
    fresh_radar = radar_valid and 0.0 <= radar_age <= GAS_RELEASE_MAX_RADAR_AGE
    hold_gas_release = self.gas_release_lead_guard is not None and self.gas_release_lead_guard.update(
      active, CS, radarState.leadOne, fresh_radar,
    )

    propulsion_limit = math.inf
    if self.queue_approach is not None:
      propulsion_limit = self.queue_approach.limit(active, CS, radarState.leadOne, fresh_radar, self.last_output_accel)
    if hold_gas_release:
      propulsion_limit = 0.0

    # Cover the post-change acceleration boost, but always use the live curve target.
    if not active:
      self._curve_hold_frames = 0
    elif lane_changing:
      self._curve_hold_frames = round(LANE_CHANGE_BOOST_HOLD_S / DT_CTRL)
    if active and (lane_changing or self._curve_hold_frames > 0):
      if not lane_changing:
        self._curve_hold_frames -= 1
      if 0 < curve_kph <= 250:
        ratio = CS.vCluRatio if 0.5 < CS.vCluRatio < 1.0 else 1.0
        cap = curve_kph * CV.KPH_TO_MS * ratio
        # Taper propulsion over one second of speed headroom. Never relax braking.
        propulsion_limit = min(propulsion_limit, max(0.0, cap - CS.vEgo))

    self.readParamCount += 1
    if self.readParamCount >= 100:
      self.readParamCount = 0
      self._refresh_stopping_accel()
    elif self.readParamCount == 10:
      self._refresh_longitudinal_tuning()


    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    smooth_lead_stop = (
      getattr(long_plan, "smoothLeadStop", False)
      and parallax is None
      and active and radar_valid and not soft_hold_active and not CS.brakePressed and not CS.gasPressed and not CS.standstill
      and self.long_control_state in (LongCtrlState.pid, LongCtrlState.stopping)
      and not long_plan.fcw
      and 0.0 <= t_since_plan <= 0.15 and -2.0 <= long_plan.smoothLeadAccel <= 0.0
      and (lead := radarState.leadOne).status and lead.radar and abs(lead.vLead) <= 0.25
      and lead.radarTrackId == long_plan.smoothLeadTrackId and lead.dRel >= long_plan.smoothLeadMinRange
      and (not (other := radarState.leadTwo).status or other.radarTrackId == lead.radarTrackId
           or other.dRel > lead.dRel + 2.0)
    )
    previous_state = self.long_control_state
    self.long_control_state = long_control_state_trans(self.CP, active, self.long_control_state, CS.vEgo,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill, CS.aEgo, self.stopping_accel, radarState)
    if active and soft_hold_active:
      self.long_control_state = LongCtrlState.stopping
    self.smooth_lead_stop = smooth_lead_stop and self.long_control_state in (LongCtrlState.pid, LongCtrlState.stopping)
    response_ready = (self.gas_release_lead_guard is not None and plan_valid and 0. <= t_since_plan <= .1 and
                      fresh_radar and radar_age <= .1 and not lane_changing and not self._curve_hold_frames and
                      not self.gas_release_lead_guard.arm_frames and math.isinf(propulsion_limit))
    if response_ready:
      cap = min(long_plan.cruiseTarget, curve_kph)
      lead_id = radarState.leadOne.radarTrackId if radarState.leadOne.status else None
      # Require continuous control through a fresh planning cycle and a stable
      # or rising speed cap. A disappearing lead must not cause a surge.
      clear = (cap >= self._response_cap and lead_id == self._response_lead and
               not (CS.brakePressed or CS.gasPressed or CS.paddlePause or CS.standstill or should_stop))
      self._response_clear_frames = min(EV4_RESPONSE_CLEAR_FRAMES, self._response_clear_frames + 1) if clear else 0
      self._response_cap, self._response_lead = cap, lead_id
    else:
      self._response_clear_frames = 0

    if self.turn_decel is not None:
      available = active and response_ready and self.long_control_state == LongCtrlState.pid and parallax is None and not should_stop
      turn_limit = self.turn_decel.limit(turn_cue if available else None, CS, long_plan, radarState, self.last_output_accel)
      propulsion_limit = min(propulsion_limit, turn_limit)

    # A collision warning can overlap passing boost even when a clock gap
    # discarded the planner's limit. Cap the final request, not the PID inputs.
    recovery = 0.
    if self._fcw_rise:
      if recovery_sample is not None or self.brake_recovery.last:
        available = (active and self.long_control_state == LongCtrlState.pid and not should_stop and not smooth_lead_stop
                     and parallax is None and not long_plan.fcw and not long_plan.cruiseCoastingTarget
                     and all(map(math.isfinite, (a_target_ff, v_target_now, j_target_now))))
        errors = radarState.radarErrors
        current = response_ready and not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)
        recovery = self.brake_recovery.update(recovery_sample, CS, self.last_output_accel, available, current)
      if active and long_plan.fcw:
        self._fcw_cap = 0.
      elif math.isfinite(self._fcw_cap):
        self._fcw_cap += self._fcw_rise * DT_CTRL
        if (not active or CS.gasPressed or CS.brakePressed or CS.standstill or CS.paddlePause or should_stop
            or self._fcw_cap >= accel_limits[1]):
          self._fcw_cap = math.inf
      propulsion_limit = min(propulsion_limit, self._fcw_cap)

    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.smooth_lead_stop:
      # The reference already matches measured position and speed at each solve.
      a_target_ff = long_plan.smoothLeadAccel
      j_target_now = long_plan.smoothLeadJerk
      output_accel = a_target_ff
      self.reset()

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel

      if soft_hold_active:
        output_accel = self.CP.stopAccel
      elif previous_state == LongCtrlState.off and getattr(CS, "standstill", False):
        # Re-engaging directly while stationary (e.g. buttonEnable after softHold cleared)
        # starts at holding deceleration instead of ramping slowly down from 0.0.
        output_accel = min(output_accel, self.stopping_accel)
      # Restore the original one-way ramp. Do not unwind stronger braking.
      if output_accel > self.stopping_accel:
        output_accel = min(output_accel, 0.0)
        output_accel -= self.CP.stoppingDecelRate * DT_CTRL
      self.reset()

    elif self.long_control_state == LongCtrlState.starting:
      output_accel = self.CP.startAccel
      self.reset()

    else:  # LongCtrlState.pid
      target = getattr(long_plan, 'cruiseCoastingTarget', 0.0)
      percent = getattr(long_plan, 'cruiseCoastingPercent', 0)
      relief = 0.0
      if (target > 0.0 and percent > 0 and self.CP.openpilotLongitudinalControl and
          0.0 <= t_since_plan <= MAX_PLAN_AGE and
          long_plan.longitudinalPlanSource == 'cruise' and not long_plan.fcw and not should_stop and
          not CS.brakePressed and not CS.gasPressed and not CS.carrotCruise and (parallax is None or decel_only(parallax)) and
          abs(long_plan.cruiseTarget - CS.vCruise) < 0.001 and
          not CS.cruiseState.standstill and no_coasting_lead(radarState) and
          math.isfinite(CS.aEgo) and math.isfinite(a_target_ff) and math.isfinite(v_target_now) and
          accel_limits[1] >= 0.0):
        relief = coasting_relief(CS.vEgo, target, percent)
      if relief == 0.0:
        self.coasting.reset()
      if self.use_accel_pid:
        error = a_target_ff - CS.aEgo
      else:
        error = v_target_now - CS.vEgo
        if response_ready:
          error = ev4_transition_error(error, CS, long_plan, radarState, curve_kph, self._response_clear_frames >= EV4_RESPONSE_CLEAR_FRAMES)
      previous_integral = self.pid.i
      output_accel = self.pid.update(error, speed=CS.vEgo, feedforward=a_target_ff)
      if recovery:
        propulsion_limit = min(propulsion_limit, self.brake_recovery.limit(recovery, a_target_ff, v_target_now - CS.vEgo, output_accel))
      if output_accel > propulsion_limit:
        # A clipped propulsion command must not build up in the integrator.
        self.pid.i = min(previous_integral, 0.0)
      if relief > 0.0 and output_accel < 0.0:
        # Preserve the ordinary PID exactly for positive commands and at 0%.
        # Do not integrate a speed error whose braking output we are suppressing.
        self.pid.i = previous_integral
        output_accel = self.pid.update(error, speed=CS.vEgo, feedforward=a_target_ff, freeze_integrator=True)
        output_accel = self.coasting.apply(output_accel, relief, DT_CTRL)
      else:
        self.coasting.reset()

    if (self.hyundai_fixed_longitudinal_tuning and self.recent_gas_time > 0.
        and self.long_control_state == LongCtrlState.pid and output_accel > 0.
        and not CS.gasPressed and 0.3 < CS.vEgo < 3.0):
      lead = radarState.leadOne
      if lead.status and lead.radar and 0. < lead.dRel < 8. and lead.vRel < -0.2:
        output_accel = 0.

    # A preview may replace stale propulsion, never soften an MPC braking request.
    if (entry_accel is not None and active and self.long_control_state == LongCtrlState.pid
        and not should_stop and not CS.gasPressed and not CS.brakePressed and parallax is None
        and 0. <= t_since_plan <= .12 and -MAX_ENTRY_BRAKE <= entry_accel <= 0.):
      output_accel = min(output_accel, entry_accel)

    self.parallax_trim = (brake_trim(parallax, self.parallax_trim, output_accel, DT_CTRL)
                          if active and self.long_control_state == LongCtrlState.pid and not should_stop and
                          0. <= t_since_plan <= MAX_PLAN_AGE and decel_only(parallax) else 0.)
    self.last_output_accel = np.clip(output_accel - self.parallax_trim, accel_limits[0], accel_limits[1])
    if math.isfinite(propulsion_limit):
      if ((hold_gas_release or max(self.last_output_accel, a_target_ff) > propulsion_limit)
          and (not math.isfinite(self._fcw_cap) or math.isfinite(j_target_now))):
        j_target_now = min(j_target_now, 0.0)
      self.last_output_accel = min(self.last_output_accel, propulsion_limit)
      if not math.isfinite(self._fcw_cap) or math.isfinite(a_target_ff):
        a_target_ff = min(a_target_ff, propulsion_limit)
    return self.last_output_accel, a_target_ff, j_target_now
