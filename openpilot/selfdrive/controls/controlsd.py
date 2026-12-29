#!/usr/bin/env python3
import math
import time
from numbers import Number

from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import car, log
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.cached_params import CachedParams
from openpilot.common.pid import MultiplicativeUnwindPID
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import boottime, boottime_ns
import numpy as np
from collections import deque

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.accel_transitions import TransitionClock
from openpilot.selfdrive.controls.lib.ev4_recovery import Ev4Recovery
from opendbc.car.hyundai.stop_object import signal_stop_object_requested
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.car.volkswagen.values import MEB_CURVATURE_PID_KP, MEB_CURVATURE_PID_KI, MEB_CURVATURE_PID_KF, MEB_CURVATURE_MAX

from openpilot.selfdrive.car.voice_indicator import set_lane_change_blinkers
from openpilot.selfdrive.controls.lib.drive_helpers import (
  CameraOffsetCorrector, ClampSteerCorrector,
  clip_curvature, is_volkswagen_meb, laneless_curvature_smooth_tau, read_lat_accel_limits,
)
from openpilot.selfdrive.controls.lib.latcontrol import LatControl, MIN_LATERAL_CONTROL_SPEED
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.ssikssik.lead_entry import CRAWL_LIMIT, LeadEntryPreview, fresh as entry_fresh, preview_vehicle
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, ev4_transition_inputs_fresh
from openpilot.selfdrive.controls.lib.brake_recovery import communication_sample
from openpilot.selfdrive.controls.lib.turn_decel import city_turn
from openpilot.selfdrive.controls.lib.carrot_cruise import candidate as carrot_cruise_candidate, decel_only
from openpilot.selfdrive.controls.lib.parallax_steering import ParallaxSteering
from openpilot.selfdrive.controls.lib.hipass_guide import hipass_target
from openpilot.selfdrive.controls.lib.turn_guide import guide_target
from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate, lateral_vehicle_parameters
from openpilot.selfdrive.controls.lib.model_restart import ModelRestart


from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.selfdrive.controls.lib.early_route_turn import EarlyRouteTurn
from openpilot.selfdrive.controls.lib.narrow_curve import NarrowCurveEntry
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.selfdrive.ssikssik.ssikssik_controls import SsikssikControls
from openpilot.selfdrive.ssikssik.ssikssik_man_input import curve_speed_kph, get_ssikssik_man
from openpilot.selfdrive.ssikssik.bluetooth.physical import HoldReader
from openpilot.selfdrive.selfdrived.vehicle_faults import inhibit_faulted_controls

State = log.SelfdriveState.OpenpilotState
LAT_CURVATURE_SATURATION_ACCEL = 0.1  # infiniteCable2 LatControlCurvature: 곡률 기반 steer_limited 임계 (m/s^2 환산)

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


def lateral_control_allowed(selfdrive_active: bool, always_lateral: bool, lat_enabled: bool,
                            steer_fault_temporary: bool, steer_fault_permanent: bool,
                            below_min_speed: bool, standstill: bool, steer_at_standstill: bool) -> bool:
  return ((selfdrive_active or always_lateral) and lat_enabled and
          not steer_fault_temporary and not steer_fault_permanent and
          ((standstill and steer_at_standstill) or (not standstill and not below_min_speed)))


def ev4_always_lateral_config(cp) -> tuple[bool, bool] | None:
  if cp.carFingerprint == "KIA_EV4" and cp.safetyConfigs:
    safety = cp.safetyConfigs[-1]
    mask = HyundaiSafetyFlags.CANFD_EV4_ALT2 | HyundaiSafetyFlags.CANFD_EV4_ALWAYS_LATERAL
    if safety.safetyModel == car.CarParams.SafetyModel.hyundaiCanfd and safety.safetyParam & mask:
      return safety.safetyParam & mask == mask, bool(cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.DISABLE_DISENGAGE_ON_GAS)
  return None


# Settings read every 100 Hz frame are reused for this long (about 18 reads per
# frame at ~27 us each on the device). A changed setting applies within this time.
SETTINGS_CACHE_TTL = 0.1


class Controls:
  def __init__(self) -> None:
    self.params = CachedParams(Params(), SETTINGS_CACHE_TTL)
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)
    self.ev4_always_lateral = ev4_always_lateral_config(self.CP)
    profile = drive_profile(self.CP.carFingerprint)
    self.transition_clock = TransitionClock()
    self.early_route_turn = EarlyRouteTurn() if profile.early_route_turn else None
    self.narrow_curve = NarrowCurveEntry() if profile.narrow_curve else None
    self.physical_blinker_hold = HoldReader(self.CP, self.params)

    self.sm = messaging.SubMaster(['liveDelay', 'liveParameters', 'liveTorqueParameters', 'modelV2', 'selfdriveState',
                                   'liveCalibration', 'livePose', 'longitudinalPlan', 'carState', 'carOutput',
                                   'carrotMan', 'lateralPlan', 'radarState',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])
    self.lat_err_frames = 0

    self.steer_limited_by_safety = False
    self.last_published_torque: float | None = None
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.desired_curvature_target = 0.0
    self.ev4_recovery = Ev4Recovery() if self.CP.carFingerprint == "KIA_EV4" and self.CP.extFlags & HyundaiExtFlags.EV4_GT else None
    self.px_steering = ParallaxSteering()
    self.lateral_startup = LateralStartupGate()
    self.model_restart = ModelRestart()
    self.lateral_started = False
    self.lat_active_last = False
    self.parallax_lat_active = False

    # VW MEB(ID.4/ID.5)에서만 사용. infiniteCable2 LatControlCurvature 정확 복제:
    # EnableCurvatureController=1(기본 ON) 상태의 곡률 폐루프 PID + useCarSteerCurvature 보정
    # (id4-meb 브랜치 실차 검증판). 게인은 opendbc values.py의 MEB_CURVATURE_PID_*가 단일 소스.
    self.is_vw_meb = is_volkswagen_meb(self.CP)
    self.meb_curvature_pid = (MultiplicativeUnwindPID(MEB_CURVATURE_PID_KP, MEB_CURVATURE_PID_KI,
                                                      k_f=MEB_CURVATURE_PID_KF,
                                                      pos_limit=MEB_CURVATURE_MAX, neg_limit=-MEB_CURVATURE_MAX)
                              if self.is_vw_meb else None)
    self.atc_turn_speed = self.params.get_int("AutoTurnControlSpeedTurn")

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None
    
    self.side_state = {
        "left":  {"main": {"dRel": None, "lat": None}, "sub": {"dRel": None, "lat": None}},
        "right": {"main": {"dRel": None, "lat": None}, "sub": {"dRel": None, "lat": None}},
    }

    self.LoC = LongControl(self.CP)
    self.lead_entry = LeadEntryPreview(controller=True) if preview_vehicle(self.CP) else None
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI)
    self.ssikssik_controls = SsikssikControls(self.CP)
    # 레인리스 조향용 최소거리 클램프 보정기. 레인리스에서는 lateral planner의
    # 경로 클램프가 조향에 닿지 않으므로, 여기서 모델 곡률에 직접 보정한다.
    self.clamp_steer_corrector = ClampSteerCorrector(self.params)
    # 레인리스 조향용 카메라 오프셋 보정기. 모델 경로 기준으로 차를 옆으로
    # 일정량 밀어준다. 차선을 보지 않으므로 차선이 0개/1개여도 동작하고,
    # (왼쪽 차선만 보임) 또는 (제일 왼쪽 차선)일 때만 작동한다.
    self.camera_offset_corrector = CameraOffsetCorrector(self.params)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["liveCalibration"]:
      self.pose_calibrator.feed_live_calib(self.sm['liveCalibration'])
    if self.sm.updated["livePose"]:
      device_pose = Pose.from_live_pose(self.sm['livePose'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_pose)

  def force_decel(self):
    dm = self.sm['driverMonitoringState']
    return bool((not dm.dm2Disabled and dm.alertLevel == log.DriverMonitoringState.AlertLevel.three) or
                self.sm['selfdriveState'].state == State.softDisabling)

  def state_control(self):
    CS = self.sm['carState']
    lateral_ready = self.lateral_startup.update(self.sm, CS, 'carState')

    # Update VehicleModel
    lp = self.sm['liveParameters'] if lateral_ready else lateral_vehicle_parameters(self.sm, self.CP)
    x = max(lp.stiffnessFactor, 0.1)
    # All platforms, including VW MEB, honor the manual ratio and live scaling.
    # Invalid persisted rates still fall back to the unscaled learned ratio.
    sr = resolve_vehicle_model_steer_ratio(lp.steerRatio,
                                           self.params.get_float("SteerRatioRate"),
                                           self.params.get_float("CustomSR"),
                                           self.params.get_float("SteerRatioHighSpeedRate"),
                                           CS.vEgo)
    self.VM.update_geometry(getattr(lp, "centerToFrontRatio", 0.0))
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['liveTorqueParameters']
      if self.sm.all_checks(['liveTorqueParameters']) and torque_params.useParams:
        self.LaC.update_live_torque_params(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)
      if 'liveDelay' in self.sm.valid and self.sm.all_checks(['liveDelay']) and hasattr(self.LaC, 'update_live_delay'):
        live_delay = self.sm['liveDelay']
        # lagd can publish the initial delay with a valid envelope but no usable estimate.
        if live_delay.status == log.LiveDelayData.Status.estimated:
          self.LaC.update_live_delay(live_delay.lateralDelay)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # carrot
    gear = car.CarState.GearShifter
    driving_gear = CS.gearShifter not in (gear.neutral, gear.park, gear.reverse, gear.unknown)
    # The car state can change a cycle before wrongGear reaches selfdriveState.
    profile = drive_profile(self.CP.carFingerprint)
    gear_allowed = CS.gearShifter == gear.drive or not profile.require_drive_gear
    CC.enabled = CC.enabled and gear_allowed
    # Read directly: the Tesla three-finger gesture toggles this from selfdrived,
    # and turning it off must release steering on the next frame.
    lateral_enabled = driving_gear and getattr(self.params, "raw", self.params).get_bool("AlwaysLateral")
    # Run every frame: an outage in Park must be seen before the driver shifts to D.
    restarting = self.model_restart.update(lateral_ready, CS.gearShifter == gear.park, time.monotonic(),
                                           self.sm.logMonoTime['modelV2'] * 1e-9, self.sm.all_checks(['modelV2']))
    lateral_enabled = lateral_enabled and not restarting
    # The live switch can withdraw the startup permission, never add it.
    active = self.sm['selfdriveState'].active
    if getattr(self, "ev4_always_lateral", None) is not None:
      permitted, keep_on_gas = self.ev4_always_lateral
      # Brake cancels cruise even if selfdriveState still reports active for a frame.
      # Only an existing AlwaysLateral request may continue through braking.
      if CS.brakePressed:
        active = False
        lateral_enabled = lateral_enabled and self.lat_active_last
      lateral_enabled = (lateral_enabled and permitted and CS.gearShifter == gear.drive and CS.canValid and
                         not CS.canTimeout and not CS.regenBraking and (keep_on_gas or not CS.gasPressed))
    #self.soft_hold_active = CS.softHoldActive #car.OnroadEvent.EventName.softHold in [e.name for e in self.sm['onroadEvents']]

    # Check which actuators can be enabled
    below_min_speed = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, MIN_LATERAL_CONTROL_SPEED)
    # This Tesla engagement change must not relax other brands' speed gates.
    steer_at_standstill = self.CP.brand == "tesla" and self.CP.steerAtStandstill
    CC.latActive = lateral_control_allowed(active, lateral_enabled, CS.latEnabled,
                                           CS.steerFaultTemporary, CS.steerFaultPermanent, below_min_speed,
                                           CS.standstill, steer_at_standstill)
    CC.latActive = self.ssikssik_controls.lat_suspend_control(CS, CC.latActive)
    # Wait only for the first readiness confirmation, including AlwaysLateral.
    CC.latActive = CC.latActive and lateral_ready and gear_allowed
    if self.ev4_recovery is not None:
      recovered = self.ev4_recovery.update(CS, self.sm.logMonoTime['carState'])
      CC.latActive = CC.latActive and recovered
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl
    inhibit_faulted_controls(CC, self.sm['onroadEvents'])

    # AlwaysLateral must also stop while manager drains workers for this reboot.
    # Bypass the settings cache: selfdrived raises this flag to stop control before a reboot.
    if getattr(self.params, "raw", self.params).get_bool("ImpactDashcamReboot"):
      CC.enabled = CC.latActive = CC.longActive = False

    self.lat_active_last = CC.latActive
    actuators = CC.actuators

    set_lane_change_blinkers(CC, model_v2.meta)

    if not CC.latActive:
      self.LaC.reset()
    if CC.latActive and not self.lateral_started:
      self.desired_curvature = self.curvature
      self.lateral_started = True
    # Hyundai camera SCC drops our accel under a held paddle (ACCMode 0) while the car brakes on regen. Run LoC as off then,
    # like a gas override: longControlState off also resets the planner, so on release the plan restarts from the real
    # speed instead of a stale target (IONIQ 9 000004c0 seg12, 11-16: vTarget +2 m/s above vEgo -> aReq +1.53 surge).
    long_active = CC.longActive and not CS.paddlePause
    if not long_active:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    t_since_plan = (self.sm.frame - self.sm.recv_frame['longitudinalPlan']) * DT_CTRL
    transition_ns = 0
    if profile.turn_brake_guard:
      transition_ns = self.transition_clock.read(time.monotonic, boottime_ns)
    elif long_active and profile.propulsion_guard:
      transition_ns = boottime_ns()
    response_valid = (long_active and profile.propulsion_guard and transition_ns > 0 and not self.force_decel() and
                      self.sm.all_checks(['longitudinalPlan', 'modelV2', 'carState', 'selfdriveState']) and
                      ev4_transition_inputs_fresh(long_plan, self.sm.logMonoTime['longitudinalPlan'],
                                                  self.sm.logMonoTime['radarState'], transition_ns))
    now = boottime()
    parallax = carrot_cruise_candidate(self.sm, CS, long_active, now, self.params)
    parallax_lat = self.px_steering.select(now, CS, model_v2.meta, parallax, CC.latActive)
    entry = None
    if self.lead_entry is not None:
      # A moving pedal override can supply measurements, never a command.
      moving = CS.vEgo >= CRAWL_LIMIT
      allowed = ((moving or (CC.latActive and not self.CP.pcmCruise))
                 and (not CC.enabled or long_active or (moving and (CS.gasPressed or self.LoC.recent_gas_time > .90)))
                 and not CS.paddlePause and parallax is None and not CS.cruiseCancelState
                 and CS.activateCruise >= 0 and entry_fresh(self.sm, 'carState', now))
      preview = self.lead_entry.update(self.sm, CS, now, allowed, long_active)
      if long_active:
        entry = preview
    nav = get_ssikssik_man(self.sm)
    turn_cue = (city_turn(CS, nav, transition_ns, self.sm.logMonoTime['carrotMan'], self.sm.logMonoTime['carState'])
                if response_valid and nav is not None and profile.turn_brake_guard else None)
    recovery_sample = None
    if (long_active and profile.accel_transitions and transition_ns and
        (self.sm['selfdriveState'].state == State.softDisabling or self.LoC.brake_recovery.last)):
      recovery_sample = communication_sample(self.sm, transition_ns)
    accel, aTarget, jerk = self.LoC.update(
      long_active, CS, long_plan, pid_accel_limits, t_since_plan, self.sm['radarState'],
      lane_changing=model_v2.meta.laneChangeState != log.LaneChangeState.off,
      curve_kph=curve_speed_kph(nav), turn_cue=turn_cue,
      plan_valid=response_valid, recovery_sample=recovery_sample,
      parallax=parallax, entry_accel=entry,
      radar_valid=self.sm.all_checks(['radarState']),
      radar_age=(self.sm.frame - self.sm.recv_frame['radarState']) * DT_CTRL,
    )
    actuators.parallaxActive = self.LoC.parallax_trim > 0. if decel_only(parallax) else parallax is not None
    actuators.longControlState = self.LoC.long_control_state
    actuators.accel = float(accel)
    actuators.aTarget = float(aTarget)
    actuators.jerk = float(jerk)
    actuators.smoothLeadStop = self.LoC.smooth_lead_stop

    # Steering PID loop and lateral MPC
    def smooth_value(val, prev_val, tau):
      alpha = 1 - np.exp(-DT_CTRL / tau) if tau > 0 else 1
      return alpha * val + (1 - alpha) * prev_val

    model_curvature = model_v2.action.desiredCurvature
    now, fresh = 0., False
    self.path_clamp_ns = 0
    if self.early_route_turn is not None or self.narrow_curve is not None:
      now = time.monotonic()
      fresh = all(self.sm.valid[k] and 0 <= now - self.sm.recv_time[k] < 0.25
                  for k in ('carState', 'modelV2', 'radarState', 'carrotMan'))
    if self.early_route_turn is not None:
      model_curvature = self.early_route_turn.update(
        CS, self.sm['carrotMan'], model_v2, self.sm['radarState'],
        active=CC.latActive and fresh, stamp=self.sm.logMonoTime['modelV2'] * 1e-9)

    if self.narrow_curve is not None and not CC.latActive:
      self.narrow_curve.reset()
    self.parallax_lat_active = parallax_lat
    hipass = CC.latActive and model_v2.hiPassGuide.mode == 2 and model_v2.turnGuide.mode != 2
    guide = (CC.latActive and model_v2.turnGuide.mode == 2
             and self.sm.all_checks(['carState', 'modelV2'])
             and 0 <= boottime_ns() - self.sm.logMonoTime['carState'] < 150_000_000)
    if not CC.latActive:
      new_desired_curvature = self.curvature
    elif parallax_lat:
      new_desired_curvature = self.px_steering.target(CS, model_v2.meta, parallax.parallaxCurvature, self.desired_curvature, DT_CTRL)
      if guide:
        new_desired_curvature = guide_target(new_desired_curvature, model_v2, CS, boottime_ns(), self.params)
      elif hipass:
        new_desired_curvature = hipass_target(new_desired_curvature, model_v2, CS, self.sm, boottime_ns(), self.params)
    elif self.is_vw_meb:
      new_desired_curvature = float(model_v2.action.desiredCurvature)
      if guide:
        new_desired_curvature = guide_target(new_desired_curvature, model_v2, CS, boottime_ns(), self.params)
      elif hipass:
        new_desired_curvature = hipass_target(new_desired_curvature, model_v2, CS, self.sm, boottime_ns(), self.params)
    else:
      # 레인리스: 모델 곡률에 최소거리 클램프 보정을 더한다. lateral planner의
      # 경로 클램프는 레인리스 조향에 닿지 않으므로 여기서 직접 보정한다.
      # 차가 선에 가까울 때만 위반한 만큼 개입하고, 평상시에는 0이다.
      # 차선변경 중에는 클램프 보정을 끈다. desire만으로는 부족하다: desire는
      # laneChangeStarting/Finishing에서만 서고, Finishing 종료는 타이머
      # 기준이라 차가 새 차선에 안착하기 전에 꺼질 수 있다. laneChangeState는
      # preLaneChange부터 서 있어 의도 단계부터 커버하고, 깜빡이는 FSM과
      # 무관한 독립 신호다. 종료 후 홀드오프·슬루 제한은 보정기 내부에서 처리한다.
      lane_changing = (model_v2.meta.desire != log.Desire.none
                       or model_v2.meta.laneChangeState != log.LaneChangeState.off
                       or CS.leftBlinker or CS.rightBlinker)
      clamp_kappa = self.clamp_steer_corrector.update(model_v2, CS.vEgo, lane_changing)
      # Snapshot only this cycle's slew clock. A bypass must not reuse the previous correction.
      if self.CP.carFingerprint == "KIA_EV4":
        clamp_time = self.clamp_steer_corrector._prev_time
        if clamp_time is not None and clamp_time >= now:
          self.path_clamp_ns = round(clamp_time * 1e9)
      offset_kappa = self.camera_offset_corrector.update(model_v2, CS.vEgo, lane_changing)
      target_curvature = model_curvature + clamp_kappa + offset_kappa
      if not (clamp_kappa or offset_kappa) and model_curvature == model_v2.action.desiredCurvature:
        if guide:
          target_curvature = guide_target(target_curvature, model_v2, CS, boottime_ns(), self.params)
        elif hipass:
          target_curvature = hipass_target(target_curvature, model_v2, CS, self.sm, boottime_ns(), self.params)
      laneless_tau = laneless_curvature_smooth_tau(CS.vEgo, target_curvature, self.desired_curvature)
      if self.narrow_curve is not None:
        eligible = (fresh and self.sm.valid['lateralPlan'] and 0 <= now - self.sm.recv_time['lateralPlan'] < .25 and
                    not lane_changing and not (clamp_kappa or offset_kappa) and
                    model_curvature == model_v2.action.desiredCurvature)
        self.narrow_curve.update(CS, model_v2, self.sm['radarState'], self.sm['carrotMan'], now, eligible)
        # Slow only a same-direction increase. Keep the original steady target,
        # sign changes, unwinding and downstream acceleration/jerk limits.
        growing = self.desired_curvature * target_curvature > 0. and abs(self.desired_curvature) < abs(target_curvature)
        laneless_tau += .12 * self.narrow_curve.smoothing_weight(growing, DT_CTRL)
      new_desired_curvature = smooth_value(target_curvature, self.desired_curvature, laneless_tau)

    # Rust lagd measures from the unsmoothed request. Keep the actual controller output unchanged.
    self.desired_curvature_target = float(target_curvature if CC.latActive and not self.is_vw_meb and not parallax_lat else new_desired_curvature)

    # 횡가속/저크 한도는 ej 탭 파라미터에서 매 사이클 읽는다 (실시간 조절 가능).
    # 파일이 없으면 등록 기본값, 구 빌드에서는 상수 기본값으로 동작한다.
    lat_accel_low, lat_accel_high, lat_jerk = read_lat_accel_limits(self.params)
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll,
                                                                lat_accel_low, lat_accel_high, lat_jerk)

    actuators.curvature = float(self.desired_curvature)

    # VW MEB 폐루프 곡률 보정 = infiniteCable2 LatControlCurvature.update() 정확 복제.
    # carrot엔 곡률 전용 횡제어기가 없어 모델 목표곡률을 open-loop로 보내면 EPS가 명령만큼 안 꺾여
    # 차선 쏠림 발생. infiniteCable2 기본설정(EnableCurvatureController=1 -> PID ON,
    # EnableCurvatureD=0 -> curvatured/liveCurvatureParameters 미사용, useCarSteerCurvature=True)을 그대로:
    #   output = pid(error, feedforward) + (차량실측곡률 - VM모델곡률_롤제외)
    #   feedforward = 목표곡률 - 롤보정,  error = 목표곡률 - 실측곡률(VM+pose 블렌딩)
    # PID는 MultiplicativeUnwindPID(게인 infiniteCable2 동일). steeringPressed 시 적분 unwind.
    # (brand==volkswagen & steerControlType==angle == MEB 고유 조건). 최종 rate/크기 제한은 carcontroller.
    if self.is_vw_meb:
      if not CC.latActive:
        self.meb_curvature_pid.reset()
      else:
        roll_compensation = -self.VM.roll_compensation(lp.roll, CS.vEgo)
        actual_curvature_vm_no_roll = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, 0.)
        actual_curvature_vm = actual_curvature_vm_no_roll - roll_compensation
        actual_curvature = actual_curvature_vm
        if self.calibrated_pose is not None and CS.vEgo > 5.0:
          actual_curvature_pose = self.calibrated_pose.angular_velocity.yaw / max(CS.vEgo, 0.1)
          actual_curvature = float(np.interp(CS.vEgo, [2.0, 5.0], [actual_curvature_vm, actual_curvature_pose]))
        feedforward = self.desired_curvature - roll_compensation
        error = self.desired_curvature - actual_curvature
        freeze_integrator = self.steer_limited_by_safety or CS.vEgo < 5 or CS.steeringPressed
        pid_curvature = self.meb_curvature_pid.update(error, speed=CS.vEgo, feedforward=feedforward,
                                                      freeze_integrator=freeze_integrator, override=CS.steeringPressed)
        output_curvature = pid_curvature + (CS.steeringCurvature - actual_curvature_vm_no_roll)  # useCarSteerCurvature
        # infiniteCable2와 동일: 여기선 clip 안 함. 실제 한계는 carcontroller apply_std_curvature_limits
        # (rate+평균+0.195) 와 panda(0.195)가 bound. 곡률은 물리적으로 bounded(~±0.2)라 NaN검사만으로 충분.
        actuators.curvature = float(output_curvature)

    # 주의: MEB는 위 곡률 PID가 실제 조향을 만들고, 아래 LaC(LatControlAngle)와 lac_log는
    # 파이프라인 형식 유지를 위한 더미임 (로그의 angleState는 실제 제어 상태가 아님).
    steer, steeringAngleDeg, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       self.steer_limited_by_safety, self.desired_curvature,
                                                       CC, curvature_limited,
                                                       model_data=self.sm['modelV2'])
    actuators.torque = float(steer)
    actuators.steeringAngleDeg = float(steeringAngleDeg)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    self.path_evaluation_ns = round(now * 1e9)
    return CC, lac_log

  def lat_hud_state(self, lat_active, lac_log):
    # cluster steering state, angle error over the saturation threshold for 0.3 s, saturated
    err = abs(getattr(lac_log, 'steeringAngleDesiredDeg', 0.) - getattr(lac_log, 'steeringAngleDeg', 0.))
    self.lat_err_frames = self.lat_err_frames + 1 if lat_active and err > STEER_ANGLE_SATURATION_THRESHOLD else 0
    if not lat_active:
      return 0
    if lac_log.saturated:
      return 4
    if self.lat_err_frames >= int(0.3 / DT_CTRL):
      return 3
    return 1

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    #acceleration_value = list(self.sm['liveLocationKalman'].accelerationCalibrated.value)
    #if len(acceleration_value) > 2:
    #  if abs(acceleration_value[0]) > 16.0:
    #    print("Collision detected. disable openpilot, restart")
    #    self.params.put_bool("OpenpilotEnabledToggle", False)
    #    self.params.put_int("SoftRestartTriggered", 1)

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)

    ssikssik_man = get_ssikssik_man(self.sm)
    desired_kph = CS.vCruiseCluster if ssikssik_man is None else min(CS.vCruiseCluster, ssikssik_man.desiredSpeed)
    setSpeed = float(desired_kph * CV.KPH_TO_MS)
    speeds = self.sm['longitudinalPlan'].speeds
    if len(speeds):
      CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and speeds[-1] > 0.1
      vCluRatio = CS.vCluRatio if CS.vCluRatio > 0.5 else 1.0
      setSpeed = speeds[-1] / vCluRatio

    hudControl = CC.hudControl
    hudControl.physicalBlinkerHold = self.physical_blinker_hold.read(CS.canValid)

    hudControl.activeCarrot = self.sm['carrotMan'].activeCarrot
    hudControl.atcDistance = self.sm['carrotMan'].xDistToTurn

    # VW MEB(ID.4/ID.5) 계기판 내비 표시용 - ID.4 선택 시 자동 (토글 없음).
    # ssikssik_serv의 SDI/ATC/커브 데이터를 hudControl로 전달하고, VW carcontroller가
    # MEB_ACC_01(ACC_19)의 ACC_Tempolimit/ACC_Events/ACC_Event_Wunschgeschw로 변환한다.
    # (tjddyd0130/opendbc meb-cluster-tmap 검증 표시 체계: 카메라 > 커브 > 교차로)
    if self.is_vw_meb:
      ssikssik_man = self.sm['carrotMan']
      # 단속카메라/구간단속 (방지턱 22는 계기판 미표시 - 제한속도 표지로 오인됨)
      navi_speed_limit = 0
      if ssikssik_man.xSpdType >= 0 and ssikssik_man.xSpdType != 22 and ssikssik_man.xSpdLimit > 0:
        navi_speed_limit = int(ssikssik_man.xSpdLimit)
      hudControl.naviSpeedLimit = navi_speed_limit
      # 커브 / 교차로 / 분기·출구 / 로터리 / 병목 / 정체 (실차 스캔으로 확정된 이벤트 지도 기반)
      navi_event_type = 0
      navi_event_speed = 0
      v_ego_kph = CS.vEgo * CV.MS_TO_KPH
      vturn_kph = abs(ssikssik_man.vTurnSpeed)
      atc_type = ssikssik_man.atcType
      if self.sm.frame % 100 == 0:  # 1Hz로만 파라미터 IO (100Hz 루프 보호)
        self.atc_turn_speed = self.params.get_int("AutoTurnControlSpeedTurn")
      if 0 < vturn_kph < 120 and vturn_kph < v_ego_kph - 3:  # 커브 감속이 실제로 작동 중일 때만
        navi_event_type = 1
        navi_event_speed = int(ssikssik_man.vTurnSpeed)  # 부호 유지 (양수=우커브, 음수=좌커브 - 실주행 검증)
      elif atc_type in ("turn left", "turn right", "atc left", "atc right"):  # 교차로 좌/우회전 (prepare 제외)
        navi_event_type = 2
        navi_event_speed = int(self.atc_turn_speed)
      elif atc_type in ("fork", "fork left", "fork right") and ssikssik_man.nRoadLimitSpeed > 0:  # 분기/고속도로 출구
        navi_event_type = 3
        navi_event_speed = int(ssikssik_man.nRoadLimitSpeed)
      elif ssikssik_man.xTurnInfo == 5 and 0 < ssikssik_man.xDistToTurn < 500:  # 로터리 (TBT 131~142, 500m 이내)
        navi_event_type = 4
        navi_event_speed = int(self.atc_turn_speed)
      elif ssikssik_man.szSdiDescr in ("병목지점", "Bottleneck point", "瓶颈路段"):  # 티맵 SDI 50 (경보 범위 내 수신)
        navi_event_type = 5
      elif ssikssik_man.desiredSource == "road" and 0 < ssikssik_man.desiredSpeed < 200:
        navi_event_type = 8  # 도로제한속도 자동속도 제어 중 (제한값 변경 시 "인식됨" 배너 -> km/h 아이콘)
        navi_event_speed = int(ssikssik_man.nRoadLimitSpeed)
      # 앞차가 실제로 속도를 제한 중(MPC lead 모드)이면 계기판 앞차 하이라이트 우선 (km/h 아이콘 양보)
      hudControl.leadLimiting = bool(hudControl.leadVisible and self.sm['longitudinalPlan'].xState == 0)  # XState.lead
      hudControl.naviEventType = navi_event_type
      hudControl.naviEventSpeed = navi_event_speed

    lp = self.sm['longitudinalPlan']
    if self.CP.pcmCruise:
      speed_from_pcm = self.params.get_int("SpeedFromPCM")
      if speed_from_pcm == 1: #toyota
        hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
      elif speed_from_pcm == 2:
        hudControl.setSpeed = float(max(30/3.6, desired_kph * CV.KPH_TO_MS))
      elif speed_from_pcm == 3: # honda
        hudControl.setSpeed = setSpeed if lp.xState == 3 else float(desired_kph * CV.KPH_TO_MS)
      else:
        hudControl.setSpeed = float(max(30/3.6, setSpeed))
    else:
      hudControl.setSpeed = setSpeed if lp.xState == 3 else float(desired_kph * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    # Keep the standard visual alert for consumers such as the on-device UI.
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual
    hudControl.trafficState = self.sm['longitudinalPlan'].trafficState
    hudControl.latHudState = self.lat_hud_state(CC.latActive, lac_log)
    hudControl.desiredDistance = self.sm['longitudinalPlan'].desiredDistance

    radarState = self.sm['radarState']
    leadOne = radarState.leadOne
    hudControl.leadDistance = leadOne.dRel if leadOne.status else 0
    hudControl.leadRelSpeed = leadOne.vRel if leadOne.status else 0
    hudControl.leadRadar = 1 if leadOne.radar else 0
    hudControl.leadDPath = leadOne.dPath
    hudControl.signalStopObject = signal_stop_object_requested(
      self.CP, CS, CC, lp, radarState,
      inputs_ready=self.sm.all_checks(['longitudinalPlan', 'radarState']) and
                   0 <= (self.sm.frame - self.sm.recv_frame['longitudinalPlan']) * DT_CTRL <= 0.2 and
                   0 <= (self.sm.frame - self.sm.recv_frame['radarState']) * DT_CTRL <= 0.2,
    )

    meta = self.sm['modelV2'].meta
    if False: # command
      desire_map = {
        log.Desire.turnLeft: 1,
        log.Desire.turnRight: 2,
        log.Desire.laneChangeLeft: 3,
        log.Desire.laneChangeRight: 4,
      }
      hudControl.modelDesire = desire_map.get(meta.desire, 0)
    else: # model.
      hud_desire = 0
      if len(meta.desireState) > 4:
        if meta.desireState[1] > 0.1:
          hud_desire = 1   # turnLeft
        elif meta.desireState[2] > 0.1:
          hud_desire = 2   # turnRight
        elif meta.desireState[3] > 0.1:
          hud_desire = 3   # laneChangeLeft
        elif meta.desireState[4] > 0.1:
          hud_desire = 4   # laneChangeRight
      hudControl.modelDesire = hud_desire

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if CC.latActive:
      CO = self.sm['carOutput']
      if self.is_vw_meb:
        # VW MEB: 곡률로 액추에이션하므로 곡률 기반으로 steer_limited 계산 (infiniteCable2 curvatureDEPRECATED 분기와 동일).
        # carrot 기본 angle 분기는 steeringAngleDeg(미사용 출력) 기준이라 우리 곡률 제한을 반영 못 함.
        self.steer_limited_by_safety = abs(CC.actuators.curvature - CO.actuatorsOutput.curvature) * CS.vEgo ** 2 > \
                                              LAT_CURVATURE_SATURATION_ACCEL
      elif self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        # carOutput은 직전 주기에 발행한 carControl에 대한 card 적용 결과이므로, 직전 발행 토크와 비교해 1프레임 시차 오판을 막는다.
        prev_cmd_torque = getattr(self, 'last_published_torque', None)
        ref_torque = CC.actuators.torque if prev_cmd_torque is None else prev_cmd_torque
        self.steer_limited_by_safety = abs(ref_torque - CO.actuatorsOutput.torque) > 1e-2
    else:
      self.steer_limited_by_safety = False
    self.last_published_torque = float(CC.actuators.torque) if CC.latActive else None

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    if self.CP.carFingerprint == "KIA_EV4":
      inputs = cs.init('ev4Inputs')
      for name in ('carState', 'liveParameters', 'carrotMan', 'radarState', 'lateralPlan', 'selfdriveState', 'onroadEvents'):
        setattr(inputs, name, self.sm.logMonoTime[name])
      inputs.evaluation = self.path_evaluation_ns
      if CC.latActive:
        inputs.clamp = self.path_clamp_ns
    cs.desiredCurvature = self.desired_curvature
    cs.desiredCurvatureTarget = self.desired_curvature_target
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = self.force_decel()


    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    # 클램프 조향 보정 알림: 레인리스 분기에서 보정이 의미 있게 걸릴 때만
    # True. selfdrived가 이 플래그로 clampSteerActive 이벤트를 만들어
    # prompt(띵) 사운드를 울린다. MEB/조향 비활성에서는 보정기가
    # 돌지 않으므로 플래그를 강제로 내린다 (stale True 방지).
    cs.clampSteerActive = bool(self.clamp_steer_corrector.alert_active and CC.latActive and
                               not self.is_vw_meb and not self.parallax_lat_active)
    cs.parallaxSteeringActive = self.px_steering.active
    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  # Share isolated core6 with selfdrived and camerad; keep the short 100Hz
  # control work off core4's planner/radarcan queue. Preserve FIFO53.
  config_realtime_process(6, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
