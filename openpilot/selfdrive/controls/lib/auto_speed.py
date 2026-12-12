"""0.11.3 AutoSpeed (commaai/openpilot 825e2ae257) with a vNAVI speed ceiling."""
import math

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.ssikssik.ssikssik_functions import XState
from openpilot.selfdrive.ssikssik.ssikssik_man_input import get_ssikssik_man
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.auto_speed_mpc import ACCEL_MIN, ACCEL_MAX, AutoSpeedMpc, COMFORT_BRAKE, STOP_DISTANCE
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS
from openpilot.selfdrive.modeld.constants import ModelConstants

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2
# Navigation caps can fall faster than a driver's ordinary set-speed reduction.
# Retain the existing navigation approach bound within the AutoSpeed regulator.
A_NAV_MIN = -2.0
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
REQUIRED = ('carState', 'controlsState', 'selfdriveState', 'modelV2', 'radarState', 'liveParameters')


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  step = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS) * dt
  return float(np.clip(target, min(a_cruise_prev, a_target_prev) - step, a_cruise_prev + step))


def valid_inputs(sm):
  model, cs = sm['modelV2'], sm['carState']
  if not sm.all_checks(service_list=REQUIRED):
    return False
  if not all(map(math.isfinite, (cs.vEgo, cs.aEgo, cs.vCruise, model.action.desiredAcceleration, sm['liveParameters'].roll))):
    return False
  for values in (model.position.x, model.position.t, model.velocity.x, model.orientationRate.z):
    if len(values) != ModelConstants.IDX_N or not all(map(math.isfinite, values)):
      return False
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    if lead.status and (not all(map(math.isfinite, (lead.dRel, lead.vLead, lead.aLeadK, lead.aLeadTau))) or lead.aLeadTau < 0):
      return False
  return model.position.t[-1] > 0


class AutoSpeedPlanner:
  def __init__(self, CP, init_v=0., init_a=0., dt=DT_MDL):
    self.CP = CP
    self.dt = dt
    self.mpc = AutoSpeedMpc(dt=dt)
    self.accel_boost = AccelBoost(dt)
    self.curve_speed = CurveSpeed(dt)
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, dt)
    self.a_cruise = self.output_a_target = init_a
    self.valid = False

  def update(self, sm, carrot):
    cs, model, radar = sm['carState'], sm['modelV2'], sm['radarState']
    nav = get_ssikssik_man(sm)
    # Lateral planning and lane avoidance still need the original ATC proximity.
    carrot.atc_active = bool(nav is not None and (nav.activeCarrot > 1 or nav.xTurnInfo > 0) and 0 < nav.xDistToTurn < 100)
    was_valid = self.valid
    self.valid = valid_inputs(sm)
    if not self.valid:
      if was_valid:
        self.mpc.reset()
      return

    v_ego = cs.vEgo
    personality = sm['selfdriveState'].personality
    if personality == log.LongitudinalPersonality.moreRelaxed:
      personality = log.LongitudinalPersonality.relaxed
    self.cruise_kph = min(cs.vCruise, V_CRUISE_MAX)
    a_min = A_CRUISE_MIN
    if nav is not None and nav.desiredSpeed < self.cruise_kph:
      self.cruise_kph = nav.desiredSpeed
      a_min = A_NAV_MIN
    # The fork sets cruise in cluster km/h. Never raise the driver's maximum.
    ratio = cs.vCluRatio if 0.5 < cs.vCluRatio <= 1.0 else 1.0
    v_cruise = self.cruise_kph * CV.KPH_TO_MS * ratio
    explicit_stop = bool(sm['controlsState'].forceDecel or (cs.paddleStopActive and cs.vCruise == 0))
    if cs.paddleStopActive and cs.vCruise == 0:
      a_min = A_NAV_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_min = min(a_min, A_FORCE_DECEL_MIN)

    reset = (not was_valid or sm['controlsState'].longControlState == LongCtrlState.off
             or cs.vCruise == V_CRUISE_UNSET or cs.softHoldActive > 0)
    if reset:
      self.v_desired_filter.x = v_ego
      self.a_cruise = self.output_a_target = float(np.clip(cs.aEgo, ACCEL_MIN, ACCEL_MAX))
      self.accel_boost.reset()
      self.curve_speed.reset()

    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    self.mpc.set_weights(not (reset or cs.standstill), personality)
    self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    if not self.mpc.update(model, radar, personality):
      self.valid = False
      return
    self.speeds = np.interp(CONTROL_N_T_IDX, T_IDXS, self.mpc.v_solution)
    self.accels = np.interp(CONTROL_N_T_IDX, T_IDXS, self.mpc.a_solution)
    self.jerks = np.interp(CONTROL_N_T_IDX, T_IDXS[:-1], self.mpc.j_solution)
    if not all(np.isfinite(values).all() for values in (self.speeds, self.accels, self.jerks)):
      self.valid = False
      self.mpc.reset()
      return
    self.fcw = self.mpc.crash_cnt > 2 and not cs.standstill

    prev = self.output_a_target
    action_t = max(0.3, self.CP.longitudinalActuatorDelay + DT_MDL)
    self.a_mpc = get_accel_from_plan(self.speeds, self.accels, CONTROL_N_T_IDX, action_t=action_t)[0]
    offset = self.curve_speed.update(model, sm['liveParameters'].roll)
    self.a_model = self.accel_boost.update(sm, model.action.desiredAcceleration + offset, offset)
    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev, self.dt, a_min)

    target, self.source = min(((self.a_mpc, self.mpc.source), (self.a_cruise, 'cruise'), (self.a_model, 'e2e')), key=lambda c: c[0])
    # An explicit stop request holds at once, before the cruise target ramps down.
    self.output_should_stop = bool(cs.softHoldActive or model.action.shouldStop or
                                   (v_ego < 0.3 and (explicit_stop or min(self.a_mpc, self.a_cruise) < 0.1)))
    self.output_a_target = float(np.clip(target, ACCEL_MIN, ACCEL_MAX))
    # The Hyundai controller consumes this separately. Do not pass rising
    # lead-only jerk while the selected model or navigation target is falling.
    self.output_jerk = self.jerks[0] if self.source in ('lead0', 'lead1') else (self.output_a_target - prev) / self.dt
    self.v_desired_filter.x += self.dt * (self.output_a_target + prev) / 2.0

  def publish(self, sm, pm, carrot, *, planner_execution_time=0., **_timing):
    msg = messaging.new_message('longitudinalPlan')
    msg.valid = self.valid
    plan = msg.longitudinalPlan
    plan.modelMonoTime = sm.logMonoTime['modelV2']
    plan.processingDelay = (msg.logMonoTime - plan.modelMonoTime) / 1e9
    plan.plannerExecutionTime = planner_execution_time
    plan.planningTrigger = 'modelV2'
    plan.allowBrake = True
    if not self.valid:
      plan.shouldStop = True
      pm.send('longitudinalPlan', msg)
      return

    plan.allowThrottle = True
    plan.solverExecutionTime = self.mpc.solve_time
    plan.speeds, plan.accels, plan.jerks = self.speeds.tolist(), self.accels.tolist(), self.jerks.tolist()
    plan.aTarget = self.output_a_target
    plan.aTargetBase = float(self.a_mpc)
    plan.shouldStop = self.output_should_stop
    plan.vTargetNow = float(self.speeds[0])
    plan.jTargetNow = float(self.output_jerk)
    plan.longitudinalPlanSource = self.source
    plan.fcw = self.fcw
    plan.cruiseTarget = float(self.cruise_kph)
    plan.tFollow = self.mpc.t_follow
    plan.aChangeCost = self.mpc.a_change_cost
    radar = sm['radarState']
    plan.hasLead = radar.leadOne.status or radar.leadTwo.status
    lead = radar.leadTwo if self.source == 'lead1' else radar.leadOne
    v = sm['carState'].vEgo
    plan.desiredDistance = max(0., STOP_DISTANCE + self.mpc.t_follow * v + (v**2 - (lead.vLead if lead.status else v)**2) / (2 * COMFORT_BRAKE))
    # A model request is not evidence of a particular light color.
    plan.xState = (XState.lead if self.source in ('lead0', 'lead1') else
                   XState.e2eCruise if self.source == 'e2e' else XState.cruise).value
    pm.send('longitudinalPlan', msg)
