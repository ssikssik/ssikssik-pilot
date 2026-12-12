"""Drive selection, native solver and real cereal messages, without vehicle IPC."""
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car.auto_speed import use_auto_speed
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
from opendbc.car.tesla.values import TeslaFlags


def vehicle():
  cp = car.CarParams.new_message(brand='hyundai', carFingerprint='KIA_EV4', openpilotLongitudinalControl=True,
                                 longitudinalActuatorDelay=.5, stopAccel=-2.)
  cp.longitudinalTuning.kiBP = [0.]
  cp.longitudinalTuning.kiV = [0.]
  return cp


def test_selection_latched_in_car_params():
  cp = vehicle()
  assert not cp.autoSpeed and not use_auto_speed(cp, False)
  cp.autoSpeed = use_auto_speed(cp, True)
  with car.CarParams.from_bytes(cp.to_bytes()) as saved:
    assert saved.autoSpeed
    assert not use_auto_speed(cp, False)
    assert saved.autoSpeed


@pytest.mark.parametrize('key,value', [('openpilotLongitudinalControl', False), ('passive', True), ('dashcamOnly', True), ('notCar', True)])
def test_incompatible_car(key, value):
  cp = vehicle()
  setattr(cp, key, value)
  assert not use_auto_speed(cp, True)


def test_tesla_stop_line_supervision_is_preserved():
  cp = vehicle()
  cp.brand = 'tesla'
  cp.flags = int(TeslaFlags.CAN_TRAFFIC_STOP)
  assert not use_auto_speed(cp, True)


class Messages(dict):
  healthy = True

  def all_checks(self, service_list):
    return self.healthy and 'modelV2' in service_list


def inputs(speed=20., accel=1., cruise=100., personality='standard'):
  model = log.ModelDataV2.new_message()
  times = np.array(ModelConstants.T_IDXS)
  model.position.t = times.tolist()
  model.position.x = (times * speed + .5 * times**2 * accel).tolist()
  model.velocity.x = (speed + times * accel).tolist()
  model.orientationRate.z = [0.] * len(times)
  model.action.desiredAcceleration = accel
  model.init('leadsV3', 2)
  for lead in model.leadsV3:
    lead.a = [0.] * len(ModelConstants.LEAD_T_IDXS)
  sm = Messages(carState=car.CarState.new_message(vEgo=speed, vCruise=cruise, vCluRatio=1., standstill=speed == 0.),
                controlsState=log.ControlsState.new_message(longControlState='off'),
                selfdriveState=log.SelfdriveState.new_message(enabled=True, personality=personality),
                radarState=log.RadarState.new_message(), liveParameters=log.LiveParametersData.new_message(),
                modelV2=model, carrotMan=NS(desiredSpeed=250, activeCarrot=0, xTurnInfo=-1, xDistToTurn=0))
  sm.logMonoTime = dict.fromkeys(sm, time.monotonic_ns())
  sm.seen, sm.valid, sm.alive = (dict.fromkeys(sm, True) for _ in range(3))
  sm.recv_time = dict.fromkeys(sm, time.monotonic())
  return sm


@pytest.fixture
def planner():
  pytest.importorskip('openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.c_generated_code.acados_ocp_solver_pyx')
  from openpilot.selfdrive.controls.lib.auto_speed import AutoSpeedPlanner
  cp = vehicle()
  cp.autoSpeed = True
  return AutoSpeedPlanner(cp)


def step(planner, sm, count=1):
  for _ in range(count):
    planner.update(sm, planner)
    sm['controlsState'].longControlState = 'pid'
  sent = []
  planner.publish(sm, NS(send=lambda name, msg: sent.append(msg)), planner)
  return sent[0].as_reader()


@pytest.mark.parametrize('personality,gap', [('aggressive', 1.25), ('standard', 1.45), ('relaxed', 1.45), ('moreRelaxed', 1.45)])
def test_personality_and_lead_only_mpc(planner, personality, gap):
  sm = inputs(personality=personality)
  sm['selfdriveState'].experimentalMode = True
  msg = step(planner, sm, 40)
  plan = msg.longitudinalPlan
  assert msg.valid and plan.aTarget > 0 and plan.tFollow == pytest.approx(gap)
  assert not plan.shouldStop and plan.planningTrigger == 'modelV2'
  assert not plan.smoothLeadStop and plan.cruiseCoastingTarget == 0
  assert planner.mpc.solution_status == 0
  assert np.allclose(planner.mpc.params[:, 4:], [gap, .75, 2.5, 6.])


@pytest.mark.parametrize('source', ['hda', 'hda_section', 'hda_bump', 'hda_ramp', 'hda_curve', 'school', 'hda_atc', 'route'])
def test_navigation_ceiling_atc_and_expiry(planner, source):
  sm = inputs()
  sm['carrotMan'] = NS(desiredSpeed=40, desiredSource=source, activeCarrot=2, xTurnInfo=2, xDistToTurn=60)
  plan = step(planner, sm, 40).longitudinalPlan
  assert plan.cruiseTarget == 40 and plan.longitudinalPlanSource == 'cruise' and plan.aTarget < -.5
  assert planner.atc_active and sm['carState'].vCruise == 100
  sm.recv_time['carrotMan'] -= 2
  plan = step(planner, sm, 80).longitudinalPlan
  assert not planner.atc_active and plan.cruiseTarget == 100 and plan.aTarget > 0


def test_lower_driver_limit_and_stronger_model_braking_win(planner):
  sm = inputs(cruise=60.)
  sm['carrotMan'].desiredSpeed = 80
  plan = step(planner, sm, 40).longitudinalPlan
  assert plan.cruiseTarget == 60 and plan.aTarget == pytest.approx(-.5)
  sm['modelV2'].action.desiredAcceleration = -3.8
  plan = step(planner, sm).longitudinalPlan
  assert plan.longitudinalPlanSource == 'e2e' and plan.aTarget == -3.5


def test_model_stop_hold_and_release(planner):
  sm = inputs(speed=0., accel=0.)
  sm['modelV2'].action.shouldStop = True
  assert step(planner, sm, 20).longitudinalPlan.shouldStop
  sm['modelV2'].action.shouldStop = False
  sm['modelV2'].action.desiredAcceleration = 1.
  sm['carState'].softHoldActive = 1
  assert step(planner, sm).longitudinalPlan.shouldStop
  sm['carState'].softHoldActive = 0
  plan = step(planner, sm, 20).longitudinalPlan
  assert not plan.shouldStop and plan.aTarget > 0


def test_curve_and_force_decel(planner):
  sm = inputs(accel=.1, personality='relaxed')
  sm['modelV2'].orientationRate.z = [.2] * ModelConstants.IDX_N
  plan = step(planner, sm, 30).longitudinalPlan
  assert plan.aTarget == pytest.approx(-.4)
  sm['controlsState'].forceDecel = True
  assert step(planner, sm, 50).longitudinalPlan.aTarget == pytest.approx(-1.2)


@pytest.mark.parametrize('role,source', [('leadOne', 'lead0'), ('leadTwo', 'lead1')])
def test_lead_braking_and_missing_optional_model_lead(planner, role, source):
  sm = inputs()
  sm['modelV2'].init('leadsV3', 0)
  setattr(sm['radarState'], role, {'status': True, 'dRel': 28., 'vLead': 8., 'aLeadK': -1., 'aLeadTau': 1.5, 'modelProb': .95})
  plan = step(planner, sm, 5).longitudinalPlan
  assert plan.hasLead and plan.longitudinalPlanSource == source and plan.aTarget < 0
  assert planner.mpc.solution_status == 0


@pytest.mark.parametrize('fault', ['invalid', 'nan', 'empty', 'bad_time'])
def test_bad_model_never_reuses_propulsion(planner, fault):
  sm = inputs()
  assert step(planner, sm, 30).longitudinalPlan.aTarget > 0
  if fault == 'invalid':
    sm.healthy = False
  elif fault == 'nan':
    sm['modelV2'].action.desiredAcceleration = float('nan')
  elif fault == 'empty':
    sm['modelV2'].velocity.x = []
  else:
    sm['modelV2'].position.t = [0.] * ModelConstants.IDX_N
  msg = step(planner, sm)
  assert not msg.valid and msg.longitudinalPlan.shouldStop and msg.longitudinalPlan.aTarget == 0
  assert step(planner, inputs()).valid


def test_pid_ignores_lead_trajectory_and_respects_driver_hold():
  cp = vehicle()
  cp.autoSpeed = cp.startingState = True
  ctrl = LongControl(cp)
  sm = inputs()
  cs = sm['carState']
  plan = log.LongitudinalPlan.new_message(aTarget=-.8, vTargetNow=35., cruiseCoastingTarget=10., cruiseCoastingPercent=100)

  def update(active=True):
    return ctrl.update(active, cs, plan, (-3.5, 2.), .01, sm['radarState'])[0]

  assert update() == pytest.approx(-.8)
  assert ctrl.long_control_state == LongCtrlState.pid
  cs.vEgo, cs.softHoldActive, plan.aTarget = 0., 1, 1.
  assert update() == cp.stopAccel
  cs.softHoldActive = 0
  plan.shouldStop = True
  assert update() < 0
  assert ctrl.long_control_state == LongCtrlState.stopping
  plan.shouldStop = False
  assert update() == pytest.approx(1.)
  assert update(False) == 0.


def test_failed_solve_invalidates_plan_and_recovers(planner, monkeypatch):
  sm = inputs()
  assert step(planner, sm, 15).longitudinalPlan.aTarget > 0
  with monkeypatch.context() as patch:
    patch.setattr(planner.mpc, 'run', lambda: 1)
    msg = step(planner, sm)
    assert not msg.valid and msg.longitudinalPlan.shouldStop
    assert not msg.longitudinalPlan.allowThrottle
  assert step(planner, sm).valid


def test_model_braking_replaces_positive_lead_jerk(planner):
  sm = inputs()
  step(planner, sm, 20)
  sm['modelV2'].action.desiredAcceleration = -1.
  plan = step(planner, sm).longitudinalPlan
  assert plan.longitudinalPlanSource == 'e2e'
  assert plan.jTargetNow < 0 and plan.aTarget < 0


def test_stale_plan_cannot_add_propulsion():
  cp = vehicle()
  cp.autoSpeed = True
  ctrl = LongControl(cp)
  sm = inputs()
  plan = log.LongitudinalPlan.new_message(aTarget=1., jTargetNow=.7)
  assert ctrl.update(True, sm['carState'], plan, (-3.5, 2.), .21, sm['radarState']) == (0., 0., 0.)


@pytest.mark.parametrize('speed', [5., 20., 35.])
@pytest.mark.parametrize('personality', ['aggressive', 'standard', 'relaxed', 'moreRelaxed'])
def test_simulated_set_speed_convergence(planner, speed, personality):
  # Ideal acceleration tracking, no vehicle lag or road load.
  sm = inputs(speed=speed-1., cruise=speed*3.6, personality=personality)
  sm.seen['carrotMan'] = False
  cs = sm['carState']
  for _ in range(400):
    planner.update(sm, planner)
    sm['controlsState'].longControlState = 'pid'
    assert planner.valid
    cs.vEgo += planner.dt * planner.output_a_target
    assert cs.vEgo <= speed + .01
  assert cs.vEgo == pytest.approx(speed, abs=.01)


@pytest.mark.parametrize('request_kind', ['force_decel', 'paddle_stop'])
def test_explicit_stop_request_holds_without_waiting_for_ramp(planner, request_kind):
  sm = inputs(speed=0., accel=0.)
  sm['modelV2'].action.desiredAcceleration = 1.
  step(planner, sm, 20)
  assert not planner.output_should_stop
  if request_kind == 'force_decel':
    sm['controlsState'].forceDecel = True
  else:
    sm['carState'].paddleStopActive = True
    sm['carState'].vCruise = 0.
  assert step(planner, sm).longitudinalPlan.shouldStop


def test_lead_two_ignores_second_model_lead_prediction(planner):
  sm = inputs()
  sm['radarState'].leadTwo = {'status': True, 'dRel': 40., 'vLead': 15., 'aLeadK': 0., 'aLeadTau': 1.5, 'modelProb': .95}
  sm['modelV2'].leadsV3[1].a = [-4.] * len(ModelConstants.LEAD_T_IDXS)
  planner.mpc.set_cur_state(20., 0.)
  with_prediction = planner.mpc.process_lead(sm['modelV2'].leadsV3[1], sm['radarState'].leadTwo)
  radar_only = planner.mpc.process_lead(None, sm['radarState'].leadTwo)
  assert not np.allclose(with_prediction, radar_only)
  planner.mpc.update(sm['modelV2'], sm['radarState'])
  from openpilot.selfdrive.controls.lib.auto_speed_mpc import get_stopped_equivalence_factor
  assert planner.mpc.source == 'lead1'
  assert np.allclose(planner.mpc.params[:, 2], radar_only[:, 0] + get_stopped_equivalence_factor(radar_only[:, 1]))


@pytest.mark.parametrize('hold,stale', [(True, False), (False, True)])
def test_rising_jerk_is_blocked_when_propulsion_is_withheld(hold, stale):
  cp = vehicle()
  cp.autoSpeed = True
  ctrl = LongControl(cp)
  sm = inputs()
  if hold:
    ctrl.gas_release_lead_guard = NS(update=lambda *_: True)
  plan = log.LongitudinalPlan.new_message(aTarget=-.6, jTargetNow=.8)
  _, target, jerk = ctrl.update(True, sm['carState'], plan, (-3.5, 2.), .21 if stale else .05, sm['radarState'])
  assert target == pytest.approx(-.6) and jerk == 0.


def test_brief_stop_release_keeps_hold_while_plan_brakes():
  cp = vehicle()
  cp.autoSpeed = True
  ctrl = LongControl(cp)
  cs = inputs(speed=0., accel=0.)['carState']
  plan = log.LongitudinalPlan.new_message(aTarget=-.5, shouldStop=True)

  def update():
    ctrl.update(True, cs, plan, (-3.5, 2.), .05, log.RadarState.new_message())
    return ctrl.long_control_state

  assert update() == LongCtrlState.stopping
  plan.shouldStop, plan.aTarget = False, -.39
  assert update() == LongCtrlState.stopping
  plan.aTarget = 0.
  assert update() == LongCtrlState.stopping
  plan.aTarget = .4
  assert update() == LongCtrlState.pid
