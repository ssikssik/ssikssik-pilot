import ast
import math
from functools import partial
from numbers import Number
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from opendbc.car.drive_profiles import drive_profile
from openpilot.cereal import car, log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.constants import CV
from openpilot.selfdrive.ssikssik.ssikssik_man_input import curve_speed_kph
from openpilot.selfdrive.car.voice_indicator import set_lane_change_blinkers
from openpilot.selfdrive.selfdrived.vehicle_faults import inhibit_faulted_controls
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.interfaces import CarInterfaceBase
from openpilot.selfdrive.controls.lib.model_restart import ModelRestart
from openpilot.selfdrive.controls.lib.carrot_cruise import candidate as carrot_cruise_candidate, decel_only
from openpilot.selfdrive.controls.lib.drive_helpers import CameraOffsetCorrector, ClampSteerCorrector, clip_curvature, laneless_curvature_smooth_tau, read_lat_accel_limits
from openpilot.selfdrive.controls.lib.early_route_turn import EarlyRouteTurn
from openpilot.selfdrive.controls.lib.parallax_steering import ParallaxSteering
from openpilot.selfdrive.controls.lib.hipass_guide import hipass_target
from openpilot.selfdrive.controls.lib.turn_guide import guide_target
from openpilot.selfdrive.controls.lib.longcontrol import ev4_transition_inputs_fresh
from openpilot.selfdrive.controls.lib.accel_transitions import TransitionClock
from openpilot.selfdrive.controls.lib.brake_recovery import BrakeRecovery, communication_sample
from openpilot.selfdrive.controls.lib.turn_decel import city_turn
from openpilot.selfdrive.controls.lib.latcontrol import MIN_LATERAL_CONTROL_SPEED
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate, lateral_vehicle_parameters
from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio
from openpilot.selfdrive.controls.tests.test_lateral_readiness import Messages


def control_fixture(*, clock=None):
  # Execute the complete production state_control and actual torque controller,
  # replacing only IPC/settings, the longitudinal loop and hardware construction.
  path = Path(__file__).parents[1] / 'controlsd.py'
  tree = ast.parse(path.read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controls')
  names = {'lateral_control_allowed', 'state_control'}
  nodes = [n for n in tree.body + cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
  clock = clock or NS(monotonic=lambda: 10.)
  ns = {'time': clock, 'boottime': clock.monotonic, 'boottime_ns': lambda: int(clock.monotonic() * 1e9) + getattr(clock, 'sleep_ns', 0),
        'math': math, 'np': np, 'Number': Number, 'car': car, 'log': log, 'DT_CTRL': DT_CTRL, 'CV': CV,
        'MIN_LATERAL_CONTROL_SPEED': MIN_LATERAL_CONTROL_SPEED, 'LaneChangeState': log.LaneChangeState,
        'LaneChangeDirection': log.LaneChangeDirection, 'ACTUATOR_FIELDS': tuple(car.CarControl.Actuators.schema.fields),
        'carrot_cruise_candidate': carrot_cruise_candidate, 'State': log.SelfdriveState.OpenpilotState,
        'communication_sample': communication_sample,
        'guide_target': guide_target, 'hipass_target': hipass_target,
        'ev4_transition_inputs_fresh': ev4_transition_inputs_fresh, 'drive_profile': drive_profile,
        'clip_curvature': clip_curvature, 'read_lat_accel_limits': read_lat_accel_limits,
        'decel_only': decel_only,
        'laneless_curvature_smooth_tau': laneless_curvature_smooth_tau,
        'get_ssikssik_man': lambda sm: getattr(sm, 'nav', None), 'curve_speed_kph': curve_speed_kph, 'city_turn': city_turn,
        'resolve_vehicle_model_steer_ratio': resolve_vehicle_model_steer_ratio,
        'lateral_vehicle_parameters': lateral_vehicle_parameters,
        'set_lane_change_blinkers': set_lane_change_blinkers,
        'inhibit_faulted_controls': inhibit_faulted_controls,
        'cloudlog': NS(error=lambda msg: pytest.fail(msg))}
  exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), ns)
  cp = car.CarParams.new_message(brand='hyundai', steerRatio=12.81, wheelbase=2.84, mass=1600,
                                 rotationalInertia=2700, centerToFront=1.136,
                                 tireStiffnessFront=100000, tireStiffnessRear=100000)
  torque = cp.lateralTuning.init('torque')
  torque.kp = 1.0
  torque.ki = 0.1
  torque.kf = 1.0
  torque.latAccelFactor = 2.963873863
  torque.friction = 0.07813665
  torque.useSteeringAngle = True
  cp = cp.as_reader()
  ci = NS(use_nnff=False, use_nnff_lite=False,
          torque_from_lateral_accel=lambda: partial(CarInterfaceBase.torque_from_lateral_accel_linear, None),
          get_pid_accel_limits=lambda *args: (-3.0, 2.0))
  sm = Messages()
  sm.update(longitudinalPlan=NS(), radarState=NS(), carrotMan=NS(vTurnSpeed=100), liveDelay=NS(lateralDelay=0.1))
  sm.frame = 1
  sm.logMonoTime = {'modelV2': 9_950_000_000}
  sm.recv_frame = {'longitudinalPlan': 1, 'radarState': 1}
  sm.valid['radarState'] = sm.alive['radarState'] = sm.freq_ok['radarState'] = True
  sm['carState'].gearShifter = 'drive'
  sm['carState'].latEnabled = True
  settings = {'AlwaysLateral': True, 'SteerRatioRate': 88, 'CustomSR': 0, 'LatSmoothSec': 13}
  params = NS(get=lambda k, **kw: settings.get(k), get_float=lambda k: float(settings.get(k, 0)), get_int=lambda k: int(settings.get(k, 0)),
              get_bool=lambda k: bool(settings.get(k, False)))
  control = NS(CP=cp, CI=ci, sm=sm, params=params, VM=VehicleModel(cp), LaC=LatControlTorque(cp, ci),
               lead_entry=None, transition_clock=TransitionClock(),
               LoC=NS(reset=lambda: None, update=lambda *args, **kwargs: (0.0, 0.0, 0.0), long_control_state='off',
                      smooth_lead_stop=False, brake_recovery=BrakeRecovery()),
               ssikssik_controls=NS(lat_suspend_control=lambda cs, active: active), is_vw_meb=False,
               desired_curvature=0.0, ev4_recovery=None, lateral_startup=LateralStartupGate(), model_restart=ModelRestart(), lateral_started=False,
               parallax_lat_active=False, px_steering=ParallaxSteering(),
               early_route_turn=None, narrow_curve=None, steer_limited_by_safety=False,
               clamp_steer_corrector=ClampSteerCorrector(params),
               camera_offset_corrector=CameraOffsetCorrector(params))
  return control, lambda: ns['state_control'](control)


@pytest.mark.parametrize("offset", [-0.4, 0.4])
def test_retired_centering_settings_cannot_change_model_curvature(monkeypatch, offset):
  from openpilot.selfdrive.controls.lib import drive_helpers
  from openpilot.selfdrive.controls.tests.test_lane_clamp import model

  clock = NS(now=10.)
  clock.monotonic = lambda: clock.now
  monkeypatch.setattr(drive_helpers, "time", clock)
  control, step = control_fixture(clock=clock)
  control.sm['modelV2'] = model(offset)
  control.sm['carState'].vEgo = 10.
  old = {"LaneCenterEnable": True, "LaneCenterThreshold": 5, "LaneCenterMinSpeed": 0,
         "LaneCenterGain": 20, "LaneAvoidanceMode": 2}
  get = control.params.get
  control.params.get = lambda key, **kw: old[key] if key in old else get(key, **kw)
  for _ in range(150):
    clock.now += .01
    control.sm['modelV2'].timestampEof = round(clock.now * 1e9)
    cc, _ = step()
    assert control.desired_curvature_target == control.sm["modelV2"].action.desiredCurvature
  assert cc.latActive


@pytest.mark.parametrize('fault', ['pandaCanFault', 'stockSccFault', 'stockSccLeadFrozen', 'stockSccLeadUnavailable', 'stockFcaFault'])
def test_confirmed_vehicle_fault_blocks_always_lateral_in_full_control_loop(fault):
  control, step = control_fixture()
  control.sm['selfdriveState'].enabled = control.sm['selfdriveState'].active = True
  step()
  control.sm['onroadEvents'] = [log.OnroadEvent.new_message(name=fault)]
  cc, _ = step()
  assert not cc.enabled and not cc.latActive and not cc.longActive
  assert cc.actuators.torque == 0


@pytest.mark.parametrize('gear', ['unknown', 'park', 'neutral', 'reverse', 'sport'])
def test_ev4_first_non_drive_cycle_preempts_stale_enabled_state_and_always_lateral(gear):
  control, step = control_fixture()
  cp = control.CP.as_builder()
  cp.carFingerprint = 'KIA_EV4'
  cp.openpilotLongitudinalControl = True
  control.CP = cp.as_reader()
  control.sm['selfdriveState'].enabled = control.sm['selfdriveState'].active = True
  control.sm['carState'].gearShifter = gear
  cc, _ = step()
  assert not cc.enabled and not cc.latActive and not cc.longActive


def test_turn_uses_publication_time_and_drops_pre_suspend_history():
  clock = NS(now=10., sleep_ns=36_000_000_000_000)
  clock.monotonic = lambda: clock.now
  control, step = control_fixture(clock=clock)
  cp = control.CP.as_builder()
  cp.carFingerprint, cp.openpilotLongitudinalControl = 'KIA_EV4', True
  control.CP, control.force_decel = cp.as_reader(), lambda: False
  sm = control.sm
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = True
  sm['longitudinalPlan'] = log.LongitudinalPlan.new_message()
  sm.valid['longitudinalPlan'] = sm.alive['longitudinalPlan'] = sm.freq_ok['longitudinalPlan'] = True
  cs = sm['carState']
  cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnSource = 0x45, -1, 1
  cs.vehicleNaviTurnNoticeDistance, cs.vehicleNaviTurnNoticeSpeedValid, cs.vehicleNaviAvailable = 20., True, True
  sm.nav = NS(desiredSource='hda_atc', desiredSpeed=25, externalRouteActive=False, vehicleNaviAtcBlocked=False,
              vehicleNaviAtcActive=False, xTurnInfo=-1, xDistToTurn=0)
  calls = []

  def observe(*args, **kwargs):
    calls.append((kwargs['plan_valid'], kwargs['turn_cue']))
    return 0., 0., 0.

  control.LoC.update = observe

  def sample(fresh):
    ns = int(clock.now * 1e9)
    if fresh:
      sm.logMonoTime.update(carState=ns - 4_000_000, carrotMan=ns - 40_000_000, modelV2=ns - 44_000_000,
                            longitudinalPlan=ns - 20_000_000, radarState=ns - 12_000_000)
      sm['longitudinalPlan'].modelMonoTime = ns - 44_000_000
      sm['longitudinalPlan'].deprecated.radarStateMonoTime = ns - 62_000_000
    assert step()[0].longActive
    return calls[-1]

  assert sample(True) == (True, (0x45, 20., 10_000_000_000))
  clock.sleep_ns += 2_000_000_000
  clock.now = 10.01
  assert sample(False) == (False, None)
  clock.now = 10.2
  assert sample(True) == (False, None)
  clock.now = 10.52
  assert sample(False) == (False, None)
  clock.now = 10.53
  assert sample(True) == (True, (0x45, 20., 10_530_000_000))


@pytest.mark.parametrize('enabled', [False, True])
def test_full_control_loop_waits_only_for_first_readiness(enabled):
  control, step = control_fixture()
  sm = control.sm
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = enabled
  live = sm['liveParameters']
  sm['liveParameters'] = log.LiveParametersData.new_message()
  sm.seen['liveParameters'] = sm.seen['modelV2'] = False
  for _ in range(1500):  # longer than either initialization timeout
    cc, state = step()
    assert not cc.latActive and cc.actuators.torque == 0
    assert control.VM.sR == pytest.approx(12.81 * 0.88, rel=1e-6)
    assert abs(control.curvature) < 0.01
  sm['liveParameters'] = live
  sm.seen['liveParameters'] = sm.seen['modelV2'] = True
  control.desired_curvature = -0.15  # previous geometry/activation must not leak through
  cc, state = step()
  assert cc.latActive
  assert math.isfinite(cc.actuators.torque)
  assert abs(cc.actuators.curvature - control.curvature) < 0.001
  control.LaC.pid.i = 0.8
  sm.alive['modelV2'] = False
  cc, state = step()
  assert cc.latActive and control.LaC.pid.i > 0.7
  # Neither disengagement nor later invalidity rearms startup or nominal fallback.
  sm['carState'].latEnabled = False
  sm.valid['liveParameters'] = False
  live.steerRatio = 15.5
  cc, _ = step()
  assert not cc.latActive
  assert control.VM.sR == pytest.approx(15.5 * 0.88, rel=1e-6)
  assert control.LaC.pid.i > 0.7
  sm['carState'].latEnabled = True
  control.desired_curvature = 0.01
  cc, _ = step()
  assert cc.latActive and control.lateral_startup.ready
  assert cc.actuators.curvature > 0.005  # no new measured-curvature reset on reengagement


def test_normal_torque_reset_preserves_existing_integral_and_nn_history():
  control, _ = control_fixture()
  from collections import deque
  lac = control.LaC
  lac.use_nnff = True
  for name in ('lateral_accel_desired_deque', 'roll_deque', 'error_deque'):
    setattr(lac, name, deque([100.0] * 30, maxlen=30))
  lac.pid.i = 0.8
  lac.reset()
  assert lac.pid.i == 0.8
  assert len(lac.roll_deque) == len(lac.error_deque) == len(lac.lateral_accel_desired_deque) == 30


@pytest.mark.parametrize('meb', [False, True])
@pytest.mark.parametrize('active,lane,points', [(False, True, True), (True, False, True), (True, True, False), (True, True, True)])
def test_legacy_lane_plan_does_not_select_lane_steering(active, lane, points, meb):
  control, step = control_fixture()
  control.lateral_startup.ready = True
  control.is_vw_meb = meb
  control.calibrated_pose = None
  control.meb_curvature_pid = NS(reset=lambda: None, update=lambda *a, **kw: 0.)
  reads = []
  original = control.params.get_float
  control.params.get_float = lambda key: (reads.append(key), original(key))[1]
  control.sm['carState'].latEnabled = active
  plan = control.sm['lateralPlan']
  plan.useLaneLines = lane
  if points:
    plan.psis = [0.] * 17
    plan.curvatures = [0.001] * 17
    plan.distances = list(range(17))
  for _ in range(2):
    reads.clear()
    step()
    for key in ('LatSmoothSec', 'SteerActuatorDelay'):
      assert key not in reads
    assert 'SteerRatioRate' in reads and 'CustomSR' in reads


def test_laneless_low_speed_smooth_tau_damps_straight_wobble_only():
  assert laneless_curvature_smooth_tau(30.0 / 3.6, 0.001, 0.001) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(25.0, 0.001, 0.001) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(3.0, 0.002, 0.001) == pytest.approx(0.26)
  mid_tau = laneless_curvature_smooth_tau(20.0 / 3.6, 0.002, 0.002)
  assert 0.15 < mid_tau < 0.22
  assert laneless_curvature_smooth_tau(3.0, 0.020, 0.005) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(3.0, 0.002, -0.020) == pytest.approx(0.10)


@pytest.mark.parametrize('release', ['route_point', 'right_desire', 'driver', 'stale_nav', 'closing_lead', 'curving_lane'])
def test_ev4_early_opening_and_normal_right_turn_in_control_loop(release):
  control, step = control_fixture()
  control.early_route_turn = EarlyRouteTurn()
  sm = control.sm
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = True
  cs = sm['carState']
  cs.vEgo, cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDistance, cs.vehicleNaviTurnDisplayType = 9., 2, 54., 0x43
  sm['carrotMan'] = NS(vehicleNaviAtcActive=True, xTurnInfo=2, xDistToTurn=54, atcType='atc right', vTurnSpeed=100)
  sm['radarState'] = log.RadarState.new_message()
  lead = sm['radarState'].leadOne
  lead.status, lead.dRel, lead.vLead, lead.vRel = True, 14., 9., 0.
  m = sm['modelV2']
  m.action.desiredCurvature = 0.025
  m.laneLines = [dict(x=[0., 10., 20., 30.], y=[y] * 4) for y in (-5., -1.8, 1.8, 5.)]
  m.laneLineProbs = [0., 0.94, 0.51, 0.]
  m.position.x = list(range(17))
  m.position.y = [0.] * 16 + [3.]
  m.position.t = [2.5 * i / 16 for i in range(17)]
  sm.recv_time = dict.fromkeys(sm, 9.95)
  sm.logMonoTime = {'modelV2': 9_950_000_000}
  sm.valid.update(radarState=True, carrotMan=True)
  for _ in range(100):
    cc, _ = step()
  assert cc.latActive and cc.actuators.curvature == pytest.approx(0.0025, abs=1e-5)

  if release == 'route_point':
    sm['carrotMan'].xDistToTurn = 18
  elif release == 'right_desire':
    m.meta.desire = 'turnRight'
  elif release == 'driver':
    cs.turnSignalDriverValid, cs.turnSignalDriverDirection = True, 2
  elif release == 'stale_nav':
    sm.recv_time['carrotMan'] = 9.
  elif release == 'closing_lead':
    lead.vRel = -6.
  else:
    for i in (1, 2):
      y = m.laneLines[i].y[0]
      m.laneLines[i].y = [y, y+0.5, y+2., y+4.5]
  sm.logMonoTime['modelV2'] += 50_000_000
  for _ in range(120):
    cc, _ = step()
  assert cc.actuators.curvature == pytest.approx(0.025, abs=1e-5)


@pytest.mark.parametrize('mode,applies', [('adasis_stock', True), ('external_noo', True), ('inactive', False), ('ccnc_wrong_display', False)])
def test_early_route_turn_supports_adasis_and_external_noo_without_relaxing_ccnc(mode, applies):
  ert = EarlyRouteTurn()
  cs = NS(canValid=True, vEgo=9., leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringTorque=0.,
          turnSignalDriverValid=True, turnSignalDriverDirection=0, naviMotorway=False,
          vehicleNaviControlledAccessRoad=False, vehicleNaviMainline=False, vehicleNaviTurnDistanceUnconfirmed=False,
          vehicleNaviTurnInfo=2, vehicleNaviTurnDistance=54., vehicleNaviTurnDisplayType=0, vehicleNaviTurnSource=2)
  nav = NS(vehicleNaviAtcActive=True, xTurnInfo=2, xDistToTurn=54., atcType='atc right')
  if mode in ('external_noo', 'inactive'):
    nav.externalRouteActive = mode == 'external_noo'
    nav.vehicleNaviAtcActive = False
    cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDistance, cs.vehicleNaviTurnSource = 0, 0., 0
  elif mode == 'ccnc_wrong_display':
    cs.vehicleNaviTurnSource, cs.vehicleNaviTurnDisplayType = 1, 0x42
  lead = NS(status=True, dRel=14., vLead=9., vRel=0., yRel=0.)
  radar = NS(leadOne=lead, radarErrors=NS(radarFault=False))
  model = NS(
    action=NS(desiredCurvature=0.025),
    laneLines=[NS(x=[0., 10., 20., 30.], y=[y] * 4) for y in (-5., -1.8, 1.8, 5.)],
    laneLineProbs=[0., 0.94, 0.51, 0.],
    position=NS(x=list(range(17)), y=[0.] * 16 + [3.], t=[2.5 * i / 16 for i in range(17)]),
    meta=NS(desire=log.Desire.none, laneChangeState=log.LaneChangeState.off),
  )
  out = ert.update(cs, nav, model, radar, active=True, stamp=10.0)
  assert out == pytest.approx(0.0025 if applies else 0.025, abs=1e-5)


def test_nnff_desired_lat_jerk_time_uses_live_delay_when_param_is_zero():
  control, step = control_fixture()
  control.CP = control.CP.as_builder()
  control.CP.steerActuatorDelay = 0.10
  control.CP = control.CP.as_reader()
  lac_params = {'SteerActuatorDelay': 0.0}
  lac_p = NS(get_float=lambda k: float(lac_params.get(k, 0.0)), get_int=lambda k: int(lac_params.get(k, 0)))
  ci = NS(use_nnff=False, use_nnff_lite=True,
          torque_from_lateral_accel=lambda: partial(CarInterfaceBase.torque_from_lateral_accel_linear, None))
  lac = LatControlTorque(control.CP, ci)
  lac.params = lac_p
  lac.steer_actuator_delay_param = 0.0
  lac._update_desired_lat_jerk_time()
  assert lac.desired_lat_jerk_time == pytest.approx(0.40)

  control.LaC = lac
  control.sm['liveDelay'].status = log.LiveDelayData.Status.estimated
  control.sm['liveDelay'].lateralDelay = 0.225
  control.sm.valid['liveDelay'] = control.sm.alive['liveDelay'] = control.sm.freq_ok['liveDelay'] = True
  step()
  assert lac.desired_lat_jerk_time == pytest.approx(0.525)

  for status in (log.LiveDelayData.Status.invalid, log.LiveDelayData.Status.unestimated):
    control.sm['liveDelay'].status = status
    control.sm['liveDelay'].lateralDelay = 0.1
    step()
    assert lac.desired_lat_jerk_time == pytest.approx(0.525)
  control.sm['liveDelay'].status = log.LiveDelayData.Status.estimated
  control.sm.alive['liveDelay'] = False
  step()
  assert lac.desired_lat_jerk_time == pytest.approx(0.525)
  control.sm.alive['liveDelay'] = True
  control.sm['liveDelay'].lateralDelay = 0.225

  # 0 이하 또는 비정상 liveDelay 값은 기존 유효 지연을 덮어쓰지 않아야 함
  lac.update_live_delay(0.0)
  assert lac.desired_lat_jerk_time == pytest.approx(0.525)
  lac.update_live_delay(float('nan'))
  assert lac.desired_lat_jerk_time == pytest.approx(0.525)

  # 양수 수동 SteerActuatorDelay는 10프레임 내 liveDelay를 덮어쓰고, 0 복귀 시 liveDelay를 다시 사용함
  lac_params['SteerActuatorDelay'] = 18.0
  lac.frame = 9
  step()
  assert lac.desired_lat_jerk_time == pytest.approx(0.48)

  lac_params['SteerActuatorDelay'] = 0.0
  lac.frame = 19
  step()
  assert lac.desired_lat_jerk_time == pytest.approx(0.525)


def test_gv80_nnff_v4_loads_full_input_and_is_monotonic():
  from opendbc.car.hyundai.values import CAR
  from opendbc.car.interfaces import get_nn_model

  model = get_nn_model(CAR.GENESIS_GV80, '')
  assert (model.input_size, model.output_size) == (18, 1)
  for speed in (5., 15., 25.):
    for roll in (0., float(model.input_mean[0, 3])):
      values = [model.evaluate([speed, accel, 0., roll] + [accel] * 7 + [roll] * 7)
                for accel in np.linspace(-1., 1., 21)]
      assert np.isfinite(values).all()
      assert (np.diff(values) > 0.).all()
      assert values[0] < 0 < values[-1]


@pytest.mark.parametrize("speed", [5., 15., 25., 35.])
def test_gv80_nnff_neutral_and_small_commands(speed):
  from opendbc.car.hyundai.values import CAR
  from opendbc.car.interfaces import get_nn_model
  from openpilot.selfdrive.modeld.constants import ModelConstants

  control, _ = control_fixture()
  cp = control.CP.as_builder()
  cp.carFingerprint = CAR.GENESIS_GV80
  ci = control.CI
  ci.use_nnff = True
  ci.lat_torque_nn_model = get_nn_model(CAR.GENESIS_GV80, '')
  ci.get_ff_nn = ci.lat_torque_nn_model.evaluate
  cs = car.CarState.new_message(vEgo=speed)
  cc = car.CarControl.new_message()
  params = log.LiveParametersData.new_message()
  zeros = np.zeros(len(ModelConstants.T_IDXS))

  def run(accel):
    # Start each direction with the same empty history and zero integral.
    lac = LatControlTorque(cp.as_reader(), ci)
    plan = NS(orientation=NS(x=zeros, y=zeros), acceleration=NS(y=zeros + accel))
    torque, _, state = lac.update(True, cs, control.VM, params, False, accel / speed**2, cc, False, plan)
    assert state.active and math.isfinite(torque) and abs(torque) <= 1
    assert lac.update(False, cs, control.VM, params, False, 0., cc, False, plan)[0] == 0.
    return torque

  assert run(0.) == pytest.approx(0., abs=1e-6)
  assert run(-0.02) > 0 > run(0.02)
  assert run(-1.5) > 0 > run(1.5)


def test_ev4_records_the_current_slew_clock_only(monkeypatch):
  control, step = control_fixture()
  control.CP = control.CP.as_builder()
  control.CP.carFingerprint = "KIA_EV4"
  control.sm.valid["carrotMan"] = True
  control.sm.recv_time = dict.fromkeys(control.sm, 10.)
  control.narrow_curve = NS(update=lambda *args: 0., smoothing_weight=lambda *args: 0., reset=lambda: None)
  monkeypatch.setattr("openpilot.selfdrive.controls.lib.drive_helpers.time", NS(monotonic=lambda: 10.001))
  assert step()[0].latActive
  assert control.path_evaluation_ns == 10_000_000_000
  assert control.path_clamp_ns == 10_001_000_000
  control.sm["carState"].steerFaultTemporary = True
  assert not step()[0].latActive
  assert control.path_clamp_ns == 0


def test_ev4_gt_recovery_only_inhibits_lateral_and_cannot_enable_it():
  from openpilot.selfdrive.controls.lib.ev4_recovery import Ev4Recovery
  control, step = control_fixture()
  control.ev4_recovery = Ev4Recovery()
  sm = control.sm
  sm['selfdriveState'].active = sm['selfdriveState'].enabled = True
  cs = sm['carState']
  cs.vEgo = 5.
  sm.logMonoTime = {"carState": 1_000_000_000, "modelV2": 9_950_000_000}
  cc, _ = step()
  assert cc.latActive
  cs.steerFaultTemporary = True
  assert not step()[0].latActive
  cs.steerFaultTemporary = False
  for _ in range(20):
    sm.logMonoTime['carState'] += 10_000_000
    held, _ = step()
    assert not held.latActive and held.longActive == cc.longActive
  cs.latEnabled = False
  sm.logMonoTime['carState'] += 10_000_000
  assert not step()[0].latActive
  cs.latEnabled = True
  assert step()[0].latActive


def test_always_lateral_waits_for_a_model_restarted_in_park():
  clock = NS(now=10.)
  clock.monotonic = lambda: clock.now
  control, step = control_fixture(clock=clock)
  sm = control.sm

  def run(seconds, *, model=True):
    for _ in range(round(seconds / DT_CTRL)):
      clock.now += DT_CTRL
      if model:
        sm.logMonoTime['modelV2'] = int((clock.now - .05) * 1e9)
      cc, _ = step()
    return cc.latActive

  assert run(1.)
  # A model failure while driving is handled elsewhere.
  assert run(2., model=False) and run(.1)
  sm['carState'].gearShifter = 'park'
  assert not run(1.)
  # Shifted to D right after modeld stopped.
  sm['carState'].gearShifter = 'drive'
  run(.25, model=False)
  assert not run(2., model=False)
  sm['carState'].gearShifter = 'drive'
  assert not run(.5, model=False)
  assert not run(4.9)
  assert run(.2)
