import ast
from functools import partial
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car, log
from openpilot.common.pid import PIDController
from opendbc.car import structs
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.interfaces import CarInterfaceBase, LatControlInputs
from opendbc.car.vehicle_model import VehicleModel


class FakeParams:
  def __init__(self, initial=None):
    self.store = dict(initial or {})

  def get(self, key, **kwargs):
    return self.store.get(key)

  def get_int(self, key):
    return int(self.store.get(key, 0))

  def get_float(self, key):
    return float(self.store.get(key, 0.0))

  def get_bool(self, key):
    return bool(self.store.get(key, False))

  def remove(self, key):
    self.store.pop(key, None)


def make_torque_cp(*, fingerprint="GENESIS_GV80", brand="hyundai", flags=int(HyundaiFlags.CANFD),
                   lat_accel_factor=2.5, friction=0.09):
  cp = car.CarParams.new_message(
    carFingerprint=fingerprint,
    brand=brand,
    flags=flags,
    steerRatio=14.5,
    wheelbase=2.955,
    mass=2250.0,
    rotationalInertia=3800.0,
    centerToFront=1.182,
    tireStiffnessFront=180000.0,
    tireStiffnessRear=200000.0,
    steerActuatorDelay=0.1,
    steerLimitTimer=0.4,
  )
  torque = cp.lateralTuning.init("torque")
  torque.useSteeringAngle = True
  torque.kp = 1.0
  torque.ki = 0.1
  torque.kf = 1.0
  torque.latAccelFactor = lat_accel_factor
  torque.latAccelOffset = 0.0
  torque.friction = friction
  torque.steeringAngleDeadzoneDeg = 0.0
  return cp.as_reader()


def make_ci():
  return NS(
    use_nnff=False,
    use_nnff_lite=False,
    torque_from_lateral_accel=lambda: partial(CarInterfaceBase.torque_from_lateral_accel_linear, None),
  )


def test_linear_torque_feedforward_subtracts_lat_accel_offset_only_when_gravity_adjusted():
  tune = structs.CarParams.LateralTorqueTuning(
    latAccelFactor=3.45,
    latAccelOffset=-0.123,
    friction=0.085,
    steeringAngleDeadzoneDeg=0.0,
  )
  inputs = LatControlInputs(lateral_acceleration=-0.123, roll_compensation=0.123, vego=18.0, aego=0.0)

  # 중력 보정 피드포워드(gravity_adjusted=True)에서는 거치대/노면 롤 오프셋이 정확히 상쇄되어 0 토크가 되어야 한다.
  ff = CarInterfaceBase.torque_from_lateral_accel_linear(
    None, inputs, tune, lateral_accel_error=0.0, lateral_accel_deadzone=0.0,
    friction_compensation=True, gravity_adjusted=True,
  )
  assert ff == pytest.approx(0.0, abs=1e-9)

  # NNFF 마찰 오버라이드 등 gravity_adjusted=False 호출에서는 오프셋이 섞이지 않고 순수 마찰항만 반환해야 한다.
  zero_inputs = LatControlInputs(lateral_acceleration=0.0, roll_compensation=0.0, vego=18.0, aego=0.0)
  pure_friction = CarInterfaceBase.torque_from_lateral_accel_linear(
    None, zero_inputs, tune, lateral_accel_error=0.3, lateral_accel_deadzone=0.0,
    friction_compensation=True, gravity_adjusted=False,
  )
  assert pure_friction == pytest.approx(0.085, abs=1e-9)


def test_custom_torque_mode_preserves_live_lat_accel_offset(monkeypatch):
  import openpilot.selfdrive.controls.lib.latcontrol_torque as lct

  fake_params = FakeParams({
    "LateralTorqueCustom": 1,
    "LateralTorqueAccelFactor": 3450,
    "LateralTorqueFriction": 85,
    "LateralTorqueKpV": 105,
    "LateralTorqueKiV": 12,
    "LateralTorqueKf": 100,
    "LateralTorqueKd": 0,
  })
  monkeypatch.setattr(lct, "Params", lambda: fake_params)

  cp = make_torque_cp()
  vm = VehicleModel(cp)
  lac = lct.LatControlTorque(cp, make_ci())

  # 수동 토크 모드에서도 torqued가 학습한 latAccelOffset은 반영·유지되어야 한다.
  lac.update_live_torque_params(2.8, -0.15, 0.11)
  assert lac.torque_params.latAccelOffset == pytest.approx(-0.15)

  cs = car.CarState.new_message(vEgo=18.0, steeringAngleDeg=0.0, steeringPressed=False)
  lp = log.LiveParametersData.new_message(roll=0.015, angleOffsetDeg=0.0)
  cc = car.CarControl.new_message()
  for _ in range(15):
    lac.update(True, cs, vm, lp, False, 0.0, cc, False)

  assert lac.torque_params.latAccelFactor == pytest.approx(3.45)
  assert lac.torque_params.friction == pytest.approx(0.085)
  assert lac.torque_params.latAccelOffset == pytest.approx(-0.15)


def test_low_speed_friction_input_uses_low_speed_factor_setpoint_error(monkeypatch):
  import openpilot.selfdrive.controls.lib.latcontrol_torque as lct

  monkeypatch.setattr(lct, "Params", lambda: FakeParams({"LateralTorqueCustom": 0}))
  cp = make_torque_cp(lat_accel_factor=3.45, friction=0.10)
  vm = VehicleModel(cp)
  lac = lct.LatControlTorque(cp, make_ci())

  # 시속 ~20km(5.5 m/s)에서 약 3도의 조향 추종 오차가 생겼을 때 정지마찰 보상이 즉시 100% 작동해야 한다.
  cs = car.CarState.new_message(vEgo=5.5, steeringAngleDeg=0.0, steeringPressed=False)
  lp = log.LiveParametersData.new_message(roll=0.0, angleOffsetDeg=0.0)
  cc = car.CarControl.new_message()
  desired_curv = 0.0018  # 약 4.5도 상당 곡률 (순수 v^2*dk = 0.054 m/s^2 << 0.3 이지만 low_speed_factor 포함 시 > 0.3)
  _, _, pid_log = lac.update(True, cs, vm, lp, False, desired_curv, cc, False)

  expected_linear_only = (desired_curv * 5.5 ** 2) / 3.45
  assert pid_log.f == pytest.approx(expected_linear_only + 0.10, rel=1e-5)


def test_low_speed_integrator_unwinds_opposing_stale_torque_without_new_windup(monkeypatch):
  import openpilot.selfdrive.controls.lib.latcontrol_torque as lct

  monkeypatch.setattr(lct, "Params", lambda: FakeParams({"LateralTorqueCustom": 0}))
  cp = make_torque_cp()
  vm = VehicleModel(cp)
  lac = lct.LatControlTorque(cp, make_ci())

  cs = car.CarState.new_message(vEgo=3.5, steeringAngleDeg=0.0, steeringPressed=False)
  lp = log.LiveParametersData.new_message(roll=0.0, angleOffsetDeg=0.0)
  cc = car.CarControl.new_message()

  # 1) 저속(<5 m/s)에서 적분항이 0일 때 새로 와인드업되지 않아야 한다.
  for _ in range(50):
    lac.update(True, cs, vm, lp, False, 0.01, cc, False)
  assert lac.pid.i == 0.0

  # 2) 이전에 쌓인 양(+)의 잔류 적분항이 있을 때 같은 방향(+) 오차에서는 더 커지지 않아야 한다.
  lac.pid.i = 0.08
  lac.update(True, cs, vm, lp, False, 0.01, cc, False)
  assert lac.pid.i == pytest.approx(0.08)

  # 3) 반대 방향(-) 오차로 잔류 적분항이 조향을 방해할 때는 0까지 부드럽게 줄어들고, 0을 넘어 음수로 쌓이지 않아야 한다.
  for _ in range(400):
    lac.update(True, cs, vm, lp, False, -0.02, cc, False)
    assert lac.pid.i >= 0.0
  assert lac.pid.i == 0.0


def test_driver_override_unwinds_integrator_cleanly_to_zero():
  pid = PIDController(1.0, 0.1, k_f=1.0, pos_limit=1.0, neg_limit=-1.0, rate=100)
  pid.i = 0.010
  for _ in range(10):
    pid.update(0.2, speed=10.0, override=True, feedforward=0.0, freeze_integrator=True)
  assert pid.i == 0.0


def test_publish_compares_car_output_against_previous_published_torque():
  from openpilot.selfdrive.controls.tests.test_controlsd_publish import publish_fixture_with_cc

  control, cc, _, publish = publish_fixture_with_cc(enabled=True, long_active=True, lat_active=True)

  # 1주기: 0.20 명령 발행
  cc.actuators.torque = 0.20
  control.sm["carOutput"].actuatorsOutput.torque = 0.20
  publish()
  assert control.steer_limited_by_safety is False
  assert control.last_published_torque == pytest.approx(0.20)

  # 2주기: carOutput은 직전 0.20 명령의 정상 출력(0.20)이고 이번 주기 새 명령만 0.217로 증가 -> 오판하지 않아야 함
  cc.actuators.torque = 0.217
  control.sm["carOutput"].actuatorsOutput.torque = 0.20
  publish()
  assert control.steer_limited_by_safety is False
  assert control.last_published_torque == pytest.approx(0.217)

  # 3주기: 실제로 직전 0.217 명령이 안전 제한에 걸려 0.18만 출력된 경우 -> 정확히 감지해야 함
  cc.actuators.torque = 0.230
  control.sm["carOutput"].actuatorsOutput.torque = 0.18
  publish()
  assert control.steer_limited_by_safety is True


def test_custom_steer_max_scales_torqued_bounds_and_rejects_mismatched_cache(monkeypatch):
  import openpilot.selfdrive.locationd.torqued as tqd

  cp = make_torque_cp(fingerprint=CAR.GENESIS_GV80, flags=int(HyundaiFlags.CANFD), lat_accel_factor=2.5, friction=0.09)

  # 순정 STEER_MAX=270 대비 CustomSteerMax=409 설정 시 배율 = 409/270
  stale_evt = log.Event.new_message()
  ltp = stale_evt.init("liveTorqueParameters")
  ltp.version = tqd.VERSION
  ltp.liveValid = True
  ltp.latAccelFactorFiltered = 2.40  # 순정 270 시절 캐시 (409 기준 하한 2.65 미만 -> 거부되어야 함)
  ltp.latAccelOffsetFiltered = -0.10
  ltp.frictionCoefficientFiltered = 0.085
  ltp.decay = 100

  fake_params = FakeParams({
    "CustomSteerMax": 409,
    "CarParamsPrevRoute": cp.as_builder().to_bytes(),
    "LiveTorqueParameters": stale_evt.to_bytes(),
  })
  monkeypatch.setattr(tqd, "Params", lambda: fake_params)

  est = tqd.TorqueEstimator(cp)
  expected_scale = 409.0 / 270.0
  assert est.steer_max_scale == pytest.approx(expected_scale)
  assert est.offline_latAccelFactor == pytest.approx(2.5 * expected_scale)
  assert est.min_lataccel_factor < 3.45 < est.max_lataccel_factor
  # 순정 270 시절 캐시는 거부되고 삭제되어야 한다.
  assert "LiveTorqueParameters" not in fake_params.store


def test_modeld_eliminates_laneless_double_smoothing_and_includes_control_filter_delay():
  from openpilot.selfdrive.controls.lib.drive_helpers import LANELESS_CURVATURE_SMOOTH_TAU, laneless_curvature_smooth_tau

  modeld_path = Path(__file__).parents[2] / "modeld" / "modeld.py"
  source = modeld_path.read_text(encoding="utf-8")
  tree = ast.parse(source)
  fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "get_lat_smooth_seconds_dynamic")
  ns = {"np": np, "Plan": NS(POSITION=0)}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), str(modeld_path), "exec"), ns)

  # LatSmoothSec=10(0.10초) 사용자의 경우 controlsd 기본 0.10초와 중복되지 않도록 modeld 스무딩은 0.0초가 되어야 한다.
  lat_smooth_seconds = 0.10
  base_non_meb = max(0.0, lat_smooth_seconds - LANELESS_CURVATURE_SMOOTH_TAU)
  dyn_smooth, _, _ = ns["get_lat_smooth_seconds_dynamic"]({}, base_non_meb)
  assert dyn_smooth == 0.0

  # 저속(20 km/h) 직진 구간에서는 controlsd의 laneless_curvature_smooth_tau(~0.184초)가 action_t 지연에 포함되어야 한다.
  ctrl_delay = laneless_curvature_smooth_tau(20.0 / 3.6, 0.001, 0.001)
  assert 0.15 < ctrl_delay < 0.22
  assert "ctrl_smooth_delay" in source
