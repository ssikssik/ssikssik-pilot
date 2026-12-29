import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car
from openpilot.common.cached_params import CachedParams
from opendbc.car.drive_profiles import drive_profile
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from openpilot.selfdrive.controls.lib.model_restart import ModelRestart
from opendbc.safety import ALTERNATIVE_EXPERIENCE


def run_lateral_gate(*, brand="tesla", supported=True, speed=0.0, stopped=True, min_speed=0.0,
                     active=True, always_lateral=False, lat_enabled=True, temporary_fault=False,
                     permanent_fault=False, gear="drive", params=None, ev4_param=None, alternative=1, lat_active_last=False, **car_state):
  # Execute the production state_control path through its lateral gating call,
  # without starting hardware, IPC, model inference, or actuator controllers.
  path = Path(__file__).parents[1] / "controlsd.py"
  tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
  tree.body = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef))]
  namespace = {
    "math": math, "car": car, "MIN_LATERAL_CONTROL_SPEED": 0.3,
    "drive_profile": drive_profile,
    "HyundaiSafetyFlags": HyundaiSafetyFlags, "ALTERNATIVE_EXPERIENCE": ALTERNATIVE_EXPERIENCE,
    "resolve_vehicle_model_steer_ratio": lambda *_args: 15.0,
    "lateral_vehicle_parameters": lambda sm, _cp: sm["liveParameters"],
    "time": SimpleNamespace(monotonic=lambda: 10.0),
  }
  exec(compile(tree, str(path), "exec"), namespace)
  controls = namespace["Controls"].__new__(namespace["Controls"])
  controls.CP = SimpleNamespace(brand=brand, steerAtStandstill=supported, minSteerSpeed=min_speed,
                               carFingerprint="KIA_EV4" if ev4_param is not None else "MOCK",
                               lateralTuning=SimpleNamespace(which=lambda: "angle"))
  if ev4_param is not None:
    cp = car.CarParams.new_message(carFingerprint="KIA_EV4", alternativeExperience=alternative,
                                   safetyConfigs=[dict(safetyModel="hyundaiCanfd", safetyParam=ev4_param)])
    controls.ev4_always_lateral = namespace["ev4_always_lateral_config"](cp.as_reader())
  controls.params = params or SimpleNamespace(get_float=lambda _key: 0.0, get_bool=lambda _key: always_lateral)
  controls.lat_active_last = lat_active_last
  controls.is_vw_meb = False
  controls.lateral_startup = SimpleNamespace(ready=True, update=lambda *_args: True)
  controls.model_restart = ModelRestart()
  controls.VM = SimpleNamespace(update_geometry=lambda *_args: None, update_params=lambda *_args: None,
                                calc_curvature=lambda *_args: 0.0)
  state = car.CarState.new_message(vEgo=speed, standstill=stopped, gearShifter=gear, latEnabled=lat_enabled,
                                   steerFaultTemporary=temporary_fault, steerFaultPermanent=permanent_fault, **car_state)
  class Messages(dict):
    logMonoTime = {"modelV2": 9_950_000_000}

    def all_checks(self, _services):
      return True

  controls.sm = Messages({
    "carState": state,
    "liveParameters": SimpleNamespace(stiffnessFactor=1.0, steerRatio=15.0, angleOffsetDeg=0.0, roll=0.0),
    "longitudinalPlan": SimpleNamespace(), "modelV2": SimpleNamespace(),
    "selfdriveState": SimpleNamespace(enabled=active, active=active),
  })

  class ReachedLateralGate(Exception):
    pass

  result = []

  def capture(_state, lat_active):
    result.append(lat_active)
    raise ReachedLateralGate

  controls.ssikssik_controls = SimpleNamespace(lat_suspend_control=capture)
  with pytest.raises(ReachedLateralGate):
    controls.state_control()
  return result[0]


@pytest.mark.parametrize("active,always_lateral", [(True, False), (False, True)])
def test_tesla_can_steer_at_true_standstill(active, always_lateral):
  assert run_lateral_gate(active=active, always_lateral=always_lateral)


@pytest.mark.parametrize('active,always_lateral,expected', [(False, False, False), (True, False, True), (False, True, True)])
def test_toyota_lateral_selection_requires_engagement_or_always_lateral(active, always_lateral, expected):
  assert run_lateral_gate(brand='toyota', speed=15.0, stopped=False, active=active, always_lateral=always_lateral) == expected


@pytest.mark.parametrize("brand", ["tesla", "ford", "volkswagen", "psa", "hyundai"])
@pytest.mark.parametrize("speed,min_speed", [(0.1, 0.0), (0.25, 0.0), (4.9, 5.0), (5.0, 5.0)])
def test_moving_cars_still_obey_minimum_lateral_speed(brand, speed, min_speed):
  assert not run_lateral_gate(brand=brand, speed=speed, min_speed=min_speed, stopped=False)


@pytest.mark.parametrize("brand", ["ford", "volkswagen", "psa", "hyundai"])
def test_standstill_exception_does_not_change_other_brands(brand):
  assert not run_lateral_gate(brand=brand)


@pytest.mark.parametrize("override", [
  {"supported": False}, {"active": False}, {"lat_enabled": False},
  {"temporary_fault": True}, {"permanent_fault": True},
  {"active": False, "always_lateral": True, "gear": "park"},
  {"active": False, "always_lateral": True, "gear": "reverse"},
  {"active": False, "always_lateral": True, "gear": "neutral"},
])
def test_standstill_preserves_engagement_fault_and_gear_gates(override):
  assert not run_lateral_gate(**override)


@pytest.mark.parametrize("brand", ["tesla", "ford", "volkswagen", "psa", "hyundai"])
def test_lateral_control_remains_available_above_minimum_speed(brand):
  assert run_lateral_gate(brand=brand, speed=5.1, min_speed=5.0, stopped=False)


def test_always_lateral_toggle_bypasses_the_settings_cache():
  # controlsd caches settings for 0.1 s, but turning AlwaysLateral off (for
  # example by the Tesla three-finger gesture) must release steering next frame.
  values = {"AlwaysLateral": True}
  raw = SimpleNamespace(get_float=lambda _key: 0.0, get_bool=lambda key: values[key])
  params = CachedParams(raw, 0.1, clock=lambda: 50.0)
  assert run_lateral_gate(brand="toyota", speed=15.0, stopped=False, active=False, params=params)
  values["AlwaysLateral"] = False
  assert not run_lateral_gate(brand="toyota", speed=15.0, stopped=False, active=False, params=params)


@pytest.mark.parametrize("overrides,expected", [
  ({}, True), ({"ev4_param": 189}, True), ({"ev4_param": 189 | 8192}, False),
  ({"ev4_param": 189 | 16384}, False), ({"always_lateral": False}, False),
  ({"brakePressed": True}, False), ({"regenBraking": True}, False),
  ({"gasPressed": True}, True), ({"gasPressed": True, "alternative": 0}, False),
  ({"canValid": False}, False), ({"canTimeout": True}, False), ({"gear": "reverse"}, False),
  ({"lat_enabled": False}, False), ({"temporary_fault": True}, False),
  ({"active": True, "ev4_param": 189 | 8192, "always_lateral": False}, True),
])
def test_ev4_always_lateral_requires_startup_and_live_permission(overrides, expected):
  options = dict(brand="hyundai", stopped=False, speed=14., active=False, always_lateral=True, canValid=True,
                 ev4_param=189 | 8192 | 16384)
  assert run_lateral_gate(**(options | overrides)) == expected


@pytest.mark.parametrize("overrides,expected", [
  ({}, True), ({"active": True}, True), ({"lat_active_last": False}, False),
  ({"active": True, "always_lateral": False}, False), ({"ev4_param": 189 | 8192}, False),
  ({"active": True, "regenBraking": True}, False), ({"gasPressed": True, "alternative": 0}, False),
  ({"active": True, "canTimeout": True}, False), ({"canValid": False}, False),
  ({"lat_enabled": False}, False), ({"gear": "neutral"}, False), ({"permanent_fault": True}, False),
  ({"speed": 0.2}, False), ({"stopped": True}, False),
])
def test_ev4_brake_only_continues_active_always_lateral(overrides, expected):
  options = {"brand": "hyundai", "stopped": False, "speed": 14., "active": False, "always_lateral": True, "canValid": True,
             "ev4_param": 189 | 8192 | 16384, "brakePressed": True, "lat_active_last": True}
  assert run_lateral_gate(**(options | overrides)) == expected
