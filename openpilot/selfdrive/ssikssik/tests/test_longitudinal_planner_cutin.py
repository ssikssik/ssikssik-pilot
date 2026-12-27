import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.drive_profiles import drive_profile
from openpilot.selfdrive.controls.lib.cutin_predecel import (
  apply_cutin_predecel_accel_limit,
  get_cutin_predecel_accel_limit,
)


def radar_state_with_risk(**overrides):
  values = {
    "status": True,
    "radar": True,
    "score": 0.9,
    "dRel": 20.0,
    "vRel": -6.5,
  }
  values.update(overrides)
  return SimpleNamespace(leadCutInRisk=SimpleNamespace(**values))


def test_cutin_predecel_requests_negative_acceleration_at_target_ttc() -> None:
  limit = get_cutin_predecel_accel_limit(radar_state_with_risk())

  assert limit == pytest.approx(-0.608, abs=0.002)


@pytest.mark.parametrize(
  "overrides",
  (
    {"status": False},
    {"radar": False},
    {"score": 0.1},
    {"dRel": -1.0},
    {"vRel": 0.0},
  ),
)
def test_cutin_predecel_ignores_invalid_or_weak_risk(overrides) -> None:
  assert get_cutin_predecel_accel_limit(
    radar_state_with_risk(**overrides),
  ) is None


def test_cutin_predecel_is_bounded_for_urgent_and_distant_risk() -> None:
  urgent = get_cutin_predecel_accel_limit(
    radar_state_with_risk(dRel=8.0, vRel=-8.0),
  )
  distant = get_cutin_predecel_accel_limit(
    radar_state_with_risk(dRel=40.0, vRel=-4.0),
  )

  assert urgent == pytest.approx(-0.65)
  assert distant == pytest.approx(-0.25)


def test_cutin_predecel_reduces_positive_acceleration_then_reaches_decel() -> None:
  acceleration = 0.96
  limits = []
  for _ in range(11):
    acceleration = apply_cutin_predecel_accel_limit(
      1.0,
      acceleration,
      -0.608,
    )
    limits.append(acceleration)

  assert limits[0] == pytest.approx(0.81)
  assert limits[6] == pytest.approx(-0.09)
  assert limits[-1] == pytest.approx(-0.608)


def test_normal_accel_limit_keeps_existing_small_step() -> None:
  assert apply_cutin_predecel_accel_limit(
    -1.0,
    0.5,
    None,
  ) == pytest.approx(0.45)


@pytest.fixture
def closing_merge_step():
  # Load the production output step without constructing the native MPC.
  from openpilot.selfdrive.controls.lib import cutin_predecel
  path = Path(cutin_predecel.__file__).with_name("longitudinal_planner.py")
  node = next(n for n in ast.walk(ast.parse(path.read_text())) if isinstance(n, ast.FunctionDef) and n.name == "apply_closing_merge_coast")
  scope = {"drive_profile": drive_profile}
  exec(compile(ast.Module([node], []), str(path), "exec"), scope)
  return scope["apply_closing_merge_coast"]


@pytest.mark.parametrize("condition", ("merge", "strong_braking", "pedal", "blinker", "lane_change", "disengaged", "stale", "clear"))
def test_closing_merge_respects_existing_command_and_driver(closing_merge_step, condition):
  class Messages(dict):
    def all_checks(self, names):
      return condition != "stale"

  cs = SimpleNamespace(vEgo=28., gasPressed=condition == "pedal", brakePressed=False,
                       leftBlinker=condition == "blinker", rightBlinker=False)
  sm = Messages(carState=cs, radarState=SimpleNamespace(closingMerge=condition != "clear"),
                carControl=SimpleNamespace(longActive=condition != "disengaged"))
  accel = -1.2 if condition == "strong_braking" else 0.1
  planner = SimpleNamespace(CP=SimpleNamespace(carFingerprint="KIA_EV4", openpilotLongitudinalControl=True),
                            mpc=SimpleNamespace(mode="acc"), dt=0.05, output_a_target=accel,
                            a_desired=accel, output_v_target_now=29., output_j_target_now=0., coasting_target=25.)
  ssikssik = SimpleNamespace(lane_change_active=condition == "lane_change")
  closing_merge_step(planner, sm, ssikssik, 0., False)
  if condition == "merge":
    assert planner.output_a_target == pytest.approx(-0.0375)
    assert planner.output_j_target_now == pytest.approx(-0.75)
    assert planner.coasting_target == 0.
    closing_merge_step(planner, sm, ssikssik, -0.24, False)
    assert planner.output_a_target == pytest.approx(-0.25)
  else:
    assert planner.output_a_target == accel
