import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from opendbc.car.drive_profiles import drive_profile


def load_accel_limiter():
  # The planner's generated MPC extension is unavailable on the host.
  path = Path(__file__).resolve().parents[1] / 'lib/longitudinal_planner.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'limit_lane_change_acceleration')
  namespace = {"drive_profile": drive_profile}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace[method.name]


class TestLaneChangeAcceleration:
  def setup_method(self):
    self.limit = load_accel_limiter()
    self.cs = NS(vEgo=24., gasPressed=False, brakePressed=False)
    self.ssikssik = NS(lane_change_accel_boost=True, lane_change_ignore_lead_active=True)
    self.planner = NS(CP=NS(carFingerprint='KIA_EV4', openpilotLongitudinalControl=True),
                      mpc=NS(mode='acc', source='cruise'), dt=.05, fcw=False,
                      output_should_stop=False, output_a_target=0., _lane_change_accel_releasing=False)

  def step(self, target, reset=False):
    p = self.planner
    previous = p.output_a_target
    p.output_a_target = p.a_desired = target
    p.output_v_target_now, p.output_j_target_now = self.cs.vEgo + .2, 1.5
    self.limit(p, self.cs, self.ssikssik, previous, reset)
    return p.output_a_target

  def test_caps_initial_acceleration_and_ramps_out(self):
    assert self.step(1.2) == pytest.approx(.045)
    assert self.planner.a_desired == pytest.approx(.045)
    assert self.planner.output_v_target_now == pytest.approx(24.00225)
    assert self.planner.output_j_target_now == pytest.approx(.9)
    for _ in range(30):
      target = self.step(1.2)
    assert target == pytest.approx(.8)
    self.ssikssik.lane_change_accel_boost = self.ssikssik.lane_change_ignore_lead_active = False
    assert self.step(1.2) == pytest.approx(.845)
    for _ in range(30):
      target = self.step(1.2)
    assert target == pytest.approx(1.2)
    assert not self.planner._lane_change_accel_releasing

  def test_reacquired_lead_can_reduce_acceleration_immediately(self):
    for _ in range(30):
      self.step(1.2)
    self.planner.mpc.source = 'lead0'
    self.ssikssik.lane_change_ignore_lead_active = False
    assert self.step(.1) == .1
    assert self.step(-2.0) == -2.0
    assert self.step(.8) == pytest.approx(.045)

  def test_preserves_acceleration_already_in_progress(self):
    self.planner.output_a_target = .95
    assert self.step(1.2) == .95

  def test_closing_lead_cancels_positive_target_after_lane_change_and_preserves_braking(self):
    self.ssikssik.lane_change_accel_boost = self.ssikssik.lane_change_ignore_lead_active = False
    self.ssikssik.lane_change_closing = True
    self.planner.mpc.source = 'lead0'
    self.planner.output_a_target = .171
    assert self.step(.111) == 0.
    assert self.planner.a_desired == 0.
    assert self.planner.output_v_target_now == self.cs.vEgo
    assert self.planner.output_j_target_now < 0.
    assert self.step(.08) == pytest.approx(-.0375)
    for _ in range(10):
      a = self.step(.08)
    assert a == pytest.approx(-.25)
    assert self.step(-1.8) == -1.8
    self.ssikssik.lane_change_closing = False
    assert self.step(.9) == pytest.approx(.045)

  @pytest.mark.parametrize('reason', ['reset', 'gas', 'brake', 'stop', 'fcw', 'other_car', 'inactive'])
  def test_bypasses_acceleration_limiter(self, reason):
    self.ssikssik.lane_change_closing = reason != 'inactive'
    self.planner._lane_change_accel_releasing = True
    self.cs.gasPressed = reason == 'gas'
    self.cs.brakePressed = reason == 'brake'
    self.planner.output_should_stop = reason == 'stop'
    self.planner.fcw = reason == 'fcw'
    if reason == 'other_car':
      self.planner.CP.carFingerprint = 'OTHER'
    if reason == 'inactive':
      self.ssikssik.lane_change_accel_boost = self.ssikssik.lane_change_ignore_lead_active = False
      self.planner._lane_change_accel_releasing = False
    assert self.step(.9, reset=reason == 'reset') == .9
    assert not self.planner._lane_change_accel_releasing
