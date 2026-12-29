import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib import stop_go_assist
from openpilot.selfdrive.controls.tests.test_stop_go_assist import STOP, lead, planner_hook


def apply_at_planner_call(speed, accel, mode, first, *, invalid=False, force=False):
  # Use update's actual call, including override selection. Clamping aTarget
  # later cannot restore shouldStop or undo a changed MPC starting value.
  path = Path(stop_go_assist.__file__).with_name('longitudinal_planner.py')
  cls = next(n for n in ast.parse(path.read_text(encoding='utf-8')).body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  update = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update')
  call = next(n for n in update.body if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call)
              and isinstance(n.value.func, ast.Attribute) and n.value.func.attr == 'apply_stop_go_assist')
  planner = NS(dt=.05, mpc=NS(mode='acc', source='lead0'), since_standstill=0.,
               output_should_stop=True, output_v_target_now=speed, output_a_target=accel, a_desired=accel)
  planner.apply_stop_go_assist = planner_hook().__get__(planner)
  cs = NS(standstill=speed == 0., vEgo=speed, gasPressed=False, brakePressed=False)
  sm = {'carState': cs, 'radarState': NS(leadOne=first, leadTwo=NS(status=False))}
  drive = NS(stopGoAssist=mode, soft_hold_active=0, lane_change_active=False, stop_distance=STOP,
             xState=NS(name='lead'), trafficState=NS(name='off'))
  # The set speed remains positive when only the cluster ratio is invalid.
  values = {'self': planner, 'sm': sm, 'ssikssik': drive, 'reset_state': False, 'accel_limits_turns': (-3., 1.2),
            'lead_track_frames': (100, 0), 'v_cruise': 40. / 3.6, 'force_slow_decel': force, 'invalid_cruise': invalid}
  exec(compile(ast.Module(body=[call], type_ignores=[]), str(path), 'exec'), values)
  return planner


@pytest.mark.parametrize('invalid,force', [(True, False), (False, True)])
def test_override_preserves_standstill_when_a_tracked_lead_departs(invalid, force):
  first = lead(4., vLead=1., aLeadK=.4)
  assert not apply_at_planner_call(0., -.5, 2, first).output_should_stop
  p = apply_at_planner_call(0., -.5, 2, first, invalid=invalid, force=force)
  assert p.output_should_stop and p.output_v_target_now == 0.
  assert p.output_a_target == p.a_desired == -.5


def test_invalid_cruise_preserves_stronger_braking_and_allows_the_stop_guard():
  p = apply_at_planner_call(.5, -1.2, 3, lead(STOP + 1.), invalid=True)
  assert p.output_a_target == p.a_desired == -1.2
  p = apply_at_planner_call(.9, -.3, 3, lead(STOP + .58), invalid=True)
  assert p.output_a_target == pytest.approx(-.81 / 1.16)
