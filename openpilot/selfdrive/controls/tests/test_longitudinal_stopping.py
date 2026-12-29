"""Baseline stop-intent timing and same-cycle publication."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.brake_recovery import communication_sample
from openpilot.selfdrive.ssikssik.ssikssik_man_input import curve_speed_kph
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan


@pytest.mark.parametrize('threshold', [.07, .5])
def test_stop_waits_for_normal_action_horizon(threshold):
  # The removed preview used to request a stop on this approaching trajectory.
  times = np.array([0., .25, .5, 1., 1.25, 1.5, 2.25, 2.5])
  speeds = np.array([.6, .55, .34, .08, 0., 0., 0., 0.])
  accels = np.array([-.5, -.5, -.5, -.2, 0., 0., 0., 0.])
  _, should_stop, _, _ = get_accel_from_plan(speeds, accels, times, action_t=.25, vEgoStopping=threshold)
  assert not should_stop
  _, should_stop, _, _ = get_accel_from_plan(speeds, accels, times, action_t=1.25, vEgoStopping=threshold)
  assert should_stop


@pytest.mark.parametrize('mode', ['acc', 'blended'])
@pytest.mark.parametrize('mpc_stop', [False, True])
@pytest.mark.parametrize('model_stop', [False, True])
def test_planner_uses_current_mpc_or_model_stop_without_early_override(mode, mpc_stop, model_stop):
  path = Path(__file__).resolve().parents[1] / 'lib/longitudinal_planner.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  update = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'update')
  start = next(i for i, n in enumerate(update.body) if isinstance(n, ast.If)
               and any(isinstance(x, ast.Assign) and any(ast.unparse(t) == 'self.output_should_stop' for t in x.targets)
                       for x in n.body))
  state = SimpleNamespace(CP=SimpleNamespace(carFingerprint="mock"), mpc=SimpleNamespace(mode=mode))
  ns = {'self': state, 'SMOOTH_LEAD_STOP_CAR': {'KIA_EV4'}, 'output_should_stop_mpc': mpc_stop, 'output_should_stop_e2e': model_stop,
        'output_a_target_mpc': -.3, 'output_a_target_e2e': -.5, 'output_a_target_base': -.3,
        'output_v_target_mpc': .6, 'output_v_target_now_e2e': .4}
  state.j_desired_trajectory = [0.]
  # Isolate the decision from later platform-specific helpers, and detect any direct override.
  assert not any(isinstance(n, ast.Attribute) and n.attr == 'output_should_stop' and isinstance(n.ctx, ast.Store)
                 for stmt in update.body[start+1:] for n in ast.walk(stmt))
  exec(compile(ast.Module(body=[update.body[start]], type_ignores=[]), str(path), 'exec'), ns)
  assert state.output_should_stop == (mpc_stop if mode == 'acc' else mpc_stop or model_stop)


@pytest.mark.parametrize('configured,warning,history', [(False, True, 0), (True, True, 0), (True, False, 0), (True, False, 1)])
def test_controlsd_publishes_new_longitudinal_state_in_same_cycle(configured, warning, history):
  path = Path(__file__).resolve().parents[1] / 'controlsd.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)
                and any(isinstance(x, ast.Assign) and isinstance(x.value, ast.Call)
                        and ast.unparse(x.value.func) == 'self.LoC.update' for x in n.body))
  start = next(i for i, n in enumerate(method.body) if isinstance(n, ast.Assign)
               and isinstance(n.value, ast.Call) and ast.unparse(n.value.func) == 'get_ssikssik_man'
               and any(ast.unparse(t) == 'nav' for t in n.targets))
  end = next(i for i in range(start, len(method.body)) if isinstance(method.body[i], ast.Assign)
             and any(ast.unparse(t) == 'actuators.accel' for t in method.body[i].targets))
  control = SimpleNamespace(long_control_state='pid', brake_recovery=SimpleNamespace(last=history))
  def update(*args, **kwargs):
    assert args[0] and kwargs['lane_changing'] and kwargs['curve_kph'] == 90
    assert kwargs['entry_accel'] is None and kwargs['parallax'] is None and kwargs['turn_cue'] is None
    assert kwargs['radar_valid'] and kwargs['radar_age'] == .01
    expected = (10, 9, 8, warning) if configured and (warning or history) else None
    assert kwargs['recovery_sample'] == expected
    control.long_control_state = 'stopping'
    return -.5, -.5, 0.
  control.update = update
  actuators = SimpleNamespace(longControlState='pid')
  class Inputs(dict):
    frame = 50
    recv_frame = {'radarState': 49}
    logMonoTime = {'carState': 9, 'selfdriveState': 8}
    valid = {'carState': True, 'selfdriveState': True}

    def all_checks(self, services):
      return True

  nav = SimpleNamespace(desiredSpeed=90, desiredSource='route')
  model = SimpleNamespace(meta=SimpleNamespace(laneChangeState=log.LaneChangeState.laneChangeStarting))
  state = log.SelfdriveState.new_message(active=True, enabled=True, state='softDisabling' if warning else 'enabled',
                                         alertType='commIssue/softDisable')
  ns = {'self': SimpleNamespace(LoC=control, sm=Inputs(radarState=None, selfdriveState=state)), 'long_active': True,
        'profile': SimpleNamespace(accel_transitions=configured), 'State': log.SelfdriveState.OpenpilotState,
        'transition_ns': 10, 'communication_sample': communication_sample,
        'log': log, 'model_v2': model, 'DT_CTRL': .01, 'curve_speed_kph': curve_speed_kph, 'get_ssikssik_man': lambda sm: nav,
        'entry': None, 'parallax': None, 'decel_only': lambda _: False, 'CS': None, 'long_plan': None, 'pid_accel_limits': None, 't_since_plan': 0., 'response_valid': False, 'actuators': actuators}
  exec(compile(ast.Module(body=method.body[start:end+1], type_ignores=[]), str(path), 'exec'), ns)
  assert actuators.longControlState == 'stopping'
  assert actuators.accel == -.5
