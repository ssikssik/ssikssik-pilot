from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.ui.mici.tests.test_vision_renderer import mici_modules as mici_modules
from openpilot.selfdrive.ui.tests.test_carrot_model_renderer_lane_visibility import model_renderer_module as model_renderer_module


@pytest.fixture
def path_renderer(mici_modules, monkeypatch):
  module, _ = mici_modules
  renderer = object.__new__(module.ModelRenderer)
  renderer._rect = module.rl.Rectangle(0, 0, 536, 240)
  renderer._path = module.ModelPoints(projected_points=np.ones((6, 2), dtype=np.float32))
  renderer._longitudinal_control = True
  renderer._experimental_mode = False
  renderer._blend_filter = SimpleNamespace(x=1.0, update=lambda value: None)
  renderer._display_clock = SimpleNamespace(update_filter=lambda filt, value: filt.update(value))
  state = SimpleNamespace(new_ui=True, status=module.UIStatus.DISENGAGED, lat_active=False)
  monkeypatch.setattr(module, 'ui_state', state)
  calls = []
  monkeypatch.setattr(module, 'draw_polygon', lambda _rect, points, color=None, gradient=None: calls.append((color, gradient)))
  sm = {'longitudinalPlan': SimpleNamespace(allowThrottle=True)}
  return module, renderer, state, calls, sm


@pytest.mark.parametrize('status', ['DISENGAGED', 'ENGAGED', 'OVERRIDE'])
@pytest.mark.parametrize('lat_active', [False, True])
def test_lateral_only_means_disengaged_and_steering(mici_modules, status, lat_active):
  module, _ = mici_modules
  assert module.lateral_only_path(getattr(module.UIStatus, status), lat_active) == (status == 'DISENGAGED' and lat_active)


@pytest.mark.parametrize('experimental', [False, True])
def test_disengaged_steering_path_is_grey(path_renderer, experimental):
  module, renderer, state, calls, sm = path_renderer
  renderer._experimental_mode = experimental
  state.lat_active = True
  renderer._draw_path(sm)
  assert len(calls) == 1
  color, gradient = calls[0]
  assert color is None and gradient.colors == module.LATERAL_ONLY_COLORS
  assert all(c.r == c.g == c.b for c in gradient.colors)  # grey


@pytest.mark.parametrize('status', ['ENGAGED', 'OVERRIDE'])
def test_engaged_path_is_unchanged(path_renderer, status):
  module, renderer, state, calls, sm = path_renderer
  state.status = getattr(module.UIStatus, status)
  state.lat_active = True
  renderer._draw_path(sm)
  assert len(calls) == 1 and calls[0][1] is not None
  assert calls[0][1].colors != module.LATERAL_ONLY_COLORS


def _update_status_from_source():
  """ui_state.UIState._update_status as written, without importing the UI process (no native modules on a Mac)."""
  import ast
  import enum
  import time
  from pathlib import Path
  path = Path(__file__).resolve().parents[2] / 'ui_state.py'
  tree = ast.parse(path.read_text())
  ui_status = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'UIStatus')
  ui_state_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'UIState')
  update = next(n for n in ui_state_class.body if isinstance(n, ast.FunctionDef) and n.name == '_update_status')
  openpilot_state = SimpleNamespace(preEnabled='preEnabled', overriding='overriding')
  ns = {'Enum': enum.Enum, 'time': time, 'log': SimpleNamespace(SelfdriveState=SimpleNamespace(OpenpilotState=openpilot_state))}
  exec(compile(ast.Module(body=[ui_status, update], type_ignores=[]), str(path), 'exec'), ns)
  return ns['_update_status'], ns['UIStatus']


class _SubMaster:
  def __init__(self, alive=True, valid=True, selfdrive_updated=True, recv_frame=5):
    self.updated = {'selfdriveState': selfdrive_updated}
    self.alive = {'carControl': alive}
    self.valid = {'carControl': valid}
    self.recv_frame = {'carControl': recv_frame}
    self.frame = 5
    self._data = {'selfdriveState': SimpleNamespace(state='enabled', enabled=False),
                  'carControl': SimpleNamespace(latActive=True)}

  def __getitem__(self, name):
    return self._data[name]


@pytest.mark.parametrize('alive', [True, False])
@pytest.mark.parametrize('valid', [True, False])
@pytest.mark.parametrize('selfdrive_updated', [True, False])
def test_only_a_live_valid_car_control_shows_steering(alive, valid, selfdrive_updated):
  # carControl keeps its last latActive after controlsd stops publishing (also when selfdriveState stops with it), and a
  # live message can be marked invalid: only a live, valid one may show "openpilot steers" (grey path).
  update_status, ui_status = _update_status_from_source()
  state = SimpleNamespace(started=True, sm=_SubMaster(alive, valid, selfdrive_updated), status=ui_status.DISENGAGED,
                          lat_active=True, engaged=False, _engaged_prev=False, _engaged_transition_callbacks=[],
                          _started_prev=True, _offroad_transition_callbacks=[], started_frame=1)
  update_status(state)
  assert state.status == ui_status.DISENGAGED
  assert state.lat_active is (alive and valid)


def test_no_steering_shown_offroad():
  update_status, ui_status = _update_status_from_source()
  state = SimpleNamespace(started=False, sm=_SubMaster(), status=ui_status.DISENGAGED, lat_active=True, engaged=False,
                          _engaged_prev=False, _engaged_transition_callbacks=[], _started_prev=False,
                          _offroad_transition_callbacks=[], started_frame=0)
  update_status(state)
  assert state.lat_active is False


@pytest.mark.parametrize('recv_frame', [4, 5])
def test_steering_from_before_this_drive_is_not_shown(recv_frame):
  # Going onroad on frame 5: a carControl still alive from the previous drive (received on frame 4) does not count.
  update_status, ui_status = _update_status_from_source()
  state = SimpleNamespace(started=True, sm=_SubMaster(recv_frame=recv_frame), status=ui_status.DISENGAGED,
                          lat_active=True, engaged=False, _engaged_prev=False, _engaged_transition_callbacks=[],
                          _started_prev=False, _offroad_transition_callbacks=[], started_frame=0)
  update_status(state)
  assert state.started_frame == 5
  assert state.lat_active is (recv_frame == 5)
