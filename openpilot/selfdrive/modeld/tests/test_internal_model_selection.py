import ast
import hashlib
from pathlib import Path

from openpilot.selfdrive.modeld import cheddar_model as client
from openpilot.selfdrive.modeld.cheddar_runtime import MODEL_SHA256


def test_cheddar_bytes_match_the_compiler_contract():
  path = Path(__file__).parents[1] / 'models/driving_supercombo.onnx'
  with path.open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == MODEL_SHA256


def test_model_factory_selects_cheddar_for_internal_and_keeps_legacy_external(monkeypatch):
  # Exercise the production factory without loading vehicle-only native modules.
  path = Path(__file__).parents[1] / 'modeld.py'
  cls = next(node for node in ast.parse(path.read_text(encoding='utf8')).body
             if isinstance(node, ast.ClassDef) and node.name == 'ModelState')
  method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == '__new__')
  minimal = ast.ClassDef(name='ModelState', bases=[], keywords=[], body=[method], decorator_list=[])
  scope = {'modeld_pkl_path': lambda external: Path('internal.pkl')}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[minimal], type_ignores=[])), str(path), 'exec'), scope)
  from openpilot.common import internal_model_catalog as internal
  monkeypatch.setattr(internal, 'effective_id', lambda: 'cheddar')
  calls = []
  monkeypatch.setattr(client, 'CheddarModelState', lambda *args: calls.append(args) or 'internal')
  assert scope['ModelState'](1928, 1208, False) == 'internal'
  assert calls == [(1928, 1208, Path('internal.pkl'), 'cheddar')]
  assert isinstance(scope['ModelState'].__new__(scope['ModelState'], 1928, 1208, True), scope['ModelState'])


def test_cd210_factory_keeps_legacy_runtime(monkeypatch):
  from openpilot.common import internal_model_catalog as internal
  monkeypatch.setattr(internal, 'effective_id', lambda: 'cd210')
  path = Path(__file__).parents[1] / 'modeld.py'
  cls = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef) and n.name == 'ModelState')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '__new__')
  minimal = ast.ClassDef(name='ModelState', bases=[], keywords=[], body=[method], decorator_list=[])
  scope = {}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[minimal],type_ignores=[])),str(path),'exec'),scope)
  assert isinstance(scope['ModelState'].__new__(scope['ModelState'], 1344, 760, False), scope['ModelState'])


def test_dtr6_highest_weight_trajectory_and_legacy_outputs():
  import numpy as np
  from openpilot.selfdrive.modeld.parse_model_outputs import DTR6Parser

  hypotheses = np.zeros((1, 5, 991), np.float32)
  hypotheses[0, :, 0] = np.arange(5)
  hypotheses[0, 3, -1] = 7
  out = DTR6Parser().parse_policy_outputs({
    'plan': hypotheses.reshape(1, -1), 'desire_state': np.zeros((1, 8), np.float32),
    'desired_curvature': np.array([[.01, 0]], np.float32),
  })
  assert out['plan'].shape == (1, 33, 15) and out['plan'][0, 0, 0] == 3
  assert out['plan_stds'].shape == out['plan'].shape and out['plan_stds'][0, 0, 0] == 1
  assert out['plan_hypotheses'].shape == (1, 5, 33, 15) and 'action' not in out
  np.testing.assert_allclose(out['desired_curvature'], [[.01]])
  np.testing.assert_allclose(out['desire_state'], [[.125] * 8])
