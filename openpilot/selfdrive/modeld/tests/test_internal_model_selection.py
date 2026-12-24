import ast
import hashlib
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common import big_model_catalog as catalog, internal_model_catalog as internal
from openpilot.selfdrive.modeld import cheddar_model as client, cheddar_runtime, internal_model


@pytest.mark.parametrize('kind', ['cheddar', 'scarab', 'k-model'])
def test_internal_bytes_match_the_compiler_contract(kind):
  spec = cheddar_runtime.RUNTIMES[kind]
  with internal.onnx_path(kind).open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == spec.model_sha256
  archive = Path(__file__).parents[1] / 'runtimes' / f'tinygrad-{spec.revision}.tar.gz'
  with archive.open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == spec.archive_sha256


@pytest.mark.parametrize('kind', ['cheddar', 'scarab', 'k-model'])
def test_model_factory_selects_isolated_runtime_and_keeps_legacy_external(monkeypatch, kind):
  # Exercise the production factory without loading vehicle-only native modules.
  path = Path(__file__).parents[1] / 'modeld.py'
  cls = next(node for node in ast.parse(path.read_text(encoding='utf8')).body
             if isinstance(node, ast.ClassDef) and node.name == 'ModelState')
  method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == '__new__')
  minimal = ast.ClassDef(name='ModelState', bases=[], keywords=[], body=[method], decorator_list=[])
  scope = {'modeld_pkl_path': lambda external: Path('internal.pkl')}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[minimal], type_ignores=[])), str(path), 'exec'), scope)
  monkeypatch.setattr(internal, 'effective_id', lambda: kind)
  calls = []
  monkeypatch.setattr(client, 'CheddarModelState', lambda *args: calls.append(args) or 'internal')
  assert scope['ModelState'](1928, 1208, False) == 'internal'
  assert calls == [(1928, 1208, Path('internal.pkl'), kind)]
  assert isinstance(scope['ModelState'].__new__(scope['ModelState'], 1928, 1208, True), scope['ModelState'])


def test_cd210_factory_keeps_legacy_runtime(monkeypatch):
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


@pytest.mark.parametrize('kind', ['cheddar', 'scarab'])
def test_unloadable_internal_model_uses_cd210_for_this_boot_only(monkeypatch, tmp_path, kind):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  internal.select(kind)
  internal.freeze_boot()

  def broken(*args):
    raise RuntimeError('cannot load')

  monkeypatch.setattr(client, 'CheddarModelState', broken)
  with pytest.raises(RuntimeError, match='cannot load'):
    internal_model.load_isolated(1344, 760, tmp_path / 'model.pkl', kind, allow_fallback=False)
  assert internal.effective_id() == kind and not internal.failed()
  assert internal_model.load_isolated(1344, 760, tmp_path / 'model.pkl', kind, allow_fallback=True) is None
  assert internal.freeze_boot() == 'cd210' and internal.failed() and internal.selected() == kind
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  assert internal.freeze_boot() == kind and not internal.failed()


def test_cd210_failure_and_a_stale_boot_record_are_not_hidden(monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  assert not internal_model.fall_back('scarab')  # nothing frozen for this boot
  internal.select('cd210')
  internal.freeze_boot()
  assert not internal_model.fall_back('cd210') and not internal.failed()


DTR6_JITS = {'metadata': {'input_shapes': {'lateral_control_params': (1, 2)}, 'output_slices': {}}, 'run_policy': 1, (1344, 760): 1}
CD210_JITS = {'metadata': {'input_shapes': {}, 'output_slices': {}}, 'run_policy': 1, (1344, 760): 1}


@pytest.mark.parametrize('broken', [
  None, {}, CD210_JITS, {k: v for k, v in DTR6_JITS.items() if k != (1344, 760)},
  {k: v for k, v in DTR6_JITS.items() if k != 'run_policy'},
], ids=['unreadable', 'empty', 'other-model', 'no-camera', 'no-policy'])
@pytest.mark.parametrize('kind,external,explicit,recovers', [
  ('dtr6', False, None, True), ('cd210', False, None, False),
  ('dtr6', True, None, False), ('dtr6', False, 'explicit.pkl', False),
])
def test_shared_loader_recovers_only_the_selected_internal_model(monkeypatch, tmp_path, kind, external, explicit, recovers, broken):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  internal.select(kind)
  internal.freeze_boot()
  path = Path(__file__).parents[1] / 'modeld.py'
  cls = next(n for n in ast.parse(path.read_text(encoding='utf8')).body if isinstance(n, ast.ClassDef) and n.name == 'ModelState')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '__init__')
  load = next(n for n in method.body if isinstance(n, ast.Try))
  helper = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'load_jits')
  helper.decorator_list = []
  if broken is CD210_JITS and kind == 'cd210':
    broken = DTR6_JITS
  if broken is CD210_JITS and external:
    broken = {}  # an eGPU artifact is not compared with the internal choice
  opened = []

  def load_oob(artifact):
    opened.append(artifact)
    if len(opened) > 1:
      return CD210_JITS
    if broken is None:
      raise ValueError('bad artifact')
    return broken

  scope = {'load_oob': load_oob, 'open_file_chunked': lambda p: Path(p).name, 'pkl_path': explicit, 'usbgpu': external,
           'modeld_pkl_path': lambda usb: 'big.pkl' if usb else internal.pkl_path(), 'effective_id': internal.effective_id,
           'cam_w': 1344, 'cam_h': 760}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[helper], type_ignores=[])), str(path), 'exec'), scope)
  scope['self'] = SimpleNamespace(load_jits=scope['load_jits'])
  code = compile(ast.fix_missing_locations(ast.Module(body=[load], type_ignores=[])), str(path), 'exec')
  if recovers:
    exec(code, scope)
    assert scope['jits'] is CD210_JITS and opened == ['driving_dtr6_tinygrad.pkl', 'driving_cd210_tinygrad.pkl']
    assert internal.effective_id() == 'cd210' and internal.failed()
  else:
    with pytest.raises((ValueError, KeyError)):
      exec(code, scope)
    assert len(opened) == 1 and internal.effective_id() == kind and not internal.failed()


def test_k_model_internal_only_and_fallback_for_one_boot(monkeypatch, tmp_path):
  from openpilot.selfdrive.modeld import model_library
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  internal.freeze_boot()
  internal.select('k-model')
  assert internal.effective_id() == 'scarab'
  assert model_library.status()['internal_noo'] == ['k-model']
  assert 'k-model' not in catalog.available() and 'k-model' not in catalog.jetson_models()
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  assert internal.freeze_boot() == 'k-model'
  artifact = tmp_path / internal.pkl_path().name
  stamp = artifact.with_suffix('.stamp')
  stamp.touch()

  def broken(*args):
    raise ValueError('bad checkpoint')

  monkeypatch.setattr(client, 'CheddarModelState', broken)
  with pytest.raises(ValueError, match='bad checkpoint'):
    internal_model.load_isolated(1344, 760, artifact, 'k-model', allow_fallback=False)
  assert internal.effective_id() == 'k-model' and stamp.exists()
  assert internal_model.load_isolated(1344, 760, artifact, 'k-model', allow_fallback=True) is None
  assert internal.freeze_boot() == 'cd210' and not stamp.exists()
  status = model_library.status()
  assert status['internal_failed'] and status['internal_selection']['failed']
  assert status['internal_selected'] == 'k-model' and status['internal_effective'] == 'cd210'
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'third')
  assert internal.freeze_boot() == 'k-model' and not internal.failed()


def test_prepare_caches_only_the_selected_artifact(tmp_path, monkeypatch):
  from openpilot.selfdrive.modeld import helpers
  builds = []
  monkeypatch.setattr(internal_model, 'artifact_for', lambda model: tmp_path / f'{model}.pkl')
  monkeypatch.setattr(helpers, 'get_tg_input_devices', lambda *args: {'WARP_DEV': 'QCOM'})
  monkeypatch.setattr(cheddar_runtime, 'ensure_runtime', lambda directory, spec: None)

  def compile_model(args, **kwargs):
    key = args[args.index('--kind') + 1]
    assert Path(args[args.index('--onnx') + 1]).name == f'{key}.onnx'
    assert kwargs['env']['DEV'] == 'QCOM'
    Path(args[args.index('--output') + 1]).write_bytes(key.encode())
    builds.append(key)

  monkeypatch.setattr(internal_model.subprocess, 'run', compile_model)
  for selected in ('cd210', 'k-model', 'k-model', 'scarab', 'k-model'):
    monkeypatch.setattr(internal, 'effective_id', lambda key=selected: key)
    internal_model.prepare()
  assert builds == ['k-model']
  assert (tmp_path / 'k-model.pkl').read_bytes() == b'k-model'
