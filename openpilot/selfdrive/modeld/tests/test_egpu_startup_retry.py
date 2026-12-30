"""Exercise the production loader with failed and recovering device constructors."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.modeld import precompiled_runner
from openpilot.selfdrive.modeld.helpers import usbgpu_pcie_not_ready
from openpilot.selfdrive.modeld.precompiled_model import device_open_failure_detail, gpu_pcie_link_down

# Springbock's runtime re-raises device-open failures, as captured on an EV6.
CAUSE = '\n\nThe above exception was the direct cause of the following exception:\n\nTraceback (most recent call last):\n  File "device.py"\n'
CONTEXT = '\n\nDuring handling of the above exception, another exception occurred:\n\nTraceback (most recent call last):\n  File "device.py"\n'
NO_TARGET = 'RuntimeError: no target for AMD: set its arch in DEV, or open it\n'
LINK_DOWN = 'Traceback (most recent call last):\n  File "usb.py"\nRuntimeError: PCIe link not up (LTSSM=0x48), custom firmware not ready'


@pytest.mark.parametrize('precompiled,failures,message,start,expected_calls,expected_waits', [
  (True, 10, 'PCIe link not up (LTSSM=0x4C), custom firmware not ready', 0., 5, [0., 1., 3., 3.]),
  (True, 10, 'PCIe link not up (LTSSM=0x48), custom firmware not ready', 0., 5, [2., 3., 5., 5.]),
  (True, 3, 'RuntimeError: PCIe link not up (LTSSM=0x01), custom firmware not ready', 0., 4, [2., 3., 5.]),
  (True, 10, 'PCIe link not up (LTSSM=0x52)', 117., 2, [2.]),
  (True, 10, 'PCIe link not up (LTSSM=0x00)', 118., 1, []),
  (True, 10, 'bulk OUT 0x02 failed: Input/Output Error', 0., 2, [2.]),
  (True, 1, 'PCIe link not up (LTSSM=0x48)\nValueError: checksum mismatch', 0., 1, []),
  (True, 10, LINK_DOWN + CAUSE + NO_TARGET, 0., 5, [2., 3., 5., 5.]),
  (True, 2, LINK_DOWN + CAUSE + NO_TARGET, 0., 3, [2., 3.]),
  (True, 1, LINK_DOWN + CAUSE + 'ValueError: checksum mismatch', 0., 1, []),
  (True, 1, 'ValueError: checksum mismatch' + CAUSE + NO_TARGET, 0., 1, []),
  (True, 1, LINK_DOWN + CAUSE + 'ValueError: checksum mismatch' + CONTEXT + NO_TARGET, 0., 1, []),
  (True, 1, NO_TARGET, 0., 1, []),
  (False, 10, 'bulk OUT 0x02 failed: Input/Output Error', 0., 6, [2.] * 5),
])
def test_link_retry_stops_then_preserves_internal_fallback(
    monkeypatch, tmp_path, precompiled, failures, message, start, expected_calls, expected_waits):
  source = Path(__file__).parents[1] / 'modeld.py'
  tree = ast.parse(source.read_text(encoding='utf8'))
  constants = [node for node in tree.body if isinstance(node, ast.Assign)
               and any(isinstance(t, ast.Name) and t.id.startswith('USBGPU_') for t in node.targets)]
  loader = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == 'load_usbgpu_model')
  # The enclosing modeld loop needs device services. Run its unmodified loader body
  # with closure storage represented by globals, plus the actual attempt selection.
  loader.body = [ast.copy_location(ast.Global(names=n.names), n) if isinstance(n, ast.Nonlocal) else n for n in loader.body]
  selection = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                   and any(isinstance(t, ast.Name) and t.id == 'init_attempts' for t in n.targets))
  calls, queued, sleeps, refreshes = [], [], [], []
  sentinel = object()
  def construct(*args, **kwargs):
    assert kwargs == ({'startup_warmup': True} if precompiled else {})
    calls.append(args)
    if len(calls) <= failures:
      raise RuntimeError(message)
    return sentinel
  monkeypatch.setattr(precompiled_runner, 'PrecompiledModelState', construct)
  namespace = {
    'precompiled': precompiled, 'usbgpu_model': None, 'usbgpu_pkl_path': tmp_path / 'model.pkl',
    'vipc_client_main': SimpleNamespace(width=1928, height=1208), 'ModelState': construct,
    'usbgpu_pcie_not_ready': usbgpu_pcie_not_ready, 'device_open_failure_detail': device_open_failure_detail,
    'gpu_pcie_link_down': gpu_pcie_link_down, 'load_deadline': 120.,
    'time': SimpleNamespace(sleep=sleeps.append, monotonic=lambda: start + sum(sleeps) + (2 * len(calls) if '0x4C' in message else 0)),
    'refresh_usbgpu_device_cache': lambda: refreshes.append(True),
    'cloudlog': SimpleNamespace(warning=lambda *a: None, exception=lambda *a: None),
    'queue_usbgpu_error_tmux': lambda *a: queued.append(a), 'params': object(),
  }
  exec(compile(ast.fix_missing_locations(ast.Module(body=[*constants, selection, loader], type_ignores=[])), str(source), 'exec'), namespace)
  namespace['load_usbgpu_model']()
  assert len(calls) == expected_calls
  assert sleeps == expected_waits
  assert len(refreshes) == expected_calls - 1
  if failures < expected_calls:
    assert namespace['usbgpu_model'] is sentinel and not queued and 'usbgpu_load_error' not in namespace
  else:
    assert namespace['usbgpu_model'] is None and len(queued) == 1
    assert str(namespace['usbgpu_load_error']) == message and namespace['usbgpu_load_error'].__traceback__ is None
