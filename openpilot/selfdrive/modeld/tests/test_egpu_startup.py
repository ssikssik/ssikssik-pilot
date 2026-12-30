import ast
import io
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.modeld import egpu_usb_wait as wait
from openpilot.selfdrive.modeld import precompiled_runner as runner
from openpilot.selfdrive.modeld import precompiled_worker as worker
from openpilot.selfdrive.modeld.generic_model_runtime import host_input_layout


@pytest.mark.parametrize('sha', sorted(wait.PCIE_POLL_RUNTIMES))
@pytest.mark.parametrize('mode', ['ready', 'training', 'stuck', 'read_error'])
def test_pinned_controller_waits_for_link_on_the_same_handle(monkeypatch, sha, mode):
  now, power, polls = [0.], [], []
  monkeypatch.setattr(wait, 'time', SimpleNamespace(monotonic=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s)))

  class Controller:
    def __init__(self):
      # Both pinned Light Speed 2 and Springbok check just once after F3.
      if self.read(0xB450, 1)[0] != 0x78:
        self.set_pcie_power(True)
      if self.read(0xB450, 1)[0] != 0x78:
        raise RuntimeError('link down')

    def set_pcie_power(self, enabled, timeout=10000):
      power.append((enabled, timeout))

    def read(self, address, count):
      assert (address, count) == (0xB450, 1)
      polls.append(now[0])
      if power and mode == 'read_error':
        raise OSError('unplugged')
      return bytes([0x78 if mode == 'ready' or (mode == 'training' and now[0] >= .15) else 0x4C])

  monkeypatch.setitem(sys.modules, 'tinygrad.runtime.support.usb', SimpleNamespace(CustomASM24Controller=Controller))
  original = Controller.set_pcie_power
  assert not wait.configure_pcie_wait({'runtime': {'sha256': 'unknown'}})
  assert Controller.set_pcie_power is original
  for _ in range(2):
    assert wait.configure_pcie_wait({'runtime': {'sha256': sha}})
  if mode == 'stuck':
    with pytest.raises(RuntimeError, match='link down'):
      Controller()
    assert now[0] == pytest.approx(2.) and len(polls) <= 44
  elif mode == 'read_error':
    with pytest.raises(OSError, match='unplugged'):
      Controller()
    assert now[0] == 0.
  else:
    Controller()
    assert now[0] == pytest.approx(.15 if mode == 'training' else 0.)
  assert power == ([] if mode == 'ready' else [(True, 10000)])


def test_startup_warmup_uses_shared_layout_then_clears_every_state():
  specs = {'action_t': ((1, 2), 'float32', 'AMD'), 'traffic_convention': ((1, 2), 'float32', 'AMD'),
           'desire': ((1, 8), 'float32', 'AMD')}
  packed, views, _ = host_input_layout(specs, 48, {})
  shared = np.zeros_like(packed)
  events = []

  def run():
    events.append('run')
    for offset in (0, 36):
      np.testing.assert_array_equal(np.ndarray((3, 3), np.float32, shared, offset), np.eye(3))
    np.testing.assert_allclose(np.ndarray((2,), np.float32, shared, 128), [.2, .2])
    np.testing.assert_allclose(np.ndarray((2,), np.float32, shared, 256), [1., 0.])
    assert not shared[-96:].any()
    return np.array([2.])

  adapter = SimpleNamespace(packed=packed, views=views, run=run, reset_state=lambda: events.append('reset'))
  worker.warm_startup_model(adapter, shared, 1, SimpleNamespace(mark=events.append))
  assert events == ['run', 'reset_state', 'reset']
  assert not shared.any()
  adapter.run = lambda: np.array([np.nan])
  with pytest.raises(ValueError, match='invalid precompiled model output'):
    worker.warm_startup_model(adapter, shared, 1, SimpleNamespace(mark=events.append))


def test_startup_wait_charges_standby_time_and_does_not_consume_first_frame(monkeypatch):
  model = object.__new__(runner.PrecompiledModelState)
  model.process = None
  model.warmup_started, model.first_run = 10., True
  monkeypatch.setattr(runner, 'time', SimpleNamespace(monotonic=lambda: 12.3))
  durations = []
  model._receive = lambda t: durations.append(t) or b'W\n'
  model.finish_startup_warmup()
  model.finish_startup_warmup()
  assert durations == pytest.approx([runner.FIRST_RUN_TIMEOUT - 2.3])
  assert model.first_run


def test_recovery_reset_uses_separate_deadline_and_requires_ack():
  model = object.__new__(runner.PrecompiledModelState)
  model.process = SimpleNamespace(stdin=io.BytesIO())
  model.prev_desire = np.ones(8)
  model.held_output, model.last_good_time = True, 10.
  waits = []
  model._receive = lambda t: waits.append(t) or b'1\n'
  with pytest.raises(RuntimeError, match='invalid eGPU recovery reset'):
    model.reset_after_probe()
  assert model.prev_desire.all() and model.held_output
  model._receive = lambda t: waits.append(t) or b'Z\n'
  model.reset_after_probe()
  assert waits == [5., 5.] and runner.INFERENCE_TIMEOUT == .15
  assert model.process.stdin.getvalue() == b'zz'
  assert not model.prev_desire.any() and not model.held_output and model.last_good_time is None
  model.process = None


@pytest.mark.parametrize('succeeds', [True, False])
def test_only_a_finished_warmup_can_replace_the_ready_standby(succeeds):
  source = Path(__file__).parents[1] / 'modeld.py'
  body = next(n for n in ast.parse(source.read_text()).body if isinstance(n, ast.FunctionDef) and n.name == 'main').body
  start = next(i for i, n in enumerate(body) if isinstance(n, ast.If) and ast.unparse(n.test) == 'usbgpu_model_loaded and precompiled')
  end = next(i for i, n in enumerate(body[start:], start) if isinstance(n, ast.If) and ast.unparse(n.test) == 'model is None')
  flags, queued = {}, []

  def finish():
    if not succeeds:
      raise TimeoutError('precompiled eGPU worker timed out')

  standby = object()
  gpu = SimpleNamespace(finish_startup_warmup=finish)
  env = {'USBGPU': True, 'precompiled': True, 'usbgpu_model_loaded': True, 'usbgpu_load_error': None,
         'small_model': standby, 'model': gpu, 'params': SimpleNamespace(put_bool=flags.__setitem__),
         'queue_usbgpu_error_tmux': lambda *a: queued.append(a), 'cloudlog': SimpleNamespace(exception=lambda *a: None)}
  exec(compile(ast.Module(body=body[start:end+1], type_ignores=[]), str(source), 'exec'), env)
  assert env['model'] is (gpu if succeeds else standby)
  assert flags['UsbGpuActive'] is succeeds
  assert flags.get('UsbGpuStartupFailed', False) is not succeeds
  assert bool(queued) is not succeeds
  assert isinstance(env['usbgpu_load_error'], TimeoutError) is not succeeds


@pytest.mark.parametrize('last,current,advance,measured', [(None, 347, 346, 0), (347, 371, 23, 23), (347, 372, 24, 24),
                                                        (0, 3, 2, 2), (371, 372, 0, 0)])
def test_first_camera_id_preserves_pose_guard_without_hiding_a_real_gap(last, current, advance, measured):
  source = Path(__file__).parents[1] / 'modeld.py'
  equations = [n for n in ast.walk(ast.parse(source.read_text())) if isinstance(n, ast.Assign)
               and ast.unparse(n.targets[0]) in ('vipc_dropped_frames', 'observed_gap')]
  env = {'last_vipc_frame_id': last, 'meta_main': SimpleNamespace(frame_id=current)}
  exec(compile(ast.Module(body=equations, type_ignores=[]), str(source), 'exec'), env)
  assert env['vipc_dropped_frames'] == advance
  assert env['observed_gap'] == measured


@pytest.mark.parametrize('reply', [b'1\n', b'0\n', b'Z\n', b''])
def test_startup_rejects_an_unexpected_reply_and_closes_worker(reply, monkeypatch, tmp_path):
  from openpilot.selfdrive.modeld import precompiled_model
  model = object.__new__(runner.PrecompiledModelState)
  model.warmup_started, model.process, model.pkl_path = runner.time.monotonic(), None, tmp_path / 'model.pkl'
  model._receive = lambda timeout: reply
  events = []
  model.close = lambda: events.append('close')
  monkeypatch.setattr(precompiled_model, 'record_failure', lambda path, exc, phase: events.append(phase))
  with pytest.raises(RuntimeError, match='invalid eGPU startup warmup'):
    model.finish_startup_warmup()
  assert model.failed and events == ['close', 'load']
