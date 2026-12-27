"""Exercise the production PythonProcess without importing device-only services."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock  # noqa: TID251 - use pytest with stdlib call assertions

import pytest


@pytest.fixture
def factories():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  definition = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'PythonProcess')
  default, spawned = Mock(), Mock()
  namespace = {'ManagerProcess': type('Base', (), {'proc': None, 'shutting_down': False}),
               'Process': default, 'get_context': Mock(return_value=SimpleNamespace(Process=spawned)),
               'launcher': Mock(), 'cloudlog': Mock()}
  exec(compile(ast.Module(body=[definition], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace, default, spawned


@pytest.mark.parametrize('spawn', [False, True])
def test_start_uses_selected_context_and_does_not_duplicate_child(factories, spawn):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=spawn)
  process.start()
  process.start()
  selected, unused = (spawned, default) if spawn else (default, spawned)
  selected.assert_called_once_with(name='worker', target=ns['launcher'], args=('worker.module', 'worker'))
  selected.return_value.start.assert_called_once_with()
  unused.assert_not_called()
  if spawn:
    ns['get_context'].assert_called_once_with('spawn')
  else:
    ns['get_context'].assert_not_called()


def test_deferred_and_restart_sensitive_services_select_spawn():
  path = Path(__file__).parents[1] / 'process_config.py'
  calls = [n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
           if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'PythonProcess']
  selected = [n.args[0].value for n in calls if any(k.arg == 'spawn' and ast.literal_eval(k.value) for k in n.keywords)]
  assert selected == ['signalcolord', 'realityviewd', 'qcomgpsd', 'ssikssik_man', 'xiaoge_data', 'ccnc_lane_type', 'obdd']


@pytest.mark.parametrize('legacy_fork', [False, True])
@pytest.mark.parametrize('service', ['ssikssik_man', 'qcomgpsd'])
def test_real_crash_restart_and_supervisor_responsiveness(tmp_path, legacy_fork, service):
  if legacy_fork and not hasattr(os, 'fork'):
    pytest.skip('fork comparison requires POSIX')
  probe = Path(__file__).with_name('process_lifecycle_probe.py')
  result = subprocess.run([sys.executable, str(probe), str(tmp_path), str(int(legacy_fork)), service],
                          capture_output=True, text=True, timeout=20)
  assert result.returncode == 0, result.stdout + result.stderr
  data = json.loads(result.stdout)
  assert data['pids'][0] != data['pids'][1]
  assert data['crash_exitcode'] != 0
  assert data['max_supervision_s'] < 2.0
  assert data['fork_callbacks'] == (2 if legacy_fork else 0)
  assert data['inherited_parent_state'] == [legacy_fork, legacy_fork]
  assert data['stopped']


def test_native_gps_keeps_spawn_and_single_owner(factories):
  ns, default, spawned = factories
  base = Path(__file__).parents[1]
  ns.update(os=os, BASEDIR="/checkout", nativelauncher=Mock(),
            _rust={"qcomgpsd": "rust/bin/sensors/openpilot-qcomgpsd"}, runtime_command=lambda name, path: [path])
  for file, name in (("process.py", "NativeProcess"), ("process_config.py", "rust_process")):
    tree = ast.parse((base / file).read_text())
    node = next(n for n in tree.body if getattr(n, "name", None) == name)
    exec(compile(ast.Module(body=[node], type_ignores=[]), file, "exec"), ns)
  source = ns["PythonProcess"]("qcomgpsd", "module", lambda *_: True, spawn=True)
  native = ns["rust_process"](source)
  assert native.should_run is source.should_run
  assert native.enabled == source.enabled
  native.start()
  native.start()
  spawned.assert_called_once_with(name="qcomgpsd", target=ns["nativelauncher"],
                                  args=(["rust/bin/sensors/openpilot-qcomgpsd"], "/checkout/.", "qcomgpsd"))
  default.assert_not_called()
  control = ns["PythonProcess"]("controlsd", "module", lambda *_: True)
  assert ns["rust_process"](control) is control


@pytest.mark.parametrize("name,cwd", [("loggerd", "openpilot/system/loggerd"), ("bridge", "openpilot/cereal/messaging")])
def test_native_rust_switch_preserves_launch_context(factories, name, cwd):
  ns, default, _ = factories
  base = Path(__file__).parents[1]
  ns.update(os=os, BASEDIR="/checkout", nativelauncher=Mock(), _rust={}, runtime_command=lambda _, path: [path])
  for file, definition in (("process.py", "NativeProcess"), ("process_config.py", "rust_process")):
    node = next(n for n in ast.parse((base / file).read_text()).body if getattr(n, "name", None) == definition)
    exec(compile(ast.Module(body=[node], type_ignores=[]), file, "exec"), ns)
  gate = Mock()
  source = ns["NativeProcess"](name, cwd, ["./" + name], gate, sigkill=True)
  assert ns["rust_process"](source).cmdline == ["./" + name]
  ns["_rust"] = {name: "/checkout/rust/bin/" + name, "camerad": "unexpected"}
  selected = ns["rust_process"](source)
  assert selected.should_run is gate and selected.sigkill
  selected.start()
  default.assert_called_once_with(name=name, target=ns["nativelauncher"],
                                  args=([ns["_rust"][name]], "/checkout/" + cwd, name))
  other = ns["NativeProcess"]("camerad", ".", ["./camerad"], gate)
  assert ns["rust_process"](other).cmdline == ["./camerad"]
