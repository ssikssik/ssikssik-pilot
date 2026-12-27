import os
import signal
import subprocess
import sys
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.common import big_model_catalog as C, internal_model_catalog as I, internal_model_switch as S
from openpilot.selfdrive.modeld import internal_model, model_library, prepare_internal as P
from openpilot.system.manager import manager, process_config


@pytest.fixture
def store(tmp_path, monkeypatch):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(C, 'boot_id', lambda: 'boot-one')
  I.freeze_boot()
  S.reset()
  return tmp_path


def test_choice_applies_in_the_same_boot_once_prepared(store):
  assert S.change() == '' and not S.apply()
  I.select('cheddar')
  assert S.change() == 'preparing' and P.needed()
  assert not S.apply() and I.effective_id() == I.DEFAULT
  S.mark('cheddar', True)
  status = model_library.status()
  assert status['internal_selection']['change'] == 'ready' and not status['reboot_required']
  assert not P.needed()
  assert S.apply() and I.effective_id() == 'cheddar'
  assert not S.apply() and S.change() == ''
  I.select(I.DEFAULT)  # built for this boot
  assert S.apply() and I.effective_id() == I.DEFAULT
  I.select('cd210')  # always built
  assert S.apply() and I.effective_id() == 'cd210'


def test_failures_wait_for_a_reboot(store, monkeypatch):
  I.select('dtr6')
  S.mark('dtr6', False)
  assert S.change() == 'reboot' and not P.needed() and not S.apply()
  assert model_library.status()['reboot_required']
  I.select('cheddar')
  S.mark('cheddar', True)
  assert S.apply()
  I.mark_failed('cheddar')  # modeld could not load it
  assert S.change() == 'reboot' and not S.apply()
  assert I.effective_id() == 'cd210' and I.failed()
  I.select('cd210')
  assert not S.apply(), 'CD210 is already running'
  assert not I.failed()
  # A real reboot forgets both and tries the saved choice again.
  I.select('dtr6')
  monkeypatch.setattr(C, 'boot_id', lambda: 'boot-two')
  assert S.change() == 'reboot' and not S.apply(), 'not frozen yet'
  I.freeze_boot()
  S.reset()
  assert I.effective_id() == 'dtr6' and S.change() == ''


def test_manager_restart_forgets_what_older_code_prepared(store):
  I.select('cheddar')
  S.mark('cheddar', True)
  S.reset()
  assert S.change() == 'preparing'


@pytest.mark.parametrize('ready', [1, [{}], None, 'cheddar', {'cheddar': 1}])
def test_a_damaged_record_is_ignored(store, ready):
  I.select('cheddar')
  C.atomic_json(store / S.RECORD, {'boot': 'boot-one', 'ready': ready, 'failed': ready})
  assert S.change() == 'preparing' and not S.apply()
  S.mark('cheddar', True)
  assert S.apply()


class SM(dict):
  def __init__(self, *, updated=True, valid=True, model=True, jetlink=False, gear='park', enabled=False):
    super().__init__(modelV2=NS(jetlinkBig=jetlink), selfdriveState=NS(enabled=enabled, active=enabled),
                     carState=NS(canValid=True, gearShifter=gear, standstill=True))
    self.updated = {'deviceState': updated}
    self.valid = {'deviceState': valid, 'modelV2': model, 'carState': True, 'selfdriveState': True}
    self.alive = {'modelV2': model, 'carState': True, 'selfdriveState': True}


def params(**on):
  return NS(get_bool=lambda key: on.get(key, False))


@pytest.mark.parametrize('sm, on, started, parked, applied, restart', [
  (SM(), {}, False, False, True, False),
  (SM(updated=False), {}, False, False, False, False),
  (SM(valid=False), {}, False, False, False, False),
  (SM(model=False), {'UsbGpuActive': True}, False, False, True, False),
  (SM(), {}, True, True, True, True),
  (SM(), {}, True, False, False, False),
  (SM(gear='drive'), {}, True, True, False, False),
  (SM(enabled=True), {}, True, True, False, False),
  (SM(model=False), {}, True, True, False, False),
  (SM(jetlink=True), {}, True, True, False, False),
  (SM(), {'UsbGpuActive': True}, True, True, False, False),
  (SM(), {'UsbGpuLoading': True}, True, True, False, False),
])
def test_manager_switches_only_when_off_or_parked_on_the_internal_model(store, monkeypatch, sm, on, started, parked, applied, restart):
  I.select('cheddar')
  S.mark('cheddar', True)
  monkeypatch.setattr(manager, 'in_park', lambda: parked)
  assert manager.switch_internal_model(sm, params(**on), started, not started) is restart
  assert (I.effective_id() == 'cheddar') is applied


def test_ignition_on_without_the_driving_processes_is_not_off(store):
  I.select('cd210')
  assert not manager.switch_internal_model(SM(gear='drive'), params(), False, False)
  assert I.effective_id() == I.DEFAULT


@pytest.mark.parametrize('alive, valid, pandas, reported', [
  (True, True, ['tres'], True), (True, True, ['unknown', 'tres'], True), (True, True, ['unknown'], False), (True, True, [], False),
  (False, True, ['tres'], False), (True, False, ['tres'], False),
])
def test_an_unknown_ignition_is_not_off(alive, valid, pandas, reported):
  sm = type('SubMaster', (dict,), {})(pandaStates=[NS(pandaType=getattr(log.PandaState.PandaType, p)) for p in pandas])
  sm.alive, sm.valid = {'pandaStates': alive}, {'pandaStates': valid}
  assert manager.panda_reported(sm) is reported


def test_manager_never_waits_for_the_web(store):
  I.select('cd210')
  held = subprocess.Popen([sys.executable, '-c', f'''
import fcntl, sys
f = open({str(store / '.library.lock')!r}, 'a')
fcntl.flock(f, fcntl.LOCK_EX)
print('held', flush=True)
sys.stdin.read()'''], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
  assert held.stdout.readline() == 'held\n'
  assert not S.apply()
  held.communicate('')
  assert S.apply()


def test_manager_survives_a_broken_store(store, monkeypatch):
  def broken():
    raise OSError('read-only')
  monkeypatch.setattr(S, 'apply', broken)
  assert manager.switch_internal_model(SM(), params(), False, True) is False


def test_preparation_runs_only_with_the_car_off(store):
  assert not process_config.prepare_internal_model(False, None, None)
  I.select('cheddar')
  assert process_config.prepare_internal_model(False, None, None)
  assert not process_config.prepare_internal_model(True, None, None)


def test_prepare_builds_only_the_selected_target(store, monkeypatch):
  calls = []
  def run(cmd, env=None, **kwargs):
    if cmd[0] == 'git':
      return NS(stdout='abc\n')
    calls.append((cmd, env))
    # The recipe's core pin is dropped, the command after it runs.
    out = subprocess.check_output(['taskset', '-c', '7', 'echo', 'a b'], env=env, text=True)
    assert out == 'a b\n'
  real = subprocess.run
  monkeypatch.setattr(P, 'subprocess', NS(run=run, TimeoutExpired=subprocess.TimeoutExpired))
  monkeypatch.setenv('SSIKSSIK_BUILD_CLOCKS', '1')
  P.prepare('cheddar', 'abc')
  (cmd, env), = calls
  assert cmd == ['scons', '-j1', '--cache-populate', 'openpilot/selfdrive/modeld/models/driving_tinygrad.pkl.chunkmanifest']
  assert env['PREPARE_INTERNAL_MODEL'] == 'cheddar' and 'SSIKSSIK_BUILD_CLOCKS' not in env
  prepared = []
  monkeypatch.setattr(internal_model, 'prepare', lambda key, timeout: prepared.append(key))
  P.prepare('k-model', 'abc')
  assert prepared == ['k-model'] and len(calls) == 1
  for commit in ('old', None):
    with pytest.raises(RuntimeError):
      P.prepare('cheddar', commit)
  assert len(calls) == 1 and subprocess.run is real


@pytest.mark.parametrize('error', [None, RuntimeError('compiler')])
def test_prepare_records_the_result(store, monkeypatch, error):
  def prepare(key, commit):
    if error:
      raise error
  monkeypatch.setattr(P, 'prepare', prepare)
  monkeypatch.setattr(P, 'Params', lambda: NS(get=lambda key: 'abc'))
  monkeypatch.setattr(P.os, 'setpgid', lambda *a: None)
  monkeypatch.setattr(P.os, 'nice', lambda n: None)
  monkeypatch.setattr(P.signal, 'signal', lambda *a: None)
  I.select('cheddar')
  P.main()
  assert S.change() == ('reboot' if error else 'ready')


@pytest.mark.skipif(os.name == 'nt', reason='process groups')
def test_ignition_kills_the_whole_compiler_tree(store, tmp_path):
  I.select('cheddar')
  child = tmp_path / 'child.pid'
  code = f"""
import subprocess
from types import SimpleNamespace as NS
from openpilot.common import big_model_catalog as C
C.boot_id = lambda: 'boot-one'
from openpilot.selfdrive.modeld import prepare_internal as P
P.Params = lambda: NS(get=lambda key: 'abc')
P.prepare = lambda key, commit: subprocess.run(['sh', '-c', 'echo $$ > {child}; sleep 60; true'])
P.main()
"""
  proc = subprocess.Popen([sys.executable, '-c', code], env=os.environ.copy())
  deadline = time.monotonic() + 30
  while not (child.exists() and child.read_text().strip()):
    assert proc.poll() is None and time.monotonic() < deadline
    time.sleep(0.05)
  assert os.getpgid(proc.pid) == proc.pid
  os.killpg(proc.pid, signal.SIGINT)
  assert proc.wait(5) == -signal.SIGKILL
  time.sleep(0.2)
  with pytest.raises(ProcessLookupError):
    os.kill(int(child.read_text()), 0)
  assert S.change() == 'preparing', 'tried again after the next ignition-off'


@pytest.mark.skipif(os.name == 'nt', reason='process groups')
def test_a_timeout_stops_the_compiler_before_waiting_for_the_web(store):
  I.select('cheddar')
  code = """
import subprocess
from types import SimpleNamespace as NS
from openpilot.common import big_model_catalog as C
C.boot_id = lambda: 'boot-one'
from openpilot.selfdrive.modeld import prepare_internal as P
P.Params = lambda: NS(get=lambda key: 'abc')
def prepare(key, commit):
  P.compiler = subprocess.Popen(['sleep', '60'])
  raise subprocess.TimeoutExpired('scons', 1)
P.prepare = prepare
mark = P.switch.mark
def checked_mark(key, ok):
  assert P.compiler.wait(5) == -15
  mark(key, ok)
P.switch.mark = checked_mark
P.main()
"""
  proc = subprocess.run([sys.executable, '-c', code], env=os.environ.copy(), timeout=30)
  assert proc.returncode == -signal.SIGKILL
  assert S.change() == 'reboot'
