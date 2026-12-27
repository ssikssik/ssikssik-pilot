#!/usr/bin/env python3
"""Compile a newly chosen internal model while the car is off."""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile

from openpilot.common import internal_model_catalog as I
from openpilot.common import internal_model_switch as switch
from openpilot.common.basedir import BASEDIR
from openpilot.common.file_chunker import get_manifest_path
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

# Cores 4-7 are off while parked, so this is slower than the boot build.
TIMEOUT_S = 45 * 60


def needed():
  return switch.change() == 'preparing'


def _stop(signum, frame):
  # The compiler must be gone before modeld starts. An unfinished target has no
  # manifest or SCons record, so it is built again.
  os.killpg(0, signal.SIGKILL)


def _head():
  return subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=BASEDIR, check=True, capture_output=True, text=True).stdout.strip()


def _scons(key, shims):
  # The recipe pins the compiler to core 7. Changing the recipe would rebuild
  # every device's models, so drop the pin through PATH instead.
  shim = Path(shims) / 'taskset'
  shim.write_text('#!/bin/sh\nshift 2\nexec "$@"\n')
  shim.chmod(0o755)
  env = {name: value for name, value in os.environ.items()
         if name not in ('SSIKSSIK_BUILD_CLOCKS', 'SCONS_CACHE_LOCK_FD', 'BUILD_USB_GPU_MODEL', 'SCONS_PROGRESS')}
  env |= {'PREPARE_INTERNAL_MODEL': key, 'PATH': f"{shims}{os.pathsep}{env['PATH']}"}
  target = os.path.relpath(get_manifest_path(I.pkl_path(key)), BASEDIR)
  subprocess.run(['scons', '-j1', '--cache-populate', target], cwd=BASEDIR, env=env, check=True, timeout=TIMEOUT_S)


def prepare(key, commit):
  # After an update the sources no longer match the running code.
  if not commit or _head() != commit:
    raise RuntimeError('the installed version changed; reboot first')
  if key == 'k-model':
    from openpilot.selfdrive.modeld.internal_model import prepare as prepare_k_model
    for stale in I.ROOT.glob('.k-model-*'):  # left by an interrupted run
      shutil.rmtree(stale, ignore_errors=True)
    prepare_k_model(key, timeout=TIMEOUT_S)
  else:
    with tempfile.TemporaryDirectory() as shims:
      _scons(key, shims)
  if _head() != commit:
    raise RuntimeError('the installed version changed while compiling; reboot first')


def main():
  os.setpgid(0, 0)
  for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(sig, _stop)
  os.nice(10)
  key = I.selected()
  if not needed() or key != I.selected():
    return
  cloudlog.warning(f'preparing internal model {key}')
  try:
    prepare(key, Params().get('GitCommit'))
  except subprocess.TimeoutExpired:
    # The compiler outlives scons. Stop it before `mark` can wait for the web.
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    os.killpg(0, signal.SIGTERM)
    try:
      switch.mark(key, False)
    finally:
      os.killpg(0, signal.SIGKILL)
  except Exception:
    cloudlog.exception(f'internal model {key} could not be prepared; it waits for a reboot')
    switch.mark(key, False)
    return
  switch.mark(key, True)
  cloudlog.warning(f'internal model {key} is ready')


if __name__ == '__main__':
  sys.exit(main())
