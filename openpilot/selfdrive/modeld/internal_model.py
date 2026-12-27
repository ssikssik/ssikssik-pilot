"""Prepare optional K-model Nav independently of the CD210 fallback built by SCons."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import traceback

from openpilot.common import internal_model_catalog as internal
from openpilot.selfdrive.modeld import cheddar_runtime as runtime

ROOT = Path(__file__).resolve().parent


def artifact_for(key):
  return internal.pkl_path(key)


def prepare(key=None, timeout=600):
  key = key or internal.effective_id()
  if key != 'k-model':
    return
  artifact = artifact_for(key)
  from openpilot.selfdrive.modeld.helpers import get_tg_input_devices
  device = get_tg_input_devices('openpilot.selfdrive.modeld.modeld', False)['WARP_DEV']
  if device == 'CPU' and sys.platform != 'darwin':
    device = 'CPU:LLVM'
  identity = hashlib.sha256((device + runtime.RUNTIMES[key].model_sha256).encode())
  for source in (Path(__file__), Path(runtime.__file__), ROOT / 'precompiled_artifact.py',
                 ROOT.parents[1] / 'system/camerad/cameras/nv12_info.py'):
    identity.update(source.read_bytes())
  runtime.ensure_runtime(artifact.parent / '.cheddar-runtime', key)
  marker = artifact.with_suffix('.stamp')
  if artifact.is_file() and marker.is_file() and marker.read_text() == identity.hexdigest():
    return
  env = os.environ | {'DEV': device, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
  if device == 'QCOM':
    env.update(IMAGE='1', FLOAT16='1', NOLOCALS='1', JIT_BATCH_SIZE='0', OPENPILOT_HACKS='1')
  with tempfile.TemporaryDirectory(dir=artifact.parent, prefix=f'.{key}-') as directory:
    output = Path(directory) / artifact.name
    subprocess.run([sys.executable, runtime.__file__, '--kind', key, '--onnx', str(internal.onnx_path(key)),
                    '--output', str(output), '--camera-resolutions', '1928x1208', '1344x760'],
                   env=env, check=True, timeout=timeout)
    output.replace(artifact)
    marker.write_text(identity.hexdigest())


def fall_back(kind):
  """Switch this boot to CD210 after `kind` failed to load. Call from an except block."""
  if kind == internal.FALLBACK:
    return False
  traceback.print_exc()
  internal.mark_failed(kind)
  return internal.effective_id() == internal.FALLBACK


def load_isolated(width, height, artifact, kind, *, allow_fallback):
  from openpilot.selfdrive.modeld.cheddar_model import CheddarModelState
  try:
    return CheddarModelState(width, height, artifact, kind)
  except Exception:
    if not allow_fallback or not fall_back(kind):
      raise
    try:
      artifact.with_suffix('.stamp').unlink(missing_ok=True)
    except OSError:
      traceback.print_exc()
    return None


if __name__ == '__main__':
  try:
    prepare()
  except Exception:
    if not fall_back('k-model'):
      raise
