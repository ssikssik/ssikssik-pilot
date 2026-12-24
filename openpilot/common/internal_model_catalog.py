"""Internal policy preference, frozen before build and inference for one boot."""
from pathlib import Path
from openpilot.common import big_model_catalog as C, model_policy

DEFAULT = 'scarab'
MODELS = C.INTERNAL
FALLBACK = 'cd210'  # always built, used for the rest of a boot when the chosen model cannot load
# Scarab was saved as 'springbock' before it was told apart from the eGPU Springbok model.
LEGACY_IDS = {'springbock': 'scarab'}
ROOT = Path(__file__).resolve().parents[1] / 'selfdrive/modeld/models'
ONNX_FILES = {'cd210': 'driving_cd210.onnx', 'cheddar': 'driving_supercombo.onnx', 'scarab': 'driving_scarab.onnx',
              'dtr6': 'driving_dtr6.onnx', 'k-model': 'k-model.onnx'}
PKL_FILES = {key: filename.removesuffix('.onnx') + '_tinygrad.pkl' for key, filename in ONNX_FILES.items()}
PKL_FILES['cheddar'] = 'driving_tinygrad.pkl'


def _read(name):
  value = C.read_json(C.storage() / name)
  key = value.get('selected')
  if isinstance(key, str) and key in LEGACY_IDS:
    value = {**value, 'selected': LEGACY_IDS[key]}
  return value


def selected():
  return model_policy.pick(_read('internal-selection.json'), MODELS, DEFAULT)


def effective_id():
  return model_policy.pick(_read('internal-boot-selection.json'), MODELS, DEFAULT, C.boot_id())


def failed():
  value = C.read_json(C.storage() / 'internal-boot-selection.json')
  return value.get('boot') == C.boot_id() and value.get('failed') is True


@C.synchronized
def freeze_boot():
  path = C.storage() / 'internal-boot-selection.json'
  value = _read('internal-boot-selection.json')
  if model_policy.pick(value, MODELS, boot=C.boot_id()) is None:
    C.atomic_json(path, {'boot': C.boot_id(), 'selected': selected()})
  return effective_id()


@C.synchronized
def select(key):
  key = LEGACY_IDS.get(key, key) if isinstance(key, str) else key
  if model_policy.pick({'selected': key}, MODELS) is None:
    raise ValueError('unknown internal model')
  C.atomic_json(C.storage() / 'internal-selection.json', {'selected': key})


@C.synchronized
def mark_failed(key=None):
  # Never retry a model that failed to load on every modeld restart during this boot.
  path = C.storage() / 'internal-boot-selection.json'
  value = _read('internal-boot-selection.json')
  current = value.get('selected')
  if value.get('boot') == C.boot_id() and current in MODELS and current != FALLBACK and (key is None or current == key):
    C.atomic_json(path, {**value, 'selected': FALLBACK, 'failed': True, 'failed_model': current})


def onnx_path(key=None):
  return ROOT / ONNX_FILES[effective_id() if key is None else key]


def pkl_path(key=None):
  return ROOT / PKL_FILES[effective_id() if key is None else key]


def status():
  current, pending = effective_id(), selected()
  return {'models': [{'id': key, 'name': name} for key, name in MODELS.items()],
          'effective': current, 'selected': pending, 'reboot_required': current != pending,
          'failed': failed()}
