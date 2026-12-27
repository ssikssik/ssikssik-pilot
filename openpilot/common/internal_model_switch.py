"""Apply a saved internal model within the same boot.

The model is frozen in internal-boot-selection.json. The manager moves it to the
saved choice while the car is off, or in Park on the internal model. A modeld
restart on its own never picks up a pending choice.
"""
from openpilot.common import big_model_catalog as C
from openpilot.common import internal_model_catalog as I

# Models whose artifact matches the running code. Reset at every manager start.
RECORD = 'internal-prepared.json'


def _record():
  value = C.read_json(C.storage() / RECORD)
  if value.get('boot') != C.boot_id():
    return {'ready': [], 'failed': []}
  # A damaged record counts as empty: this runs in the manager loop.
  return {key: [m for m in I.MODELS if isinstance(value.get(key), list) and m in value[key]] for key in ('ready', 'failed')}


def _write(record):
  C.atomic_json(C.storage() / RECORD, {'boot': C.boot_id(), **record})


@C.synchronized
def reset():
  """The boot build covers the frozen model and CD210 only."""
  _write({'ready': [I.effective_id()], 'failed': []})


@C.synchronized
def mark(key, ok):
  record = _record()
  for name in record:
    record[name] = [m for m in record[name] if m != key]
  record['ready' if ok else 'failed'].append(key)
  _write(record)


def change():
  """'' (nothing pending), 'preparing', 'ready' or 'reboot'."""
  want = I.selected()
  if want == I.effective_id():
    return ''
  frozen, record = C.read_json(C.storage() / 'internal-boot-selection.json'), _record()
  # A model that could not be prepared or loaded waits for the next boot.
  if frozen.get('boot') != C.boot_id() or want in record['failed'] or (I.failed() and frozen.get('failed_model') == want):
    return 'reboot'
  return 'ready' if want == I.FALLBACK or want in record['ready'] else 'preparing'


def _due():
  want = I.selected()
  # CD210 chosen after another model failed: same model, but no longer a failure.
  return change() == 'ready' or (I.failed() and want == I.effective_id())


def _apply():
  # Never wait in the manager loop. The next pass checks the car again.
  import fcntl
  with (C.storage() / '.library.lock').open('a') as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      return False
    return _apply_locked()


def _apply_locked():
  # The web may have saved another choice, or modeld a failure.
  if not _due():
    return False
  want, changed = I.selected(), I.selected() != I.effective_id()
  C.atomic_json(C.storage() / 'internal-boot-selection.json', {'boot': C.boot_id(), 'selected': want})
  return changed


def apply():
  """Returns whether a running modeld has to restart. The caller decides when that is safe."""
  return _due() and _apply()


def parked(sm):
  """What the car reports now. The shared Park stamp outlives a shift by up to 500 ms."""
  if not all(sm.alive[s] and sm.valid[s] for s in ('carState', 'selfdriveState')):
    return False
  car, state = sm['carState'], sm['selfdriveState']
  return car.canValid and car.gearShifter == 'park' and car.standstill and not (state.enabled or state.active)


def internal_alone(sm, params):
  """modeld publishes from the comma's own model: no eGPU, and no Jetson answering."""
  return (not params.get_bool('UsbGpuActive') and not params.get_bool('UsbGpuLoading') and
          sm.alive['modelV2'] and sm.valid['modelV2'] and not sm['modelV2'].jetlinkBig)
