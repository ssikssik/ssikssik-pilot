"""The view's net with its programs made, kept in a file. Making them takes 7 minutes and much memory on a comma, so only those that come with the code are
used: they fit this net, its weights and the bundled tinygrad they were made with. When one of them changed, there is no view"""
import functools
import hashlib
import importlib.util
import pickle
from pathlib import Path

import zstandard

WEIGHTS = Path(__file__).with_name('view.npz')
# SPLIT_REDUCEOP: else reading a table of more than 32768 rows takes ten times the memory
GPU_ENV = {'DEV': 'QCOM', 'FLOAT16': '1', 'IMAGE': '1', 'NOLOCALS': '1', 'SPLIT_REDUCEOP': '0', 'OPENPILOT_HACKS': '1'}
RUNTIME_FOLDER = Path('/data/reality_view')   # the bundled tinygrad, unpacked


@functools.cache
def key() -> str:
  """of this net, its weights and the tinygrad that an import finds: programs of another key do not fit"""
  tinygrad = Path(importlib.util.find_spec('tinygrad').origin).parent
  digest = hashlib.sha256(repr(GPU_ENV).encode())
  for p in (WEIGHTS, *(Path(__file__).with_name(name) for name in ('net.py', 'lens.py', 'pose.py')), *sorted(tinygrad.rglob('*.py'))):
    digest.update(p.read_bytes())
  return digest.hexdigest()[:16]


def activate(folder=RUNTIME_FOLDER):
  """the tinygrad that the programs were made with, for this process alone"""
  from openpilot.selfdrive.modeld.cheddar_runtime import SPRINGBOCK, activate
  return activate(folder, SPRINGBOCK)


def file() -> Path:
  path = WEIGHTS.with_name(f'programs_{key()}.pkl.zst')
  if not path.exists():
    raise FileNotFoundError(f"no programs for {key()}")
  return path


def in_turns(view, turn):
  """from now on each part of a stage's programs runs inside of turn(its stage, its place in it)"""
  from tinygrad.engine import jit
  run_all, cut = jit.run_linear, {}

  def run_each(linear, *args, **kwargs):
    if id(linear) not in cut:
      cut[id(linear)] = linear, [linear.replace(src=(call,)) for call in linear.src]
    for i, one in enumerate(cut[id(linear)][1]):
      with turn((view.stage, i)):
        run_all(one, *args, **kwargs)
  jit.run_linear = run_each


def share_scratch(view):
  """tinygrad gives each jit its own memory for what lies between its programs. The view's stages run one after the other, so one piece is enough"""
  from tinygrad.device import Buffer
  from tinygrad.dtype import dtypes
  from tinygrad.uop.ops import Ops, UOp
  jits = [stage.captured for stage in view.stages.values()]
  scratch = [[u for u in jit._linear.toposort() if u.op is Ops.ALLOC and u.arg.name is None] for jit in jits]
  sizes = [sum(u.nbytes() for u in own) for own in scratch]
  one = Buffer(jits[0]._externs[0].device, max(sizes)).allocate()
  for jit, own in zip(jits, scratch, strict=True):
    start, inputs, names, parts = 0, len(jit.expected_input_info) + len(jit._externs), {}, []
    for u in own:
      assert u.dtype == dtypes.int8
      parts.append(UOp.from_buffer(one.view(u.nbytes(), start), dtypes.int8))
      names[u] = parts[-1].as_extern(inputs + len(names))
      start += u.nbytes()
    jit._linear = jit._linear.substitute(names, walk=True)
    jit._externs += tuple(parts)


def load():
  with open(file(), 'rb') as f:
    view = pickle.load(zstandard.ZstdDecompressor().stream_reader(f))
  share_scratch(view)
  view.forget()   # tinygrad: a loaded memory does not fit the programs, a new one does
  return view
