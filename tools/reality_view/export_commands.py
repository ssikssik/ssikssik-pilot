#!/usr/bin/env python3
"""Turns the official Reality View programs (programs_<key>.pkl.zst) into view.bin, which the Rust realityviewd runs.

The pickle holds tinygrad's finished command streams for the comma's graphics chip: a template of the commands and of the kernels' arguments, the
machine code, the weights, and which addresses go where. This tool only writes them down in a plain form. It compiles nothing and needs no comma.
What waits for and signals tinygrad's own timeline is left out, as the Rust device submits and waits itself.

  python3 tools/reality_view/export_commands.py            write view.bin
  python3 tools/reality_view/export_commands.py --check    does view.bin still fit the programs?

The file: MAGIC, u64 length of the JSON head, the head, then the sections that it names (zstd, all of them in one stream).
An address patch is four u32: byte offset | target << 28 , index, addend, 0. Targets: TARGETS."""
import argparse
import hashlib
import json
import os
import pickle
import struct
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REALITY = ROOT / 'openpilot/selfdrive/modeld/parallax/reality'
OUTPUT = REALITY / 'view.bin'
MAGIC = b'RVIEW001'
TARGETS = ('stack', 'dummy', 'border', 'arguments', 'code', 'scratch', 'buffer', 'input')
# packets of the timeline: wait for a value in memory | write one
WAIT_REG_MEM, EVENT_WRITE = 0x3c, 0x46


def load():
  """the pickled view. No graphics chip is needed: its buffers are plain memory here"""
  sys.path.insert(0, str(ROOT))
  from openpilot.selfdrive.modeld.parallax.reality import programs
  os.environ.update(programs.GPU_ENV | {'DEV': 'CPU'})
  programs.activate(Path(tempfile.mkdtemp(prefix='reality_view_')))
  from tinygrad import device
  import zstandard
  own = device._Device.__getitem__
  device._Device.__getitem__ = lambda self, name: own(self, 'CPU' if name.split(':')[0] == 'QCOM' else name)
  with open(programs.file(), 'rb') as f:
    return pickle.load(zstandard.ZstdDecompressor().stream_reader(f)), programs.key()


def packets(words):
  """(first word, end, opcode or register, is it a command)"""
  i = 0
  while i < len(words):
    h = words[i]
    if h >> 28 == 7:
      n, what = h & 0x3fff, (h >> 16 & 0x7f, True)
    elif h >> 28 == 4:
      n, what = h & 0x7f, (h >> 8 & 0x3ffff, False)
    else:
      raise ValueError(f"no packet at {i}: {h:#x}")
    yield i, i + n + 1, *what
    i += n + 1
  assert i == len(words)


class Export:
  def __init__(self, view):
    from tinygrad.uop.ops import Ops
    self.Ops, self.view = Ops, view
    self.data, self.code, self.code_at = bytearray(), bytearray(), {}
    self.buffers, self.buffer_of, self.scratch, self.stack = [], {}, 0, 4096

  def add(self, data):
    self.data += b'\0' * (-len(self.data) % 16)
    at = len(self.data)
    self.data += data
    return [at, len(data)]

  def buffer(self, uop):
    """number of a buffer that stays, with what is in it"""
    b = uop.arg.buffer.buffer if hasattr(uop.arg.buffer, 'buffer') else uop.arg.buffer
    assert b.base is None or b.base is b, 'a view of another buffer'
    if id(b) not in self.buffer_of:
      self.buffer_of[id(b)] = len(self.buffers), b
      self.buffers.append({'bytes': b.nbytes})
    return self.buffer_of[id(b)][0]

  def tensor(self, t):
    from tinygrad.uop.ops import Ops
    u = t.uop
    while u.op is Ops.RESHAPE:
      u = u.src[0]
    assert u.op is Ops.BUFFER, u.op
    return self.buffer(u)

  def place(self, u):
    """a view -> what it is a view of, byte offset"""
    Ops, at = self.Ops, 0
    while True:
      if u.op in (Ops.AFTER, Ops.BITCAST, Ops.RESHAPE):
        u = u.src[0]
      elif u.op is Ops.SHRINK:
        assert len(u.src) == 3 and u.src[1].op is Ops.CONST
        at += u.src[1].arg * u.dtype.itemsize
        u = u.src[0]
      else:
        assert u.op in (Ops.ALLOC, Ops.EXTERN, Ops.PARAM), u.op
        return u, at

  def number(self, u):
    if u.op is self.Ops.CAST:
      u = u.src[0]
    assert u.op is self.Ops.CONST, u.op
    return u.arg

  def address(self, u):
    """-> what, byte offset, for an address"""
    add = 0
    while u.op is self.Ops.ADD:
      add, u = add + self.number(u.src[1]), u.src[0]
    assert u.op is self.Ops.GETADDR, u.op
    what, at = self.place(u.src[0])
    return what, at + add

  def written_at_run(self, call):
    """what the small host program of a call writes before each run: buffer -> [(byte offset, bytes, address or None for the timeline's number)]"""
    Ops, args, out = self.Ops, call.src[1:], {}

    def value(u, now):
      if u.op is Ops.CONST:
        return u.arg
      if u.op is Ops.RANGE:
        return now[u]
      if u.op in (Ops.CAST, Ops.AFTER):
        return value(u.src[0], now)
      if u.op is Ops.ADD:
        a, b = value(u.src[0], now), value(u.src[1], now)
        return a + b if isinstance(a, int) and isinstance(b, int) else ('number',)
      if u.op is Ops.SHR:
        a, b = value(u.src[0], now), value(u.src[1], now)
        if isinstance(a, int):
          return a >> b
        assert a[0] == 'argument' and b == 32
        return 'upper', a[1]
      assert u.op is Ops.LOAD and u.src[0].op is Ops.INDEX, u.op
      view, i = u.src[0].src[0], value(u.src[0].src[1], now)
      root = view
      while root.op in (Ops.BITCAST, Ops.AFTER):
        root = root.src[0]
      if root.op is Ops.BINARY:
        return struct.unpack_from('<I', root.arg, 4 * i)[0]
      if root.op is Ops.PARAM and root.arg.name == 'args':
        return ('argument', i) if view.dtype.itemsize == 8 else ('number',)
      assert args[root.arg.slot].arg.name == 'timeline'
      return 'number',

    for u in call.src[0].src[0].toposort(gate=lambda u: u.op is not Ops.PROGRAM):
      if u.op is not Ops.STORE or u.src[0].op is not Ops.INDEX:
        continue
      root, view = u.src[0].src[0], u.src[0].src[0]
      while root.op in (Ops.BITCAST, Ops.AFTER):
        root = root.src[0]
      assert root.op is Ops.REFPARAM, root.op
      to = args[root.arg.slot]
      if to.arg.name not in ('cmdbuf_compute_0', 'kernargs_compute_0'):
        continue
      loops, size = [r for r in u.toposort(gate=lambda x: x.op is not Ops.AFTER) if r.op is Ops.RANGE], view.dtype.itemsize
      assert len(loops) <= 1
      for i in range(value(loops[0].src[0], {}) if loops else 1):
        now = {loops[0]: i} if loops else {}
        out.setdefault(to, []).append((value(u.src[0].src[1], now) * size, size, value(u.src[1], now)))
    whole = {}
    for to, writes in out.items():
      half = {at: (size, v) for at, size, v in writes}
      assert len(half) == len(writes)
      for at, (size, v) in sorted(half.items()):
        if v == ('number',):
          assert size == 4
          whole.setdefault(to, []).append((at, 4, None))
        elif v[0] == 'argument':
          assert size == 8 or half[at + 4] == (4, ('upper', v[1]))
          whole.setdefault(to, []).append((at, 8, args[v[1]]))
        else:
          assert size == 4 and half[at - 4] == (4, ('argument', v[1]))
    return whole

  def part(self, after, inputs, externs, scratch):
    call = after.src[0]
    from tinygrad.uop.ops import UOp
    Ops = self.Ops
    whole, patches = {}, {}
    for u in UOp.sink(*after.src[1:]).toposort():
      if u.op is not Ops.STORE:
        continue
      to = u.src[0]
      if u.src[1].op is Ops.BINARY and to.op is Ops.ALLOC:
        assert whole.setdefault(to, u.src[1].arg) == u.src[1].arg
      elif to.op is Ops.INDEX:
        what, at = self.place(to.src[0])
        size = to.src[0].dtype.itemsize
        assert len(to.src) == 2 and len(to.src[1].src) == len(u.src[1].src)
        for i, value in zip(to.src[1].src, u.src[1].src, strict=True):
          patches.setdefault(what, []).append((at + self.number(i) * size, size, value))
    named = {n: [u for u in whole if u.arg.name == n] for n in ('cmdbuf_compute_0', 'kernargs_compute_0')}
    (commands,), (arguments,) = named.values()
    for to, writes in self.written_at_run(call).items():
      patches.setdefault(to, []).extend(writes)
    for u in whole:
      if u.arg.name == 'program' and u not in self.code_at:
        code = whole[u]
        same = hashlib.sha256(code).digest()
        if same not in self.code_at:
          self.code += b'\0' * (-len(self.code) % 256)   # the chip loads code in units of 128 bytes
          self.code_at[same] = len(self.code)
          self.code += code
        self.code_at[u] = self.code_at[same]

    def resolved(target):
      out, timeline = [], []
      for at, size, value in patches.get(target, []):
        if value is None:
          timeline.append(at)
          continue
        what, add = self.address(value)
        assert size == 8 and at % 4 == 0
        assert whole[target][at:at + 8] == bytes(8), 'a place that is not empty'
        name = what.arg.name
        if what.op is Ops.EXTERN and name == 'timeline':
          timeline.append(at)
          continue
        if what.op is Ops.EXTERN and name is not None:
          kind, index = {'stack': 'stack', 'dummy': 'dummy', 'border_color': 'border'}[name], 0
          assert add == 0
          if kind == 'stack':
            self.stack = max(self.stack, what.nbytes())
        elif what.op is Ops.PARAM or what.op is Ops.EXTERN:
          slot = what.arg.slot
          assert (what.op is Ops.PARAM) == (slot < inputs)
          kind, index = ('input', slot) if slot < inputs else ('buffer', self.buffer(externs[slot - inputs]))
          if kind == 'buffer':
            assert add < self.buffers[index]['bytes']
        elif what is arguments:
          kind, index = 'arguments', 0
          assert add < len(whole[arguments])
        elif name == 'program':
          kind, index, add = 'code', 0, self.code_at[what] + add
        else:
          assert name is None
          kind, index, add = 'scratch', 0, scratch[what] + add
        out.append((at, TARGETS.index(kind), index, add))
      return sorted(out), sorted(set(timeline))

    words = struct.unpack(f'<{len(whole[commands]) // 4}I', whole[commands])
    places, timeline = resolved(commands)
    kept, moved, kernels = [], {}, 0
    for first, end, what, command in packets(words):
      if any(4 * first <= at < 4 * end for at in timeline):
        assert command and what in (WAIT_REG_MEM, EVENT_WRITE), 'only waits and signals know the timeline'
        assert not any(4 * first <= p[0] < 4 * end for p in places)
        continue
      assert not (command and what == WAIT_REG_MEM)
      kernels += command and what == 0x31
      for i in range(first, end):
        moved[4 * i] = 4 * (len(kept) + i - first)
      kept += words[first:end]
    places = [(moved[at], *rest) for at, *rest in places]
    argument_places, none = resolved(arguments)
    assert not none
    self.verify(kept, {p[0]: p for p in places}, len(whole[arguments]))
    pack = lambda patches: b''.join(struct.pack('<4I', at | kind << 28, index, add, 0) for at, kind, index, add in patches)
    return {'commands': self.add(struct.pack(f'<{len(kept)}I', *kept)), 'arguments': self.add(whole[arguments]), 'kernels': kernels,
            'command_patches': self.add(pack(places)), 'argument_patches': self.add(pack(argument_places))}

  def verify(self, words, places, size):
    """every address that a packet needs is patched, with a target that makes sense, and nothing else is"""
    seen, load = set(), 0x34
    code, stack, dummy, border, arguments = (TARGETS.index(n) for n in ('code', 'stack', 'dummy', 'border', 'arguments'))
    registers = {0xa9b0: ((5, code), (8, stack)), 0xa9e2: ((1, arguments),), 0xb180: ((1, border),), 0xa9e6: ((1, arguments),), 0xa9f2: ((1, arguments),)}
    for first, _, what, command in packets(words):
      if command and what == load:
        need = (2, code if words[first + 1] >> 18 & 15 == 13 and words[first + 1] >> 14 & 3 == 0 else arguments),
        if need[0][1] == arguments:   # what it loads lies inside
          units, kind = words[first + 1] >> 22, (words[first + 1] >> 14 & 3, words[first + 1] >> 18 & 15)
          unit = {(1, 13): 16, (0, 5): 16, (1, 5): 64, (3, 13): 64}[kind]
          assert places[4 * (first + 2)][3] + units * unit <= size
      elif command and what == EVENT_WRITE and words[first + 1] == 4:
        need = (2, dummy),
      else:
        need = () if command else registers.get(what, ())
      for at, kind in need:
        assert places[4 * (first + at)][1] == kind, (what, at)
        seen.add(4 * (first + at))
    assert seen == set(places)

  def run(self, key):
    view, Ops, stages = self.view, self.Ops, {}
    for name, stage in view.stages.items():
      jit = stage.captured
      inputs = len(jit.expected_input_info)
      assert not jit.var_vals and jit.expected_names == list(range(len(jit.expected_names)))   # those of a list come last
      scratch, at = {}, 0
      for u in jit._linear.toposort():
        if u.op is Ops.ALLOC and u.arg.name is None:
          scratch[u] = at
          at += u.nbytes()
          assert u.nbytes() % 64 == 0
      self.scratch = max(self.scratch, at)
      parts = [self.part(call, inputs, jit._externs, scratch) for call in jit._linear.src]
      for i, part in enumerate(parts):
        part['ms'] = view.ms.get((name, i), 1.)
      ret = jit.ret if isinstance(jit.ret, (list, tuple)) else [] if jit.ret is None else [jit.ret]
      sizes = {u.arg.slot: u.nbytes() for u in jit._linear.toposort() if u.op is Ops.PARAM and u.arg.name is None and u.arg.slot >= 0}
      stages[name] = {'inputs': [sizes[i] for i in range(inputs)], 'outputs': [self.tensor(t) for t in ret], 'parts': parts}
    outputs = {b for s in stages.values() for b in s['outputs']}
    for i, b in self.buffer_of.values():
      data = bytes(b.as_memoryview()) if b.is_allocated() else b''
      if any(data) and i not in outputs:
        self.buffers[i]['data'] = self.add(data)
    conf = {k: getattr(view, k) for k in ('nx', 'car_x', 'road_nx', 'road_back', 'far_clear', 'c', 'c_ring', 'c_road', 'c_look', 'looks', 'kept', 'first',
                                          'road_first', 'columns', 'rows', 'cols', 'own_rays', 'front')}
    conf['wide'] = view.wide
    conf |= {k: getattr(view, k).tolist() for k in ('box', 'own_box', 'crops')}
    assert conf['front'] and conf['looks']
    code = self.add(bytes(self.code))
    return {'key': key, 'conf': conf, 'stages': stages, 'buffers': self.buffers, 'code': code, 'scratch': self.scratch, 'stack': self.stack,
            'bytes': len(self.data)}


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('--check', action='store_true')
  parser.add_argument('--output', type=Path, default=OUTPUT)
  args = parser.parse_args()
  import zstandard
  view, key = load()
  export = Export(view)
  head = export.run(key)
  head['sha256'] = hashlib.sha256(export.data).hexdigest()
  text = json.dumps(head, separators=(',', ':'), sort_keys=True).encode()
  if args.check:
    old = args.output.read_bytes()
    n, = struct.unpack('<Q', old[8:16])
    if old[:8] != MAGIC or old[16:16 + n] != text:
      sys.exit('view.bin does not fit the programs')
    return
  args.output.write_bytes(MAGIC + struct.pack('<Q', len(text)) + text + zstandard.ZstdCompressor(level=19).compress(bytes(export.data)))
  print(args.output, args.output.stat().st_size, {k: head[k] for k in ('key', 'conf', 'scratch', 'stack', 'bytes')})


if __name__ == '__main__':
  main()
