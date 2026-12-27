#!/usr/bin/env python3
"""Writes down what the official View (net.py) gives to each of its stages on a made-up drive, for the test of the Rust one.
Its stages do not run here. Of each array: length, sum, sum of squares and a few of its numbers.

  python3 tools/reality_view/record_reference.py      write rust/crates/reality-view/tests/reference.json"""
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / 'rust/crates/reality-view/tests/reference.json'
OUTPUTS = {'after': 2, 'lift': 2, 'think': 2, 'solid': 3, 'own': 2, 'join': 2, 'aim': 3, 'look_up': 3, 'tell': 3, 'up_1': 2}


def short(a):
  a = np.asarray(a).ravel()
  whole = a.dtype.kind == 'i'
  a = a.astype(np.float64)
  some = a[np.linspace(0, len(a) - 1, min(len(a), 24)).astype(int)]
  return {'whole': whole, 'n': len(a), 'sum': float(a.sum()), 'squares': float((a * a).sum()), 'some': [float(f'{x:.9g}') for x in some]}


class Fake:
  """what lies on the graphics chip"""
  events = []

  def __init__(self, name, data=None):
    self.name, self.data = name, data

  def realize(self):
    return self

  def assign(self, other):
    self.events.append(['copy', other.name, self.name])
    return self

  def numpy(self):
    return np.zeros(172 * 384 * 4, np.uint8)

  def shown(self):
    return self.name if self.data is None else short(self.data)


def main():
  sys.path.insert(0, str(ROOT))
  from openpilot.selfdrive.modeld.parallax.reality import programs
  os.environ.update(programs.GPU_ENV | {'DEV': 'CPU'})
  programs.activate(Path(tempfile.mkdtemp(prefix='reality_view_')))
  from openpilot.selfdrive.modeld.parallax.reality.net import View
  from openpilot.selfdrive.modeld.parallax.reality.pose import swung

  class Told(View):
    def forget(self):
      super().forget()
      self.map, self.ring, self.road, self.nod = (Fake(n) for n in ('map', 'ring', 'road', 'no_nod'))
      self.seen = [(Fake('seen'), Fake('seen_nod'))]

    def run(self, stage, *x):
      flat = [t for a in x for t in (a if isinstance(a, (list, tuple)) else [a])]
      Fake.events.append(['run', stage, [t.shown() if isinstance(t, Fake) else short(t.numpy()) for t in flat]])
      out = [Fake(f'{stage}.{i}') for i in range(OUTPUTS.get(stage, 1))]
      return out if stage in OUTPUTS else out[0]

    def put(self, name, *arrays):
      return [Fake(name, np.array(a, np.int32 if a.dtype == np.int32 else np.float32)) for a in arrays]

    def copies(self, name, tensors):
      for i, t in enumerate(tensors):
        Fake.events.append(['copy', t.name, f'{name}.{i}'])
      return [Fake(f'{name}.{i}') for i in range(len(tensors))]

  view, rng, actions = Told(programs.WEIGHTS), np.random.default_rng(3), []

  def act(what, *numbers):
    actions.append({'do': what, 'with': [float(x) for x in numbers], 'events': list(Fake.events)})
    Fake.events.clear()
  parts = None
  way = [(1.2, .01, .002), (4.9, -.05, .03), (6.5, .2, .1), (-3.5, 0., -.02), (2., .3, .4), (0., 0., 0.), (8., 1., -.5)]
  for turn, step in enumerate(way):
    if turn in (1, 4):
      rpy = np.array([.004, -.03, .031]) * (turn / 2) + rng.normal(0, .003, 3)
      view.calibrate(rpy)
      act('calibrate', *rpy)
    view.move(step)
    act('go', *step)
    parts = view.look_in_parts(np.full((1, 128, 24), turn, np.float32), np.full((1, 32, 512), -turn, np.float32))
    act('look', turn)
    for part in range(7):
      last = next(parts, 'done') == 'done'
      assert last == (part == 6)
      act('look_on', last)
      small = rng.normal(0, 1, 3) * (.5, .03, .01)
      view.move(small)
      act('go', *small)
      if view.block_now is not None and part % 3 == turn % 3:
        angle, height = (0., 3.7) if part == 3 else (rng.uniform(-3.1, 3.1), rng.uniform(.8, 14.))
        lamps, back = [float(x) for x in rng.integers(0, 2, 3)], -rng.uniform(0, 1, 3) * (20., .5, .2)
        for _ in range(1 + (part == 3)):   # the second one has our own car already
          view.draw(*swung(angle, height), lamps, back)
          act('draw', angle, height, *lamps, *back)
  OUTPUT.parent.mkdir(exist_ok=True)
  OUTPUT.write_text(json.dumps(actions, separators=(',', ':')) + '\n')
  print(OUTPUT, OUTPUT.stat().st_size, len(actions), sum(len(a['events']) for a in actions))


if __name__ == '__main__':
  main()
