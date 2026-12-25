"""The newest history slot's own side net (vision/sidenet.py): the net, its pictures, the frame its answer is for, and its process."""
import sys
import time

import numpy as np
import pytest

from openpilot.selfdrive.modeld.parallax.context.indexes import SIDE_REUSE
from openpilot.selfdrive.modeld.parallax.context.runtime import Context
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads import v4
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.vision import sidenet


def plain(w, pictures):
  """the net from its definition, in float64 with direct sums"""
  x = pictures.astype(float)
  x = (x - 64) / 64 if 'raw' in w else (x - x.mean((-1, -2), keepdims=True)) / (x.std((-1, -2), keepdims=True, ddof=1) + 4.)
  x = np.stack([x[:, 0, :, ::-1], x[:, 1]])
  for i, (n, stride, pad) in enumerate(sidenet.CONVS):
    weight = w[f'enc.net.{n}.weight'].astype(float)
    k, x = weight.shape[-1], np.pad(x, ((0, 0), (0, 0), (pad, pad), (pad, pad)))
    size = (x.shape[-1] - k) // stride + 1
    x = sum(np.einsum('oc,schw->sohw', weight[:, :, a, b], x[:, :, a:a + stride * size:stride, b:b + stride * size:stride]) for a in range(k) for b in range(k))
    x = x + w[f'enc.net.{n}.bias'][:, None, None] + (w[f'enc.token.{i}'] if 'enc.token.0' in w else 0)
    x = x / (1 + np.exp(-x))

  def norm(n, y):
    return (y - y.mean(-1, keepdims=True)) / np.sqrt(y.var(-1, keepdims=True) + 1e-5) * w[n + '.weight'] + w[n + '.bias']

  def line(n, y):
    return y @ w[n + '.weight'].T + w[n + '.bias']

  def silu(y):
    return y / (1 + np.exp(-y))

  cells, seen = x.reshape(2, 64, 100).transpose(0, 2, 1), []
  for side in range(2):
    y = silu(line('read.inp.1', norm('read.inp.0', cells[side])) + w['read.where'][0])
    a = np.exp(line('read.score', y))
    seen += [((a[:, h] / a[:, h].sum())[:, None] * y).sum(0) for h in range(4)] + [y.max(0)]
  root = silu(line('read.out.1', norm('read.out.0', np.concatenate(seen)))) @ w['root.weight'].T
  small = np.stack([x[s, :, 2 * i:2 * i + 2, 2 * j:2 * j + 2].mean((1, 2)) for s in range(2) for i in range(5) for j in range(5)])
  return np.concatenate((root, (line('cell', small) + w['slot'][0]).ravel()))


def pictures(seed):
  return np.random.default_rng(seed).integers(0, 256, sidenet.PICTURES, np.uint8)


def wait(process, frame_id=None):
  end = time.monotonic() + 20.
  while time.monotonic() < end:
    if frame_id is None:
      if process.free():
        return None
    elif (answer := process.collect()) is not None:
      assert answer[0] == frame_id
      return answer
    time.sleep(.005)
  raise AssertionError('the side net process did not answer')


def test_net_matches_its_definition():
  w = sidenet.side_weights(v4.weights())
  net = sidenet.SideNet(w)
  for x in (pictures(1), np.zeros(sidenet.PICTURES, np.uint8)):
    out = net(x)
    assert out.shape == (sidenet.ANSWER,) and out.dtype == np.float32
    np.testing.assert_allclose(out, plain(w, x), atol=5e-5, rtol=1e-4)


def test_pictures():
  c = Context()
  assert c.side_pictures(100) is None
  for f in range(100, 112):
    c.add_strips(f, np.full((2, 80, 80), f, np.uint8))
  assert c.side_pictures(110)[:, 0, 0, 0].tolist() == [110, 100, 106]
  # as in training: without the older frame its own strip again, without the .2 s one black
  assert c.side_pictures(105)[:, 0, 0, 0].tolist() == [105, 105, 101]
  assert c.side_pictures(103)[:, 0, 0, 0].tolist() == [103, 103, 0]


def test_answer_is_reused_for_a_short_time_only():
  c = Context()
  c.add_side_answer(100, 'a')
  assert c.answer_of(99) is None
  assert all(c.answer_of(100 + i) == 'a' for i in range(SIDE_REUSE + 1))
  assert c.answer_of(100 + SIDE_REUSE + 1) is None


def test_answer_belongs_to_the_source_frame():
  runner = ParallaxRunner(V4Context(max_bridge=1), v4.V4Head())
  rng = np.random.default_rng(3)
  strips = [rng.integers(0, 256, (2, 80, 80), np.uint8) for _ in range(40)]
  black = np.zeros((2, 80, 80), np.uint8)
  net = sidenet.SideNet(sidenet.side_weights(v4.weights()))
  for f, x in enumerate(strips):
    runner.prepare_side(f, x)
    if f:
      s = f - 1
      expected = net(np.stack((strips[s], strips[s - 10] if s >= 10 else strips[s], strips[s - 4] if s >= 4 else black)))
      np.testing.assert_array_equal(runner.context.answer_of(s), expected)
  runner.reset()
  runner.prepare_side(40, strips[0])
  assert not runner.context.side_answers   # the answer of frame 39 belongs to the old history


def test_process_gives_the_same_numbers_and_starts_again_once():
  process = sidenet.SideProcess()
  try:
    net, encoder = sidenet.SideNet(sidenet.side_weights(v4.weights())), v4.side_encoder(v4.weights())
    for f in range(3):
      wait(process)
      x = pictures(f)
      process.enqueue(x, f)
      _, look, tokens = wait(process, f)
      np.testing.assert_allclose(look, net(x), atol=1e-5)
      np.testing.assert_allclose(tokens, encoder.tokens(x[:2]), atol=1e-5)
    wait(process)
    process.enqueue(pictures(9), 9)
    process.discard()
    wait_until = time.monotonic() + 20.
    while process.waiting is not None and time.monotonic() < wait_until:
      assert process.collect() is None
      time.sleep(.005)
    first = process.process
    first.kill()
    first.wait()
    process.enqueue(pictures(4), 4)
    process.collect()
    wait(process)
    assert process.process is not first and process.starts == 2
    process.enqueue(pictures(5), 5)
    wait(process, 5)
  finally:
    process.close()


def test_process_that_cannot_start_gives_no_answer():
  process = sidenet.SideProcess((sys.executable, '-c', 'raise SystemExit(1)'))
  try:
    end = time.monotonic() + 20.
    while process.starts <= sidenet.RESTARTS or process.thread.is_alive() or process.sock is not None:
      process.enqueue(pictures(0), 0)
      assert process.collect() is None
      assert time.monotonic() < end
      time.sleep(.005)
    assert not process.free()
  finally:
    process.close()
