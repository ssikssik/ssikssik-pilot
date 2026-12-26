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
  wide = w['read.where'].shape[1] == 380
  x = x[None] if wide else np.stack([x[:, 0, :, ::-1], x[:, 1]])
  sides = len(x)
  for i, (n, stride, pad) in enumerate(sidenet.CONVS):
    weight = w[f'enc.net.{n}.weight'].astype(float)
    k, x = weight.shape[-1], np.pad(x, ((0, 0), (0, 0), (pad, pad), (pad, pad)))
    h, wd = ((s - k) // stride + 1 for s in x.shape[-2:])
    x = sum(np.einsum('oc,schw->sohw', weight[:, :, a, b], x[:, :, a:a + stride * h:stride, b:b + stride * wd:stride]) for a in range(k) for b in range(k))
    x = x + w[f'enc.net.{n}.bias'][:, None, None] + (w[f'enc.token.{i}'] if 'enc.token.0' in w else 0)
    x = x / (1 + np.exp(-x))

  def norm(n, y):
    return (y - y.mean(-1, keepdims=True)) / np.sqrt(y.var(-1, keepdims=True) + 1e-5) * w[n + '.weight'] + w[n + '.bias']

  def line(n, y):
    return y @ w[n + '.weight'].T + w[n + '.bias']

  def silu(y):
    return y / (1 + np.exp(-y))

  cells, seen = x.reshape(sides, 64, -1).transpose(0, 2, 1), []
  for side in range(sides):
    y = silu(line('read.inp.1', norm('read.inp.0', cells[side])) + w['read.where'][0])
    a = np.exp(line('read.score', y))
    seen += [((a[:, h] / a[:, h].sum())[:, None] * y).sum(0) for h in range(a.shape[1])]
    seen += [y[np.arange(380) % 38 < 19].max(0), y[np.arange(380) % 38 >= 19].max(0)] if wide else [y.max(0)]
  root = silu(line('read.out.1', norm('read.out.0', np.concatenate(seen)))) @ w['root.weight'].T
  small = np.stack([x[s, :, 2 * i:2 * i + 2, 2 * j:2 * j + 2].mean((1, 2)) for s in range(sides) for i in range(5) for j in range(19 if wide else 5)])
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


def test_wide_pictures():
  c = Context()
  for f in range(100, 111):
    c.add_strips(f, np.full((2, 80, 80), f, np.uint8), np.full((80, 304), f + 1, np.uint8))
  assert c.wide_pictures(110)[:, 0, 0].tolist() == [111, 101, 107]
  # as in training: an older picture that is not there is black, both of them
  assert c.wide_pictures(103)[:, 0, 0].tolist() == [104, 0, 0] and c.wide_pictures(99) is None
  c.add_strips(200, np.zeros((2, 80, 80), np.uint8), np.zeros((80, 304), np.uint8))
  assert list(c.wides) == list(c.strips) == [200]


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
  wide = [rng.integers(0, 256, (80, 304), np.uint8) for _ in strips]
  black = np.zeros_like(wide[0])
  net = sidenet.SideNet(sidenet.side_weights(v4.weights()))
  for f, x in enumerate(strips):
    runner.prepare_side(f, (x, wide[f]))
    if f:
      s = f - 1
      expected = net(np.stack((wide[s], wide[s - 10] if s >= 10 else black, wide[s - 4] if s >= 4 else black)))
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
      pair = np.random.default_rng(f).integers(0, 256, sidenet.PAIR, np.uint8)
      process.enqueue(sidenet.together(x, pair), f)
      _, look, tokens = wait(process, f)
      np.testing.assert_allclose(look, net(x), atol=1e-5)
      np.testing.assert_allclose(tokens, encoder.tokens(pair), atol=1e-5)
    wait(process)
    process.enqueue(sidenet.together(pictures(9), np.zeros(sidenet.PAIR, np.uint8)), 9)
    process.discard()
    wait_until = time.monotonic() + 20.
    while process.waiting is not None and time.monotonic() < wait_until:
      assert process.collect() is None
      time.sleep(.005)
    first = process.process
    first.kill()
    first.wait()
    process.enqueue(sidenet.together(pictures(4), np.zeros(sidenet.PAIR, np.uint8)), 4)
    process.collect()
    wait(process)
    assert process.process is not first and process.starts == 2
    process.enqueue(sidenet.together(pictures(5), np.zeros(sidenet.PAIR, np.uint8)), 5)
    wait(process, 5)
  finally:
    process.close()


def test_process_that_cannot_start_gives_no_answer():
  process = sidenet.SideProcess((sys.executable, '-c', 'raise SystemExit(1)'))
  try:
    end = time.monotonic() + 20.
    while process.starts <= sidenet.RESTARTS or process.thread.is_alive() or process.sock is not None:
      process.enqueue(sidenet.together(pictures(0), np.zeros(sidenet.PAIR, np.uint8)), 0)
      assert process.collect() is None
      assert time.monotonic() < end
      time.sleep(.005)
    assert not process.free()
  finally:
    process.close()
