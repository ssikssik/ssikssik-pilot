"""V4.2.25 reads a calibrated 80 x 304 picture at three times for the newest slot, and the original
side strips for the older slots. The local worker receives both in one fixed-size message.

SideNet runs in the calling thread (offline replay, tests, a Jetson host). SideProcess runs the same NumPy net in a process of its own on
the comma's small cores: modeld must neither spend its frame on it nor wait for the GIL. Upstream uses the comma's GPU; here driver
monitoring and the camera warp keep it. The pictures of frame f are sent in frame f and the answer is read in frame f + 1, whose forecast
reads frame f (SOURCE_LAG). The process also makes that frame's tokens of the small encoder (heads/edge.py) for the older slots.

Without an answer in time the head reads the last one for up to SIDE_REUSE frames, then no side view at all, as the training rows without
one. A process that died or hangs is started again once."""
import logging
import os
import socket
import struct
import subprocess
import sys
import threading
import time

import numpy as np

from ..context.indexes import SIDE_LOOKS
from ..heads import edge
from ..heads.edge import Conv, SIZE, _silu

CONVS = ((0, 2, 2), (2, 2, 1), (4, 2, 1), (6, 1, 1))   # number in side_new.enc.net, stride, padding
WIDE_SIZE = 304
CELLS = 100
PICTURES = WIDE_PICTURES = (len(SIDE_LOOKS), SIZE, WIDE_SIZE)
PAIR = (2, 2, SIZE, SIZE)
PICTURE_BYTES = int(np.prod(PICTURES) + np.prod(PAIR))
GRID, CELL_OUT, WIDTH, ROOT = 10, 28, 64, 96
LOOKS = GRID * GRID // 2   # the slot's cells: the mean of 2 x 2, both sides
ANSWER = ROOT + 95 * CELL_OUT
TOKENS = LOOKS * edge.C
CORES = (0, 1, 2, 3)
RESTARTS = 1
HUNG = 2.   # seconds without an answer
HEAD = struct.Struct('<Q')
REPLY_BYTES = HEAD.size + 4 * (ANSWER + TOKENS)


def side_weights(p):
  """the net's entries of the head's weights file, without the leading seed axis"""
  return {k[len('side_new.'):]: v[0] for k, v in p.items() if k.startswith('side_new.')}


def cabin_weights(p):
  """the same of the net on the driver camera's windows. Its cells come without the number of a history slot: the head adds it, and it differs"""
  w = {k[len('side_cabin.'):]: v[0] for k, v in p.items() if k.startswith('side_cabin.')}
  if w:
    del w['older']
    w['slot'] = np.zeros_like(w['slot'])
    if 'side_new.raw' in p:
      w['raw'] = p['side_new.raw'][0]
  return w


def is_wide(w):
  """one picture, not two sides"""
  return w['read.where'].shape[1] > CELLS


def width(w):
  """of the net's one picture, in pixels"""
  return w['read.where'].shape[1] // GRID * 8


def looks(w):
  """the look cells of the newest slot"""
  return w['read.where'].shape[1] // 4 if is_wide(w) else LOOKS


def together(wide, pair):
  """the wide pictures and the strips of one frame as one row of bytes (shape)"""
  return np.concatenate((wide.ravel(), pair.ravel()))


def apart(pictures):
  size = int(np.prod(WIDE_PICTURES))
  return pictures[:size].reshape(WIDE_PICTURES), pictures[size:].reshape(PAIR)


def side_numbers(w):
  """what each conv adds per side and channel: 4 x float32 [2 sides, channels, 1, 1], None = weights that do not know the side"""
  return [w[f'enc.token.{i}'] for i in range(len(CONVS))] if 'enc.token.0' in w else None


class SideNet:
  """pictures uint8 [3 times, 2 sides, 80, 80] (wide: [3 times, 80, 304]) -> float32 [root term, then the look cells]. With
  enqueue / free / collect it takes the place of SideProcess where no process runs"""
  encodes = False   # the runner makes the tokens itself

  def __init__(self, w):
    self.w, self.wide = w, is_wide(w)
    self.pictures, size = (1, SIZE, width(w)) if self.wide else (2, SIZE, SIZE), (SIZE, width(w)) if self.wide else SIZE
    self.convs = []
    for n, stride, pad in CONVS:
      self.convs.append(Conv(w[f'enc.net.{n}.weight'], w[f'enc.net.{n}.bias'], stride, pad, size))
      size = self.convs[-1].out_size
    self.side, self.last = side_numbers(w), None

  def conv(self, i):
    """[2 sides (wide: 1), places, channels], in the conv's own buffer"""
    out = self.convs[i]().reshape(self.pictures[0], -1, self.convs[i].out.shape[1])
    if self.side is not None:
      out += self.side[i][:, None, :, 0, 0]
    return out

  def norm(self, name, x):
    y = x - x.mean(-1, keepdims=True)
    return y / np.sqrt((y * y).mean(-1, keepdims=True) + 1e-5) * self.w[name + '.weight'] + self.w[name + '.bias']

  def linear(self, name, x):
    return x @ self.w[name + '.weight'].T + self.w[name + '.bias']

  def __call__(self, pictures):
    x = edge.scale(pictures, 'raw' in self.w)[None] if self.wide else scale(pictures, 'raw' in self.w)
    self.convs[0].inside[...] = x.transpose(0, 2, 3, 1)
    for i, after in enumerate(self.convs[1:]):
      x = self.conv(i)
      after.inside[...] = _silu(x, self.convs[i].scratch.reshape(x.shape)).reshape(after.inside.shape)
    x = self.conv(-1)
    cells = _silu(x, self.convs[-1].scratch.reshape(x.shape))
    x = self.linear('read.inp.1', self.norm('read.inp.0', cells)) + self.w['read.where']
    x = _silu(x, np.empty_like(x))
    a = self.linear('read.score', x)
    a = np.exp(a - a.max(1, keepdims=True))
    a /= a.sum(1, keepdims=True)
    seen = a.transpose(0, 2, 1) @ x
    if self.wide:   # twice the scores, and a peak of the left and of the right half
      y = np.concatenate((seen.reshape(-1), x.reshape(GRID, 2, -1, WIDTH).max((0, 2)).reshape(-1)))
    else:
      y = np.concatenate((seen.reshape(2, -1), x.max(1)), 1).reshape(-1)
    y = self.linear('read.out.1', self.norm('read.out.0', y))
    root = _silu(y, np.empty_like(y)) @ self.w['root.weight'].T
    small = cells.reshape(len(cells), GRID // 2, 2, -1, 2, WIDTH).mean((2, 4)).reshape(-1, WIDTH)
    return np.concatenate((root, (self.linear('cell', small) + self.w['slot'][0]).ravel())).astype(np.float32)

  def free(self):
    return True

  def enqueue(self, pictures, frame_id):
    self.last = int(frame_id), self(pictures), None

  def collect(self):
    last, self.last = self.last, None
    return last

  def discard(self):
    self.last = None

  def close(self):
    pass


def _log():
  # Only a failure needs the logger: replay, tests and Jetson hosts run without its ZMQ.
  try:
    from openpilot.common.swaglog import cloudlog
  except ImportError:
    return logging.getLogger(__name__)
  return cloudlog


class SideProcess:
  """SideNet and the small encoder in a process of their own. It never raises and never makes modeld wait.
  collect() -> (frame id, answer, tokens) or None"""
  encodes = True

  def __init__(self, command=(sys.executable, '-m', 'openpilot.selfdrive.modeld.parallax.vision.sidenet')):
    self.command, self.starts = command, 0
    self.process = self.sock = None
    self.buffer, self.waiting, self.sent, self.drop = bytearray(), None, 0., False
    self.start(None)

  def start(self, old):
    """from a thread with ordinary scheduling: modeld's own is realtime on one core, and the child inherits it"""
    def run():
      try:
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
        os.sched_setaffinity(0, CORES)
      except (AttributeError, OSError):
        pass
      if old is not None:
        old.kill()
        old.wait()
      if self.starts > RESTARTS:
        return
      self.starts += 1
      try:
        ours, theirs = socket.socketpair()
        ours.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * PICTURE_BYTES)
        with theirs:
          env = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
          self.process = subprocess.Popen([*self.command, str(theirs.fileno())], pass_fds=(theirs.fileno(),), stdin=subprocess.DEVNULL, env=env)
        ours.setblocking(False)
        self.sock = ours   # last: free() reads it
      except Exception:
        _log().exception('Parallax side net process did not start')
    self.thread = threading.Thread(target=run, daemon=True)
    self.thread.start()

  def failed(self, why):
    _log().error(f'Parallax side net process failed: {why}')
    self.sock.close()
    self.sock, self.waiting = None, None
    self.buffer.clear()
    self.start(self.process)

  def free(self):
    if self.sock is None:
      return False
    if self.waiting is not None and time.monotonic() - self.sent > HUNG:
      self.failed('no answer')
      return False
    return self.waiting is None

  def enqueue(self, pictures, frame_id):
    if pictures is None or not self.free():
      return
    if pictures.dtype != np.uint8 or pictures.shape != (PICTURE_BYTES,):
      raise ValueError("invalid Parallax side pictures")
    message = HEAD.pack(int(frame_id)) + pictures.tobytes()
    try:
      # One request at a time: the empty socket buffer holds all of it.
      if self.sock.send(message) != len(message):
        raise OSError('short send')
      self.waiting, self.sent, self.drop = int(frame_id), time.monotonic(), False
    except OSError as e:
      self.failed(e)

  def collect(self):
    if self.sock is None or self.waiting is None:
      return None
    try:
      while len(self.buffer) < REPLY_BYTES:
        data = self.sock.recv(REPLY_BYTES - len(self.buffer))
        if not data:
          raise OSError('closed')
        self.buffer += data
    except BlockingIOError:
      return None
    except OSError as e:
      self.failed(e)
      return None
    frame_id, = HEAD.unpack_from(self.buffer)
    out = np.frombuffer(bytes(self.buffer), '<f4', offset=HEAD.size)
    self.buffer.clear()
    if frame_id != self.waiting or not np.isfinite(out).all():
      self.failed('wrong answer')
      return None
    self.waiting = None
    return None if self.drop else (frame_id, out[:ANSWER], out[ANSWER:].reshape(LOOKS, edge.C))

  def discard(self):
    """a new history: the answer still on its way belongs to the old one"""
    self.drop = True

  def close(self):
    self.starts = RESTARTS + 1
    self.thread.join()
    if self.sock is not None:
      self.sock.close()
      self.sock = None
    if self.process is not None:
      self.process.kill()
      self.process.wait()


def serve(sock):
  """The process: one answer per request, until modeld is gone (its end of the socket closes)."""
  from ..heads import v4
  p = v4.weights()
  net, encoder = SideNet(side_weights(p)), v4.side_encoder(p)
  with sock.makefile('rb') as requests:
    while len(message := requests.read(HEAD.size + PICTURE_BYTES)) == HEAD.size + PICTURE_BYTES:
      pictures, pair = apart(np.frombuffer(message, np.uint8, offset=HEAD.size))
      sock.sendall(message[:HEAD.size] + net(pictures).tobytes() + encoder.tokens(pair).tobytes())


if __name__ == '__main__':
  serve(socket.socket(fileno=int(sys.argv[1])))
