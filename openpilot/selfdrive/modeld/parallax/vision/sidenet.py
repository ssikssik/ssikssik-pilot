"""The net of the side view at the newest history slot (weights side_new.*): four convs on three pictures of each side strip, SIDE_LOOKS
frames apart, the left strip mirrored, so that one net serves both sides. It gives the head a term of the root (a read of its own over
the 2 x 100 cells) and the slot's 50 look cells. enc.token tells the net which side it sees. Port of upstream V4.2.20 vision/sidenet.py.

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
PICTURES = (len(SIDE_LOOKS), 2, SIZE, SIZE)
PICTURE_BYTES = len(SIDE_LOOKS) * 2 * SIZE * SIZE
GRID, CELL_OUT, WIDTH, ROOT = 10, 28, 64, 96
LOOKS = GRID * GRID // 2   # the slot's cells: the mean of 2 x 2, both sides
ANSWER = ROOT + LOOKS * CELL_OUT
TOKENS = LOOKS * edge.C
CORES = (0, 1, 2, 3)
RESTARTS = 1
HUNG = 2.   # seconds without an answer
HEAD = struct.Struct('<Q')
REPLY_BYTES = HEAD.size + 4 * (ANSWER + TOKENS)


def side_weights(p):
  """the net's entries of the head's weights file, without the leading seed axis"""
  return {k[len('side_new.'):]: v[0] for k, v in p.items() if k.startswith('side_new.')}


class SideNet:
  """pictures uint8 [3 times, 2 sides, 80, 80] -> float32 [root term, then the look cells]"""
  encodes = False   # the runner makes the tokens itself

  def __init__(self, w):
    self.w, size = w, SIZE
    self.convs = []
    for n, stride, pad in CONVS:
      self.convs.append(Conv(w[f'enc.net.{n}.weight'], w[f'enc.net.{n}.bias'], stride, pad, size))
      size = self.convs[-1].out_size
    self.side = [w[f'enc.token.{i}'] for i in range(len(CONVS))] if 'enc.token.0' in w else None
    self.last = None

  def conv(self, i):
    """[2 sides, places, channels], in the conv's own buffer"""
    out = self.convs[i]().reshape(2, -1, self.convs[i].out.shape[1])
    if self.side is not None:
      out += self.side[i][:, None, :, 0, 0]
    return out

  def norm(self, name, x):
    y = x - x.mean(-1, keepdims=True)
    return y / np.sqrt((y * y).mean(-1, keepdims=True) + 1e-5) * self.w[name + '.weight'] + self.w[name + '.bias']

  def linear(self, name, x):
    return x @ self.w[name + '.weight'].T + self.w[name + '.bias']

  def __call__(self, pictures):
    x = edge.scale(pictures, 'raw' in self.w)
    self.convs[0].inside[...] = np.stack((x[:, 0, :, ::-1], x[:, 1])).transpose(0, 2, 3, 1)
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
    y = np.concatenate(((a.transpose(0, 2, 1) @ x).reshape(2, -1), x.max(1)), 1).reshape(-1)
    y = self.linear('read.out.1', self.norm('read.out.0', y))
    root = _silu(y, np.empty_like(y)) @ self.w['root.weight'].T
    small = cells.reshape(2, GRID // 2, 2, GRID // 2, 2, WIDTH).mean((2, 4)).reshape(LOOKS, WIDTH)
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
      pictures = np.frombuffer(message, np.uint8, offset=HEAD.size).reshape(PICTURES)
      # pictures[:2]: the frame and the one .5 s before
      sock.sendall(message[:HEAD.size] + net(pictures).tobytes() + encoder.tokens(pictures[:2]).tobytes())


if __name__ == '__main__':
  serve(socket.socket(fileno=int(sys.argv[1])))
