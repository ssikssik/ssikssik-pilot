"""Offline paramsd replay barrier for a complete livePose write (from 9d61c1eb83)."""

from __future__ import annotations

import json
import os
import struct
import time
from pathlib import Path

# msgq/msgq.h: three fixed words and three arrays of 40 reader slots.
HEADER_BYTES = (3 + 3 * 40) * 8
HEADER_START = struct.Struct('<2Q')


class StartupGate:
  def __init__(self, position: Path, queue: Path, output: Path) -> None:
    self.position, self.queue, self.output = position, queue, output
    self.release_read, self.release_write = os.pipe()
    self.descriptors = [self.release_read, self.release_write]
    self.report = {'input_queued_before_release': False, 'exact_committed_pose_cursor': False,
                   'batches_queued_before_release': 0}

  def pointer(self) -> int:
    with self.queue.open('rb') as stream:
      return HEADER_START.unpack(stream.read(HEADER_START.size))[1]

  def release(self, previous: int, packet_size: int) -> None:
    """Match msgq_msg_send, including the intermediate cursor at a ring wrap."""
    capacity = self.queue.stat().st_size - HEADER_BYTES
    offset, cycle = previous & 0xFFFFFFFF, previous >> 32
    total = (packet_size + 8 + 7) & ~7
    if not 0 <= previous < (1 << 64) or packet_size <= 0 or 3 * total > capacity or offset >= capacity or offset % 8:
      raise ValueError('invalid livePose queue position or payload size')
    # An 8-byte wrap tag must still fit after a normal write.
    if capacity - offset <= total + 8:
      cycle, offset = (cycle + 1) & 0xFFFFFFFF, 0
    committed = (cycle << 32) | (offset + total)
    deadline = time.monotonic() + 2
    while (current := self.pointer()) != committed:
      if time.monotonic() >= deadline:
        raise AssertionError(('livePose batch was not fully committed', previous, committed, current))
      time.sleep(.001)

    self.report['input_queued_before_release'] = True
    self.report['exact_committed_pose_cursor'] = True
    self.report['batches_queued_before_release'] += 1
    (self.output / 'startup-poll-gate.json').write_text(json.dumps(self.report, indent=2))
    if os.write(self.release_write, b'R') != 1:
      raise OSError('livePose release pipe write failed')

  def close(self) -> None:
    for descriptor in self.descriptors:
      os.close(descriptor)
    self.descriptors.clear()
