"""Extra blind-spot evidence only. Do not feed GV80 corner objects into lead selection."""
from dataclasses import dataclass

from opendbc.car import DT_CTRL


# 20 Hz nominal. A missed report breaks confirmation, even if another slot is alive.
MIN_INTERVAL_NS = 25_000_000
MAX_AGE_NS = 80_000_000
HOLD_NS = 600_000_000
CONFIRM_REPORTS = 3
POLL_NS = round(DT_CTRL * 1e9)


@dataclass(slots=True)
class _Slot:
  timestamp: int
  object_id: int
  left: bool
  near: bool
  approach_count: int


class Gv80CornerRadar:
  def __init__(self):
    self.slots: dict[int, _Slot] = {}
    self.hold_until = {True: 0, False: 0}
    self.last_time = 0
    self.silent_ns = 0

  def _receive(self, addr, ts, msg, single, v_ego):
    previous = self.slots.get(addr)
    if previous is not None and ts <= previous.timestamp:
      return

    obj = int(msg["OBJECT_ID"])
    x, y, speed = msg["LONG_DIST"], msg["LAT_DIST"], msg["REL_SPEED"]
    if not obj or not 1.5 <= abs(y) <= 5.0:
      self.slots.pop(addr, None)
      return

    left = y > 0
    distance = x - msg["OBJECT_LENGTH"] * .5 - .1 if x >= 0 else -x
    near = distance < 7
    # KINGBEAKSUU/v80 rear approach criteria. Reject saturated positive speeds.
    closing = -70 <= x <= -4 and 3.5 <= speed < 102.3 and speed + v_ego >= 8.3 and -x <= 3.5 * speed
    if not (near or closing):
      self.slots.pop(addr, None)
      return

    count = int(closing)
    # A batch with multiple updates may contain a reassigned slot. Start
    # again with its last receipt instead of joining unrelated tracks.
    if (closing and single and previous is not None and previous.left == left and previous.object_id == obj and
        MIN_INTERVAL_NS <= ts - previous.timestamp <= MAX_AGE_NS):
      count = min(CONFIRM_REPORTS, previous.approach_count + 1)
    if count == CONFIRM_REPORTS:
      self.hold_until[left] = max(self.hold_until[left], ts + HOLD_NS)
    self.slots[addr] = _Slot(ts, obj, left, near, count)

  def update(self, parser, ret, now):
    # A completely empty CAN update freezes the parser clock. Let evidence
    # expire in that case, but never confirm an object by polling.
    if now < self.last_time:
      self.slots.clear()
      self.hold_until = {True: 0, False: 0}
    self.silent_ns = self.silent_ns + POLL_NS if now == self.last_time else 0
    self.last_time = now
    now += self.silent_ns
    for left, until in self.hold_until.items():
      if now >= until:
        self.hold_until[left] = 0

    for addr in parser.addresses:
      ids = parser.vl_all[addr].get("OBJECT_ID")
      if ids:
        ts = parser.ts_nanos[addr]["OBJECT_ID"]
        if ts > 0 and 0 <= now - ts <= MAX_AGE_NS:
          self._receive(addr, ts, parser.vl[addr], len(ids) == 1, ret.vEgo)
      slot = self.slots.get(addr)
      if slot is None:
        continue
      if now - slot.timestamp > MAX_AGE_NS:
        del self.slots[addr]
      elif slot.near:
        if slot.left:
          ret.leftBlindspot = True
        else:
          ret.rightBlindspot = True

    # Only supplement the stock BSD and ssikssik-pilot proximity guards.
    ret.leftBlindspot |= now < self.hold_until[True]
    ret.rightBlindspot |= now < self.hold_until[False]
