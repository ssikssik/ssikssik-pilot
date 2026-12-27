"""Extra blind-spot evidence only. Do not feed GV80 corner objects into lead selection."""
from dataclasses import dataclass

from opendbc.car import DT_CTRL
from opendbc.car.rear_opening import SignedRearGap


# 20 Hz nominal. A missed report breaks confirmation, even if another slot is alive.
MIN_INTERVAL_NS = 25_000_000
MAX_AGE_NS = 80_000_000
HOLD_NS = 600_000_000
CONFIRM_REPORTS = 3
POLL_NS = round(DT_CTRL * 1e9)
RIGHT_BANK_START = 0x279


@dataclass(slots=True)
class _Slot:
  timestamp: int
  object_id: int
  x: float
  y: float
  speed: float
  near: bool
  approach_count: int

  @property
  def left(self):
    return self.y > 0

  @property
  def confirmed_at(self):
    return self.timestamp if self.approach_count == CONFIRM_REPORTS else 0

  def matches(self, other, dt=0.0):
    # KINGBEAKSUU/v80 position and relative-speed tolerances. Keep x signed
    # for the rear approach check and account for motion between scans.
    return (abs(self.x - (other.x + other.speed * dt)) <= 2.0 and abs(self.y - other.y) <= 1.5 and
            abs(self.speed - other.speed) <= 2.0)


def _observation(ts, msg, v_ego):
  obj = int(msg["OBJECT_ID"])
  x, y, speed = msg["LONG_DIST"], msg["LAT_DIST"], msg["REL_SPEED"]
  if not obj or not 1.5 <= abs(y) <= 5.0:
    return None

  distance = x - msg["OBJECT_LENGTH"] * .5 - .1 if x >= 0 else -x
  near = distance < 7
  # KINGBEAKSUU/v80 rear approach criteria. Reject saturated positive speeds.
  closing = -70 <= x <= -4 and 3.5 <= speed < 102.3 and speed + v_ego >= 8.3 and -x <= 3.5 * speed
  if not (near or closing):
    return None
  return _Slot(ts, obj, x, y, speed, near, int(closing))


class Gv80CornerRadar:
  def __init__(self):
    self.gaps = [SignedRearGap(), SignedRearGap()]
    self.gap_scans = {}
    self.slots: dict[int, _Slot] = {}
    self.last_rx: dict[int, int] = {}
    self.hold_until = {True: 0, False: 0}
    self.last_time = 0
    self.silent_ns = 0

  def _handoff(self, addr, slot, updates, parser):
    # Require a unique move within one sensor. Silence from the old address
    # is not evidence that it was vacated. Never chain moves within a batch.
    left_bank = addr < RIGHT_BANK_START
    old = [a for a, s in self.slots.items() if (a < RIGHT_BANK_START) == left_bank and s.object_id == slot.object_id]
    if len(old) != 1:
      return None
    source = old[0]
    if source not in updates or self.last_rx[source] != slot.timestamp or len(parser.vl_all[source]["OBJECT_ID"]) != 1:
      return None
    if any(a != addr and (a < RIGHT_BANK_START) == left_bank and slot.object_id in parser.vl_all[a]["OBJECT_ID"] for a in updates):
      return None
    return self.slots[source]

  def _objects(self):
    # Keep confirmations independent. Pair opposite sensors one-to-one only
    # for the decision, retaining either near guard and the actual confirmation time.
    if len(self.slots) < 2:
      for slot in self.slots.values():
        yield slot.left, slot.near, slot.confirmed_at
      return
    right = [s for a, s in self.slots.items() if a >= RIGHT_BANK_START]
    for addr, slot in self.slots.items():
      if addr >= RIGHT_BANK_START:
        continue
      for i, other in enumerate(right):
        if slot.left == other.left and slot.matches(other):
          right.pop(i)
          yield slot.left, slot.near or other.near, max(slot.confirmed_at, other.confirmed_at)
          break
      else:
        yield slot.left, slot.near, slot.confirmed_at
    for slot in right:
      yield slot.left, slot.near, slot.confirmed_at

  def _rear_gap(self, parser, updates, now):
    for addr in updates:
      msg = parser.vl[addr]
      key = int(msg["OBJECT_ID"])
      self.gap_scans[addr] = (self.last_rx[addr], key, msg["LONG_DIST"], msg["LAT_DIST"], msg["REL_SPEED"])
    if (len(self.gap_scans) != 30 or any(not 0 <= now - row[0] <= MAX_AGE_NS for row in self.gap_scans.values())
        or any(len(parser.vl_all[a]["OBJECT_ID"]) != 1 for a in updates)):
      for gap in self.gaps:
        gap.invalidate()
      return sum(1 << s for s, gap in enumerate(self.gaps) if gap.blocked)
    if updates:
      for s, gap in enumerate(self.gaps):
        # Keep sensor banks distinct. A simultaneous second observation is ambiguous.
        objects = (((a >= RIGHT_BANK_START) * 128 + key, x, abs(y), v)
                   for a, (_, key, x, y, v) in self.gap_scans.items() if key and (y < 0) == bool(s))
        gap.update(now, objects)
    return sum(1 << s for s, gap in enumerate(self.gaps) if gap.blocked)

  def update(self, parser, ret, now):
    # A completely empty CAN update freezes the parser clock. Let evidence
    # expire in that case, but never confirm an object by polling.
    if now < self.last_time:
      self.gap_scans.clear()
      self.slots.clear()
      self.last_rx.clear()
      self.hold_until = {True: 0, False: 0}
    self.silent_ns = self.silent_ns + POLL_NS if now == self.last_time else 0
    self.last_time = now
    now += self.silent_ns
    for left, until in self.hold_until.items():
      if now >= until:
        self.hold_until[left] = 0

    updates = {}
    for addr in parser.addresses:
      if parser.vl_all[addr].get("OBJECT_ID"):
        ts = parser.ts_nanos[addr]["OBJECT_ID"]
        if self.last_rx.get(addr, 0) < ts and 0 <= now - ts <= MAX_AGE_NS:
          self.last_rx[addr] = ts
          updates[addr] = _observation(ts, parser.vl[addr], ret.vEgo)

    ret.rearGapBlocked = self._rear_gap(parser, updates, now)

    for addr, slot in updates.items():
      if slot is None or not slot.approach_count or len(parser.vl_all[addr]["OBJECT_ID"]) != 1:
        continue
      previous = self.slots.get(addr)
      if previous is None or previous.object_id != slot.object_id:
        previous = self._handoff(addr, slot, updates, parser)
      if previous is None:
        continue
      # A fast approach can cover more than the spatial tolerance in one scan.
      elapsed = slot.timestamp - previous.timestamp
      if MIN_INTERVAL_NS <= elapsed <= MAX_AGE_NS and slot.matches(previous, elapsed * 1e-9):
        slot.approach_count = min(CONFIRM_REPORTS, previous.approach_count + 1)

    for addr, slot in updates.items():
      if slot is None:
        self.slots.pop(addr, None)
      else:
        self.slots[addr] = slot
    for addr in tuple(self.slots):
      if now - self.slots[addr].timestamp > MAX_AGE_NS:
        del self.slots[addr]

    for left, near, confirmed_at in self._objects():
      if confirmed_at:
        self.hold_until[left] = max(self.hold_until[left], confirmed_at + HOLD_NS)
      if near:
        if left:
          ret.leftBlindspot = True
        else:
          ret.rightBlindspot = True

    # Only supplement the stock BSD and ssikssik-pilot proximity guards.
    ret.leftBlindspot |= now < self.hold_until[True]
    ret.rightBlindspot |= now < self.hold_until[False]
