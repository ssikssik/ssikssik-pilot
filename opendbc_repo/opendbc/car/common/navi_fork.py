"""Match a guided fork using road records and both branch descriptions.

Adapters supply odometer positions in metres and signed angles in degrees
(right positive). A side is relative to the alternative, never a lane index.
"""
import math
from collections import deque
from typing import NamedTuple


SECOND = 1_000_000_000
NODE_TOLERANCE_M = 20.
PAIR_WINDOW_NS = 8 * SECOND
MAX_AGE_NS = 120 * SECOND
MAX_DISTANCE_M = 2000.


class BranchRecord(NamedTuple):
  stamp: int
  target: float
  selected: bool
  form: int
  lanes: int
  angle: float | None = None  # None for the road segment, numeric for its branch.


class Fork(NamedTuple):
  target: float
  stamp: int
  side: int  # 1 left, 2 right, 0 ambiguous


class SelectedFork:
  def __init__(self, road_form: int):
    self.road_form = road_form
    self.records: deque[BranchRecord] = deque(maxlen=64)
    self.forks: deque[Fork] = deque(maxlen=16)

  def clear(self):
    self.records.clear()
    self.forks.clear()

  def add(self, record: BranchRecord):
    self.records.append(record)
    parts = {}
    for part in reversed(self.records):
      if record.stamp - part.stamp > PAIR_WINDOW_NS:
        break
      if abs(part.target - record.target) < NODE_TOLERANCE_M:
        parts.setdefault((part.selected, part.angle is not None), part)
    if len(parts) != 4:
      return
    targets = [part.target for part in parts.values()]
    if max(targets) - min(targets) >= NODE_TOLERANCE_M:
      return

    chosen, other = parts[True, True], parts[False, True]
    a, b = chosen.angle, other.angle
    if a is None or b is None:
      return
    # Two bends in the same direction, a straight alternative and compound
    # turns do not establish a left/right split on the verified road type.
    matches = all(part.form == self.road_form and 1 <= part.lanes <= 14 and
                  part.lanes == parts[part.selected, False].lanes for part in parts.values())
    side = 0
    if matches and a * b < 0 and 5 <= abs(a - b) < 45:
      side = 1 if a < b else 2
    for i, fork in enumerate(self.forks):
      if abs(fork.target - chosen.target) < NODE_TOLERANCE_M:
        # Repeat messages cannot move the target or rearm a conflict.
        if fork.side != side:
          self.forks[i] = fork._replace(side=0)
        return
    self.forks.append(Fork(chosen.target, record.stamp, side))

  def guidance(self, now: int, distance: float) -> tuple[int, float] | None:
    if not self.forks or not math.isfinite(distance):
      return None
    first = min((f for f in self.forks if f.target > distance - 30.), default=None)
    if first is None or not first.side or not SECOND <= now - first.stamp <= MAX_AGE_NS:
      return None
    remaining = first.target - distance
    if not 0 < remaining <= MAX_DISTANCE_M or any(f != first and abs(f.target - first.target) < 60. for f in self.forks):
      return None
    return first.side, remaining
