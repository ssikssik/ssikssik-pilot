"""EV4 display-only branch geometry. Never synthesize a maneuver or a lane target."""
import math
from collections import deque
from typing import NamedTuple

from opendbc.car.hyundai.navi_turn import accepted_navigation_batch

# In EV4 logs path 9 precedes the path 8 exit by about 0.5 s. Compare
# odometer-relative positions, since the car moves between the two receipts.
PAIR_NS = 1_100_000_000
PAIR_M = 15.0
MAX_AGE_NS = 180_000_000_000
MAX_OFFSET_M = 2000


class Segment(NamedTuple):
  timestamp: int
  target: float
  road: int
  form: int
  lanes: int


class Fork(NamedTuple):
  timestamp: int
  target: float
  side: int


class Ev4ForkPreview:
  def __init__(self):
    self.segments: deque[Segment] = deque(maxlen=16)
    self.forks: list[Fork] = []
    self.last_time = 0
    self.last_distance = 0.0
    self.primary = None

  def _clear(self):
    self.segments.clear()
    self.forks.clear()
    self.primary = None

  def _segment(self, values, timestamp, distance):
    # The first slot may be padding even when the second is populated.
    if not all(values[f'BYTE_{i}'] == 255 for i in range(1, 9)):
      path, route = int(values['SEGMENT_PATH_INDEX']), int(values['SEGMENT_CALCULATED_ROUTE'])
      if route not in (0, 1) or path != 8:
        self._clear()
        return
      if self.primary is not None and route != self.primary:
        self._clear()
      self.primary = route
    # EV4 can send slot 2 alone for many minutes after the last primary
    # segment. Require a fresh path-8 stub, not a cached primary route.
    offset = int(values['SEGMENT_OFFSET_2'])
    road = int(values['SEGMENT_FUNCTIONAL_ROAD_CLASS_2'])
    form, lanes = int(values['SEGMENT_FOW_2']), int(values['SEGMENT_LANE_COUNT_2'])
    if (values['SEGMENT_PATH_INDEX_2'] != 9 or values['SEGMENT_CALCULATED_ROUTE_2'] != 0 or
        not 0 < offset <= MAX_OFFSET_M or road not in (1, 2) or form not in (2, 3, 5, 7) or not 1 <= lanes <= 9):
      return
    target = distance + offset
    # Repeated transmissions must not move an existing candidate with the car.
    if not any(abs(s.target - target) <= PAIR_M and s[2:] == (road, form, lanes) for s in self.segments):
      self.segments.append(Segment(timestamp, target, road, form, lanes))

  def _stub(self, values, timestamp, distance):
    offset = int(values['STUB_OFFSET'])
    if values['STUB_PATH_INDEX'] != 8 or values['STUB_BRANCH_TYPE'] != 0x49 or not 0 < offset <= MAX_OFFSET_M:
      return
    target = distance + offset
    angle = float(values['STUB_TURN_ANGLE'])
    side = 1 if -180 < angle < 0 else 2 if 0 < angle < 180 else 0
    for i, fork in enumerate(self.forks):
      if abs(fork.target - target) <= PAIR_M:
        if fork.side != side:
          self.forks[i] = fork._replace(side=0)  # conflicting directions cannot verify guidance
        return

    candidates = [s for s in self.segments if 0 < timestamp - s.timestamp <= PAIR_NS and abs(s.target - target) <= PAIR_M]
    if len(candidates) != 1 or not side:
      return
    segment = candidates[0]
    if segment[2:] != (values['STUB_ROAD_CLASS_RAW'], values['STUB_FOW'], values['STUB_LANE_COUNT_RAW']):
      return
    self.segments.remove(segment)
    self.forks.append(Fork(timestamp, target, side))
    self.forks.sort(key=lambda f: f.target)
    del self.forks[16:]

  def update(self, cp, distance, ret, *, live, reset_time, pending, exit_points):
    now = cp._last_update_nanos
    previous, self.last_time = self.last_time, now
    if not live or not math.isfinite(distance) or now < previous or distance < self.last_distance - 0.5:
      self._clear()
      self.last_distance = distance if math.isfinite(distance) else 0.0
      return
    distance = self.last_distance = max(distance, self.last_distance)
    if reset_time > previous or now - previous > 2_000_000_000:
      self._clear()

    # Keep all receipts in a burst, including resets hidden by later FF padding.
    packets = []
    for address, key in ((0x099, 'SEGMENT_OFFSET_2'), (0x09A, 'STUB_OFFSET')):
      state = cp.message_states.get(address)
      values = cp.vl_all.get(address, {})
      count = len(values.get(key, ()))
      if not count:
        continue
      if (state is None or state.size != 24 or len(cp.dat.get(address, b'')) != 24 or
          count > len(state.timestamps) or any(len(v) != count for v in values.values())):
        self._clear()
        return
      for timestamp, row in accepted_navigation_batch(cp, address, key):
        if timestamp > max(previous, reset_time):
          packets.append((timestamp, address, row))
    for timestamp, address, row in sorted(packets, key=lambda p: (p[0], p[1])):
      while self.segments and timestamp - self.segments[0].timestamp > PAIR_NS:
        self.segments.popleft()
      if address == 0x099:
        self._segment(row, timestamp, distance)
      else:
        self._stub(row, timestamp, distance)

    if not self.forks:
      return
    self.forks = [f for f in self.forks if f.target > distance and 0 <= now - f.timestamp <= MAX_AGE_NS]
    if not self.forks or not self.forks[0].side:
      return
    fork = self.forks[0]
    remaining = fork.target - distance
    matches = self._guidance_matches(ret, pending, distance, exit_points)
    ret.vehicleNaviForkPreview = {'distance': remaining, 'side': fork.side, 'guidanceMatches': matches}

  def _guidance_matches(self, ret, pending, distance, exit_points):
    if ret.vehicleNaviTurnSource != 1 or pending or getattr(ret, 'vehicleNaviTurnDistanceUnconfirmed', False):
      return False
    fork = self.forks[0]
    # The projection 0x95 icon does not establish a side on EV4.
    if ret.vehicleNaviTurnDisplayType == 0x95 or ret.vehicleNaviTurnInfo != {1: 3, 2: 4}[fork.side]:
      return False
    ahead = ret.vehicleNaviTurnDistance
    remaining = fork.target - distance
    tolerance = min(100.0, max(20.0, 0.1 * remaining))
    if not (ahead > 0 and abs(ahead - remaining) <= tolerance):
      return False

    # A TBT for a later exit must never point at the nearer one. Include
    # unpaired stubs, excluding our own repeats and taper starts (source 2).
    target = distance + ahead
    if any(abs(f.target - target) <= tolerance for f in self.forks[1:]):
      return False
    return not any(p['source'] == 1 and p['position'] > distance and abs(p['position'] - fork.target) > PAIR_M
                   and abs(p['position'] - target) <= tolerance for p in exit_points)
