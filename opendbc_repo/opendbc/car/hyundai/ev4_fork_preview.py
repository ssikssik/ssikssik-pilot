"""EV4 display-only branch geometry. Never synthesize a maneuver or a lane target."""
import math
from collections import deque
from typing import NamedTuple

from opendbc.car.hyundai.navi_turn import accepted_navigation_batch

# Path 9 normally leads by ~0.5 s. At consecutive exits the path-8 stub
# can arrive up to 56 s earlier. Compare odometer positions in both orders.
PAIR_NS = 1_100_000_000
STUB_FIRST_NS = 60_000_000_000
PAIR_M = 15.0
REPEAT_NS = 3_000_000_000
REPEAT_M = 20.0
MAX_AGE_NS = 180_000_000_000
MAX_OFFSET_M = 2000


class Segment(NamedTuple):
  timestamp: int
  target: float
  attributes: tuple[int, int, int]  # road class, form of way, lane count


class Stub(NamedTuple):
  timestamp: int
  target: float
  attributes: tuple[int, int, int]
  angle: float

  @property
  def side(self):
    return 1 if -180 < self.angle < 0 else 2 if 0 < self.angle < 180 else 0


class Fork(NamedTuple):
  timestamp: int  # original observation, stable across a brief reannouncement
  target: float
  side: int
  stub: Stub  # latest independently paired receipt, used for freshness


class Ev4ForkPreview:
  def __init__(self):
    self.segments: deque[Segment] = deque(maxlen=16)
    self.stubs: deque[Stub] = deque(maxlen=32)
    self.forks: list[Fork] = []
    self.last_time = 0
    self.last_distance = 0.0
    self.primary = None
    self.recent: Fork | None = None
    self.reset_at = 0

  def _clear(self, *, route_reset=False):
    if not route_reset:
      self.recent = None
    elif self.forks and self.forks[0].side:
      self.recent = self.forks[0]
      self.reset_at = self.last_time
    self.segments.clear()
    self.stubs.clear()
    self.forks.clear()
    self.primary = None

  def _pair(self, target, distance):
    segments = [s for s in self.segments if abs(s.target - target) <= PAIR_M]
    stubs = [s for s in self.stubs if s.target > distance and abs(s.target - target) <= PAIR_M]
    if len(segments) != 1 or len(stubs) != 1:
      return
    segment, stub = segments[0], stubs[0]
    if not stub.side or segment.attributes != stub.attributes:
      return
    # Require uniqueness from both positions, even near the edge of the window.
    if any(s is not segment and abs(s.target - stub.target) <= PAIR_M for s in self.segments):
      return
    if any(s is not stub and s.target > distance and abs(s.target - segment.target) <= PAIR_M for s in self.stubs):
      return
    self.segments.remove(segment)
    self.stubs.remove(stub)
    if any(abs(f.stub.target - stub.target) <= PAIR_M for f in self.forks):
      return

    # A route reset drops all evidence. Only a newly validated pair can
    # resume the same countdown. Never carry a TBT decision across resets.
    prev = self.recent
    if (prev is not None and prev.target > distance and abs(prev.target - stub.target) <= REPEAT_M
        and prev.stub.angle == stub.angle and prev.stub.attributes == stub.attributes):
      fork = prev._replace(stub=stub)
      self.recent = None
    else:
      fork = Fork(stub.timestamp, stub.target, stub.side, stub)
    self.forks.append(fork)
    self.forks.sort(key=lambda f: f.target)
    del self.forks[16:]

  def _segment(self, values, timestamp, distance):
    # The first slot may be padding even when the second is populated.
    if not all(values[f'BYTE_{i}'] == 255 for i in range(1, 9)):
      path, route = int(values['SEGMENT_PATH_INDEX']), int(values['SEGMENT_CALCULATED_ROUTE'])
      if route not in (0, 1) or path != 8:
        self._clear(route_reset=True)
        return
      if self.primary is not None and route != self.primary:
        self._clear(route_reset=True)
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
    attributes = (road, form, lanes)
    if not any(abs(s.target - target) <= PAIR_M and s.attributes == attributes for s in self.segments):
      self.segments.append(Segment(timestamp, target, attributes))
      self._pair(target, distance)

  def _stub(self, values, timestamp, distance):
    offset = int(values['STUB_OFFSET'])
    if values['STUB_PATH_INDEX'] != 8 or values['STUB_BRANCH_TYPE'] != 0x49 or not 0 < offset <= MAX_OFFSET_M:
      return
    target = distance + offset
    attributes = (int(values['STUB_ROAD_CLASS_RAW']), int(values['STUB_FOW']), int(values['STUB_LANE_COUNT_RAW']))
    stub = Stub(timestamp, target, attributes, float(values['STUB_TURN_ANGLE']))
    for i, fork in enumerate(self.forks):
      if abs(fork.stub.target - target) <= PAIR_M:
        if fork.side != stub.side:
          self.forks[i] = fork._replace(side=0)  # conflicting directions cannot verify guidance
        return

    if not any(abs(s.target - target) <= PAIR_M and s.angle == stub.angle and s.attributes == attributes for s in self.stubs):
      self.stubs.append(stub)
      self._pair(target, distance)

  def update(self, cp, distance, ret, *, live, reset_time, pending, exit_points):
    now = cp._last_update_nanos
    previous, self.last_time = self.last_time, now
    if not live or not math.isfinite(distance) or now < previous or distance < self.last_distance - 0.5:
      self._clear()
      self.last_distance = distance if math.isfinite(distance) else 0.0
      return
    distance = self.last_distance = max(distance, self.last_distance)
    if now - previous > 2_000_000_000:
      self._clear()
    elif reset_time > previous:
      self._clear(route_reset=True)
    if now - self.reset_at > REPEAT_NS:
      self.recent = None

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
      while self.stubs and timestamp - self.stubs[0].timestamp > STUB_FIRST_NS:
        self.stubs.popleft()
      if address == 0x099:
        self._segment(row, timestamp, distance)
      else:
        self._stub(row, timestamp, distance)

    if not self.forks:
      return
    self.forks = [f for f in self.forks if f.target > distance and 0 <= now - f.stub.timestamp <= MAX_AGE_NS]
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
    return not any(p['source'] == 1 and p['position'] > distance and abs(p['position'] - fork.stub.target) > PAIR_M
                   and abs(p['position'] - target) <= tolerance for p in exit_points)
