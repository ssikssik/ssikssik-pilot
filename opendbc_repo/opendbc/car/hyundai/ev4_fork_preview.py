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
ALTERNATE_LEAD_NS = 2_000_000_000
CONFIRM_NS = 1_000_000_000
MAX_TBT_GAP_NS = 550_000_000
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
  alternate_side: int = 0

  @property
  def side(self):
    return 1 if -180 < self.angle < 0 else 2 if 0 < self.angle < 180 else 0


class Fork(NamedTuple):
  timestamp: int  # original observation, stable across a brief reannouncement
  target: float
  side: int
  stub: Stub  # latest independently paired receipt, used for freshness


class Countdown(NamedTuple):
  stub: Stub
  carplay: bool
  start: int
  last: int
  initial_m: int
  last_m: int


class Ev4ForkPreview:
  def __init__(self):
    self.segments: deque[Segment] = deque(maxlen=16)
    self.stubs: deque[Stub] = deque(maxlen=32)
    self.forks: list[Fork] = []
    self.alternates: deque[Stub] = deque(maxlen=32)
    self.countdown: Countdown | None = None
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
    self.alternates.clear()
    self.countdown = None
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
    kind = values['STUB_BRANCH_TYPE']
    if values['STUB_PATH_INDEX'] != 8 or kind not in (0x49, 0xA9) or not 0 < offset <= MAX_OFFSET_M:
      return
    target = distance + offset
    attributes = (int(values['STUB_ROAD_CLASS_RAW']), int(values['STUB_FOW']), int(values['STUB_LANE_COUNT_RAW']))
    stub = Stub(timestamp, target, attributes, float(values['STUB_TURN_ANGLE']))
    # A9 describes another leg, never a standalone preview or a selected route.
    while self.alternates and timestamp - self.alternates[0].timestamp > ALTERNATE_LEAD_NS:
      self.alternates.popleft()
    if kind == 0xA9:
      if values['STUB_SUB_PATH_FLAGS'] == 0:
        self.alternates.append(stub)
      return

    for i, fork in enumerate(self.forks):
      if abs(fork.stub.target - target) <= PAIR_M:
        if fork.side != stub.side:
          self.forks[i] = fork._replace(side=0)  # conflicting directions cannot verify guidance
        return

    if not any(abs(s.target - target) <= PAIR_M and s.angle == stub.angle and s.attributes == attributes for s in self.stubs):
      # Duplicate receipts of one angle are common. Conflicting angles,
      # zero, same-side legs and sharp city turns cannot establish a side.
      angles = {s.angle for s in self.alternates if s.timestamp < timestamp and abs(s.target - target) <= PAIR_M}
      if len(angles) == 1:
        angle = angles.pop()
        if angle * stub.angle < 0 and max(abs(angle), abs(stub.angle)) < 45:
          stub = stub._replace(alternate_side=1 if angle < 0 else 2)
      self.stubs.append(stub)
      self._pair(target, distance)

  def update(self, cp, distance, ret, *, live, reset_time, pending, exit_points, tbt_anchor):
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

    if self.forks:
      self.forks = [f for f in self.forks if f.target > distance and 0 <= now - f.stub.timestamp <= MAX_AGE_NS]
    if not self.forks or not self.forks[0].side:
      self.countdown = None
      return
    fork = self.forks[0]
    side = fork.side
    matches = self._guidance_matches(ret, pending, distance, exit_points)
    if matches and ret.vehicleNaviTurnInfo != fork.side + 2:
      # The geometry stays anchored to 0x49. Change only the preview arrow.
      receipt = cp.ts_nanos.get(0x2A3, {}).get('TBT_DISPLAY_TYPE', 0)
      matches = self._confirm_alternate(fork.stub, now, receipt, tbt_anchor)
      if matches:
        side = fork.stub.alternate_side
    else:
      self.countdown = None
    ret.vehicleNaviForkPreview = {'distance': fork.target - distance, 'side': side, 'guidanceMatches': matches}

  def _confirm_alternate(self, stub, now, receipt, anchor):
    # Use the receiver's raw distance in metres before odometer interpolation.
    # A frozen code can still appear to count down in vehicleNaviTurnDistance.
    if anchor is None or receipt < stub.timestamp or not 0 <= now - receipt <= MAX_TBT_GAP_NS:
      self.countdown = None
      return False
    _, _, meters, carplay = anchor
    prev = self.countdown
    if (prev is None or prev.stub is not stub or prev.carplay != carplay
        or not 0 <= receipt - prev.last <= MAX_TBT_GAP_NS or meters > prev.last_m):
      self.countdown = Countdown(stub, carplay, receipt, receipt, meters, meters)
      return False
    if receipt != prev.last:
      self.countdown = prev._replace(last=receipt, last_m=meters)
    return receipt - prev.start >= CONFIRM_NS and meters < prev.initial_m

  def _guidance_matches(self, ret, pending, distance, exit_points):
    if ret.vehicleNaviTurnSource != 1 or pending or getattr(ret, 'vehicleNaviTurnDistanceUnconfirmed', False):
      return False
    fork = self.forks[0]
    # The projection 0x95 icon does not establish a side on EV4.
    if ret.vehicleNaviTurnDisplayType == 0x95 or ret.vehicleNaviTurnInfo not in (3, 4):
      return False
    if ret.vehicleNaviTurnInfo - 2 not in (fork.side, fork.stub.alternate_side):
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
