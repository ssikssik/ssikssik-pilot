"""Read-only monitor observations. Use StockCan's decoded samples, never change the TBT or ATC inputs."""
import math
from collections import deque
from statistics import median
from time import monotonic_ns
from typing import NamedTuple

from opendbc.car import structs
from opendbc.car.hyundai.canfd_signals import fresh_values
from opendbc.car.hyundai.navi_lane import NaviLaneEstimator

SEC = 1_000_000_000
MAX_AGE = 120 * SEC
NODE_MARGIN = 20.


class _Part(NamedTuple):
  stamp: int
  node: float
  kind: str
  road: int
  angle: float


class _Fork(NamedTuple):
  node: float
  stamp: int
  selected: float
  other: float
  visible: bool


class StockDisplay:
  def __init__(self):
    self.lanes = NaviLaneEstimator()
    self.parts = deque(maxlen=64)
    self.points = deque(maxlen=16)
    self.curves = deque(maxlen=192)
    self.intersections = deque(maxlen=64)
    self.seen = {}
    self.pending = []
    self.invalid = False
    self.last_time = self.last_receive = self.route = 0
    self.distance = 0.
    self._clear()

  def invalidate(self):
    self.invalid = True

  def observe(self, sample, data):
    # Keep the original order within a burst. Samples are owned by StockCan and never modified.
    last = self.pending[-1][0]["receivedMonoTime"] if self.pending else self.last_time
    if len(self.pending) < 64 and sample["receivedMonoTime"] >= last:
      self.pending.append((sample, bytes(data)))
    else:
      self.invalidate()

  def _clear(self):
    self.parts.clear()
    self.points.clear()
    self.curves.clear()
    self.seen.clear()
    self.intersections.clear()
    self.route = 0
    self.cached_node = self.cached_profiles = None
    self.cache_until = 0

  def _pair(self, part):
    self.parts.append(part)
    pieces = {}
    for old in reversed(self.parts):
      if part.stamp - old.stamp > 8 * SEC:
        break
      if abs(old.node - part.node) < NODE_MARGIN:
        pieces.setdefault(old.kind, old)
    if len(pieces) != 4 or not self.route:
      return
    a, b = pieces["selected"], pieces["other"]
    if (max(x.node for x in pieces.values()) - min(x.node for x in pieces.values()) >= NODE_MARGIN or
        a.road != pieces["segment"].road or b.road != pieces["alternate"].road or
        any(x.road >> 4 in (0, 15) for x in (a, b))):
      return
    delta = a.angle - b.angle
    if max(abs(a.angle), abs(b.angle)) > 60 or not 5 <= abs(delta) <= 75:
      return
    forms = a.road & 15, b.road & 15
    split = forms == (5, 5) and a.angle * b.angle < 0
    exit_pair = forms == (5, 2) and b.angle == 0
    visible = (split or exit_pair) and abs(delta) < 45
    for i, old in enumerate(self.points):
      if abs(old.node - a.node) < NODE_MARGIN:
        # A repeat must neither drag the target forward nor re-arm a contradictory direction.
        if not visible or (old.selected - old.other) * delta <= 0 or (old.other == 0) != exit_pair:
          self.points[i] = old._replace(visible=False)
        return
    self.points.append(_Fork(a.node, part.stamp, a.angle, b.angle, visible))

  def _sample(self, row, data):
    stamp, address, path = row["receivedMonoTime"], row["address"], row["pathIndex"]
    if address == 0x4B9:
      if path != 8 or row["routeState"] != 1:
        self._clear()
        return
      self.route = stamp
    offset = row["offsetM"]
    if offset > 2500:
      return
    # A burst of repeated 0x4BA frames would evict the other road's 0x4DC
    # profile before reaching the fork. Refresh route liveness above, but
    # retain each exact payload just once per 200 ms in the display buffers.
    key = (address, data)
    if key in self.seen and stamp - self.seen[key] < SEC // 5:
      return
    if len(self.seen) >= 128:
      self.seen.pop(next(iter(self.seen)))
    self.seen[key] = stamp
    node = self.distance + offset
    angle = 0.
    if address == 0x4B9:
      kind = "segment"
    elif address == 0x4C1 and path == 9 and row["routeState"] == 0:
      kind = "alternate"
    elif address == 0x4BF and path == 8:
      kind = {(169, 0): "selected", (73, 1): "other"}.get((row["branchType"], row["subPathFlags"]))
      if kind is None:
        return
      if not row["roadAttr"] & 8:
        self._clear()
        return
      if 0 < offset <= 2000 and not any(abs(node - x) < 8 for x in self.intersections):
        self.intersections.append(node)
      angle = row["turnAngleDeg"]
    elif address in (0x4BA, 0x4DC):
      radius = row["signedRadiusM"]
      if 25 <= abs(radius) <= 1800:
        self.curves.append((node, path, round(radius, 1), stamp))
        self.cache_until = 0
      return
    else:
      return
    road = (row["laneCountRaw"] << 4) | row["roadForm"]
    self._pair(_Part(stamp, node, kind, road, angle))

  def _profiles(self, node, now):
    """Two sets of ten signed curvature samples near a confirmed fork. Never draw half a pair."""
    if self.cached_node == node and now < self.cache_until:
      return self.cached_profiles
    self.cached_node, self.cached_profiles = node, None
    self.cache_until = now + MAX_AGE
    groups = {8: {}, 9: {}}
    for target, path, radius, stamp in self.curves:
      offset = target - node
      if -7.5 <= offset <= 128 and 0 <= now - stamp < MAX_AGE:
        groups[path].setdefault(round(offset), []).append(-100000. / radius)
        self.cache_until = min(self.cache_until, stamp + MAX_AGE)
    profiles = []
    for group in groups.values():
      if not group or min(group) > 32 or max(group) < 23:
        return None
      knots = sorted((x, median(values)) for x, values in group.items())
      samples = []
      i = 0
      for x in range(0, 91, 10):
        while i + 1 < len(knots) and knots[i + 1][0] <= x:
          i += 1
        x0, value = knots[i]
        if x > x0 and i + 1 < len(knots):
          x1, next_value = knots[i + 1]
          value += (next_value - value) * (x - x0) / (x1 - x0)
        samples.append(round(value))
      profiles.append(samples)
    self.cached_profiles = tuple(profiles)
    return self.cached_profiles

  def publish(self, state, pt, cam, distance, turn, received):
    now = pt._last_update_nanos
    receipt = monotonic_ns()
    if not received:
      self.parts.clear()
      self.seen.clear()
      self.pending.clear()
      if not (0 <= now - self.last_time < SEC // 10 and 0 <= receipt - self.last_receive < SEC // 10):
        self._clear()
        self.lanes.reset()
      return
    if (not state.canValid or state.canTimeout or now <= 0 or not math.isfinite(distance) or
        not math.isfinite(state.vEgo) or not math.isfinite(state.steeringAngleDeg)):
      self._clear()
      self.pending.clear()
      self.lanes.reset()
      return
    if now < self.last_time or now - self.last_time > SEC or distance + 1 < self.distance:
      self._clear()
      self.lanes.reset()
      self.distance = distance
    self.last_time = now
    self.last_receive = receipt
    blink = 1 if state.leftBlinker and not state.rightBlinker else 2 if state.rightBlinker and not state.leftBlinker else 0
    state.stockDisplayCurrentLane, state.stockDisplayLaneCount = self.lanes.update(
      pt, cam, now, blinker_dir=blink, steering_angle_deg=state.steeringAngleDeg, v_ego=state.vEgo,
      left_lane_line=state.leftLaneLine, right_lane_line=state.rightLaneLine)
    state.stockMapLaneCount = self.lanes.display_count
    hda = fresh_values(pt, "HDA_INFO_4A3", 0x4A3, 8, now, 2 * SEC)
    pos = fresh_values(pt, "NEW_MSG_4B4", 0x4B4, 8, now, SEC)
    if (self.invalid or state.gearShifter != structs.CarState.GearShifter.drive or state.vehicleNaviTurnSource != 2 or
        turn.explicit_tbt_seen or not hda or hda.get("LinkClass", 7) == 7 or not pos or
        pos.get("POS_OFFSET", 8191) == 8191 or pos.get("POS_RANGE_AVG_SPEED", 511) >= 510):
      self._clear()
      self.pending.clear()
      self.invalid = False
      return
    self.distance = max(self.distance, distance)
    for row, data in self.pending:
      self._sample(row, data)
    self.pending.clear()
    if self.route and not 0 <= now - self.route <= 600 * SEC:
      self._clear()
    if state.vehicleNaviTurnInfo in (1, 2) and state.vehicleNaviTurnDistance > 0 and turn.points:
      # Only decorate the exact turn already selected by the shared receiver.
      point = turn.points[0]
      if (point["side"] == state.vehicleNaviTurnInfo and abs(point["target"] - self.distance - state.vehicleNaviTurnDistance) < 1. and
          not any(self.distance - 5 <= x < point["target"] - 15 for x in self.intersections)):
        state.vehicleNaviTurnAngle = point["angle"]
    if (not self.route or not self.points or state.vehicleNaviTurnInfo != -1 or state.vEgo < 15 / 3.6 or
        not (state.vehicleNaviCurveRouteState == 3 or (state.vehicleNaviCurveRouteState == 1 and state.vehicleNaviCurveRouteActive))):
      return
    best = min((p for p in self.points if p.node >= self.distance - 30 and now - p.stamp <= 600 * SEC), default=None)
    if (best is None or not best.visible or not SEC <= now - best.stamp <= MAX_AGE or
        not 0 < best.node - self.distance <= 2000 or any(0 < abs(p.node - best.node) < 60 for p in self.points)):
      return
    if best.other == 0 and not (state.vehicleNaviControlledAccessRoad and state.vehicleNaviCurveRouteActive and
                                state.vehicleNaviCurveRouteState == 1):
      return
    fork = state.init("stockDisplayFork")
    fork.distanceM = best.node - self.distance
    fork.selectedDeg, fork.otherDeg = best.selected, best.other
    if fork.distanceM <= 110:
      profiles = self._profiles(best.node, now)
      if profiles is not None:
        fork.selectedCurve, fork.otherCurve = profiles
