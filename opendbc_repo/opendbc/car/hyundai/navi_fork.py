"""Adapt validated ADASIS SEGMENT/STUB samples to the common fork matcher."""
import math
from typing import NamedTuple

from opendbc.car.common.navi_fork import BranchRecord, SECOND, SelectedFork
from opendbc.car.hyundai.navi_turn import accepted_navigation_batch


class ForkSignals(NamedTuple):
  segment: int
  alternate: int
  stub: int
  path: int
  other_path: int
  road_form: int
  overlay: str


# Match the wire format, not the model. Wrapped ADASIS has different frame
# layouts and its existing native turn receiver owns those instructions.
LEGACY_FORK = ForkSignals(0x4B9, 0x4C1, 0x4BF, 8, 9, 5, "hyundai_canfd_navi_fork")


class ForkReceiver:
  def __init__(self, signals: ForkSignals):
    self.signals = signals
    self.matcher = SelectedFork(signals.road_form)
    self.sources = ((signals.segment, "BYTE_1"), (signals.alternate, "SEG_OFFSET"), (signals.stub, "STUB_OFFSET"))
    self.last_time = 0
    self.distance = 0.
    self.route_time = 0
    self.reset_time = 0

  def clear(self):
    self.route_time = 0
    self.matcher.clear()

  def _consume(self, stamp, address, v):
    p = self.signals
    angle = None
    if address == p.segment:
      # Only the three header bytes carry route/path/offset. Lane fields are
      # already decoded by the shared CAN parser.
      if all(v[f"BYTE_{i}"] == 255 for i in range(1, 9)):
        return
      header = int(v["BYTE_1"]) | (int(v["BYTE_2"]) << 8) | (int(v["BYTE_3"]) << 16)
      offset = header & 8191
      if header >> 22 != 1 or (header >> 13) & 63 != p.path or offset == 8191:
        self.clear()
        return
      self.route_time = stamp
      selected = True
      road = int(v["BYTE_5"])
    elif address == p.alternate:
      if v["SEG_PATH_INDEX"] != p.other_path or v["SEG_CALC_ROUTE"] != 0:
        return
      selected = False
      offset, road = int(v["SEG_OFFSET"]), int(v["SEG_LANE_FOW"])
    else:
      kind = (v["STUB_BRANCH_TYPE"], v["STUB_SUB_PATH_FLAGS"])
      if v["STUB_PATH_INDEX"] != p.path or kind not in ((0xA9, 0), (0x49, 1)):
        return
      if not int(v["STUB_ROAD_ATTR"]) & 8:
        self.clear()
        return
      selected = kind == (0xA9, 0)
      offset, road = int(v["STUB_OFFSET"]), int(v["STUB_LANE_FOW"])
      angle = float(v["STUB_TURN_ANGLE"])
    if self.route_time and 0 < offset <= 2500:
      self.matcher.add(BranchRecord(stamp, self.distance + offset, selected, road & 15, road >> 4, angle))

  def update(self, cp, state, ret):
    now, distance = cp._last_update_nanos, state.totalDistance
    turn = state.navi_turn
    if (not ret.canValid or ret.canTimeout or ret.gearShifter != "drive" or not math.isfinite(distance) or not math.isfinite(ret.vEgo) or
        turn.explicit_tbt_seen or not turn.live or turn.path != self.signals.path):
      self.clear()
      self.last_time = now
      return
    if now == self.last_time:
      return  # No new CAN tick. Do not publish or refresh a cached instruction.
    if now < self.last_time or now - self.last_time > SECOND or distance < self.distance - .5:
      self.clear()
      self.distance = distance
    self.distance = max(self.distance, distance)
    # Reuse the accepted samples, including all frames of a burst. Never join
    # records across a lost reset, a stale packet or the previous route.
    packets = []
    for addr, key in self.sources:
      batch = cp.vl_all[addr]
      count = len(batch.get(key, ()))
      if not count:
        continue
      samples = list(accepted_navigation_batch(cp, addr, key))
      if len(samples) != count or any(t <= self.last_time or now - t > SECOND for t, _ in samples):
        self.clear()
        self.last_time = now
        return
      packets.extend((t, addr, values) for t, values in samples)
    self.last_time = now
    if turn.reset_time != self.reset_time:
      # A cancelled route and its replacement can share one CAN batch. Forget the old forks before reading it.
      self.reset_time = turn.reset_time
      self.clear()
    for stamp, addr, values in sorted(packets, key=lambda x: x[0]):
      # The SEGMENT that starts a route carries the reset time itself.
      if stamp > turn.reset_time or (addr == self.signals.segment and stamp == turn.reset_time):
        self._consume(stamp, addr, values)

    if (not self.route_time or now - self.route_time > 600 * SECOND or ret.vEgo < 15 / 3.6 or
        not ret.vehicleNaviCurveRoadAllowed or not ret.vehicleNaviCurveRouteActive or ret.vehicleNaviCurveRouteState != 1 or
        state.vehicleNaviCurvePathIndex != self.signals.path or ret.vehicleNaviTurnSource != 2 or ret.vehicleNaviTurnInfo != -1):
      return
    fork = self.matcher.guidance(now, self.distance)
    if fork is not None:
      ret.vehicleNaviAdasisForkSide, ret.vehicleNaviAdasisForkDistance = fork
