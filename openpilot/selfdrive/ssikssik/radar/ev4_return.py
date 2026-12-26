"""EV4 right-lane observations for automatic return only. Never a longitudinal lead."""
import math
from bisect import bisect_left
from typing import NamedTuple


class _History(NamedTuple):
  stamps: tuple[int, ...]
  distance: float
  y: float
  relative: float


def _line(line):
  # Model y is positive right, radar y is positive left.
  x, y = tuple(line.x), tuple(-v for v in line.y)
  if (2 <= len(x) <= 33 and len(x) == len(y) and all(map(math.isfinite, x + y))
      and all(a < b for a, b in zip(x, x[1:], strict=False))):
    return x, y
  return None


def _offset(line, distance, y):
  x, ys = line
  # Use the local normal. A sensor-relative y alone picks the wrong lane on bends.
  i = max(1, bisect_left(x, distance))
  dx, dy = x[i] - x[i - 1], ys[i] - ys[i - 1]
  return ((y - ys[i - 1]) * dx - (distance - x[i - 1]) * dy) / math.hypot(dx, dy)


class ReturnTracker:
  def __init__(self):
    self._history: dict[int, _History] = {}
    self._stamp = 0
    self._last = None

  def update(self, now, stamp, model_stamp, car_stamp, valid, ego, model, points):
    if not (valid and all(t > 0 and 0 <= now - t < 150_000_000 for t in (stamp, model_stamp, car_stamp))
            and math.isfinite(ego) and ego > 0. and len(model.laneLines) >= 4 and len(model.laneLineProbs) >= 4
            and all(.5 <= model.laneLineProbs[i] <= 1. for i in (2, 3))):
      self._history.clear()
      self._last = None
      self._stamp = 0
      return None
    if stamp == self._stamp:  # Model updates can reuse a radar scan. Do not count it twice.
      return self._last
    old = self._history if 0 < stamp - self._stamp <= 160_000_000 else {}
    self._history, self._stamp, self._last = {}, stamp, None
    candidates = {}
    for p in points:
      if p.measured and str(p.radarSource) == "frontRadar" and 0 <= p.trackId < 2**31:
        # Ambiguous IDs cannot establish continuity.
        candidates[p.trackId] = p if p.trackId not in candidates else None
    lines = None
    best = math.inf
    # Break ties in projected distance by track ID, as in the Rust BTreeMap.
    for key in sorted(candidates):
      p = candidates[key]
      if p is None:
        continue
      d, y, v = p.dRel, p.yRel, p.vRel
      prev = old.get(key)
      if not (25. < d <= 180. and math.isfinite(y) and v < -.5 and ego + v >= 15. / 3.6):
        continue
      if prev:
        dt = (stamp - prev.stamps[-1]) * 1e-9
        if abs(prev.distance + prev.relative * dt - d) > 3. or abs(prev.y - y) > 2. or abs(prev.relative - v) > 4.:
          prev = None
      # Only a confirmed distant lead may overlap the ordinary 100 m list at handover.
      if d <= 100. and not (prev and len(prev.stamps) == 10):
        continue
      if lines is None:
        lines = tuple(_line(line) for line in (model.position, model.laneLines[2], model.laneLines[3]))
        if None in lines:
          return None
      if any(not line[0][0] <= d <= line[0][-1] for line in lines):
        continue
      path, left, right = (_offset(line, d, y) for line in lines)
      if not (-5.2 <= path <= -2. and left < 0. < right and 2.4 <= right - left <= 5.):
        continue
      stamps = tuple(t for t in prev.stamps[-9:] if stamp - t <= 1_000_000_000) + (stamp,) if prev else (stamp,)
      self._history[key] = _History(stamps, d, y, v)
      # Rank by the same 3 + 5 + 8 s projection used at admission.
      projected = d + v * 16.
      if len(stamps) == 10 and projected < best:
        best = projected
        self._last = {"status": True, "radar": True, "radarTrackId": key, "dRel": d, "yRel": y, "dPath": path, "vRel": v, "vLead": ego + v, "vLeadK": ego + v}
    return self._last
