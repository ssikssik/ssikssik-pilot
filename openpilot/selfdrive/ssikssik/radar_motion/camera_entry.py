"""Early risk for a slower adjacent vehicle that the camera already moves its lead to.

The camera lead slides from the current lead to the entering vehicle about a second before the
vehicle's radar track overlaps our path. Neither sign is enough alone: the camera range may jump on
its own, and radar tracks beside us are common. Together they only raise the bounded cut-in risk;
they never select or change a lead.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Any

from openpilot.selfdrive.ssikssik.radar_motion.predictor import project_to_model_path

WINDOW_S = 0.8
CONFIRM_S = 0.1
TRACK_WINDOW_S = 1.0
TRACK_MIN_S = 0.7
MAX_GAP_S = 0.25
MAX_FRAME_S = 0.15
MIN_EGO_SPEED = 8.0
MAX_YAW_RATE = 0.05
MIN_VISION_PROBABILITY = 0.6
MIN_VISION_SHRINK_M = 3.0  # beyond what the camera lead's own speed explains
MIN_PRIMARY_GAP_M = 10.0
MIN_VISION_GAP_M = 5.0
MIN_RANGE_M = 8.0
MIN_CLOSING_SPEED = 2.0
MIN_LEAD_SPEED = 3.0
MAX_SPEED_DELTA = 2.5
LATERAL_RANGE_M = (1.0, 4.0)
MIN_INWARD_M = 0.1
RECENT_S = 0.28
MAX_REMAINING = 2.0 / 3.0  # the camera range has covered a third of the way to the vehicle
SCORE = 0.3


class CameraEntryRisk:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._vision: deque[tuple[float, float, float]] = deque()  # time, range, predicted range change since the last frame
    self._tracks: dict[int, deque[tuple[float, float, float, float]]] = {}  # time, dRel, |dPath|, |yRel|
    self._candidate: int | None = None
    self._since_s = 0.0
    self._time_s: float | None = None

  def _vision_shrunk(self, time_s: float, v_ego: float, vision: Any | None) -> bool:
    if vision is None or not vision.probability > MIN_VISION_PROBABILITY:
      self._vision.clear()
      return False
    predicted = (vision.velocity - v_ego) * (time_s - self._vision[-1][0]) if self._vision else 0.0
    self._vision.append((time_s, vision.d_rel, predicted))
    while time_s - self._vision[0][0] > WINDOW_S + 0.02:
      self._vision.popleft()
    if time_s - self._vision[0][0] < WINDOW_S - 0.08:
      return False
    expected = self._vision[0][1] + sum(change for _, _, change in list(self._vision)[1:])
    return min(expected, self._vision[0][1]) - vision.d_rel > MIN_VISION_SHRINK_M

  def _track(self, time_s: float, point: Any, d_path: float) -> bool:
    history = self._tracks.setdefault(point.track_id, deque())
    if history and (time_s - history[-1][0] > MAX_GAP_S or abs(history[-1][1] - point.d_rel) > 4.0):
      history.clear()
    history.append((time_s, point.d_rel, abs(d_path), abs(point.y_rel)))
    while time_s - history[0][0] > TRACK_WINDOW_S + 0.02:
      history.popleft()
    if time_s - history[0][0] <= TRACK_MIN_S or history[0][2] - abs(d_path) < MIN_INWARD_M:
      return False
    if history[0][3] - abs(point.y_rel) < 0.5 * MIN_INWARD_M:
      return False  # only our path moved
    # Radar offsets jitter by 0.05-0.15 m, so a shorter comparison would drop real entries.
    recent = next(sample[2] for sample in reversed(history) if time_s - sample[0] >= RECENT_S)
    return recent > abs(d_path)  # still coming in, not already going back out

  def update(self, time_s: float, v_ego: float, yaw_rate: float, points: Any, vision: Any | None,
             path: Any, lead_one: dict[str, Any] | None) -> tuple[Any, float] | None:
    """Return the entering front radar point and its lateral offset from our path."""
    values = (time_s, v_ego) if vision is None else (time_s, v_ego, vision.d_rel, vision.y_rel, vision.velocity)
    if not all(math.isfinite(value) for value in values) or \
       self._time_s is not None and not 0.0 < time_s - self._time_s <= MAX_FRAME_S:
      self.reset()
    if not math.isfinite(time_s) or not math.isfinite(v_ego):
      return None
    self._time_s = time_s
    if vision is not None and not all(math.isfinite(value) for value in values):
      vision = None
    shrunk = self._vision_shrunk(time_s, v_ego, vision)
    primary_range = float(lead_one["dRel"]) if lead_one is not None and lead_one.get("status") else -math.inf
    ready = shrunk and v_ego > MIN_EGO_SPEED and abs(yaw_rate) < MAX_YAW_RATE and \
      vision.d_rel < primary_range - MIN_VISION_GAP_M
    best = None
    for point in points:
      if point.source != "frontRadar" or not point.measured or point.track_id < 0 or \
         not (point.d_rel > MIN_RANGE_M and -MIN_CLOSING_SPEED > point.v_rel and point.v_lead > MIN_LEAD_SPEED):
        continue
      if not math.isfinite(point.d_rel) or not math.isfinite(point.y_rel) or not math.isfinite(point.v_lead):
        continue
      d_path = project_to_model_path(path, point.d_rel, point.y_rel).d_path
      moved_in = self._track(time_s, point, d_path)
      if ready and moved_in and LATERAL_RANGE_M[0] < abs(d_path) < LATERAL_RANGE_M[1] and \
         point.y_rel * vision.y_rel > 0.0 and point.d_rel < primary_range - MIN_PRIMARY_GAP_M and \
         0.5 * vision.d_rel < point.d_rel < vision.d_rel + 3.0 and \
         vision.d_rel - point.d_rel < MAX_REMAINING * (primary_range - point.d_rel) and \
         abs(point.v_lead - vision.velocity) < MAX_SPEED_DELTA:
        error = abs(point.d_rel - vision.d_rel)
        if best is None or error < best[0]:
          best = error, point, d_path
    self._tracks = {track_id: history for track_id, history in self._tracks.items() if time_s - history[-1][0] <= MAX_GAP_S}
    if best is None:
      self._candidate = None
      return None
    _, point, d_path = best
    if self._candidate != point.track_id:
      self._candidate = point.track_id
      self._since_s = time_s
    return (point, d_path) if time_s - self._since_s >= CONFIRM_S - 0.01 else None
