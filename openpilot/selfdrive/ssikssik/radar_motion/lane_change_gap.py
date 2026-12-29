"""Bounded ACC departure credit; never reduce the common following time.

Coordinates: model/pose y is right-positive, radar yRel is left-positive.
The session frame is fixed at lane-change entry. Measured yaw and speed, not
the moving model path, establish that ego has actually started moving aside.
Only the selected leadOne/leadTwo enter this tracker. Stored entry identities
can veto acceleration relief; they never add or retain a braking obstacle.
Confidence below is an evidence ramp, NOT a calibrated collision probability.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Any

import numpy as np

from openpilot.selfdrive.ssikssik.t_follow import FOLLOW_BRAKE


BODY_CLEARANCE_M = 2.5  # combined half widths plus uncertainty; not lane centres
CLEARANCE_MARGIN_S = 0.35
MAX_CREDIT_S = 0.25
MAX_CREDIT_M = 4.0
MIN_RETAINED_RATIO = 0.80
CHECK_TIMES = np.linspace(0.0, 3.0, 61)

# LaneChangeFastAccel (opt-in). Logs (EV4, 8 overtakes) showed the default
# credit never engaged: a clear destination lane has no leadTwo, TF < 0.8 s is
# rejected, and the old lead kept braking ego for 2.0-3.3 s until radard
# switched leadOne. Fast mode accepts a clear destination (blind spot still
# vetoes) and checks the side-lane lead against both the previous gap and
# the normal MPC gap before releasing the departing lead's following time.
FAST_COMFORT_BRAKE = 2.4
FAST_OPENING_COMFORT_BRAKE = FOLLOW_BRAKE
FAST_CONFIDENCE_RISE_S = 0.20
# Yaw-integrated ego offset lags the real motion and the fixed-frame lead
# position drifts with heading error x distance (EV4 logs: 0.3-0.8 m at
# 50 m), so fast mode confirms on ego motion alone. Without measured body
# clearance the departing lead is checked as if ego stayed in lane for the
# whole CHECK_TIMES horizon.
FAST_MIN_OFFSET_M = 0.15
FAST_MIN_PROGRESS_M = 0.05
FAST_MIN_RATE_MPS = 0.15


@dataclass(frozen=True)
class GapLead:
  radarTrackId: int
  dRel: float
  yRel: float
  vRel: float
  vLead: float
  aLeadK: float
  aLeadTau: float = 1.5
  status: bool = True
  radar: bool = True
  modelProb: float = 0.0

  @classmethod
  def read(cls, lead: Any) -> GapLead | None:
    if lead is None or not lead.status or not lead.radar or lead.radarTrackId < 0:
      return None
    values = [float(getattr(lead, key, math.nan)) for key in ('dRel', 'yRel', 'vRel', 'vLead', 'aLeadK')]
    if not all(math.isfinite(v) for v in values) or not -30.0 < values[0] < 160.0 or abs(values[1]) > 12.0:
      return None
    if not 0.0 <= values[3] <= 70.0 or abs(values[2]) > 70.0 or not -10.0 <= values[4] <= 5.0:
      return None
    return cls(int(lead.radarTrackId), *values)


@dataclass(frozen=True)
class LaneChangeGapPlan:
  active: bool = False
  primary_id: int = -1
  targets: tuple[GapLead, ...] = ()
  clearance_s: float = 0.0
  confidence: float = 0.0
  reason: str = 'inactive'
  entry_ids: tuple[int, ...] = ()
  selected_ids: tuple[int, ...] = ()
  fast: bool = False

  def credit(self, primary: Any, horizons: np.ndarray, v_ego: float, max_accel: float,
             t_follow: float, stop_distance: float, ratio: float) -> np.ndarray:
    empty = np.zeros_like(horizons)
    lead = GapLead.read(primary)
    if self.fast:
      if (not self.active or not 0.0 < self.confidence <= 1.0 or not 0.0 <= self.clearance_s <= 2.5 or lead is None
          or lead.radarTrackId != self.primary_id or lead.vLead < 4.0 or lead.aLeadK < -1.0
          or not all(math.isfinite(v) for v in (v_ego, max_accel, t_follow, stop_distance))
          or not 5.0 <= v_ego <= 35.0 or not 0.0 < t_follow <= 3.0 or stop_distance < 0.0):
        return empty
    elif (not self.active or not 0.0 < self.confidence <= 1.0 or not 0.0 < self.clearance_s <= 2.5 or not self.targets or lead is None
        or lead.radarTrackId != self.primary_id or lead.vLead < 4.0 or lead.aLeadK < -1.0
        or not all(math.isfinite(v) for v in (v_ego, max_accel, t_follow, stop_distance, ratio))
        or not 5.0 <= v_ego <= 35.0 or t_follow < 0.8 or not 0.0 < ratio < 1.0):
      return empty
    # Check the whole transition under the allowed ego acceleration, not only
    # the arrival point or the previous MPC trajectory. Targets retain full TF.
    accel = max(0.0, max_accel)
    clearance_end = self.clearance_s + CLEARANCE_MARGIN_S
    ego_x = v_ego * CHECK_TIMES + 0.5 * accel * CHECK_TIMES**2
    ego_v = v_ego + accel * CHECK_TIMES
    for obstacle in (lead, *self.targets):
      brake = min(-1.0, obstacle.aLeadK)
      moving_t = np.minimum(CHECK_TIMES, max(0.0, obstacle.vLead) / -brake)
      obstacle_x = obstacle.dRel + obstacle.vLead * moving_t + 0.5 * brake * moving_t**2
      obstacle_v = np.maximum(0.0, obstacle.vLead + brake * CHECK_TIMES)
      gap = obstacle_x - ego_x
      if obstacle is lead:
        before_clearance = (CHECK_TIMES <= clearance_end) if self.clearance_s > 0.0 else np.ones_like(CHECK_TIMES, dtype=bool)
        minimum = max(8.0, stop_distance + 2.0) + np.maximum(0.0, ego_v - obstacle_v)**2 / 5.0
        if np.any(gap[before_clearance] <= minimum[before_clearance]):
          return empty
      elif self.fast:
        # The destination lead keeps its full TF along ego's accelerating path.
        own = min(0.0, obstacle.aLeadK)
        own_t = np.minimum(CHECK_TIMES, max(0.0, obstacle.vLead) / -own) if own < 0.0 else CHECK_TIMES
        own_x = obstacle.dRel + obstacle.vLead * own_t + 0.5 * own * own_t**2
        own_v = np.maximum(0.0, obstacle.vLead + own * CHECK_TIMES)
        # Use the smaller stopping-distance credit at each instant. Ego can catch up mid-transition.
        divisor = np.where(own_v > ego_v, 2.0 * FAST_OPENING_COMFORT_BRAKE, 2.0 * FAST_COMFORT_BRAKE)
        follow_gap = own_x - ego_x + (own_v**2 - ego_v**2) / divisor
        if np.any(follow_gap <= stop_distance + t_follow * ego_v) or np.any(own_x - ego_x <= stop_distance):
          return empty
      else:
        minimum = stop_distance + t_follow * ego_v + np.maximum(0.0, ego_v**2 - obstacle_v**2) / 5.0
        if np.any(gap <= minimum):
          return empty
    if self.fast:
      # Release the departing lead's following time only. Its collision
      # margin above was checked up to measured body clearance.
      amount = t_follow * v_ego * self.confidence
      start = 0.15
    else:
      amount = min(MAX_CREDIT_M, MAX_CREDIT_S * v_ego,
                   (1.0 - max(MIN_RETAINED_RATIO, ratio)) * t_follow * v_ego) * self.confidence
      start = clearance_end
    return amount * np.clip((horizons - start) / 0.5, 0.0, 1.0)


class LaneChangeGapTracker:
  def __init__(self):
    self.reset()

  def reset(self):
    self.direction = 0
    self.started = self.last_time = 0.0
    self.heading = self.ego_y = 0.0
    self.primary_id = -1
    self.history = deque()
    self.target_ids = ()
    self.targets_since = 0.0
    self.previous_leads = {}
    self.entry_ids = ()
    self.selection_changed = False
    self.fast = False
    self.confirmed_since = None

  def update(self, *, now: float, direction: int, v_ego: float, yaw_rate: float,
             path_t: tuple, path_x: tuple, path_y: tuple, primary: Any,
             secondary: Any = None, blindspot: bool = False, valid: bool = True,
             side_leads: tuple | None = None, side_lead: Any = None, fast: bool = False) -> LaneChangeGapPlan:
    active = direction in (-1, 1)
    if side_leads is not None:
      # A stale caller must not crash planning or turn unselected side returns
      # into braking obstacles. Require the selected-pair API for any credit.
      self.reset()
      return LaneChangeGapPlan(active=active, reason='legacy-side-input')
    if not active or not valid or not math.isfinite(now):
      self.reset()
      return LaneChangeGapPlan(active=active, reason='invalid-input' if active else 'inactive')
    lead = GapLead.read(primary)
    second = GapLead.read(secondary)
    targets = (second,) if second is not None and second.dRel > 0.0 else ()
    invalid_target = secondary is not None and secondary.status and second is None
    selected_ids = tuple(l.radarTrackId if l is not None else -1 for l in (lead, second))
    if self.direction != direction or self.fast != bool(fast):
      self.reset()
      self.direction = direction
      self.fast = bool(fast)
      self.started = self.last_time = now
      self.primary_id = lead.radarTrackId if lead else -1
      self.entry_ids = selected_ids
    elif not 0.0 < now - self.last_time <= 0.15:
      self.selection_changed = True
    if self.fast:
      side = GapLead.read(side_lead)
      if side is not None and side.dRel > 0.0 and all(side.radarTrackId != l.radarTrackId for l in (lead, *targets) if l is not None):
        targets = (*targets, side)
      # Only the departing lead anchors the session; destination leads are
      # re-evaluated every frame and may appear, change or vanish.
      self.selection_changed |= selected_ids[0] != self.entry_ids[0]
    else:
      self.selection_changed |= selected_ids != self.entry_ids
    base = {'active': True, 'primary_id': self.primary_id, 'targets': targets,
            'entry_ids': self.entry_ids, 'selected_ids': selected_ids, 'fast': self.fast}
    def inactive(reason):
      self.confirmed_since = None
      return LaneChangeGapPlan(**base, reason=reason)
    if not all(math.isfinite(v) for v in (v_ego, yaw_rate)) or not 5.0 <= v_ego <= 35.0 or abs(yaw_rate) > 0.08:
      self.history.clear()
      self.selection_changed = True
      self.last_time = now
      return inactive('pose-or-speed')
    if self.selection_changed:
      self.history.clear()
      self.last_time = now
      return inactive('selected-leads-changed')
    dt = now - self.last_time
    self.ego_y += v_ego * math.sin(self.heading + yaw_rate * dt * 0.5) * dt
    self.heading += yaw_rate * dt
    self.last_time = now
    current = {l.radarTrackId: l for l in (lead, *targets) if l is not None}
    discontinuous = any(
      abs(l.dRel - old.dRel - old.vRel * dt) > 2.0 or abs(l.vLead - old.vLead) > 3.0
      or abs(l.yRel - old.yRel) > 0.8
      for key, l in current.items() if (old := self.previous_leads.get(key)) is not None
    )
    self.previous_leads = current
    if discontinuous:
      self.history.clear()
      self.targets_since = now
      return inactive('track-discontinuity')
    if now - self.started > 6.0 or abs(self.heading) > 0.15:
      return inactive('session-limit')
    if lead is None or lead.radarTrackId != self.primary_id or not 8.0 < lead.dRel < 60.0:
      self.history.clear()
      return inactive('primary-changed')
    if (blindspot or invalid_target or (second is not None and second.dRel <= 3.0) or (not targets and not self.fast)
        or any(l.radarTrackId == lead.radarTrackId for l in targets)):
      self.targets_since = now
      return inactive('destination-unconfirmed')
    ids = tuple(sorted(l.radarTrackId for l in targets))
    if ids != self.target_ids:
      if not self.fast:
        self.targets_since = now
      self.target_ids = ids
    # Reconstruct target lateral position in a fixed frame. Raw yRel movement
    # caused only by ego yaw cannot masquerade as body clearance.
    front_y = self.ego_y + lead.dRel * math.sin(self.heading) - lead.yRel * math.cos(self.heading)
    self.history.append((now, self.ego_y, front_y))
    while self.history and now - self.history[0][0] > 0.5:
      self.history.popleft()
    if len(self.history) < 6 or now - self.history[0][0] < 0.25:
      return inactive('confirm-motion')
    old_t, old_y, old_front_y = self.history[0]
    actual_progress = direction * (self.ego_y - old_y)
    if self.fast:
      return self._fast_departure(base, inactive, now, direction, actual_progress / (now - old_t), actual_progress,
                                  front_y, path_t, path_x, path_y)
    if (direction * self.ego_y < 0.25 or actual_progress < 0.10
        or actual_progress / (now - old_t) < 0.25
        or abs(front_y - old_front_y) > 0.10 or now - self.targets_since < 0.30):
      return inactive('unconfirmed-motion')
    if (len(path_t) < 6 or len(path_t) != len(path_x) or len(path_t) != len(path_y)
        or not all(math.isfinite(v) for v in (*path_t, *path_x, *path_y))
        or any(b <= a for a, b in zip(path_t, path_t[1:], strict=False)) or path_t[0] > 0.1 or path_t[-1] < 3.0):
      return inactive('invalid-path')
    times = CHECK_TIMES
    xs, ys = np.interp(times, path_t, path_x), np.interp(times, path_t, path_y)
    predicted_y = self.ego_y + xs * math.sin(self.heading) + ys * math.cos(self.heading)
    separation = direction * (predicted_y - front_y)
    # Do not assume the requested path crosses faster than the lateral motion
    # already measured. A path-only jump cannot advance the clearance time.
    observed_rate = actual_progress / (now - old_t)
    separation = np.minimum(separation, direction * (self.ego_y - front_y) + observed_rate * times)
    # Require sustained clearance, including an expanding lateral uncertainty
    # envelope. Never clear solely because a remote path point changed lanes.
    clear = separation > BODY_CLEARANCE_M + 0.2 * times
    indices = np.flatnonzero(clear & (times >= 0.35) & (times <= 2.5))
    if not len(indices):
      return inactive('no-clearance')
    first = int(indices[0])
    if not np.all(clear[first:]) or np.any(direction * np.diff(predicted_y) < -0.02):
      return inactive('path-reentry')
    confidence = min(1.0, max(0.0, (now - self.targets_since - 0.30) / 0.30))
    return LaneChangeGapPlan(**base, clearance_s=float(times[first]), confidence=confidence, reason='confirmed-departure')

  def _fast_departure(self, base, inactive, now, direction, observed_rate, actual_progress, front_y, path_t, path_x, path_y):
    if direction * self.ego_y < FAST_MIN_OFFSET_M or actual_progress < FAST_MIN_PROGRESS_M or observed_rate < FAST_MIN_RATE_MPS:
      return inactive('unconfirmed-motion')
    if (len(path_t) < 6 or len(path_t) != len(path_x) or len(path_t) != len(path_y)
        or not all(math.isfinite(v) for v in (*path_t, *path_x, *path_y))
        or any(b <= a for a, b in zip(path_t, path_t[1:], strict=False)) or path_t[0] > 0.1 or path_t[-1] < 3.0):
      return inactive('invalid-path')
    times = CHECK_TIMES
    xs, ys = np.interp(times, path_t, path_x), np.interp(times, path_t, path_y)
    predicted_y = self.ego_y + xs * math.sin(self.heading) + ys * math.cos(self.heading)
    if np.any(direction * np.diff(predicted_y) < -0.02):
      return inactive('path-reentry')  # an aborting manoeuvre never earns credit
    separation = np.minimum(direction * (predicted_y - front_y), direction * (self.ego_y - front_y) + observed_rate * times)
    clear = separation > BODY_CLEARANCE_M + 0.2 * times
    indices = np.flatnonzero(clear & (times >= 0.35) & (times <= 2.5))
    clearance = float(times[indices[0]]) if len(indices) and np.all(clear[indices[0]:]) else 0.0
    if self.confirmed_since is None:
      self.confirmed_since = now
    confidence = min(1.0, (now - self.confirmed_since + 0.05) / FAST_CONFIDENCE_RISE_S)
    return LaneChangeGapPlan(**base, clearance_s=clearance, confidence=confidence,
                             reason='confirmed-departure' if clearance > 0.0 else 'moving-in-lane-check')
