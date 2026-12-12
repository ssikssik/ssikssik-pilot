"""Bounded, multi-gate longitudinal assist for a braking vehicle ahead of leadOne (L2).

Uses multi-object front/corner radar tracks (liveTracks) aligned against the
modelV2 predicted path to softly suppress unnecessary acceleration and slightly
expand following time (t_follow) when a verified moving vehicle ahead of the
primary lead decelerates sharply.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np


# Eligibility & geometric alignment thresholds
LEAD2_MIN_EGO_SPEED_MPS = 30.0 / 3.6        # 30 km/h
LEAD2_MIN_L1_DIST_M = 3.0
LEAD2_MAX_L1_DIST_M = 80.0
LEAD2_MIN_BEHIND_L1_M = 5.0
LEAD2_MAX_DIST_M = 110.0
LEAD2_MAX_GAP_FROM_L1_M = 65.0
LEAD2_MAX_ABS_DPATH_M = 1.15
LEAD2_MAX_Y_DIFF_FROM_L1_M = 1.10

# Moving-to-braking clutter rejection & braking confirmation thresholds
LEAD2_ALLOWED_SOURCES = frozenset(("frontRadar", "corner235"))
LEAD2_MOVING_SPEED_MPS = 15.0 / 3.6         # 15 km/h minimum moving speed history
LEAD2_MIN_MOVING_HISTORY_S = 0.40           # continuous moving history before braking qualifies
LEAD2_BRAKE_ACCEL_THRESH = -1.2             # m/s^2 physical L2 accel (aRel + aEgo)
LEAD2_HARD_BRAKE_ACCEL = -3.0               # m/s^2 for severity = 1.0
LEAD2_BRAKE_DVDT_THRESH = -0.5              # m/s^2 filtered d(vLead)/dt cross-check
LEAD2_DEBOUNCE_S = 0.25                     # 5 frames at 20 Hz
LEAD2_HOLD_S = 1.0                          # brief hold during transient L1 occlusion
LEAD2_STALE_TRACK_S = 0.35
LEAD2_MAX_TIME_GAP_S = 1.0

# Gentle 2-stage output bounds (never hard-brakes on L2 alone)
LEAD2_MIN_ACCEL_LIMIT = -0.25               # m/s^2 mild coasting ceiling at max severity
LEAD2_MAX_ACCEL_LIMIT = 0.15                # m/s^2 acceleration suppression at threshold
LEAD2_MIN_T_FOLLOW_ADD_S = 0.15             # s extra following time at threshold
LEAD2_MAX_T_FOLLOW_ADD_S = 0.35             # s extra following time at max severity
LEAD2_T_FOLLOW_RISE_RATE = 0.40             # s/s
LEAD2_T_FOLLOW_DECAY_RATE = 0.25            # s/s
LEAD2_T_FOLLOW_FAST_DECAY_RATE = 0.60       # s/s when disabled / gas / blinker
LEAD2_MAX_ACCEL_STEP = 0.05                 # m/s^2 per 20 Hz plan step (<= 1.0 m/s^3 jerk)


@dataclass(frozen=True)
class Lead2PreDecelDecision:
  active: bool = False
  holding: bool = False
  accel_limit: float | None = None
  t_follow_offset: float = 0.0
  d_rel: float = 0.0
  v_lead: float = 0.0
  a_lead: float = 0.0


@dataclass
class _TrackHistory:
  last_t: float
  last_v: float
  moving_s: float = 0.0
  dv_dt: float = 0.0
  braking_s: float = 0.0


def apply_lead2_predecel_accel_limit(
  maximum_accel: float,
  a_desired: float,
  predecel_limit: float | None,
) -> float:
  """Apply the gentle L2 acceleration cap without relaxing existing tighter limits."""
  current_max = float(maximum_accel)
  if predecel_limit is None:
    return current_max
  target = float(predecel_limit)
  if target >= current_max:
    return current_max
  stepped = max(target, float(a_desired) - LEAD2_MAX_ACCEL_STEP)
  return min(current_max, stepped)


def _source_name(point: Any) -> str:
  return str(getattr(point, "radarSource", "")).rsplit(".", 1)[-1]


def _extract_model_xy(model_msg: Any) -> tuple[list[float], list[float]]:
  position = getattr(model_msg, "position", None)
  if position is None:
    return [], []
  xs = getattr(position, "x", None)
  ys = getattr(position, "y", None)
  if xs is None or ys is None:
    return [], []
  out_x: list[float] = []
  out_y: list[float] = []
  for x, y in zip(xs, ys, strict=False):
    fx, fy = float(x), float(y)
    if math.isfinite(fx) and math.isfinite(fy):
      out_x.append(fx)
      out_y.append(fy)
  return out_x, out_y


class Lead2PreDecelTracker:
  """Tracks moving radar objects ahead of leadOne and emits gentle predictive assistance."""

  def __init__(self) -> None:
    self._history: dict[tuple[str, int], _TrackHistory] = {}
    self._last_tracks_ns: int = 0
    self._last_update_s: float = -1.0
    self._active_until_s: float = -1.0
    self._active_severity: float = 0.0
    self._active_d_rel: float = 0.0
    self._active_v_lead: float = 0.0
    self._active_a_lead: float = 0.0
    self._t_follow_offset: float = 0.0

  def reset(self) -> None:
    self._history.clear()
    self._last_tracks_ns = 0
    self._last_update_s = -1.0
    self._active_until_s = -1.0
    self._active_severity = 0.0
    self._active_d_rel = 0.0
    self._active_v_lead = 0.0
    self._active_a_lead = 0.0
    self._t_follow_offset = 0.0

  def _decay_inactive(self, dt: float, *, fast: bool) -> Lead2PreDecelDecision:
    self._active_until_s = -1.0
    self._active_severity = 0.0
    rate = LEAD2_T_FOLLOW_FAST_DECAY_RATE if fast else LEAD2_T_FOLLOW_DECAY_RATE
    self._t_follow_offset = max(0.0, self._t_follow_offset - rate * dt)
    return Lead2PreDecelDecision(t_follow_offset=self._t_follow_offset)

  def _update_track_history(self, now_s: float, v_ego: float, points: Any) -> None:
    for p in points:
      src = _source_name(p)
      if src not in LEAD2_ALLOWED_SOURCES:
        continue
      v_rel = float(getattr(p, "vRel", math.nan))
      if not math.isfinite(v_rel):
        continue
      tid = int(getattr(p, "trackId", -1))
      key = (src, tid)
      v_lead = v_ego + v_rel
      hist = self._history.get(key)
      if hist is None or now_s - hist.last_t > LEAD2_STALE_TRACK_S or now_s < hist.last_t:
        self._history[key] = _TrackHistory(last_t=now_s, last_v=v_lead)
      else:
        dt_tr = now_s - hist.last_t
        if dt_tr > 1e-3:
          inst_dv = max(-8.0, min(6.0, (v_lead - hist.last_v) / dt_tr))
          alpha = min(1.0, dt_tr / 0.20)
          hist.dv_dt = hist.dv_dt + alpha * (inst_dv - hist.dv_dt)
          if v_lead >= LEAD2_MOVING_SPEED_MPS:
            hist.moving_s = min(10.0, hist.moving_s + dt_tr)
        hist.last_t = now_s
        hist.last_v = v_lead

    stale = [k for k, h in self._history.items() if now_s - h.last_t > LEAD2_STALE_TRACK_S]
    for k in stale:
      del self._history[k]

  def update(
    self,
    *,
    enabled: bool,
    reset_state: bool,
    dt: float,
    v_ego: float,
    a_ego: float,
    gas_pressed: bool,
    blinker_active: bool,
    lane_change_active: bool,
    lead_one: Any,
    live_tracks: Any,
    live_tracks_ns: int,
    model_msg: Any,
  ) -> Lead2PreDecelDecision:
    dt_clean = max(0.0, min(0.2, float(dt))) if math.isfinite(dt) else 0.05

    if not enabled or reset_state:
      self.reset()
      return Lead2PreDecelDecision()

    if live_tracks is None or live_tracks_ns <= 0:
      return self._decay_inactive(dt_clean, fast=True)

    now_s = live_tracks_ns * 1e-9
    if self._last_update_s >= 0.0 and (now_s < self._last_update_s or now_s - self._last_update_s > LEAD2_MAX_TIME_GAP_S):
      self.reset()

    points = getattr(live_tracks, "points", ()) or ()
    new_tracks_frame = live_tracks_ns > self._last_tracks_ns
    if new_tracks_frame:
      dt_tracks = (now_s - self._last_update_s) if self._last_update_s >= 0.0 else dt_clean
      dt_tracks = max(0.0, min(0.2, dt_tracks))
      self._update_track_history(now_s, v_ego, points)
      self._last_tracks_ns = live_tracks_ns
      self._last_update_s = now_s
    else:
      dt_tracks = 0.0

    # Immediate release on driver override, lane-change intent, low speed, or missing L1
    l1_status = bool(getattr(lead_one, "status", False)) if lead_one is not None else False
    l1_d = float(getattr(lead_one, "dRel", 0.0)) if l1_status else 0.0
    l1_y = float(getattr(lead_one, "yRel", 0.0)) if l1_status else 0.0
    l1_v = float(getattr(lead_one, "vLeadK", getattr(lead_one, "vLead", 0.0))) if l1_status else 0.0
    l1_a = float(getattr(lead_one, "aLeadK", getattr(lead_one, "aLead", 0.0))) if l1_status else 0.0

    if (
      gas_pressed
      or blinker_active
      or lane_change_active
      or not math.isfinite(v_ego)
      or v_ego < LEAD2_MIN_EGO_SPEED_MPS
      or not l1_status
      or not (LEAD2_MIN_L1_DIST_M <= l1_d <= LEAD2_MAX_L1_DIST_M)
    ):
      return self._decay_inactive(dt_clean, fast=True)

    model_x, model_y = _extract_model_xy(model_msg)
    has_model = len(model_x) >= 2
    max_l2_d = min(LEAD2_MAX_DIST_M, l1_d + LEAD2_MAX_GAP_FROM_L1_M)

    best: tuple[float, float, float] | None = None  # (d_rel, v_l2, a_l2)
    braking_keys: set[tuple[str, int]] = set()
    for p in points:
      src = _source_name(p)
      if src not in LEAD2_ALLOWED_SOURCES:
        continue
      d_rel = float(getattr(p, "dRel", math.nan))
      y_rel = float(getattr(p, "yRel", math.nan))
      v_rel = float(getattr(p, "vRel", math.nan))
      a_rel = float(getattr(p, "aRel", math.nan))
      if not (
        math.isfinite(d_rel) and math.isfinite(y_rel)
        and math.isfinite(v_rel) and math.isfinite(a_rel)
      ):
        continue
      if not (l1_d + LEAD2_MIN_BEHIND_L1_M <= d_rel <= max_l2_d):
        continue

      # modelV2.position.y is +right while radar yRel is +left -> d_path = yRel + model_y
      d_path = y_rel + float(np.interp(d_rel, model_x, model_y)) if has_model else y_rel
      if abs(d_path) > LEAD2_MAX_ABS_DPATH_M or abs(y_rel - l1_y) > LEAD2_MAX_Y_DIFF_FROM_L1_M:
        continue

      tid = int(getattr(p, "trackId", -1))
      key = (src, tid)
      hist = self._history.get(key)
      if hist is None or hist.moving_s < LEAD2_MIN_MOVING_HISTORY_S:
        continue

      v_l2 = v_ego + v_rel
      a_l2 = a_rel + (a_ego if math.isfinite(a_ego) else 0.0)
      converging = (v_l2 < l1_v - 0.5) or (v_l2 < l1_v + 1.5 and a_l2 <= l1_a - 0.8)
      is_braking = (
        a_l2 <= LEAD2_BRAKE_ACCEL_THRESH
        and hist.dv_dt <= LEAD2_BRAKE_DVDT_THRESH
        and converging
      )
      if is_braking:
        braking_keys.add(key)
        if dt_tracks > 0.0:
          hist.braking_s = min(5.0, hist.braking_s + dt_tracks)
        if hist.braking_s >= LEAD2_DEBOUNCE_S:
          if best is None or a_l2 < best[2]:
            best = (d_rel, v_l2, a_l2)

    if dt_tracks > 0.0:
      for key, hist in self._history.items():
        if key not in braking_keys:
          hist.braking_s = max(0.0, hist.braking_s - 2.0 * dt_tracks)

    if best is not None:
      d_l2, v_l2, a_l2 = best
      span = max(0.1, abs(LEAD2_HARD_BRAKE_ACCEL - LEAD2_BRAKE_ACCEL_THRESH))
      severity = min(1.0, max(0.0, (LEAD2_BRAKE_ACCEL_THRESH - a_l2) / span))
      self._active_until_s = now_s + LEAD2_HOLD_S
      self._active_severity = max(severity, self._active_severity * 0.9)
      self._active_d_rel = d_l2
      self._active_v_lead = v_l2
      self._active_a_lead = a_l2
      target_tf = LEAD2_MIN_T_FOLLOW_ADD_S + (LEAD2_MAX_T_FOLLOW_ADD_S - LEAD2_MIN_T_FOLLOW_ADD_S) * self._active_severity
      self._t_follow_offset = min(target_tf, self._t_follow_offset + LEAD2_T_FOLLOW_RISE_RATE * dt_clean)
      accel_limit = LEAD2_MAX_ACCEL_LIMIT - (LEAD2_MAX_ACCEL_LIMIT - LEAD2_MIN_ACCEL_LIMIT) * self._active_severity
      return Lead2PreDecelDecision(
        active=True,
        holding=False,
        accel_limit=accel_limit,
        t_follow_offset=self._t_follow_offset,
        d_rel=d_l2,
        v_lead=v_l2,
        a_lead=a_l2,
      )

    if now_s <= self._active_until_s:
      # Release early if L1 is clearly accelerating away with a safe open gap
      if l1_a > 0.6 and l1_v > v_ego + 1.5:
        return self._decay_inactive(dt_clean, fast=False)
      self._t_follow_offset = max(0.0, self._t_follow_offset - 0.15 * dt_clean)
      accel_limit = LEAD2_MAX_ACCEL_LIMIT - 0.75 * (LEAD2_MAX_ACCEL_LIMIT - LEAD2_MIN_ACCEL_LIMIT) * self._active_severity
      return Lead2PreDecelDecision(
        active=True,
        holding=True,
        accel_limit=accel_limit,
        t_follow_offset=self._t_follow_offset,
        d_rel=self._active_d_rel,
        v_lead=self._active_v_lead,
        a_lead=self._active_a_lead,
      )

    return self._decay_inactive(dt_clean, fast=False)
