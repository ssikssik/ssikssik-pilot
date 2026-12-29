"""Experimental red pre-deceleration. No permission to depart or stop-line estimate.

Geometry rejects implausible candidates; it cannot prove signal identity or lane
applicability. Housing ranges assume dimensions/heights. Night groups use only
road-direction support, with no bounded distance or stopping target.
"""
from dataclasses import dataclass
from itertools import combinations
import math

import numpy as np

from openpilot.selfdrive.ssikssik.signal_red_stop import valid_index, valid_number, valid_track_numbers


LANE_SIGNAL_MARGIN = 3.5  # metres outside EACH ego-lane boundary; experimental


def road_corridor(distances, edges, edge_stds, lane_lines=(), lane_probs=(), lane_stds=(), *, lane_margin=LANE_SIGNAL_MARGIN,
                  uncertainty_inset=False, continuation=False):
  """Interpolate trustworthy road/ego-lane boundaries, never the time-based plan.

  Expand the two ego-lane lines to include offset/adjacent overhead signals.
  This is a candidate search region, not proof of which lane a signal controls.
  Reliable road edges bound it with 0.3m inward clearance, or act as fallback.
  Check source agreement BEFORE expansion. Never extrapolate either curve.
  """
  if not math.isfinite(lane_margin) or not 0 <= lane_margin <= 5.:
    return None
  def pair(curves, confidences, lanes=False):
    try:
      max_std = 1. if uncertainty_inset and not lanes else .7 if continuation and lanes else .5
      if len(curves) != 2 or len(confidences) != 2 or not all(math.isfinite(s) and 0 <= s <= max_std for s in confidences):
        return None
      values = []
      for curve in curves:
        xs, ys, zs = [np.asarray(getattr(curve, k), dtype=float) for k in ('x', 'y', 'z')]
        if (len(xs) < 2 or xs.ndim != 1 or ys.shape != xs.shape or zs.shape != xs.shape
            or not all(np.isfinite(a).all() for a in (xs, ys, zs)) or np.any(np.diff(xs) <= 0)):
          return None
        values.append((np.interp(distances, xs, ys), np.interp(distances, xs, zs),
                       (distances >= xs[0]) & (distances <= xs[-1])))
      left, right = values
      width = right[0]-left[0]
      valid = left[2] & right[2] & (width >= 2.) & (width <= (5. if lanes else 20.))
      return left[0], right[0], (left[1]+right[1])/2, valid
    except (AttributeError, TypeError, ValueError, IndexError):
      return None

  road = pair(edges, edge_stds)
  if road is not None:
    inset = .3+2*np.asarray(edge_stds) if uncertainty_inset else [.3, .3]
    road = (road[0]+inset[0], road[1]-inset[1], road[2], road[3])
    if uncertainty_inset:
      road = (*road[:3], road[3] & (road[1]-road[0] >= 2.))
  lane = None
  try:
    if (len(lane_lines) == len(lane_probs) == len(lane_stds) == 4
        and all(math.isfinite(lane_probs[i]) and (.55 if continuation else .8) <= lane_probs[i] <= 1. for i in (1, 2))):
      lane = pair(list(lane_lines)[1:3], list(lane_stds)[1:3], lanes=True)
  except (TypeError, ValueError, IndexError):
    pass
  if lane is None:
    return None if road is None else (*road, 'edges')
  left, right, z, valid = lane
  if road is not None:
    # A reliable road corridor contradicting reliable lanes must not be ignored.
    valid &= road[3] & (np.maximum(left, road[0]) < np.minimum(right, road[1]))
  left, right = left-lane_margin, right+lane_margin
  if road is not None:
    left = np.maximum(left, road[0])
    right = np.minimum(right, road[1])
  return left, right, z, valid, 'lanes' if road is None else 'lanes+edges'


def housing_range(box, focal, rpy, edges, edge_stds, lane_lines=(), lane_probs=(), lane_stds=(), *, lane_margin=LANE_SIGNAL_MARGIN):
  """Return a plausible range, not a measured distance. Full housings only."""
  try:
    from openpilot.common.transformations.orientation import rot_from_euler
    x1, y1, x2, y2 = map(float, box)
    if not (all(math.isfinite(v) for v in (*box, focal, *rpy))
            and len(rpy) == 3 and focal > 0
            and 0 <= x1 < x2 <= 1344 and 0 <= y1 < y2 <= 760
            and 16 <= x2-x1 <= 160 and 4 <= y2-y1 <= 50
            and 2.6 <= (x2-x1)/(y2-y1) <= 6.8):
      return None
    # Red lamp occupies the left end of the measured horizontal housing.
    ray = rot_from_euler(rpy).T @ np.array([1., (x1+.125*(x2-x1)-672)/focal, ((y1+y2)/2-380)/focal])
    if ray[0] <= 0:
      return None
    ray /= ray[0]
    lo, hi = focal*.7/(x2-x1), focal*2.5/(x2-x1)
    ds = np.linspace(lo, hi, 65)
    corridor = road_corridor(ds, edges, edge_stds, lane_lines, lane_probs, lane_stds, lane_margin=lane_margin)
    if corridor is None:
      return None
    left, right, road_z, valid, _ = corridor
    side = ray[1]*ds
    height = road_z-ray[2]*ds
    possible = (valid & (side >= left) & (side <= right)
                & (height >= 3.) & (height <= 9.))
    valid = ds[possible]
    if len(valid) < 3 or valid[0] < 25 or valid[-1] > 140:
      return None
    return float(valid[0]), float(valid[-1])
  except (AttributeError, TypeError, ValueError, IndexError):
    return None


def night_lamp_support(box, focal, rpy, edges, edge_stds, lane_lines=(), lane_probs=(), lane_stds=(), *, continuation=False):
  """Road-direction support for a red lamp; NOT a distance estimate.

  A saturated core's inferred housing width has no metric meaning. Instead
  project its red-lamp ray into the supported road volume. This existential
  test cannot bound the real distance or prove movement association. Use only
  with a persistent group of distinct red lamps for gentle preparation, never
  for a stopping target. Uncertain edges shrink the usable region by two stds.
  """
  try:
    from openpilot.common.transformations.orientation import rot_from_euler
    x1, y1, x2, y2 = map(float, box)
    if (len(rpy) != 3 or not all(math.isfinite(v) for v in (*box, focal, *rpy)) or focal <= 0
        or not 0 <= x1 < x2 <= 1344 or not 0 <= y1 < y2 <= 760):
      return None
    ray = rot_from_euler(rpy).T @ np.array([1., (x1+.125*(x2-x1)-672)/focal, ((y1+y2)/2-380)/focal])
    if ray[0] <= 0:
      return None
    ray /= ray[0]
    ds = np.arange(25., 191.)
    # Only for an already braking pair. Narrow the search by 1 m on both
    # sides when lane estimates are noisier. Require both current rays.
    corridor = road_corridor(ds, edges, edge_stds, lane_lines, lane_probs, lane_stds,
                             uncertainty_inset=True, continuation=continuation,
                             lane_margin=2.5 if continuation else LANE_SIGNAL_MARGIN)
    if corridor is None:
      return None
    left, right, road_z, valid, _ = corridor
    height = road_z-ray[2]*ds
    # Require space for the full lamp including one pixel of localization error.
    margin = ds/focal
    possible = valid & (height >= 3.+margin) & (height <= 9.-margin)
    possible &= (ray[1]*ds >= left+margin) & (ray[1]*ds <= right-margin)
    indices = np.flatnonzero(possible)
    if len(indices) < 21 or not possible[indices[0]:indices[-1]+1].all():
      return None
    return float(ds[indices[0]]), float(ds[indices[-1]])
  except (AttributeError, TypeError, ValueError, IndexError):
    return None


def housing_alignment(box, distance, focal, rpy, edges, edge_stds, lane_lines=(), lane_probs=(), lane_stds=()):
  """Signed housing extent relative to ego-lane half-width over the FULL range.

  Zero is the projected ego-lane center; +/-1 are the unexpanded boundaries.
  Use both housing ends, not the illuminated lamp, to avoid color-dependent
  position. This is a geometric hypothesis, not signal-to-movement assignment.
  Road edges can constrain lanes, but road center alone cannot identify ego lane.
  """
  try:
    from openpilot.common.transformations.orientation import rot_from_euler
    x1, y1, x2, y2 = map(float, box)
    lo, hi = map(float, distance)
    if (len(rpy) != 3 or not all(math.isfinite(v) for v in (*box, lo, hi, focal, *rpy))
        or focal <= 0 or not 25 <= lo < hi <= 140
        or not (0 <= x1 < x2 <= 1344 and 0 <= y1 < y2 <= 760)):
      return None
    # Include every source knot: lane interpolation is piecewise linear, so the
    # normalized lateral extrema occur at knots or range endpoints, not between.
    knots = [v for curve in (*edges, *lane_lines) for v in curve.x if lo < v < hi]
    ds = np.unique([lo, hi, *knots])
    corridor = road_corridor(ds, edges, edge_stds, lane_lines, lane_probs, lane_stds, lane_margin=0.)
    if corridor is None or corridor[-1] == 'edges' or not corridor[3].all():
      return None
    # Road clipping must not move the ego-lane center toward one edge.
    lane = road_corridor(ds, (), (), lane_lines, lane_probs, lane_stds, lane_margin=0.)
    if lane is None or not lane[3].all():
      return None
    left, right = lane[:2]
    half_width = (right-left)/2
    if np.any(half_width < 1.):
      return None
    rays = rot_from_euler(rpy).T @ np.array([
      [1., 1.], [(x1-672)/focal, (x2-672)/focal], [((y1+y2)/2-380)/focal]*2])
    if np.any(rays[0] <= 0):
      return None
    sides = rays[1]/rays[0]
    bounds = (sides[:, None]*ds-(left+right)/2)/half_width
    return float(bounds.min()), float(bounds.max())
  except (AttributeError, TypeError, ValueError, IndexError):
    return None


def central_red_priority(reds, greens, alignment):
  """Return stable support IDs only for clearly central red versus lateral green.

  Bands are experimental half-lane-width units, not learned probabilities.
  One red must fit +/-0.75; two distinct reds may fit +/-1.25. Every green must
  lie wholly outside +/-1.75 and at least0.5 farther out than the red support.
  """
  if alignment is None:
    return None
  red_extents = {}
  for tid, distance, box in reds:
    bounds = alignment(box, distance)
    if bounds is not None and len(bounds) == 2 and all(math.isfinite(v) for v in bounds) and bounds[0] <= bounds[1]:
      red_extents[tid] = max(abs(v) for v in bounds)
  support = tuple(sorted(tid for tid, extent in red_extents.items() if extent <= .75))
  kind = 'central_red'
  if not support:
    support = tuple(sorted(tid for tid, extent in red_extents.items() if extent <= 1.25))
    if len(support) < 2:
      return None
    kind = 'central_red_pair'
  extent = max(red_extents[tid] for tid in support)
  green_ids = []
  for tid, distance, box in greens:
    bounds = alignment(box, distance)
    if (bounds is None or len(bounds) != 2 or not all(math.isfinite(v) for v in bounds)
        or bounds[0] > bounds[1] or bounds[0] <= 0 <= bounds[1]):
      return None
    nearest = min(abs(v) for v in bounds)
    if nearest < 1.75 or nearest-extent < .5:
      return None
    for _, _, red_box in reds:
      if min(box[2], red_box[2]) > max(box[0], red_box[0]) and min(box[3], red_box[3]) > max(box[1], red_box[1]):
        return None
    green_ids.append(tid)
  if len(set(green_ids)) != len(green_ids) or set(green_ids) & {tid for tid, _, _ in reds}:
    return None
  return kind, support, tuple(sorted(green_ids))


@dataclass(frozen=True)
class PrepareDecision:
  active: bool = False
  entered: bool = False
  reason: str = 'disabled'
  track_id: int = -1
  distance_range: tuple | None = None
  track_ids: tuple = ()
  priority: str = 'none'
  priority_ids: tuple = ()
  side_green_ids: tuple = ()
  evidence_kind: str = 'housing'
  support_interval: tuple | None = None
  ease_only: bool = False
  recovering: bool = False
  ease_entry: bool = False


PREPARE_LEAD_DISTANCE = 50.0  # metres; fixed near-lead exclusion, not a stop-line estimate


def prepare_lead_blocked(radar_state):
  """Both MPC leads remain obstacles; only nearby leads suppress extra preparation."""
  try:
    for lead in (radar_state.leadOne, radar_state.leadTwo):
      if lead.status and (not math.isfinite(lead.dRel) or lead.dRel <= PREPARE_LEAD_DISTANCE):
        return True
    return False
  except (AttributeError, TypeError, ValueError):
    return True


def _core_box(box, diameter):
  x = box[0]+.125*(box[2]-box[0])
  y = (box[1]+box[3])/2
  return [x-diameter/2, y-diameter/2, x+diameter/2, y+diameter/2]


def _distinct(a, b):
  aw, bw = a[2]-a[0], b[2]-b[0]
  overlaps = min(a[2], b[2]) > max(a[0], b[0]) and min(a[3], b[3]) > max(a[1], b[1])
  return not overlaps and max(aw, bw) <= 2*min(aw, bw)


class SignalStopPrepare:
  MAX_AGE = .2
  MAX_GAP = .25
  NIGHT_MAX_AGE = .35  # bounded capture age, including inference latency
  CONFIRM = .6
  TARGET_ACCEL = -.5
  RAMP = .25  # m/s^3; zero to -0.5 takes two seconds

  def __init__(self):
    self.session = None
    self.last_frame = -1
    self.last_capture = -math.inf
    self.histories = {}
    self.priority_key = None
    self.priority_since = None
    self.priority_count = 0
    self.active = False
    self.last_now = None
    self.cooldown = -math.inf
    self.last_sound = -math.inf
    self.easing = False
    self.last_night_support = -math.inf
    self.strict_pair = None
    self.release_pair = None
    self.night_anchors = {}

  def reset(self, reason):
    if reason not in ('no_red', 'too_many_red'):
      self.night_anchors.clear()
    self.histories.clear()
    self.priority_key = None
    self.priority_since = None
    self.priority_count = 0
    self.active = False
    self.easing = False
    self.last_night_support = -math.inf
    self.strict_pair = None
    self.release_pair = None
    return PrepareDecision(reason=reason)

  def _distinct_pair(self, pair):
    # The inferred housings may overlap. Check the actual red cores even
    # after the road geometry is lost, before easing a previous constraint.
    a, b = (self.night_anchors[i] for i in pair)
    return _distinct(_core_box(a[2], a[1]), _core_box(b[2], b[1]))

  def update(self, now, observation, *, enabled, valid, drive, speed, gas, brake,
             lead, turning, model_stopping, entry_allowed, geometry, alignment=None, night_geometry=None, night_follow=None):
    if not math.isfinite(now) or (self.last_now is not None and now <= self.last_now):
      return self.reset('clock')
    self.last_now = now
    if gas or brake:
      self.cooldown = now+10.
    if (not enabled or not valid or not drive or gas or brake or lead or turning
        or model_stopping or not entry_allowed or not math.isfinite(speed)
        or not 5/3.6 < speed < 82/3.6 or now < self.cooldown):
      return self.reset('ineligible')
    try:
      stamp, frame = observation['timestamp'], observation['frame_id']
      if (not valid_number(stamp) or not valid_index(frame)
          or not all(map(valid_track_numbers, observation['tracks']))):
        return self.reset('malformed')
      session = observation['session']
      night = night_geometry is not None and (any(t['age'] == 0 and t['evidence']['raw'] == 'red'
                                                  and (t['evidence'].get('source') == 'night_lamp_core'
                                                       or t['id'] in self.night_anchors) for t in observation['tracks'])
                                             or self.priority_key == ('night_red_group', (), ()))
      max_age = self.NIGHT_MAX_AGE if night else self.MAX_AGE
      if (type(observation.get('version')) is not int or observation.get('version') != 1 or observation.get('stream') != 'road'
          or observation.get('size') != [1344, 760] or not isinstance(session, str) or not session
          or stamp < 0 or now < stamp):
        return self.reset('stale')
      if now-stamp > max_age:
        # Planner reads faster than camera inference publishes. An unchanged
        # accepted sample ageing out between arrivals is NOT a new negative
        # observation. Retain its confirmation only until the latest possible
        # timely successor (capture gap + freshness); never actuate on it.
        # An unseen late frame/session, or a longer outage, still clears history.
        if (session == self.session and frame == self.last_frame and stamp == self.last_capture
            and now-stamp <= self.MAX_GAP+self.MAX_AGE):
          self.active = self.easing = False
          self.release_pair = None
          return PrepareDecision(reason='awaiting_fresh')
        return self.reset('stale')
      if session != self.session:
        self.reset('new_session')
        self.session = session
        self.last_frame, self.last_capture = -1, -math.inf
      if frame < self.last_frame or stamp < self.last_capture:
        return self.reset('reordered')
      fresh = frame != self.last_frame and stamp > self.last_capture
      if not fresh and (frame != self.last_frame or stamp != self.last_capture):
        return self.reset('inconsistent_frame')
      if fresh:
        if stamp-self.last_capture > self.MAX_GAP:
          self.reset('capture_gap')
        self.last_frame, self.last_capture = frame, stamp
      self.night_anchors = {tid: a for tid, a in self.night_anchors.items() if 0 <= stamp-a[0] <= .5}
      if fresh and night:
        for t in observation['tracks']:
          e = t['evidence']
          b = t['box']
          if (len(b) != 4 or not all(math.isfinite(v) for v in b)
              or not 0 <= b[0] < b[2] <= 1344 or not 0 <= b[1] < b[3] <= 760):
            return self.reset('malformed')
          diameter = e.get('core_diameter', 0)
          if (t['age'] == 0 and e['raw'] == 'red' and e.get('source') == 'night_lamp_core'
              and .5 <= e.get('quality', 0) <= 1 and 3 <= diameter <= 22
              and len(b) == 4 and all(math.isfinite(v) for v in b)
              and 0 <= b[0] < b[2] <= 1344 and 0 <= b[1] < b[3] <= 760
              and abs(b[2]-b[0]-4*diameter) <= 2 and abs(b[3]-b[1]-2*diameter) <= 2):
            self.night_anchors[t['id']] = (stamp, float(e['core_diameter']), list(t['box']))
      candidates = []
      greens = []
      direct_reds = set()
      if night and any(t['age'] == 0 and t['evidence']['raw'] == 'green'
                       and .25*1344 <= (t['box'][0]+t['box'][2])/2 <= .8*1344
                       for t in observation['tracks']):
        return self.reset('night_green_conflict')
      following = (night and self.active and night_follow is not None and len(self.histories) == 2
                   and stamp-self.last_night_support <= self.MAX_GAP)
      reduced = False
      for t in observation['tracks']:
        e = t['evidence']
        # Night cores use a separate direction-support callback. Templates may
        # bridge a recent direct night core but never establish a new object.
        if (t['age'] != 0 or t['state'] not in ('red', 'green') or e['raw'] != t['state']
            or (not night and e.get('source') != 'detected') or t['observations'] < 3
            or not .5 <= float(e.get('quality', 0)) <= 1):
          continue
        if (night and t['state'] == 'red' and e.get('source') == 'night_lamp_core'
            and .4 <= float(e.get('red_score', 0)) <= 1 and 0 <= float(e.get('green_score', 1)) < .08
            and self.night_anchors.get(t['id']) == (stamp, e.get('core_diameter'), t['box'])):
          direct_reds.add(t['id'])
        distance = (night_geometry if night else geometry)(t['box'])
        if distance is None and following and t['id'] in self.histories and t['id'] in direct_reds:
          distance = night_follow(t['box'])
          reduced |= distance is not None
        if distance is None:
          continue
        if t['state'] == 'green':
          greens.append((t['id'], distance, t['box']))
        elif (.4 <= float(e.get('red_score', 0)) <= 1
              and 0 <= float(e.get('green_score', 1)) < .08):
          box = t['box']
          if night:
            anchor = self.night_anchors.get(t['id'])
            if anchor is None:
              continue
            if e.get('source') == 'night_lamp_core':
              diameter = float(e.get('core_diameter', 0))
              if not 3 <= diameter <= 22 or anchor[0] != stamp:
                continue
            elif e.get('source') == 'causal_template' and .9 <= e.get('match_score', 0) <= 1:
              diameter = anchor[1]
              old_box = anchor[2]
              # Correspondence is not a new object/range measurement. Do not
              # let a template jump to a neighbour or grow into a large sign.
              if (abs((box[0]+box[2]-old_box[0]-old_box[2])/2) > 2*diameter
                  or abs((box[1]+box[3]-old_box[1]-old_box[3])/2) > 2*diameter
                  or not .8 <= (box[2]-box[0])/(old_box[2]-old_box[0]) <= 1.25
                  or not .8 <= (box[3]-box[1])/(old_box[3]-old_box[1]) <= 1.25):
                continue
            else:
              continue
            box = _core_box(box, diameter)
          candidates.append((t['id'], distance, box))
      release, self.release_pair = self.release_pair, None
      if not (2 if night else 1) <= len(candidates) <= 4:
        if night and len(candidates) < 2:
          same = len(self.histories) == 2 and self.histories.keys() == direct_reds and self._distinct_pair(self.histories)
          recovering = stamp-self.last_night_support <= self.NIGHT_MAX_AGE
          # A braking pair may finish its positive ramp after geometry
          # expires. Arm only at the original handoff, never renew the timer.
          if recovering and same and self.active and self.strict_pair and self.strict_pair.keys() == direct_reds:
            release = now + .4, self.strict_pair
          if release is not None:
            until, pair = release
            tracks = observation['tracks']
            if (now > until + 1e-9 or now-stamp > self.MAX_AGE or not pair.keys() <= direct_reds or len(direct_reds) > 4
                or len({t['id'] for t in tracks}) != len(tracks) or not self._distinct_pair(pair)
                or any('green' in (t['state'], t['evidence']['raw']) for t in tracks)
                or any(max(abs(a-b) for a, b in zip(box, self.night_anchors[i][2], strict=True)) > 32
                       for i, box in pair.items())):
              release = None
            elif not recovering or not same:
              # No votes, negative cap, stop distance or new entry. Extra reds
              # cannot substitute for either of the original two direct lamps.
              self.reset('no_red')
              self.release_pair = release
              return PrepareDecision(reason='night_release', evidence_kind='night_lamp_group',
                                     track_ids=tuple(sorted(pair)), ease_only=True, recovering=True)
          if recovering:
            self.easing = (self.easing or self.active) and same
            self.active = False
            if self.easing:
              self.release_pair = release
              return PrepareDecision(reason='night_recover', evidence_kind='night_lamp_group',
                                     track_ids=tuple(sorted(self.histories)), ease_only=True, recovering=True)
            return PrepareDecision(reason='night_waiting', evidence_kind='night_lamp_group')
        return self.reset('no_red' if len(candidates) < (2 if night else 1) else 'too_many_red')
      ids = tuple(sorted(tid for tid, _, _ in candidates))
      distance = (max(d[0] for _, d, _ in candidates), min(d[1] for _, d, _ in candidates))
      if len(set(ids)) != len(ids) or distance[0] >= distance[1]:
        return self.reset('incompatible_red_group')
      # A common plausible distance plus a similar row/scale supports a group
      # hypothesis, NOT proof of common lane/direction. Reject overlapping boxes
      # (duplicate detections), distinct rows and very different apparent scales.
      row_jitter = False
      for (_, _, a), (_, _, b) in combinations(candidates, 2):
        if not _distinct(a, b):
          return self.reset('incompatible_red_group')
        excess = abs((a[1]+a[3]-b[1]-b[3])/2) - 2*max(a[3]-a[1], b[3]-b[1])
        if excess > 0:
          # One pixel per core can shift a measured row. Keep only this
          # established pair, without a vote or extending its deadline.
          if not (night and len(ids) == 2 and excess <= 2 and set(ids) == self.histories.keys()
                  and stamp-self.last_night_support <= self.MAX_GAP):
            return self.reset('incompatible_red_group')
          row_jitter = True
      # Only continue a brake request on the same two direct lamps. No
      # history, new entry or extension from lower-confidence lanes or jitter.
      same_pair = night and len(ids) == 2 and set(ids) == self.histories.keys() == direct_reds
      if reduced or (row_jitter and self.active):
        if not same_pair or greens:
          return self.reset('incompatible_red_group')
        return PrepareDecision(active=True, reason='night_follow', track_id=ids[0], track_ids=ids,
                               priority='night_red_group', evidence_kind='night_lamp_group', support_interval=distance)
      priority = ('night_red_group' if night else 'red_only', (), ())
      if greens:
        priority = central_red_priority(candidates, greens, alignment)
        if priority is None:
          return self.reset('mixed_colors')
      # The same central support AND lateral green identities must maintain
      # their separation over time; a one-frame geometry jump is insufficient.
      if priority != self.priority_key:
        if self.priority_key is not None and ((self.priority_key[0] == 'night_red_group') != night):
          self.histories.clear()
        self.priority_key = priority
        self.priority_since, self.priority_count = None, 0
      if fresh and not row_jitter:
        # Freeze the two directly observed boxes on strict road support.
        # The current night anchors already include the next, weaker frame
        # by the time recovery starts and cannot validate that first jump.
        self.strict_pair = None
        if night:
          self.last_night_support = stamp
          if not greens and len(ids) == 2 and set(ids) == direct_reds:
            self.strict_pair = {i: tuple(self.night_anchors[i][2]) for i in ids}
        if self.priority_since is None:
          self.priority_since = stamp
        self.priority_count += 1
      # Confirm each identity independently. Extra lamps do not multiply frame
      # counts, and a newly appearing lamp cannot inherit a vanished lamp's age.
      self.histories = {tid: h for tid, h in self.histories.items() if tid in ids}
      if fresh and not row_jitter:
        for tid in ids:
          since, count = self.histories.get(tid, (stamp, 0))
          self.histories[tid] = (since, count+1)
      confirmed = [tid for tid, (since, count) in self.histories.items()
                   if count >= 4 and stamp-since >= self.CONFIRM-1e-9]
      tid = min(confirmed) if confirmed else ids[0]
      was_active = self.active
      self.active = bool(confirmed)
      ease_only = False
      if night:
        # A dense pair can transition from easing to gentle braking at
        # half a second, only with strict road support on this frame.
        dense = (self.last_night_support == stamp and not greens and len(ids) == 2 and set(ids) == direct_reds and (self.easing or was_active)
                 and all(count >= 8 and stamp-since >= .5-1e-9 for since, count in self.histories.values()))
        self.active = not row_jitter and (len(confirmed) >= 2 or dense)
        # Positive acceleration only. Both lamps must be directly observed
        # now, with current road support and five compatible observations.
        ease_only = (not self.active and len(ids) == len(self.histories) == 2 and self.histories.keys() <= direct_reds
                     and all(count >= 5 and self.last_night_support-since >= .3-1e-9 for since, count in self.histories.values()))
      if greens:
        self.active = (self.active and all(tid in confirmed for tid in priority[1])
                       and self.priority_count >= 4 and self.priority_since is not None
                       and stamp-self.priority_since >= self.CONFIRM-1e-9)
        tid = priority[1][0]
      # At low camera rates the fifth vote can arrive on the confirmation
      # frame. Keep the positive ramp even if there was no earlier easing tick.
      ease_entry = (self.active and not was_active and night and not greens and self.last_night_support == stamp
                    and len(ids) == 2 and set(ids) == direct_reds and all(count >= 5 for _, count in self.histories.values()))
      self.easing = ease_only
      entered = self.active and not was_active and now-self.last_sound >= 10.
      if entered:
        self.last_sound = now
      reason = 'red_prepare' if self.active else 'night_ease' if ease_only else 'confirming'
      return PrepareDecision(self.active, entered, reason, tid,
                             None if night else distance, ids, *priority,
                             'night_lamp_group' if night else 'housing', distance if night else None, ease_only, ease_entry=ease_entry)
    except (KeyError, TypeError, ValueError, OverflowError, IndexError):
      return self.reset('malformed')


class PrepareAccel:
  """Final upper acceleration cap; stronger existing braking always wins."""
  def __init__(self):
    self.cap = None
    self.easing = False

  def apply(self, target, previous, dt, active, *, ease_only=False, recovering=False, ease_entry=False):
    if not active or not all(math.isfinite(x) for x in (target, previous, dt)) or not 0 < dt <= .2:
      self.cap = None
      self.easing = False
      return target
    # Finish easing positive propulsion before the gentler negative ramp.
    if ease_only or ((self.easing or ease_entry) and previous > 0):
      self.easing = not recovering
      self.cap = None
      return min(target, max(0., previous + (1. if recovering else -1.5)*dt))
    self.easing = False
    if self.cap is None:
      self.cap = max(SignalStopPrepare.TARGET_ACCEL, previous)
    self.cap = max(SignalStopPrepare.TARGET_ACCEL, self.cap-SignalStopPrepare.RAMP*dt)
    return min(target, self.cap)
