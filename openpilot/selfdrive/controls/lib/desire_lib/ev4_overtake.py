"""Short-lived radar evidence for EV4's automatic lane changes."""
from bisect import bisect_left
from collections import deque
from enum import IntEnum
from itertools import chain
import math
import time

from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT, BLINKER_NONE
from openpilot.selfdrive.controls.radar_constants import RADAR_TO_CAMERA


class ReturnGate(IntEnum):
  """Ev4LaneDecision.returnWaitReason, evaluated by the actual admission checks."""
  CLEAR = 0
  MINIMUM = 1
  DWELL = 2
  ROUTE = 3
  HOLD = 4
  LANE = 5
  LINE = 6
  BLINDSPOT = 7
  REAR = 8
  FRONT = 9
  CHANGED = 10
  REPASS = 11
  LAST = 12
  INVALID = 13
  SIDE = 14
  QUEUED = 15


MAX_RADAR_INTERVAL_S = .2
LEFT_BSD_CLEAR_S = 7.
OPENING_PROJECTION_S = 2.5
MAX_TRACK_HISTORY_S = 3.
MIN_TREND_S = 1.
RIGHT_CHANGE_RANGE_M = 100.
LOST_CLOSING_TTC_S = 10.
LOST_CLOSING_HOLD_S = 2.


def vision_matches_current_lead(model, radar, x, y):
  """Exclude a confirmed ego-lane lead only from the additional long-range return check."""
  lead = getattr(radar, "leadOne", None)
  if not (getattr(lead, "status", False) and getattr(lead, "radar", False) and
          abs(getattr(lead, "dPath", math.inf)) < 1. and abs(lead.dRel - (x - RADAR_TO_CAMERA)) <= 3.):
    return False
  # Match the lane at the object's range. On a bend its near-field lateral
  # position can already be outside the lane next to the ego vehicle.
  try:
    if not (model.laneLineProbs[1] >= .7 and model.laneLineProbs[2] >= .7):
      return False
    bounds = []
    for index in (1, 2):
      line = model.laneLines[index]
      i = bisect_left(line.x, x)
      if not 0 < i < len(line.x) or i >= len(line.y) or not line.x[i-1] <= x <= line.x[i] or line.x[i-1] == line.x[i]:
        return False
      fraction = (x - line.x[i-1]) / (line.x[i] - line.x[i-1])
      bounds.append(line.y[i-1] + fraction * (line.y[i] - line.y[i-1]))
    return 2.5 <= bounds[1] - bounds[0] <= 4.5 and bounds[0] + .5 < y < bounds[1] - .5
  except (AttributeError, IndexError, TypeError, ValueError):
    return False


def radar_fault(radar):
  errors = getattr(radar, "radarErrors", None)
  return any(getattr(errors, k, False) for k in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary"))


def adjacent_tracks(radar, side):
  tracks = chain(getattr(radar, "leads" + side, None) or (), getattr(radar, "leads" + side + "2", None) or (),
                 (getattr(radar, "lead" + side, None),))
  return (obj for obj in tracks if getattr(obj, "status", False) and abs(getattr(obj, "dPath", 3.5)) <= 5.2)


def _adjacent(radar, side):
  return min((obj for obj in adjacent_tracks(radar, side) if 0. < getattr(obj, "dRel", 0.)),
             key=lambda obj: obj.dRel, default=None)


class RadarMotion:
  """Track one vehicle. Never carry an opening gap over a dropout, jump or ID change."""

  def __init__(self):
    self.samples = deque(maxlen=80)
    self.track_id = -1

  def clear(self):
    self.samples.clear()
    self.track_id = -1

  def update(self, stamp, obj):
    track_id = getattr(obj, "radarTrackId", -1)
    distance, speed = getattr(obj, "dRel", 0.), getattr(obj, "vRel", math.nan)
    if (not getattr(obj, "status", False) or not getattr(obj, "radar", False) or track_id < 0 or
        not math.isfinite(distance) or distance <= 0. or not math.isfinite(speed)):
      self.clear()
      return
    if self.samples:
      last, d, v = self.samples[-1]
      if track_id != self.track_id or abs(distance - d - v * (stamp - last)) > 1.5 or abs(speed - v) > 2.:
        self.samples.clear()
    self.track_id = track_id
    while self.samples and stamp - self.samples[0][0] > MAX_TRACK_HISTORY_S:
      self.samples.popleft()
    self.samples.append((stamp, distance, speed))

  def matches(self, obj):
    return (self.track_id >= 0 and getattr(obj, "radar", False) and getattr(obj, "radarTrackId", -1) == self.track_id and
            abs(obj.dRel - self.samples[-1][1]) < 1.)

  @property
  def trend(self):
    if not self.samples:
      return None
    t0, d0, _ = self.samples[0]
    t, d, _ = self.samples[-1]
    return (d - d0) / (t - t0) if t - t0 >= MIN_TREND_S else None

  def opening(self, obj):
    if not self.matches(obj) or self.trend is None:
      return 0.
    return max(0., min(self.trend, obj.vRel, min(v for _, _, v in self.samples)))


class EV4OvertakeTraffic:
  def __init__(self):
    self.lead, self.left, self.right = RadarMotion(), RadarMotion(), RadarMotion()
    self.reset()

  def reset(self):
    for track in (self.lead, self.left, self.right):
      track.clear()
    self.stamp = self.updated_at = self.left_clear_since = None
    self.right_hold_until = 0.
    self.right_changed = False
    self.record_cancellation(BLINKER_NONE)

  def record_cancellation(self, side):
    self.cancel_side = side
    self.cancel_lead = self.lead.track_id
    self.cancel_range = self.lead.samples[-1][1] if self.lead.samples else 0.
    self.missing_since = self.passed_at = None
    self.lost_lead = self.saw_bsd = False

  def update(self, cs, radar, valid):
    stamp = getattr(radar, "mdMonoTime", 0) * 1e-9
    if not valid or not math.isfinite(stamp) or stamp <= 0. or radar_fault(radar):
      if self.stamp is not None or self.cancel_side:
        self.reset()
      return
    now = time.monotonic()
    blind = cs.leftBlindspot or getattr(cs, "leftBlindspotOem", False) or getattr(cs, "leftBlindspotOnnx", False)
    if blind:
      self.left_clear_since = None
    if self.stamp is not None:
      if stamp == self.stamp and now - self.updated_at < MAX_RADAR_INTERVAL_S:
        return
      if not (0. < stamp - self.stamp < MAX_RADAR_INTERVAL_S and 0. <= now - self.updated_at < MAX_RADAR_INTERVAL_S):
        self.reset()
    self.stamp, self.updated_at = stamp, now
    self.lead.update(stamp, getattr(radar, "leadOne", None))
    self.left.update(stamp, _adjacent(radar, "Left"))
    previous = self.right.samples[-1] if self.right.samples else None
    self.right.update(stamp, _adjacent(radar, "Right"))
    if self.left_clear_since is None and not blind:
      self.left_clear_since = stamp

    # A newly seen track or a dropped neighbor must earn a fresh clear interval.
    lost = previous is not None and len(self.right.samples) <= 1
    if lost and previous[1] > 5. and previous[1] + previous[2] * LOST_CLOSING_TTC_S < 0.:
      # A fast-closing radar track can drop out well before reaching the blind spot.
      self.right_hold_until = stamp + LOST_CLOSING_HOLD_S
    self.right_changed = (stamp < self.right_hold_until or (lost and previous[1] < RIGHT_CHANGE_RANGE_M) or
                          (len(self.right.samples) == 1 and self.right.samples[-1][1] < RIGHT_CHANGE_RANGE_M))
    if self.cancel_side == BLINKER_LEFT:
      if not getattr(getattr(radar, "leadOne", None), "status", False):
        if self.missing_since is None:
          self.missing_since = stamp
        self.lost_lead |= stamp - self.missing_since >= 2.
      else:
        self.missing_since = None
    elif self.cancel_side == BLINKER_RIGHT:
      # A disappearing front track alone is not proof that we passed it.
      if self.right.trend is not None and self.right.trend < -1. and self.right.samples[-1][1] <= 5.:
        self.passed_at = stamp
      if self.passed_at is not None and stamp - self.passed_at <= 5. and getattr(cs, "rightBlindspotOem", False):
        self.saw_bsd = True

  def changed_since_cancel(self, cs):
    if self.cancel_side == BLINKER_LEFT:
      if self.lead.trend is None or self.lead.trend >= -.5 or self.lead.samples[-1][2] >= -.5:
        return False
      # Neither slot renumbering nor reacquiring the same nearby lead is
      # sufficient to override the driver's cancellation.
      if self.cancel_lead < 0:
        return self.lost_lead and not cs.leftBlindspot
      different = self.lost_lead or self.lead.track_id != self.cancel_lead
      return different and self.lead.samples[0][1] > self.cancel_range + 8. and not cs.leftBlindspot
    if self.cancel_side == BLINKER_RIGHT:
      return (self.saw_bsd and getattr(cs, "tbtRearInputsAvailable", False) and not cs.rightBlindspot and not getattr(cs, "rightBlindspotOem", False) and
              not getattr(cs, "tbtRightRearBlocked", False) and not self.right.samples)
    return False

  def left_opening_margin(self, obj):
    # A rapidly departing vehicle can hide a follower. Keep the full gap after
    # BSD, and only project a sustained opening that is still growing faster.
    if self.left_clear_since is None or self.stamp - self.left_clear_since < LEFT_BSD_CLEAR_S or not self.left.matches(obj):
      return 0.
    start, _, speed = self.left.samples[0]
    if self.stamp - start < OPENING_PROJECTION_S or obj.vRel < speed + .5:
      return 0.
    if self.left.opening(obj) <= 0.:
      return 0.
    return min(self.left.trend, obj.vRel) * OPENING_PROJECTION_S
