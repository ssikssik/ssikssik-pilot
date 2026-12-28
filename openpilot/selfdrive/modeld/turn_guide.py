"""Track the painted guide under the approach lane through a stopped left turn.

Camera coordinates are metres forward/right/down. This observer publishes geometry;
it never edits a model action, selects a model, or changes the model camera crop.
"""
import math
from dataclasses import dataclass

import numpy as np

from openpilot.cereal import car, log

GREEN, PINK = 1, 2
WAITING, FOLLOWING, CONNECTED = 1, 2, 3
# Sample the calibrated ground, including the inside of the bend outside the model crop.
_X = np.arange(3., 11.)[:, None]
_Y = np.arange(-150, 81)[None, :] * .05
_FLANK = 11  # compare to pavement 55 cm either side of each sample


def paint_rows(buf, stock_warp, height, *, blue=False):
  """Sparse NV12 sampling with the stock wide warp, including row and UV padding."""
  w, h, stride, uv = buf.width, buf.height, buf.stride, buf.uv_offset
  try:
    data = np.frombuffer(buf.data, dtype=np.uint8)
  except (TypeError, ValueError, BufferError):
    return None
  if (not 1. <= height <= 1.9 or not 0 < w <= stride or h <= 0 or (w | h | stride | uv) & 1
      or uv < stride * h or uv + stride * (h // 2) > data.size
      or np.shape(stock_warp) != (3, 3) or not np.isfinite(stock_warp).all()):
    return None
  # stock_warp maps the 512x256 wide model plane into the original camera.
  def project(row):
    return row[0] * (256 * _X + 455 * _Y) + row[1] * (151.8 * _X + 455 * height) + row[2] * _X

  depth = project(stock_warp[2])
  if not np.isfinite(depth).all() or depth.min() <= 0:
    return None
  col, row = project(stock_warp[0]) / depth, project(stock_warp[1]) / depth
  valid = (col >= 0) & (col < w) & (row >= 0) & (row < h)
  i = np.where(valid, col, 0).astype(np.intp)
  j = np.where(valid, row, 0).astype(np.intp)
  offset = uv + (j // 2) * stride + (i & ~1)
  u = data[offset].astype(np.int16) - 128
  v = data[offset + 1].astype(np.int16) - 128
  y = data[j * stride + i]
  # Require directional chroma, contrast to both flanks and a bounded physical
  # width. This rejects white arrows, uniformly tinted roads and isolated red lights.
  f = _FLANK
  score = u - v if blue else u + v
  mid = score[:, f:-f]
  lower, upper = np.minimum(score[:, :-2*f], score[:, 2*f:]), np.maximum(score[:, :-2*f], score[:, 2*f:])
  ok = valid[:, f:-f] & valid[:, :-2*f] & valid[:, 2*f:] & (y[:, f:-f] >= 28) & (y[:, f:-f] < 224)
  u, v = u[:, f:-f], v[:, f:-f]
  if blue:
    # Blue/cyan must be distinct from the road on both sides, including in shadow.
    codes = (ok & (u >= 4) & (v <= -5) & (mid - upper >= 9)).astype(np.int8)
  else:
    green = ok & (mid <= -8) & (u <= -2) & (v <= 1) & (lower - mid >= 5)
    pink = ok & (mid >= 10) & (u >= 1) & (v >= 5) & (mid - upper >= 6)
    codes = green.astype(np.int8) + 2 * pink
  edges = np.diff(codes, axis=1, prepend=0, append=0)
  rows = [[] for _ in range(8)]
  minimum, maximum = (5, 14) if blue else (3, 16)
  for k, row in enumerate(codes):
    boundaries = np.flatnonzero(edges[k])
    for start, end in zip(boundaries[:-1], boundaries[1:], strict=True):
      if row[start] and minimum <= end - start <= maximum:
        rows[k].append((int(row[start]), (int(start + end) - 1 + 2 * (f - 150)) * .025))
  return rows


def _y(line, x):
  xs, ys = line.x, line.y
  # A turn can fold the far end of the path back towards the car. Only
  # interpolate the first forward crossing, never binary-search the entire path.
  if not len(xs) or len(xs) != len(ys) or not math.isfinite(xs[0]) or xs[0] >= x:
    return math.nan
  prev = xs[0]
  for n in range(1, min(len(xs), 33)):
    cur = xs[n]
    if not prev < cur or not math.isfinite(cur):
      return math.nan
    if cur >= x:
      return ys[n-1] + (ys[n] - ys[n-1]) * (x - prev) / (cur - prev)
    prev = cur
  return math.nan


def _center(model, pair, x):
  lines, probs = model.laneLines, model.laneLineProbs
  if len(lines) < 4 or len(probs) < 4 or not all(.45 <= probs[i] <= 1. for i in (pair, pair+1)):
    return math.nan
  l, r = _y(lines[pair], x), _y(lines[pair+1], x)
  return (l + r) / 2 if 2.7 <= r - l <= 4.6 else math.nan


def entrance(model, rows):
  """Acquire only paint running down the middle of the confirmed ego lane."""
  matches = []
  for k in range(4):
    center = _center(model, 1, k + 3)
    if not abs(center) <= .7:
      return None
    candidates = [(color, y - center) for color, y in rows[k] if abs(y - center) <= .45]
    if len(candidates) > 1:
      return None
    matches.extend(candidates)
  if len(matches) < 3 or len({color for color, _ in matches}) != 1:
    return None
  offsets = [y for _, y in matches]
  if max(offsets) - min(offsets) > .25:
    return None
  return matches[0][0], sum(offsets) / len(offsets)


def follow(rows, paint):
  """Connect a unique same-colour stripe from near to far. Never hop a fork."""
  color, offset = paint
  points = []
  slope = 0.
  for k, row in enumerate(rows):
    guess = points[-1] + slope if k else 0.
    radius = .85 if not k else .65 if k == 1 else .35
    hits = [(code, y - offset) for code, y in row if abs(y - offset - guess) <= radius]
    if len(hits) != 1 or hits[0][0] != color:
      return None
    y = hits[0][1]
    if k:
      slope = y - points[-1]
    points.append(y)
  return points


def exit_pair(model, points):
  """Match a physical lane corridor at two distances, independent of lane count changes."""
  pairs = [pair+1 for pair in range(3) if all(abs(_center(model, pair, x) - points[x-3]) <= .55 for x in (4, 8))]
  return pairs[0] if len(pairs) == 1 else 0


@dataclass(frozen=True)
class Sample:
  frame: int
  stamp: float
  speed: float
  yaw_rate: float  # left negative
  left: bool
  active: bool
  blocked: bool
  override: bool
  steering: float
  standstill: bool


class TurnGuide:
  def __init__(self, min_steer_speed=0.):
    self.mode = 0
    self.min_steer_speed = max(.3, min_steer_speed) if math.isfinite(min_steer_speed) else math.inf
    self.reset()

  def reset(self):
    self.last = None
    self.pending = self.entry = self.paint = self.last_track = None
    self.votes = self.paint_votes = self.matches = self.pair = self.pair_votes = 0
    self.support = 0
    self.lost_time = self.lost_distance = 0.
    self.last_entry = self.stop = self.start = self.distance = self.angle = 0.
    self.seen_left = self.was_active = False

  def select(self, mode):
    mode = mode if mode in (1, 2) else 0
    if mode != self.mode:
      self.reset()
      self.mode = mode

  def _approach(self, model, now):
    pos = model.meta.lanePosition
    lane = (pos.currentLane, pos.laneCount)
    if (2 <= lane[0] <= lane[1] <= 12 and 65 <= pos.confidencePercent <= 100
        and all(abs(_center(model, 1, x)) <= .7 for x in (3, 6))):
      self.votes = self.votes + 1 if lane == self.pending else 1
      self.pending = lane
      if self.votes >= 6:
        self.entry, self.last_entry = lane, now
    else:
      self.votes = 0
      if lane[0] == 1 and pos.confidencePercent >= 65:
        self.entry = None
    if now - self.last_entry > 1.5:
      self.entry = None

  def _acquire(self, model, rows):
    match = entrance(model, rows)
    if match is None:
      self.paint_votes = 0
      return
    if self.paint is None or match[0] != self.paint[0] or abs(match[1] - self.paint[1]) > .18:
      self.paint_votes = 0
    self.paint_votes += 1
    self.paint = match

  def update(self, model, s, scan):
    # Unpublished frames, restarts and delayed/reordered pairs cannot renew a lock.
    if (not self.mode or not 0 < s.stamp or not math.isfinite(s.stamp) or not 0 <= s.speed <= 9. or not abs(s.yaw_rate) < 1.
        or not math.isfinite(s.steering) or s.override or (s.standstill and s.speed > .55)
        or model.meta.laneChangeState != log.LaneChangeState.off
        or model.meta.desire not in (log.Desire.none, log.Desire.turnLeft)):
      if self.mode and s.left and s.speed <= 9.:
        model.init('turnGuide').diagnostic = 1
      self.reset()
      return
    dt = s.stamp - self.last.stamp if self.last else 0.
    if self.last and (s.frame != (self.last.frame + 1) % 2**32 or not 0.015 < dt < .10):
      # Missing model frames at a red light need not erase a confirmed
      # approach. Discard the paint and require a fresh acquisition.
      gap = (s.frame - self.last.frame) % 2**32
      if (self.stop and not self.start and self.last.standstill and s.standstill and max(self.last.speed, s.speed) <= .2 and
          2 <= gap <= 6 and .05 <= dt <= .3):
        self.paint, self.paint_votes = None, 0
      else:
        if s.left:
          model.init('turnGuide').diagnostic = 1
        self.reset()
        return
    self.last = s
    if not self.stop:
      if not s.standstill or s.speed > .2:
        if s.speed > .05:
          self._approach(model, s.stamp)
        if s.left:
          model.init('turnGuide').diagnostic = 2 if self.entry else 3
        return
      if not self.entry or s.stamp - self.last_entry > 1.5:
        if s.left:
          model.init('turnGuide').diagnostic = 3
        return
      self.stop = s.stamp

    out = model.init('turnGuide')
    out.mode, out.phase = self.mode, WAITING
    out.entryLane, out.entryCount = self.entry
    if not self.start:
      self.seen_left |= s.left
      out.diagnostic = 4
      if s.stamp - self.stop > 180:
        self.reset()
        return
      if s.speed < .55:
        if self.paint_votes >= 4:
          out.color = self.paint[0]
        elif self.seen_left:
          out.diagnostic = 5
          if s.frame % 4 == 0:
            rows = scan()
            if rows is not None:
              self._acquire(model, rows)
            else:
              self.paint, self.paint_votes = None, 0
        return
      if s.stamp - self.stop < 1.5 or not self.seen_left or not s.left:
        self.reset()
        return
      self.start = s.stamp

    self.distance += s.speed * dt
    self.angle -= s.yaw_rate * dt
    # On cars with a minimum steering speed, track the original paint on
    # the straight rollout only. Never re-enable after a lateral disengagement.
    waiting_for_speed = not self.was_active and s.speed <= min(8.33, self.min_steer_speed + .25)
    if (s.speed < .2 or s.stamp - self.start > 18 or self.distance > 80. or not -.08 <= self.angle <= 2.36
        or (not self.was_active and (self.distance > 14. or abs(self.angle) > .06))
        or (not s.active and not waiting_for_speed) or (not s.left and self.angle < .35)):
      self.reset()
      return
    self.was_active = s.active
    out.phase, out.diagnostic = FOLLOWING, 0
    rows = scan()
    if rows is None:
      out.diagnostic = 1
      self.reset()
      return
    # A lead can obscure the paint at the stop. A new lock is possible only
    # inside the original lane before turn-in, never in the intersection.
    if self.paint_votes < 4:
      out.diagnostic = 5
      if self.distance > 14. or self.angle > .06 or model.meta.desire != log.Desire.none:
        self.reset()
      else:
        self._acquire(model, rows)
      return

    out.color = self.paint[0]
    points = follow(rows, self.paint)
    if points is None or (self.last_track and any(abs(points[i] - self.last_track[i]) > .4 for i in (1, 5))):
      # Keep the last verified stripe for comparison only. A dropout must
      # never enable an instant jump onto a neighbouring same-colour stripe.
      self.matches = self.pair_votes = self.support = 0
      self.lost_time += dt
      self.lost_distance += s.speed * dt
      if self.lost_time >= .5 or self.lost_distance >= 2.5:
        self.reset()
      return
    self.lost_time = self.lost_distance = 0.
    self.last_track = points
    self.matches = min(self.matches+1, 255)
    out.matches, out.centerY = self.matches, points[5]
    if self.angle >= .6:
      pair = exit_pair(model, points)
      self.pair_votes = self.pair_votes + 1 if pair and pair == self.pair else int(bool(pair))
      self.pair = pair
      if self.pair_votes >= 4:
        out.exitPair, out.phase = pair, CONNECTED
        self.reset()
        return
    error = points[5] - _y(model.position, 8)
    previous, self.support = self.support, 0
    if not math.isfinite(error):
      return
    out.pathError = error
    # Never generate a turn. Require an actual bend in the tracked stripe,
    # a leftward model departure at two distances and a weak ego lane pair.
    if (not s.active or s.speed <= self.min_steer_speed or not s.left or s.blocked or not 2.5 <= s.speed <= 8.33
        or not .025 < self.angle < 1.45 or s.yaw_rate >= -.04 or not 10. <= s.steering <= 175.
        or model.meta.desire != log.Desire.turnLeft or self.pair_votes
        or len(model.laneLineProbs) < 3 or not all(0 <= model.laneLineProbs[i] < .35 for i in (1, 2))
        or not .45 <= error <= 1.8 or not .08 <= points[3] - _y(model.position, 6) <= error
        or not -3.0 <= points[5] <= -.35 or points[7] >= points[5] - .2
        or points[7] - 2*points[4] + points[1] > -.08):
      return
    self.support = min(previous + 1, 255)
    out.support = self.support
    if self.support >= 4:
      out.curvature = 2 * points[5] / (64 + points[5]**2)

  def observe(self, model, sm, main, extra, buf, warp, yaw_rate, ready, now_ns):
    if not self.mode:
      return
    cs, calibration = sm['carState'], sm['liveCalibration']
    if (not ready or yaw_rate is None or len(calibration.height) != 1 or not 1. <= calibration.height[0] <= 1.9
        or not all(sm.valid[k] and sm.alive[k] and 0 <= now_ns - sm.logMonoTime[k] < age for k, age in
                   (('carState', 150_000_000), ('carControl', 150_000_000), ('liveCalibration', 2_000_000_000)))
        or not 0 < main.timestamp_sof <= main.timestamp_eof or not 0 < extra.timestamp_sof <= extra.timestamp_eof
        or not 0 <= now_ns - main.timestamp_eof < 150_000_000
        or not 0 <= now_ns - extra.timestamp_eof < 150_000_000
        or abs(main.timestamp_sof - extra.timestamp_sof) > 10_000_000
        or not cs.canValid or cs.canTimeout or cs.gearShifter != car.CarState.GearShifter.drive
        or cs.naviMotorway or cs.vehicleNaviControlledAccessRoad or cs.naviRoundabout):
      if cs.leftBlinker and cs.vEgo <= 9.:
        model.init('turnGuide').diagnostic = 1
      self.reset()
      return
    sample = Sample(main.frame_id, main.timestamp_eof * 1e-9, max(cs.vEgo, 0.) if cs.standstill and cs.vEgo > -.01 else cs.vEgo,
                    yaw_rate, cs.leftBlinker, sm['carControl'].latActive,
                    cs.gasPressed or cs.brakePressed or cs.leftBlindspot or cs.rightBlindspot,
                    cs.steeringPressed or cs.rightBlinker, cs.steeringAngleDeg, cs.standstill)
    self.update(model, sample, lambda: paint_rows(buf, warp, calibration.height[0]))
