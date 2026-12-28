"""Closed-course supplemental endpoint. Signal positions never determine range."""
import math

from openpilot.selfdrive.ssikssik.signal_red_stop import _direct_red

FOCAL = 1141.5
RESERVE = 5.5  # camera to line, including room for tracking error and bumper overhang


def _valid_camera(camera):
  if camera is None:
    return False
  roll, pitch, yaw, height = camera
  return abs(roll) <= .025 and abs(pitch) < .1 and abs(yaw) <= .04 and .9 <= height <= 1.65


def paint_distance(rows, calibration):
  """Intersect the near edge with the calibrated road plane and check paint dimensions."""
  if rows is None or not _valid_camera(calibration):
    return None
  near, far, span, zebra, period = rows
  roll, pitch, yaw, height = calibration
  if not (350 < zebra < far < near < 700 and 1 <= near-far <= 25 and 44 <= span <= 256 and 24 <= period <= 160):
    return None

  def ground(row):
    k = (row-380)/FOCAL
    denominator = k*math.cos(yaw)*math.cos(pitch)+math.sin(pitch)
    if denominator <= 0:
      return math.inf
    xz = math.cos(yaw)*math.sin(pitch)*math.cos(roll)+math.sin(yaw)*math.sin(roll)
    return height*(math.cos(pitch)*math.cos(roll)-k*xz)/denominator

  d, z = ground(near+.5), ground(zebra)
  if (5 <= d <= 30 and .22 <= ground(far-.5)-d <= .95 and span*d/FOCAL >= 1.1
      and 1.2 <= z-d <= 6.5 and .65 <= period*z/FOCAL <= 1.45):
    return d
  return None


def _red_pair(tracks):
  if not 2 <= len(tracks) <= 20 or _direct_red(tracks) is None:
    return None
  pair = []
  for t in tracks:
    if t['state'] in ('yellow', 'green') or t['evidence']['raw'] in ('green', 'yellow'):
      return None
    match = _direct_red([t])
    if match:
      pair.append(match[1:])
  if len(pair) != 2:
    return None
  (_, x1, y1), (_, x2, y2) = sorted(pair, key=lambda m: m[1])
  if not (x1 < 672 < x2 and 38 <= x2-x1 <= 260 and abs(y1-y2) <= 16):
    return None
  return sorted(pair)


class PaintStop:
  def __init__(self):
    self.blocked_until = -1.
    self.clear()

  def clear(self):
    self.target = None
    self.hold = False
    self.pair = None
    self.session = None
    self.frame = self.stamp = self.last_line = self.now = -1.
    self.count = 0
    self.distance = self.travel = self.speed = 0.

  def update(self, obs, now, speed, *, enabled, straight, entry, calibration, override=False):
    # A continuous red must not re-arm the same stop just after a pedal override.
    visible = (enabled and 0 <= now < self.blocked_until and isinstance(obs, dict) and isinstance(obs.get('tracks'), list)
               and any(isinstance(t, dict) and t.get('state') == 'red' for t in obs['tracks']))
    if (override or visible) and math.isfinite(now):
      self.blocked_until = now+3.
    if not enabled or override or not (math.isfinite(now) and now >= 0 and 0 <= speed <= 25/3.6 and now >= self.blocked_until):
      self.clear()
      return
    # A vanished light or a green is never launch authority for this stop.
    if self.hold and speed < .3:
      return
    try:
      if not straight or not self._observe(obs, now, speed, entry, calibration):
        self.clear()
    except (TypeError, AttributeError, IndexError, KeyError, ValueError, OverflowError):
      self.clear()

  def _observe(self, obs, now, speed, entry, calibration):
    active = self.target is not None
    if not active and (not entry or speed < 1.):
      return False
    dt = 0. if self.now < 0 else now-self.now
    if not 0 <= dt <= .2 or self.hold:
      return False
    step = .5*(self.speed+speed)*dt
    self.now, self.speed = now, speed
    self.distance -= step
    self.travel += step
    if active and speed < .3 and 0. <= self.distance <= RESERVE+2.:
      self.target, self.hold = 0., True
      return True
    stamp, frame, session = obs['timestamp'], obs['frame_id'], obs['session']
    if (obs['version'] != 1 or obs['stream'] != 'road' or obs['size'] != [1344, 760]
        or type(frame) is not int or frame < 0 or not isinstance(session, str) or not session
        or not 0 <= now-stamp <= .2 or stamp < 0 or not _valid_camera(calibration)):
      return False
    pair = _red_pair(obs['tracks'])
    if pair is None:
      return False
    if self.pair:
      if (session != self.session or not 0 <= stamp-self.stamp <= .2 or frame < self.frame
          or (frame == self.frame) != (stamp == self.stamp)
          or any(a != b or abs(x-u) > 32 or abs(y-v) > 32 for (a, x, y), (b, u, v) in zip(pair, self.pair, strict=True))):
        return False
    if frame != self.frame:
      self.pair, self.session, self.frame, self.stamp = pair, session, frame, stamp
      # Inside 8 m, a nearby bar can be clipped or a second bar can enter the
      # ROI. Use only odometry and fresh direct reds during the final approach.
      final = active and self.distance <= 8.
      line = None if final else paint_distance(obs.get('paint'), calibration)
      if line is None:
        if not final and 'paint' in obs:
          return False
        # A thin stripe can temporarily disappear. Retain prior votes only
        # under the same direct pair. The missing frame cannot start braking.
        if not active and (not self.count or stamp-self.last_line > .2+1e-9):
          return False
      else:
        if self.count and not active and stamp-self.last_line > .35+1e-9:
          return False
        measured = line-speed*(now-stamp)
        if not self.count:
          self.since, self.distance = stamp, measured
        if abs(measured-self.distance) > max(.9, .06*self.distance):
          return False
        self.last_line = stamp
        self.count += 1
        if not active and self.count >= 6 and stamp-self.since >= .35-1e-9 and self.travel >= 1.5-1e-9:
          # Reject late entries. Never chase the line forward or demand a panic stop.
          if abs(measured-self.distance) > .4*self.travel:
            return False
          self.distance = min(measured, self.distance)
          available = self.distance-RESERVE-.5*speed
          if available <= 0 or speed**2 > 2*1.6*available:
            return False
          active = True
    if active:
      # The near bar passes below the image. Only a confirmed approach may finish by odometry.
      if now-self.last_line > (6. if self.distance <= 12 else .45) or self.distance < 0.:
        return False
      self.target = max(0., self.distance-RESERVE)
    return True
