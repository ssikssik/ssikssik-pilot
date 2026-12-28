"""Confirm from the camera path that a guided slight turn really is gentle.

Stock navigation uses the same "slight" icons for a 130 m radius bend and for a 12 m side street,
so the icon alone keeps the low speed. The higher speed needs the camera path to pass the guided
point, bend to the guided side and stay wide, and it ends as soon as that is no longer seen.
"""

import math

SPEED_MAX_KPH = 55.
SPEED_MIN_KPH = 43.
LATERAL_ACCEL = 1.6
MIN_HEADING_RAD = math.radians(25.)
MIN_PATH_SPEED = 35. / 3.6  # a path that plans to slow down more is not a gentle turn
MAX_DISTANCE_M = 160.
PATH_BEYOND_M = 15.
GUIDED_RANGE_M = 30.
MIN_GUIDED_RAD = math.radians(10.)  # net turning around the guided point, not a bend before or after it
MAX_OPPOSITE_RAD = math.radians(5.)
CONFIRM_S = 0.4
RELEASE_S = 0.25
MAX_GAP_S = 0.5
T_IDXS = [10. * (i / 32.) ** 2 for i in range(33)]


def path_turn_speed(x, velocity, yaw_rate, side, distance):
  """Comfortable speed (km/h) through the camera path's guided bend.

  None: the bend is not in sight. 0: the path is unusable, slow, tight or bends the other way.
  """
  if any(len(values) != len(T_IDXS) or not all(math.isfinite(value) for value in values) for values in (x, velocity, yaw_rate)):
    return 0.
  if min(velocity) < MIN_PATH_SPEED:
    return 0.
  heading = peak = guided = low = curvature = travelled = 0.
  start = None  # heading just before the guided point
  for i in range(1, len(T_IDXS)):
    dt = T_IDXS[i] - T_IDXS[i - 1]
    travelled += (velocity[i] + velocity[i - 1]) * 0.5 * dt
    if start is None and travelled > distance - GUIDED_RANGE_M:
      start = heading
    heading += side * (yaw_rate[i] + yaw_rate[i - 1]) * 0.5 * dt
    low = min(low, heading)
    peak = max(peak, heading)
    if start is not None and travelled <= distance + GUIDED_RANGE_M:
      guided = heading - start
    curvature = max(curvature, abs(yaw_rate[i]) / velocity[i])
  if low < -MAX_OPPOSITE_RAD:
    return 0.
  speed = 3.6 * math.sqrt(LATERAL_ACCEL / curvature) if curvature > 0. else SPEED_MAX_KPH
  if speed < SPEED_MIN_KPH:
    return 0.
  if not 0. < distance <= MAX_DISTANCE_M or x[-1] < distance + PATH_BEYOND_M or \
     peak < MIN_HEADING_RAD or guided < MIN_GUIDED_RAD:
    return None
  return min(speed, SPEED_MAX_KPH)


class GentleTurn:
  def __init__(self):
    self.reset()

  def reset(self):
    self.cue = None
    self.distance = 0.
    self.since = self.seen = self.last = None
    self.speed = 0.
    self.confirmed = False

  def update(self, now, cue, distance, model):
    """Return the confirmed speed in km/h, or 0. cue is (turn info, display type) or None; model is a new camera path (x, velocity, yaw rate) or None."""
    if (cue is None or cue != self.cue or distance > self.distance + 50. or
        (self.last is not None and not 0. <= now - self.last <= MAX_GAP_S)):
      self.reset()
    if cue is None:
      return 0.
    self.cue, self.distance, self.last = cue, distance, now
    speed = None if model is None else path_turn_speed(*model, 1. if cue[0] == 2 else -1., distance)
    if not speed:
      if speed is not None or self.seen is None or now - self.seen > RELEASE_S or model is not None and not self.confirmed:
        self.since, self.confirmed, self.speed = None, False, 0.
      return self.speed if self.confirmed else 0.
    self.seen = now
    if self.since is None:
      self.since, self.speed = now, speed
    self.speed = min(self.speed, speed)  # never rises again within one turn
    self.confirmed = self.confirmed or now - self.since >= CONFIRM_S
    return self.speed if self.confirmed else 0.
