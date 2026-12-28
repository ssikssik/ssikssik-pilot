"""Confirm from the camera path that a guided slight turn really is gentle.

Stock navigation uses the same "slight" icons for a 130 m radius bend and for a 12 m side street,
so the icon alone keeps the low speed. The higher speed needs the camera path to pass the guided
point, bend to the guided side and stay wide, and it ends as soon as that is no longer seen.

A plain left turn across a large junction can be wide too (000004db--3: 50 m radius driven at 40 km/h
under a 25 km/h limit). The guided point is a poor reference there, so the path well past it counts too.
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
PLAIN_LEFT_DISPLAY_TYPE = 0x46
WIDE_MAX_KPH = 40.
WIDE_MIN_KPH = 27.5
WIDE_LATERAL_ACCEL = 1.93  # same reference as the map radius rule: 25 km/h at 25 m
WIDE_MIN_HEADING_RAD = math.radians(20.)  # a path that hardly turns yet says nothing about the turn
WIDE_MAX_DISTANCE_M = 60.
WIDE_MIN_PATH_SPEED = 2.  # curvature of the crawling part of a launch is noise
WIDE_CONFIRM_S = 1.0
WIDE_BEFORE_M = 15.  # a short lead into the junction, excluding a separate approach bend
WIDE_BEYOND_M = 40.  # a large junction bends well past its guided point, a farther bend is another one
WIDE_NEXT_TURN_M = 15.  # a farther guided point is the next turn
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


def wide_turn_speed(velocity, yaw_rate, side, distance):
  """Comfortable speed (km/h) through a plain turn, also from a standstill. None: not in sight. 0: unusable, tight or the other way."""
  if any(len(values) != len(T_IDXS) or not all(math.isfinite(value) for value in values) for values in (velocity, yaw_rate)):
    return 0.
  heading = turned = low = curvature = travelled = approach = 0.
  start = distance - WIDE_BEFORE_M
  for i in range(1, len(T_IDXS)):
    dt = T_IDXS[i] - T_IDXS[i - 1]
    previous = travelled
    step = (velocity[i] + velocity[i - 1]) * 0.5 * dt
    travelled += step
    if min(velocity[i - 1], velocity[i]) <= WIDE_MIN_PATH_SPEED:
      continue
    delta = side * (yaw_rate[i] + yaw_rate[i - 1]) * 0.5 * dt
    heading += delta
    low = min(low, heading)
    # Interpolate the heading where the path enters the junction window.
    if travelled <= start:
      approach = heading
    elif previous < start:
      approach = heading - delta * ((travelled - start) / step)
    if travelled <= distance + WIDE_BEYOND_M:
      turned = heading  # net, an S-bend back is not a turn
    curvature = max(curvature, abs(yaw_rate[i]) / velocity[i])
  if low < -MAX_OPPOSITE_RAD or travelled < distance or turned - approach < MIN_GUIDED_RAD:
    return 0.
  speed = 3.6 * math.sqrt(WIDE_LATERAL_ACCEL / curvature) if curvature > 0. else WIDE_MAX_KPH
  if speed <= WIDE_MIN_KPH:
    return 0.
  if not 0. < distance <= WIDE_MAX_DISTANCE_M or turned < WIDE_MIN_HEADING_RAD:
    return None
  return min(speed, WIDE_MAX_KPH)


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
    wide = cue is not None and cue[1] == PLAIN_LEFT_DISPLAY_TYPE
    if (cue is None or cue != self.cue or distance > self.distance + (WIDE_NEXT_TURN_M if wide else 50.) or
        (self.last is not None and not 0. <= now - self.last <= MAX_GAP_S)):
      self.reset()
    if cue is None:
      return 0.
    self.cue, self.distance, self.last = cue, distance, now
    side = 1. if cue[0] == 2 else -1.
    if model is None:
      speed = None
    else:
      speed = wide_turn_speed(*model[1:], side, distance) if wide else path_turn_speed(*model, side, distance)
    if not speed:
      if speed is not None or self.seen is None or now - self.seen > RELEASE_S or model is not None and not self.confirmed:
        self.since, self.confirmed, self.speed = None, False, 0.
      return self.speed if self.confirmed else 0.
    self.seen = now
    if self.since is None:
      self.since, self.speed = now, speed
    self.speed = min(self.speed, speed)  # never rises again within one turn
    self.confirmed = self.confirmed or now - self.since >= (WIDE_CONFIRM_S if wide else CONFIRM_S)
    return self.speed if self.confirmed else 0.
