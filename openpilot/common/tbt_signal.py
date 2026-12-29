"""Short native lamp permissions; the persistent lamp-isolation mask remains."""
import math


class StockTurnResumeGuard:
  """Do not join a close intersection turn when longitudinal control returns mid-steer."""
  NEAR_M = 30.
  TURN_ANGLE_DEG = 45.
  GAP_S = 1.
  NEW_TURN_M = 40.

  def __init__(self):
    self.was_active = False
    self.blocked_side = 0
    self.last_seen = -math.inf
    self.continuing_side = 0

  def blocked(self, now, required, active, side, distance, angle, *, held_only=False):
    if not required:
      self.was_active = False
      self.continuing_side = self.blocked_side = 0
      return False
    near = side in (1, 2) and math.isfinite(distance) and 0 <= distance <= self.NEAR_M
    # Brief missing TBT packets and steering returning to center do not create a new maneuver.
    new_turn = side > 0 and (side != self.blocked_side or distance > self.NEW_TURN_M)
    if self.blocked_side and (new_turn or not 0 <= now - self.last_seen <= self.GAP_S):
      self.blocked_side = 0
    if near and active and not self.was_active and abs(angle) >= self.TURN_ANGLE_DEG:
      self.blocked_side = side
    self.was_active = active
    # A held turn may continue through the intersection. A loss of control or a
    # missing cue ends continuity even if the wheel has already straightened.
    city = side in (1, 2)
    continuing = self.continuing_side == side and 0 <= now - self.last_seen <= self.GAP_S
    blocked = not active or bool(self.blocked_side) or (city and (held_only or distance < 0) and not continuing)
    self.continuing_side = side if city and not blocked and -35. < distance <= 35. else 0
    if self.continuing_side or (self.blocked_side and side == self.blocked_side):
      self.last_seen = now
    return blocked


def navigation_allowed(nav, cs, long_active):
  """The source can veto a maneuver. Consumers must also check their newer control sample."""
  return not getattr(nav, 'vehicleNaviAtcBlocked', False) and (
    not getattr(nav, 'vehicleNaviAtcRequiresLong', False) or (long_active and not getattr(cs, 'brakePressed', False)))


def lane_request(journal, now):
  stamp = journal.get('time')
  request = journal.get('tbt_lane_request')
  mask = journal.get('mask', 0)
  if (type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= now-stamp < .2 and
      journal.get('direction') == 2 and type(mask) is int and mask in (2, 3) and
      isinstance(request, str) and 0 < len(request) <= 100):
    return request
  return None


def bluetooth_lane_direction(journal, now):
  """Only a fresh, accepted remote tap can promote its own real lamp to driver input."""
  stamp, direction = journal.get('time'), journal.get('direction')
  request, mask = journal.get('bluetooth_lane_request'), journal.get('mask', 0)
  if (type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= now-stamp < .2 and
      type(direction) is int and direction in (1, 2) and type(mask) is int and mask in (1, 2, 3) and mask & direction and
      isinstance(request, str) and 0 < len(request) <= 100):
    return direction
  return 0
