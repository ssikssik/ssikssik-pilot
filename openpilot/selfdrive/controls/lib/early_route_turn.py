import math
from bisect import bisect_left

from openpilot.cereal import log


def _lane_y(line, distance):
  if len(line.x) < 2 or len(line.y) != len(line.x):
    return math.nan
  i = bisect_left(line.x, distance)
  if not 0 < i < len(line.x):
    return math.nan
  x0, x1 = line.x[i-1], line.x[i]
  if not x0 <= distance <= x1 or x1 <= x0:
    return math.nan
  return line.y[i-1] + (line.y[i] - line.y[i-1]) * (distance - x0) / (x1 - x0)


class EarlyRouteTurn:
  """Limit an early rightward departure from a continuing lane on an EV4 city-turn approach."""
  def __init__(self):
    self.last_frame = -1
    self.until = self.recovery_until = 0.
    self.limit = math.inf

  def _observe(self, model, lead, distance, preparing, speed, stamp):
    probs, lines = model.laneLineProbs, model.laneLines
    if len(lines) < 3 or len(probs) < 3:
      return
    if not (0.35 <= probs[1] <= 1. and 0.35 <= probs[2] <= 1. and max(probs[1], probs[2]) >= 0.8):
      return
    left, right = lines[1], lines[2]
    if not len(left.y) or not len(right.y):
      return
    ly, ry = _lane_y(left, 20.), _lane_y(right, 20.)
    dl, dr = ly - left.y[0], ry - right.y[0]
    if not (abs(dl) <= 0.75 and abs(dr) <= 0.75 and left.y[0] < 0 < right.y[0] and 2.7 <= ry - ly <= 4.8):
      self.until = 0.
      return

    path = model.position
    if (min(len(path.x), len(path.y), len(path.t)) <= 16 or not 2.0 <= path.t[16] <= 3.0 or
        not 10. <= path.x[16] <= 24.):
      return
    # The near-term path crosses the right line at least 20 m before the route point,
    # while a moving lead is still in the lane and the boundaries continue ahead.
    if preparing and distance >= 45. and abs(lead.yRel) < 1. and path.y[16] > _lane_y(right, path.x[16]) + 0.5:
      self.limit = 2. * (0.5 + max(0., (dl + dr) * 0.5)) / 20.**2
      self.until = stamp + min(2.5, 20. / speed)
      self.recovery_until = self.until + 0.6
    elif stamp < self.until and abs(path.y[16]) < 0.5 * ry:
      # The path can straighten a few frames before the action. Avoid a second
      # pulse during that recovery, bounded by the last confirmed departure.
      self.until = max(self.until, min(self.recovery_until, stamp + 0.3))

  def update(self, cs, nav, model, radar, *, active, stamp):
    raw = model.action.desiredCurvature
    stock_city_right = (nav.vehicleNaviAtcActive and nav.xTurnInfo == cs.vehicleNaviTurnInfo == 2 and
                        (cs.vehicleNaviTurnDisplayType == 0x43 or
                         (cs.vehicleNaviTurnDisplayType == 0 and getattr(cs, 'vehicleNaviTurnSource', 0) == 2)) and
                        not getattr(cs, 'vehicleNaviTurnDistanceUnconfirmed', False))
    external_city_right = (not nav.vehicleNaviAtcActive and getattr(nav, "externalRouteActive", False) and
                           nav.xTurnInfo == 2 and nav.xDistToTurn > 0)
    distance = min(cs.vehicleNaviTurnDistance, nav.xDistToTurn) if stock_city_right else nav.xDistToTurn
    city_right = ((stock_city_right or external_city_right) and
                  nav.atcType in ('turn right prepare', 'atc right', 'turn right') and
                  not (cs.naviMotorway or cs.vehicleNaviControlledAccessRoad or getattr(cs, 'vehicleNaviMainline', False)))
    manual = (cs.leftBlinker or cs.rightBlinker or (cs.steeringPressed and cs.steeringTorque < 0) or
              (cs.turnSignalDriverValid and cs.turnSignalDriverDirection != 0))
    lead = radar.leadOne
    steady_lead = (not radar.radarErrors.radarFault and lead.status and 8. <= lead.dRel <= 35. and
                   lead.vLead > 3. and lead.vRel > -lead.dRel / 5. and abs(lead.yRel) < 1.8)
    if (not active or not cs.canValid or not city_right or manual or not steady_lead or
        not 4. <= cs.vEgo <= 17. or not max(24., 2.5 * cs.vEgo) < distance <= 160. or
        model.meta.desire != log.Desire.none or model.meta.laneChangeState not in
        (log.LaneChangeState.off, log.LaneChangeState.preLaneChange)):
      self.until = 0.
      return raw

    if stamp != self.last_frame:
      self.last_frame = stamp
      if raw > 0.:
        self._observe(model, lead, distance, nav.atcType != 'turn right', cs.vEgo, stamp)
    return min(raw, self.limit) if stamp < self.until else raw
