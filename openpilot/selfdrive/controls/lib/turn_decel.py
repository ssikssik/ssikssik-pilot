"""Limit renewed propulsion while a confirmed city turn overlaps a stop approach."""
import math

from openpilot.selfdrive.controls.lib.cruise_coasting import no_coasting_lead


def city_turn(cs, nav, now_ns, nav_ns, car_ns):
  if (nav is None or nav.desiredSource != 'hda_atc' or not 0 < nav.desiredSpeed <= 40 or
      nav_ns <= 0 or not 0 <= now_ns - nav_ns <= 200_000_000 or
      car_ns <= 0 or not 0 <= now_ns - car_ns <= 100_000_000 or
      nav.externalRouteActive or nav.vehicleNaviAtcBlocked or not cs.vehicleNaviAvailable or cs.vehicleNaviTurnSource != 1 or
      cs.vehicleNaviTurnDistanceUnconfirmed or cs.naviMotorway or cs.vehicleNaviControlledAccessRoad or
      cs.vehicleNaviMainline or cs.naviTunnel or cs.naviRoundabout):
    return None
  icon, info = cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnInfo
  if (icon, info) in ((0x43, 2), (0x46, 1)):
    distance = cs.vehicleNaviTurnDistance
    if not nav.vehicleNaviAtcActive or nav.xTurnInfo != info or not 0 < nav.xDistToTurn or abs(nav.xDistToTurn - distance) > 5.:
      return None
  elif nav.vehicleNaviAtcActive or nav.xTurnInfo != -1 or nav.xDistToTurn != 0:
    # Speed-only notices must not inherit a held turn from the previous intersection.
    return None
  elif (icon, info) == (0x44, 12):
    distance = cs.vehicleNaviTurnDistance
  elif (icon, info) == (0x45, -1) and cs.vehicleNaviTurnNoticeSpeedValid:
    # 10 o'clock is speed-only. Its directional turn distance is always zero.
    distance = cs.vehicleNaviTurnNoticeDistance
  else:
    return None
  return (icon, distance, now_ns) if 0. < distance <= 40. else None


class TurnDecel:
  def __init__(self):
    self.reset()

  def reset(self):
    self.cue = None
    self.start = self.decel_start = self.braking = 0

  def limit(self, cue, cs, plan, radar, last):
    if cue is None:
      self.reset()
      return math.inf
    errors = radar.radarErrors
    if (not cs.canValid or cs.canTimeout or cs.gearShifter != 'drive' or not 3. <= cs.vEgo <= 12.5 or
        cs.gasPressed or cs.brakePressed or cs.paddlePause or cs.regenBraking or cs.brakeHoldActive or cs.parkingBrake or
        cs.standstill or cs.cruiseState.standstill or cs.carrotCruise or plan.shouldStop or plan.fcw or
        plan.xState not in (1, 2, 3, 6) or plan.hasLead or plan.smoothLeadStop or plan.cruiseCoastingTarget > 0 or plan.longitudinalPlanSource != 'cruise' or
        plan.signalObservationColor not in (0, 1) or plan.signalAssistAction not in (0, 1, 2) or not no_coasting_lead(radar) or
        errors.radarFault or errors.canError or errors.radarUnavailableTemporary or errors.wrongConfig or
        not all(math.isfinite(v) for v in (plan.aTarget, plan.jTargetNow, plan.vTargetNow, cs.aEgo, last))):
      self.reset()
      return math.inf
    icon, distance, now = cue
    if (self.cue is None or self.cue[0] != icon or distance > self.cue[1] + 3. or
        not 0 < now - self.cue[2] <= 50_000_000):
      self.reset()
    self.cue = cue
    if plan.xState not in (3, 6) or plan.aTarget > -.05:
      self.decel_start = 0
    elif not self.decel_start:
      self.decel_start = now
    if plan.xState in (3, 6):
      if not self.start:
        self.start = now
      if now - self.start >= 150_000_000:
        if plan.aTarget < 0.:
          if self.decel_start and now - self.decel_start >= 100_000_000:
            self.braking = now
          elif not self.braking:
            return max(0., last - .015)
        elif not self.braking and plan.jTargetNow < 0. and plan.aTarget < .3:
          # Ease out positive speed feedback as an established stop plan crosses zero.
          return max(2. * plan.aTarget, last - .015)
    else:
      self.start = 0
    if not self.braking:
      return math.inf
    elapsed = (now - self.braking) * 1e-9
    if elapsed >= 4.:
      self.braking = 0
      return math.inf
    # Never add braking. Ease an existing positive request down at 1.5 m/s³,
    # then allow propulsion back at 1 m/s³ after at most 2 s without braking.
    return max(0., last - .015, elapsed - 2.)
