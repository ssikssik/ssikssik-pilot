"""Only attenuate the selected request toward an already established stripe."""
import math

from openpilot.cereal import car, log


def hipass_target(raw, model, cs, sm, now, params):
  g = model.hiPassGuide
  if (g.mode != 2 or g.diagnostic != 5 or not g.anchored or not 4 <= g.support <= 26 or g.matches < 5 + g.support
      or not 20 <= g.distance <= 180 or not abs(g.centerY) <= .48 or not .10 <= abs(g.pathError) <= .35
      or not math.isfinite(raw) or not .0005 < abs(raw) <= .025 or raw * g.pathError <= 0
      or not 0 < model.timestampEof <= now < model.timestampEof + 150_000_000
      or model.meta.desire != log.Desire.none or model.meta.laneChangeState != log.LaneChangeState.off
      or len(model.laneLineProbs) != 4 or not all(0 <= model.laneLineProbs[i] < .45 for i in (1, 2))
      or not cs.canValid or cs.canTimeout or cs.gearShifter != car.CarState.GearShifter.drive or cs.naviRoundabout
      or cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or cs.leftBlindspot or cs.rightBlindspot
      or cs.gasPressed or cs.brakePressed or cs.standstill or not 15/3.6 <= cs.vEgo <= 70/3.6
      or not sm.all_checks(['carState', 'modelV2', 'carrotMan'])
      or not 0 < sm.logMonoTime['carState'] <= now < sm.logMonoTime['carState'] + 150_000_000
      or not 0 < sm.logMonoTime['carrotMan'] <= now < sm.logMonoTime['carrotMan'] + 350_000_000
      or sm['carrotMan'].xTurnInfo != 6 or not 20 <= sm['carrotMan'].xDistToTurn <= g.distance
      or g.distance - sm['carrotMan'].xDistToTurn > 5 or params.get_int("HiPassGuide") != 2):
    return raw
  # Model Y and curvature are positive right. Avoid pulling across centre,
  # increasing steering, or transferring a stronger request to another head.
  stripe = 2 * g.centerY / (64 + g.centerY**2)
  if raw * stripe < 0 or abs(stripe) >= abs(raw):
    return raw
  delta = min(.08 * abs(raw), .0006, .08 / cs.vEgo**2, .25 * (abs(raw) - abs(stripe)))
  return raw - math.copysign(delta * min(1., (g.support - 3) / 6), raw)
