"""One-sided, bounded EV4 turn-in correction, before normal smoothing and limits."""
import math

from openpilot.cereal import car, log


def guide_target(raw, model, cs, now_ns, params):
  # Only the selected action is eligible. Never transfer a correction between
  # the standard and Parallax channels, or apply it to a lane-change request.
  guide = model.turnGuide
  if (guide.mode != 2 or guide.phase != 2 or not 4 <= guide.support <= guide.matches or guide.exitPair
      or not 2 <= guide.entryLane <= guide.entryCount <= 12 or guide.color not in (1, 2)
      or not .45 <= guide.pathError <= 1.8 or not -3. <= guide.centerY <= -.35
      or not -.08 <= guide.curvature < 0. or not math.isfinite(raw) or raw >= -.01
      or abs(guide.curvature - 2 * guide.centerY / (64 + guide.centerY**2)) > 1e-6
      or len(model.laneLineProbs) < 3 or not all(0 <= model.laneLineProbs[i] < .35 for i in (1, 2))
      or not model.timestampEof or not 0 <= now_ns - model.timestampEof < 150_000_000
      or model.meta.desire != log.Desire.turnLeft or model.meta.laneChangeState != log.LaneChangeState.off
      or not cs.canValid or cs.canTimeout or cs.gearShifter != car.CarState.GearShifter.drive
      or not cs.leftBlinker or cs.rightBlinker or cs.leftBlindspot or cs.rightBlindspot
      or cs.gasPressed or cs.brakePressed or cs.steeringPressed or cs.standstill
      or not 2.5 <= cs.vEgo <= 8.33 or not 10. <= cs.steeringAngleDeg <= 175.
      or cs.naviMotorway or cs.vehicleNaviControlledAccessRoad or cs.naviRoundabout
      or params.get_int("EV4TurnGuide") != 2):
    return raw
  # Positive delta only, never reverse the request. Bound both curvature
  # (1/m) and lateral acceleration (m/s²), ramp in on independent frames.
  delta = min(.10 * -raw, .004, .12 / cs.vEgo**2, .30 * max(0., guide.curvature - raw - .003))
  return raw + min(1., (guide.support - 3) / 6) * delta
