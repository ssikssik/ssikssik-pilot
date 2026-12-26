"""EV4 following trim based on ajouatom/openpilot carrot-wip 7c927b5a0c."""
import math


class LeadMargin:
  # Only adjust an already negative lead0 feedforward. Repeated planner ticks
  # on the same radar observation must not advance confirmation or ramp-up.
  def __init__(self):
    self.clear()

  def clear(self):
    self.track = -1
    self.first = self.last = 0
    self.previous_target = 0.
    self.trim = 0.

  def step(self, stamp, target, lead, ego, desired, minimum):
    if not (stamp > 0 and lead.status and lead.radar and lead.radarTrackId >= 0
            and all(map(math.isfinite, (target, ego, desired, minimum, lead.dRel, lead.vRel, lead.yRel, lead.vLead)))
            and 4. < ego < 22. and 3. < lead.dRel < 55. and 4. < desired < 65. and abs(lead.yRel) < 1.2
            and lead.vLead > .25 and ego + lead.vRel > .25):
      self.clear()
      return target
    if self.track != lead.radarTrackId or not 0 <= stamp - self.last <= 150_000_000:
      self.clear()
      self.first = self.last = stamp
      self.track = lead.radarTrackId
      self.previous_target = target
      return target
    dt = (stamp - self.last) * 1e-9
    self.last = stamp
    # Do not stack trim on an already falling base acceleration. Use only
    # the part of the upstream .35 m/s³ ramp the planner has not used.
    rise = min(.07 * dt, max(0., .35 * dt - (self.previous_target - target)))
    self.previous_target = target
    if target >= 0.:
      self.trim = 0.
      return target
    deficit = max(0., desired - lead.dRel - .25)
    closing = max(0., -lead.vRel - .20)
    request = 0.
    if stamp - self.first >= 500_000_000:
      request = min(.45, .105 * deficit, .75 * closing) * min(1., max(0., (target + 1.8) / .8))
    # EV4 uses one fifth of the upstream trim and slew rates. Bound the
    # immediate release on signal loss and taper as the lead leaves the lane.
    self.trim = max(self.trim - .11 * dt, min(request * .2, self.trim + rise))
    lateral_cap = .09 * min(1., (1.2 - abs(lead.yRel)) / .6)
    # No stored correction behind any limit. Never soften stronger braking.
    self.trim = min(self.trim, lateral_cap, -target * .25, max(0., target - max(minimum, -1.8)))
    return target - self.trim

  def apply(self, sm, now_ns, target, desired, enabled, minimum):
    if enabled:
      cs, ctrl, radar, state = sm["carState"], sm["carControl"], sm["radarState"], sm["selfdriveState"]
      err = radar.radarErrors
      enabled = (
        cs.canValid and not cs.canTimeout and not cs.vehicleSensorsInvalid and not cs.standstill and cs.gearShifter == "drive"
        and not (cs.doorOpen or cs.seatbeltUnlatched or cs.softHoldActive)
        and not (cs.leftBlinker or cs.rightBlinker or cs.gasPressed or cs.brakePressed or cs.parkingBrake or cs.brakeHoldActive)
        and ctrl.longActive and not ctrl.actuators.parallaxActive and state.enabled and state.active and not state.experimentalMode
        and not (err.canError or err.radarFault or err.wrongConfig or err.radarUnavailableTemporary or radar.closingMerge)
        and not radar.leadCutInRisk.status and not radar.leadsCutIn
        and all(sm.valid[k] and 0 < sm.logMonoTime[k] <= now_ns < sm.logMonoTime[k] + 150_000_000
                for k in ("carState", "carControl", "radarState", "modelV2", "controlsState", "selfdriveState"))
      )
    if not enabled:
      self.clear()
      return target
    return self.step(sm.logMonoTime["radarState"], target, sm["radarState"].leadOne, sm["carState"].vEgo, desired, minimum)
