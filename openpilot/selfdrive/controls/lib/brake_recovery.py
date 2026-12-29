"""Fade excess propulsion after verified braking during a communications fault."""
import math

from openpilot.cereal import log


def communication_sample(sm, now):
  state = sm['selfdriveState']
  if not (state.active and state.enabled and sm.valid['selfdriveState'] and sm.valid['carState']
          and all(0 < sm.logMonoTime[k] <= now <= sm.logMonoTime[k] + 50_000_000 for k in ('carState', 'selfdriveState'))):
    return None
  # The text can stay visible after the state machine has recovered.
  braking = state.state == log.SelfdriveState.OpenpilotState.softDisabling
  if braking and state.alertType != 'commIssue/softDisable':
    return None
  return now, sm.logMonoTime['carState'], sm.logMonoTime['selfdriveState'], braking


class BrakeRecovery:
  """Remember only elapsed time, never an acceleration or speed from a failed input."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.last = self.since = self.release = 0
    self.car = self.state = 0

  def update(self, sample, cs, previous, available, current):
    if (not sample or not available or not cs.canValid or cs.canTimeout or cs.vehicleSensorsInvalid or cs.gearShifter != 'drive'
        or cs.brakePressed or cs.gasPressed or cs.regenBraking or cs.parkingBrake or cs.brakeHoldActive or cs.paddlePause
        or cs.paddleStopActive or cs.cruiseCancelState or cs.activateCruise < 0
        or cs.standstill or cs.cruiseState.standstill or cs.softHoldActive or cs.carrotCruise
        or not (5. <= cs.vEgo < 80. and math.isfinite(cs.aEgo) and math.isfinite(previous))):
      self.reset()
      return 0.

    now, car, state, braking = sample
    if self.last and not (0 < now - self.last <= 50_000_000 and 0 <= car - self.car <= 50_000_000
                          and 0 <= state - self.state <= 50_000_000):
      self.reset()
    if braking:
      # A loss of radar can cause the warning. During it we only observe
      # ongoing commanded and measured braking. Never limit a forced plan.
      if max(cs.aEgo, previous) > -.3:
        self.reset()
        return 0.
      if self.release:
        self.reset()
      self.since = self.since or now
      self.last = now
      self.car, self.state = car, state
      return 0.

    # A repeated sample may bridge a control tick but cannot earn time.
    if not current or not self.since or min(self.car, self.state) - self.since < 300_000_000:
      self.reset()
      return 0.
    self.release = self.release or now
    self.last = now
    self.car, self.state = car, state
    age = now - self.release
    if age >= 6_000_000_000:
      self.reset()
      return 0.
    return .75 * min(1., (6_000_000_000 - age) / 2_000_000_000)

  @staticmethod
  def limit(weight, target, error, output):
    # Leave the requested acceleration and small speed corrections alone.
    # Only damp *excess* positive feedback, with a continuous 2 s fade.
    if weight > 0. and target > 0. and error > 0. and math.isfinite(output):
      knee = max(1.1, target + .3)
      if output > knee:
        return output - weight * (output - knee)
    return math.inf
