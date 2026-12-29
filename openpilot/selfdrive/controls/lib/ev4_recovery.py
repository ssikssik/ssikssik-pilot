"""EV4 GT low-speed MDPS fault recovery. Mirror controlsd/ev4_recovery.rs."""

import math


class Ev4Recovery:
  def __init__(self):
    self.pending = False
    self.start = self.last = 0
    self.anchor = 0.
    self.stable_since = 0
    self.low = self.high = 0.

  def update(self, cs, now):
    if cs.steerFaultTemporary and (not math.isfinite(cs.vEgo) or abs(cs.vEgo) <= 30 / 3.6):
      self.pending = True
    if not self.pending:
      return True

    angle = cs.steeringAngleDeg
    if (cs.steerFaultTemporary or cs.steerFaultPermanent or not cs.canValid or cs.canTimeout or
        not math.isfinite(cs.vEgo) or not math.isfinite(angle) or now <= 0):
      self.start = self.last = self.stable_since = 0
      return False

    # steeringRateDeg can stay zero during unwind. Compare measured angles directly.
    if not self.start or not 0 < now - self.last <= 30_000_000:
      self.start, self.anchor = now, angle
      self.stable_since = 0
    self.last = now
    if cs.steeringPressed or abs(angle) > 150:
      self.stable_since = 0
      return False
    # Keep the original minimum wait and also require 100 ms of hands-off,
    # in-range steering with no more than 10 degrees of measured excursion.
    self.low, self.high = min(self.low, angle), max(self.high, angle)
    if not self.stable_since or self.high - self.low > 10:
      self.stable_since = now
      self.low = self.high = angle
    delay = 350_000_000 if abs(angle - self.anchor) > 10 else 200_000_000
    if now - self.start >= delay and now - self.stable_since >= 100_000_000:
      self.pending = False
    return not self.pending
