"""Side-independent rear gap evidence. Positions in decimetres, time in nanoseconds."""
import math
from collections import deque


class RearOpening:
  def __init__(self):
    self.samples = deque(maxlen=21)

  def update(self, now, target):
    if target is None:
      self.samples.clear()
      return
    gap, lateral = target
    if self.samples:
      stamp, previous, offset = self.samples[-1]
      if not (65_000_000 <= now - stamp <= 135_000_000 and 0 < gap - previous <= 10 and abs(lateral - offset) <= 5):
        self.samples.clear()
    self.samples.append((now, gap, lateral))

  def confirmed(self):
    if len(self.samples) < 21:
      return False
    now, gap, _ = self.samples[-1]
    # A bounded reduction from 50 m only after sustained separation. Check
    # short and long baselines so a recent slowdown cannot ride an old trend.
    if gap < 320 or now - self.samples[0][0] < 1_900_000_000:
      return False
    for age, minimum in ((5, 12), (10, 17), (20, 17)):
      stamp, previous, _ = self.samples[-1-age]
      if (gap - previous) * 1_000_000_000 < minimum * (now - stamp):
        return False
    return True


class SignedRearGap:
  """One lane. Positive vRel closes the gap. Never grants permission over another veto."""
  def __init__(self):
    self.track = RearOpening()
    self.identity = None
    self.last = self.empty_since = 0
    self.active = self.blocked = False
    self.previous = None

  def invalidate(self):
    self.track.update(0, None)
    self.identity = self.previous = None
    self.last = self.empty_since = 0
    self.blocked = self.active
    return self.blocked

  def update(self, stamp, objects):
    # Input: (source-local ID, signed longitudinal metres, absolute lateral metres, m/s).
    candidate = None
    ambiguous = occupied = False
    for obj in objects:
      key, x, y, v = obj
      if not all(map(math.isfinite, (x, y, v))):
        self.active = True
        return self.invalidate()
      if not (-80 <= x <= 30 and .5 <= y <= 5.5):
        continue
      if x < 0 and (x >= -50 or x + max(v, 0.) * 3 >= -15):
        occupied = True
      if candidate is not None and candidate != obj:
        ambiguous = True
      candidate = obj
    self.active |= occupied
    if not self.active:
      return False
    if stamp <= 0 or stamp < self.last:
      return self.invalidate()
    if stamp == self.last:
      if not self.blocked and (ambiguous or candidate is None or self.previous is None or
                               candidate != (self.identity, *self.previous[1:])):
        return self.invalidate()
      return self.blocked
    if stamp - self.last > 150_000_000:
      self.invalidate()
    self.last = stamp
    if not occupied:
      # Loss before exiting the monitored range is not an observed opening.
      if not self.blocked and (ambiguous or candidate is None or self.previous is None or
                               candidate[0] != self.identity or not -51.5 <= candidate[1] < -50 or
                               candidate[3] > -1.7 or abs(candidate[1] - self.previous[1]) > 1.5):
        self.blocked = True
      elif not self.blocked:
        self.active = False
      self.track.update(stamp, None)
      self.identity = self.previous = None
      self.empty_since = (self.empty_since or stamp) if self.active else 0
      if stamp - self.empty_since >= 2_000_000_000:
        self.active = self.blocked = False
      return self.blocked
    self.empty_since = 0
    key, x, y, v = candidate
    if ambiguous or key < 0 or not (-50 <= x <= -20 and 2 <= y <= 5 and -10 <= v <= -1.7):
      return self.invalidate()
    if self.previous is not None:
      t, px, py, pv = self.previous
      if (key != self.identity or x > px or abs(y - py) > .5 or abs(v - pv) > 2 or
          abs(x - px - pv * (stamp - t) * 1e-9) > .5):
        self.track.update(stamp, None)
    self.identity = key
    self.previous = stamp, x, y, v
    if not self.track.samples or stamp - self.track.samples[-1][0] >= 65_000_000:
      self.track.update(stamp, (int(-x * 10 + .5), int(y * 10 + .5)))
    self.blocked = x > -32 or not self.track.confirmed()
    return self.blocked
