"""Side-independent rear gap evidence. Positions in decimetres, time in nanoseconds."""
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
