"""AlwaysLateral after modeld was restarted in Park for another internal model."""

# modelV2 publishes at 20 Hz. modeld needs longer than this to load a model.
OUTAGE_S = 0.3
# One full model history.
SETTLE_S = 5.0
# The manager gives the old modeld this long to stop. Its last frames can still
# arrive after the shift to D.
STOP_S = 5.0


class ModelRestart:
  """The driver can leave Park before the new model is up. selfdrived already
  refuses engagement then, but AlwaysLateral would follow the last curvature.
  Only an outage that began in Park counts, so a model failure while driving
  keeps its existing handling.
  """
  def __init__(self):
    self.hold = False
    self.since = None
    # Last time in Park.
    self.park = float('-inf')
    # Last model message, and whether it came in Park or soon after leaving it.
    self.last = 0.
    self.parked = False

  def update(self, ready, park, now, model, healthy):
    """`ready`: controlsd saw its first complete inputs. `healthy`: modelV2 is
    alive and valid. Returns whether to hold."""
    if park:
      self.park = now
    if model != self.last:
      self.last, self.parked = model, now - self.park <= STOP_S
    if ready and now - model > OUTAGE_S:
      self.hold = self.hold or self.parked
      self.since = None
    elif not healthy:
      self.since = None
    elif self.hold:
      # In message time: only a new frame can end the wait.
      if self.since is None:
        self.since = model
      elif model - self.since >= SETTLE_S:
        self.hold, self.since = False, None
    return self.hold
