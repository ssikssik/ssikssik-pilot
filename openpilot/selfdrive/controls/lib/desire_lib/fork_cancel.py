from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT


class AtcCrossing:
  """A brief loss of a lane cue must not rearm the same unconfirmed move."""

  def __init__(self):
    self.side = self.turn = 0
    self.distance = self.last = 0.
    self.empty_since = None
    self.blocked = False

  @staticmethod
  def _maneuver(turn, distance):
    # CarrotMan publishes 1..8 and 11. Stock-only display codes are not new exits.
    return turn in (1, 2, 3, 4, 5, 6, 7, 8, 11) and 0. < distance <= 2**31 - 1

  def start(self, side, nav, now):
    self.turn = getattr(nav, 'xTurnInfo', -1)
    self.distance = getattr(nav, 'xDistToTurn', 0.)
    self.side = side if self._maneuver(self.turn, self.distance) else 0
    self.last, self.empty_since, self.blocked = now, None, False

  def observe(self, nav, valid, now):
    if not self.side:
      return 0
    turn, distance = getattr(nav, 'xTurnInfo', None), getattr(nav, 'xDistToTurn', 0.)
    # An instruction still shown at 0..-50 m is not an empty route. A missing
    # input cannot count toward the timeout, even if the next sample is blank.
    empty = ((turn == -1 and -(2**31) <= distance <= 0. or turn == 0 and -50. <= distance <= 2**31 - 1)
             and getattr(nav, 'atcType', '') in ('', 'none', 'none prepare'))
    if valid and empty:
      # Match the navigation freshness window in modeld.
      if self.empty_since is None or not 0. < now - self.last < .35:
        self.empty_since = now
      elif now - self.empty_since > 1. + 1e-6:
        self.side = 0
      self.last = now
    else:
      self.empty_since = None
      if valid and self._maneuver(turn, distance):
        # Same reset distance as ForkCancel. Keep following the original
        # instruction through prepare/execute and lane-count changes.
        if turn != self.turn or distance > self.distance + 100:
          self.side = 0
        else:
          self.distance = distance
    return self.side if self.blocked else 0

  def finish(self, atc, direction, completed, crossed):
    if atc:
      self.blocked = completed and not crossed
    elif completed and crossed and direction == self.side:
      self.side = 0


class ForkCancel:
  """Remember an EV4 driver veto across navigation and lamp requests for the same exit."""
  def __init__(self):
    self.side = BLINKER_NONE
    self.tail = BLINKER_NONE
    self.fork = BLINKER_NONE
    self.distance = None
    self.dark_since = None
    self.nav_canceled = False
    self.released = False
    self._handoff_time = -1e9
    self._handoff_limit = 0
    self.confirm_left = False

  def _update_handoff(self, nav, cs, now):
    # A cancelled exit can immediately turn into a left merge instruction.
    # Keep the latter available for driver confirmation, without treating it
    # as permission for an additional automatic move in the other direction.
    self.confirm_left = False
    if not getattr(cs, 'canValid', False) or getattr(nav, 'externalRouteActive', False):
      self._handoff_limit = 0
      return
    native = (getattr(nav, 'vehicleNaviAtcActive', False) and getattr(cs, 'vehicleNaviMainline', False) and
              getattr(cs, 'vehicleNaviTurnSource', 0) == 1)
    if (native and self.nav_canceled and self.side == BLINKER_RIGHT and nav.atcType == 'fork right canceled' and
        0 < self.distance <= 100):
      self._handoff_time, self._handoff_limit = now, 500
    elif not 0 <= now - self._handoff_time <= .5:
      self._handoff_limit = 0
    elif self.fork == BLINKER_NONE and nav.atcType == 'none':
      # The two instructions can have a brief blank frame between them.
      return
    elif (native and self.fork == BLINKER_LEFT and nav.atcType in ('fork left', 'fork left prepare') and
          0 < self.distance <= self._handoff_limit):
      self.confirm_left = True
      self._handoff_time = now
      self._handoff_limit = min(self._handoff_limit, self.distance + 100)
    else:
      self._handoff_limit = 0

  def update(self, nav, cs, active, valid, fresh_driver, stalk, lamp, commanded, now):
    if not active:
      self.__init__()
      return
    if valid:
      instruction = getattr(nav, 'xTurnInfo', -1)
      fork = {3: BLINKER_LEFT, 4: BLINKER_RIGHT}.get(instruction, BLINKER_NONE)
      distance = getattr(nav, 'xDistToTurn', 0)
      # The next exit can be on the same side. Require a substantial distance reset.
      if fork != self.fork or (self.distance is not None and distance > self.distance + 100):
        self.side = BLINKER_NONE
        self.nav_canceled = False
        self.dark_since = None
      self.fork, self.distance = fork, distance
      canceled = nav.atcType in ('fork left canceled', 'fork right canceled')
      if canceled and not self.nav_canceled and self.opposed(cs, fork):
        self.cancel(fork, lamp)
        self.nav_canceled = True
      if not canceled:
        self.nav_canceled = False
      self._update_handoff(nav, cs, now)
    if not fresh_driver:
      self.dark_since = None
      return
    if lamp != self.tail or stalk == self.tail:
      self.tail = BLINKER_NONE
    if not self.side:
      return
    # A lamp lit by our own request is feedback. Keep it masked until it goes dark,
    # even if navigation switches to the next maneuver while it is still lit.
    new_lamp = lamp == self.side and self.tail != lamp and self.released and not (commanded & lamp)
    if stalk == self.side or (new_lamp and (not cs.steeringPressed or not self.nav_canceled)):
      self.side = self.tail = BLINKER_NONE
    elif lamp == self.side:
      self.tail = self.side
    if lamp or cs.steeringPressed:
      self.dark_since = None
    elif self.dark_since is None:
      self.dark_since = now
    elif now - self.dark_since >= 0.5:
      self.released = True

  @staticmethod
  def opposed(cs, side):
    return cs.steeringPressed and ((side == BLINKER_LEFT and cs.steeringTorque < 0) or
                                   (side == BLINKER_RIGHT and cs.steeringTorque > 0))

  def cancel(self, side, lamp):
    if side and side == self.fork and self.distance is not None and 0 < self.distance <= 2000:
      self.released = False
      self.side = side
      self.dark_since = None
      if lamp == side:
        self.tail = side
