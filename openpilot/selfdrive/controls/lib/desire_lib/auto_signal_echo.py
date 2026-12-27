"""Separate external lane-indicator feedback from driver inputs."""
import time
from pathlib import Path

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT, LaneChangeDirection
from openpilot.selfdrive.controls.lib.desire_lib.lever import LEVER_LATCHED, LEVER_ONE_TOUCH, LEVER_RELEASED
from openpilot.selfdrive.ssikssik.bluetooth.model import read_json

BADGE = Path('/dev/shm/carrot-b1-link.json')


def lane_command(side, started, now):
  # The monitor refreshes this snapshot every 350 ms and on command submission.
  value = read_json(BADGE, {})
  if not isinstance(value, dict) or value.get('state') not in ('ready', 'sending', 'waiting') or value.get('source_ready') is not True:
    return None
  cmd = value.get('last_command')
  if not isinstance(cmd, dict) or cmd.get('lane') != ('left' if side == BLINKER_LEFT else 'right'):
    return None
  stamp, sent = value.get('time'), cmd.get('time')
  if (type(stamp) in (float, int) and type(sent) in (float, int) and
      started <= sent <= stamp <= now and stamp > now - .6):
    return sent
  return None


class AutoSignalEcho:
  def __init__(self):
    self.request = self.side = BLINKER_NONE
    self.started = self.dark = self.tail = 0.
    self.blocked = False

  def update(self, direction, lane_change):
    side = BLINKER_NONE
    if lane_change:
      if direction == LaneChangeDirection.left:
        side = BLINKER_LEFT
      elif direction == LaneChangeDirection.right:
        side = BLINKER_RIGHT
    if not lane_change and direction != LaneChangeDirection.none:
      self.side = BLINKER_NONE
    if side != self.request:
      self.request = side
      self.blocked = False
      if side:
        self.started = time.monotonic()
        self.side = BLINKER_NONE
        self.dark = self.tail = 0.

  def filter(self, cs, enabled, driver, changed, active, physical, press, lever):
    inputs = driver, changed, active, physical, press, lever
    side = self.request or self.side
    if not side or self.blocked:
      return inputs
    opposite = BLINKER_RIGHT if side == BLINKER_LEFT else BLINKER_LEFT
    independent = getattr(cs, 'turnSignalDriverValid', False) and getattr(cs, 'turnSignalDriverDirection', 0)
    override = (not enabled or not cs.canValid or lever not in (LEVER_RELEASED, LEVER_ONE_TOUCH) or
                physical == opposite or driver == opposite or (cs.rightBlinker if side == BLINKER_LEFT else cs.leftBlinker) or
                independent)
    if self.request and not override:
      now = time.monotonic()
      sent = lane_command(side, self.started, now)
      if sent is None:
        # A late snapshot must never take over a press already given to the driver.
        if not self.side and not physical and not driver and not lever:
          return inputs
        override = True
      elif (physical or lever) and now - sent > .5:
        override = True
      else:
        self.side = side
    elif not override:
      # Remaining lamp flashes only. A new stalk edge always belongs to the driver.
      self.tail += DT_MDL
      self.dark = 0. if cs.leftBlinker or cs.rightBlinker else self.dark + DT_MDL
      override = physical or lever or self.dark >= .6 or self.tail >= 1.5
    if override:
      self.blocked = bool(self.request)
      # A stale report or a timeout cannot create a new rising edge on a steady lamp.
      new_press = self.side == side and driver == side and (physical == side or independent == side or lever == LEVER_LATCHED)
      self.side = BLINKER_NONE
      return driver, changed or new_press, active, physical, press, lever
    if driver == side:
      driver, changed, active = BLINKER_NONE, False, False
    return driver, changed, active, BLINKER_NONE, BLINKER_NONE, LEVER_RELEASED
