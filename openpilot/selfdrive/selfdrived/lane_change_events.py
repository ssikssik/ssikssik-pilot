"""Choose lane-change wait alerts without changing control or blinker requests."""

from openpilot.cereal import log

EventName = log.OnroadEvent.EventName
LaneChangeDirection = log.LaneChangeDirection


def outermost_navi_lane_wait(CS, direction):
  """Suppress idle ATC wait alerts when stock navi confirms ego is already in
  the outermost lane and the driver did not request a blinker. Keep blind-spot
  warnings and manual blinker alerts untouched."""
  if not getattr(CS, 'vehicleNaviAvailable', False):
    return False
  lane = int(getattr(CS, 'vehicleNaviCurrentLane', 0) or 0)
  count = int(getattr(CS, 'vehicleNaviLaneCount', 0) or 0)
  if not (1 <= lane <= count < 15):
    return False
  if direction == LaneChangeDirection.left:
    return lane == 1 and not CS.leftBlinker
  if direction == LaneChangeDirection.right:
    return lane == count and not CS.rightBlinker
  return False


def pre_lane_change_event(CS, meta) -> int | None:
  direction = meta.laneChangeAlertDirection
  if direction == LaneChangeDirection.none:
    # Older producers only supply the control direction, which can still be unknown.
    direction = meta.laneChangeDirection

  if direction == LaneChangeDirection.left:
    blindspot, event = CS.leftBlindspot, EventName.preLaneChangeLeft
  elif direction == LaneChangeDirection.right:
    blindspot, event = CS.rightBlindspot, EventName.preLaneChangeRight
  else:
    return None

  if blindspot:
    return EventName.laneChangeBlocked
  return None if outermost_navi_lane_wait(CS, direction) else event
