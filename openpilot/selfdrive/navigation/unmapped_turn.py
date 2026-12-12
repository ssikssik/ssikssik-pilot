"""Opt-in, short stock maneuver hints. Never turn a model plan into a map."""
import math
from collections import deque

import numpy as np


def _bounds(model):
  if len(model.roadEdges) != 2 or len(model.roadEdgeStds) != 2:
    return None
  if not all(0. < sigma <= 1. for sigma in model.roadEdgeStds):
    return None
  bounds = []
  for edge in model.roadEdges:
    x, y = np.asarray(edge.x), np.asarray(edge.y)
    if (len(x) != 33 or len(y) != 33 or not np.isfinite(x).all() or not np.isfinite(y).all() or
        x[0] > 1 or x[-1] < 12 or np.any(np.diff(x) <= 0)):
      return None
    bounds.append(np.interp([1., 4., 8., 12., 15.], x, y))
  return bounds


def edge_bend(model) -> int:
  return _bend(_bounds(model))


def _bend(bounds):
  if bounds is None:
    return 0
  left, right = (y[:4] for y in bounds)
  width = right - left
  if not (left[0] < -1. and right[0] > 1. and np.all((width >= 3.) & (width <= 9.)) and np.ptp(width) <= 2.):
    return 0
  # Subtract the near tangent to exclude a straight road seen at an angle.
  shifts = [y[3] - y[1] - (y[1] - y[0]) * 8 / 3 for y in bounds]
  for sign, side in ((1, 2), (-1, 1)):
    if all(sign * delta > 1.25 for delta in shifts) and all(sign * (y[3] - y[2]) > .75 for y in bounds):
      return side
  return 0


class RightEntrance:
  """A local widening on the right while the original street continues ahead."""
  def __init__(self):
    self.samples = deque(maxlen=20)
    self.reference = None
    self.frames = 0

  def observe(self, bounds, distance, continuous):
    if not continuous or bounds is None:
      self.frames = 0
      self.reference = None
      self.samples.clear()
    if bounds is None:
      return
    left, right = bounds
    widths = right - left
    near = (widths[0] + widths[1]) * .5
    curb = (right[0] + right[1]) * .5
    if not (left[0] < -1 and right[0] > 1 and np.all((widths >= 3.) & (widths <= 8.))):
      self.frames = 0
      self.reference = None
      self.samples.clear()
      return
    if distance > 25.:
      self.reference = None
      self.frames = 0
      self.samples.append((near, curb))
      return
    if self.reference is None and len(self.samples) == self.samples.maxlen:
      if np.all(np.ptp(self.samples, axis=0) <= .8):
        self.reference = np.median(self.samples, axis=0)
      self.samples.clear()
    if self.reference is None:
      return
    width, edge = self.reference
    # Reject lateral translation, a left-side opening and a lasting width change.
    growth, shift = near - width, curb - edge
    if (distance <= 12. and growth >= 1. and shift >= .65 and shift > growth * .5 and
        growth >= shift and near > widths[2] > widths[4] and near - widths[4] >= .6 and
        abs(widths[4] - width) <= 1. and curb - right[4] >= .1):
      self.frames += 1
    else:
      self.frames = 0


class UnmappedTurn:
  """A single bounded hint per approach, only on a matching blank mapsd frame."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.key = None
    self.last_distance = self.approach = None
    self.used = False
    self.last_time = self.until = 0.
    self.frames = 0
    self.capture = 0.
    self.side = 0
    self.entrance = RightEntrance()
    self.confirmed = False

  def observe(self, event):
    if self.key is None or self.approach is None:
      return
    m = event.modelV2
    capture = m.timestampEof * 1e-9
    bounds = _bounds(m) if event.valid and str(m.meta.laneChangeState) == 'off' else None
    if self.confirmed:
      complete = bounds is not None and all(e.x[-1] >= 15. for e in m.roadEdges)
      self.entrance.observe(bounds if complete else None, self.last_distance, .02 <= capture - self.capture <= .12)
    side = _bend(bounds) if self.last_distance <= 20. else 0
    if not side or side != self.side or not .02 <= capture - self.capture <= .12:
      self.frames = 0
    self.frames += int(bool(side))
    self.side, self.capture = side, capture

  def update(self, sm, now, route, map_ns, blank):
    # Validate both receipt and publisher time. In particular, don't reuse a
    # held Carrot turn after the raw stock message advances to arrival.
    for name, age in (('navInstructionCarrot', .5), ('carState', .2), ('carrotMan', .5), ('navRoute', 3.)):
      if not (sm.valid[name] and 0 <= now - sm.logMonoTime[name] * 1e-9 < age and 0 <= now - sm.recv_time[name] < age):
        self.reset()
        return False
    cs, cm = sm['carState'], sm['carrotMan']
    steps = sm['navInstructionCarrot'].allManeuvers
    side = cs.vehicleNaviTurnInfo
    distance = cs.vehicleNaviTurnDistance
    if (not route or len(sm['navRoute'].coordinates) or not cm.vehicleNaviAvailable or cm.externalRouteActive or
        not cs.vehicleNaviStockTbtMonoTime or not 0 <= now - cs.vehicleNaviStockTbtMonoTime * 1e-9 < .5 or
        cs.vehicleNaviControlledAccessRoad or not cs.canValid or str(cs.gearShifter) != 'drive' or cs.vehicleNaviTurnSource != 1 or
        cs.vehicleNaviCurveRouteState != 1 or cs.vehicleNaviTurnDistanceUnconfirmed or
        (side, cs.vehicleNaviTurnDisplayType) not in ((1, 0x46), (2, 0x43)) or
        not steps or steps[0].type != 'turn' or steps[0].modifier != ('right' if side == 2 else 'left') or
        not 0. < distance <= 60. or not 0. < steps[0].distance <= 60. or abs(steps[0].distance - distance) > 4.):
      self.reset()
      return False

    # A 10 m stock display step can re-anchor the countdown by half a step.
    if self.key != (route, side) or not 0. <= now - self.last_time < .2 or distance > self.last_distance + 5.:
      self.reset()
      self.key = (route, side)
    if self.last_distance is not None and distance > self.last_distance + 1.:
      self.frames = self.entrance.frames = 0
      self.until = 0.
    confirmed = side == 2 and cs.vehicleNaviRightBranchConfirmed
    if self.confirmed and not confirmed:
      self.entrance = RightEntrance()
    self.confirmed = confirmed
    self.last_time, self.last_distance = now, distance
    if distance > 25.:
      self.used = False
      self.approach = distance
    if self.approach is None or self.approach - distance < 3.:
      return False

    branch = sm['navMissingBranch']
    if not (blank and sm.valid['navMissingBranch'] and branch.routeId == route and branch.turnInfo == side and
            branch.mapMonoTime == map_ns and 0 <= now - map_ns * 1e-9 < .5 and
            2. <= distance <= 12. and 1. <= cs.vEgo <= 6. and not cs.steeringPressed and
            not cs.leftBlindspot and not cs.rightBlindspot and
            (cs.leftBlinker, cs.rightBlinker) == (side == 1, side == 2) and
            math.isfinite(cs.yawRate) and (cs.yawRate if side == 1 else -cs.yawRate) >= -.03 and
            ((self.frames >= 3 and self.side == side) or self.entrance.frames >= 5) and 0 <= now - self.capture < .15):
      self.until = 0.
      return False
    # Output influenced by a hint cannot extend it or qualify for another.
    if not self.used:
      self.used = True
      self.until = now + .4
    return now < self.until
