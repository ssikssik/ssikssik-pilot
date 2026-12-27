from ctypes import c_float
from dataclasses import dataclass
import math

# roadEdgeStds is Float32. A reported 0.90 must fail the strict upper bound.
CONFIRM_STD_LIMIT = c_float(.9).value


def right_ramp_opening(model, *, confirming=False):
  # Compare the edge to the lane boundary at the SAME horizons. A bend or a wide,
  # parallel shoulder alone is not a diverge. T_IDXS[7, 14, 16] = 0.48, 1.91, 2.50 s.
  if (len(model.roadEdges) < 2 or len(model.roadEdgeStds) < 2 or not 0 <= model.roadEdgeStds[1] < (CONFIRM_STD_LIMIT if confirming else 0.8) or
      len(model.laneLines) < 4 or len(model.laneLineProbs) < 4 or
      not 0.2 <= model.laneLineProbs[2] <= 1.0 or not 0 <= model.laneLineProbs[3] < 0.2):
    return False
  edge, line = model.roadEdges[1].y, model.laneLines[2].y
  if min(len(edge), len(line)) < 17:
    return False
  near, split, far = (edge[i] - line[i] for i in (7, 14, 16))
  return 1.6 < near < 2.5 and 2.5 < split < far and 2.75 <= far < 5.0 and far - near >= 0.8


def same_stock_fork(cs, nav, remaining):
  """Keep a preparation only while the same stock IC taper tracks distance travelled."""
  return (getattr(nav, 'vehicleNaviAtcActive', False) and not getattr(nav, 'externalRouteActive', False) and
          nav.atcType in ('fork right prepare', 'fork right') and cs.vehicleNaviTurnInfo == 4 and
          nav.xTurnInfo == 4 and cs.vehicleNaviTurnSource == 1 and cs.vehicleNaviTurnDisplayType == 0x42 and
          not cs.vehicleNaviTurnDistanceUnconfirmed and cs.vehicleNaviCurveRoadAllowed and
          not (cs.vehicleNaviControlledAccessRoad or cs.naviMotorway or cs.vehicleNaviMainline or cs.naviTunnel or cs.naviRoundabout) and
          cs.vehicleNaviCurrentLane == cs.vehicleNaviLaneCount == 0 and cs.vehicleNaviJunctionType == 1 and cs.vehicleNaviJunctionSide == 2 and
          nav.xDistToTurn > 0 and cs.vehicleNaviJunctionDistance > 0 and abs(nav.xDistToTurn - cs.vehicleNaviJunctionDistance) <= 15 and
          abs(remaining - cs.vehicleNaviJunctionDistance) <= 15)


@dataclass
class PreparedRamp:
  """One automatic right preparation. A lane crossing alone never qualifies a second change."""
  distance: float
  completed: bool = False
  first: int = 0
  stamp: int = 0
  samples: int = 0
  width: tuple[float, float] | None = None

  def follows(self, cs, nav, remaining):
    if not same_stock_fork(cs, nav, remaining) or cs.vehicleNaviJunctionDistance > self.distance:
      return False
    self.distance = cs.vehicleNaviJunctionDistance
    return not self.completed or cs.vehicleNaviIsolatedRightFork

  def observe(self, model, side, clear, stamp, since_solid):
    # Count distinct, consecutive white observations. Never promote a repeated CAN
    # sample or let an intervening veto contribute to either width measurement.
    # A camera packet may span two model frames. Before the width checks
    # it can preserve strict geometry, but never count twice or admit a move.
    if clear and self.samples and stamp == self.stamp and self.width is None and right_ramp_opening(model):
      return False
    if not clear or not 0 < stamp - self.stamp <= 100_000_000:
      self.samples, self.width = 0, None
    fresh = stamp > self.stamp
    self.stamp = stamp
    if not clear or not fresh:
      return False

    near, far = side.dist_to_edge, side.dist_to_edge_far
    wide = math.isfinite(near) and math.isfinite(far) and near > 2.5 and far > 2.5
    pair = self.width is not None and wide and side.edge_count.true_count >= 2
    # Only the second width probe can confirm an already established opening
    # with a slightly noisier edge. Recheck the entire shape, both widths and
    # the current line. This frame never extends the qualifying sample run.
    confirm = (self.samples >= 5 and self.width is not None and side.edge_count.true_count == 2 and
               near >= self.width[0] and far >= self.width[1])
    strict = right_ramp_opening(model)
    if strict:
      if not self.samples:
        self.first = stamp
      self.samples += 1
      self.width = (near, far) if wide else None
    else:
      self.samples, self.width = 0, None
      if not confirm or not right_ramp_opening(model, confirming=True):
        return False
    return pair and since_solid >= .35 and stamp - self.first >= 200_000_000 and (confirm or self.samples >= 5)
