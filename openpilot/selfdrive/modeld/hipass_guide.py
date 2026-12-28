"""Track one blue stripe already inside the ego lane. Never select a toll lane."""
import math

from openpilot.cereal import car, log
from openpilot.selfdrive.modeld.turn_guide import _center, _y, paint_rows


def stripe(rows):
  # Reject a second marking anywhere in the ego corridor. No gap filling,
  # guessing the nearest stripe, or following paint into another lane.
  if rows is None or len(rows) != 8:
    return None
  points = []
  for row in rows:
    hits = [y for _, y in row if abs(y) <= 1.9]
    if len(hits) != 1 or not abs(hits[0]) <= .48 or (points and abs(hits[0] - points[-1]) > .12):
      return None
    points.append(hits[0])
  return points if abs(points[-1] - points[0]) <= .35 else None


class HiPassGuide:
  def __init__(self, min_steer_speed):
    self.min_speed = min_steer_speed
    self.mode = 0
    self.reset()

  def reset(self):
    self.last = None
    self.matches = self.anchors = self.support = 0
    self.error = 0.
    self.anchor_ns = self.progress_ns = 0

  def select(self, mode):
    if mode != self.mode:
      self.reset()
      self.mode = mode if mode in (1, 2) else 0

  def update(self, model, frame, stamp, distance, eligible, scan):
    if not self.mode or not 1 <= distance <= 300:
      self.reset()
      return
    out = model.init('hiPassGuide')
    out.mode, out.distance, out.diagnostic = self.mode, distance, 1
    if not stamp or model.meta.desire != log.Desire.none or model.meta.laneChangeState != log.LaneChangeState.off:
      self.reset()
      return
    points = stripe(scan())
    if points is None:
      out.diagnostic = 2
      self.reset()
      return
    if self.last is not None:
      prev_frame, prev_stamp, prev_dist, prev_points = self.last
      if (frame != prev_frame + 1 or not 25_000_000 <= stamp - prev_stamp <= 85_000_000
          or not 0 <= prev_dist - distance <= 8 or any(abs(a-b) > .15 for a, b in zip(points, prev_points, strict=True))):
        self.reset()
      elif distance < prev_dist:
        self.progress_ns = stamp
    self.last = frame, stamp, distance, points
    self.matches = min(255, self.matches + 1)
    out.matches, out.centerY, out.diagnostic = self.matches, points[5], 3
    probs = model.laneLineProbs
    if len(probs) != 4 or not all(0. <= probs[i] <= 1. for i in (1, 2)):
      self.reset()
      return
    # Establish identity on five independent frames while both white lane
    # boundaries are still reliable. A weak pair cannot bootstrap a track.
    if min(probs[1], probs[2]) >= .65:
      if not all(abs(_center(model, 1, k+3) - points[k]) <= .25 for k in (1, 5, 7)):
        self.reset()
        return
      self.anchors = min(5, self.anchors + 1)
      if self.anchors == 5:
        self.anchor_ns = stamp
    else:
      self.anchors = 0
    if self.anchor_ns and stamp - self.anchor_ns > 650_000_000:
      self.anchor_ns = 0
    out.anchored = bool(self.anchor_ns)
    if out.anchored:
      out.diagnostic = 4
    near, error, far = (_y(model.position, k+3) - points[k] for k in (3, 5, 7))
    previous, self.support = self.support, 0
    if not all(map(math.isfinite, (near, error, far))):
      self.reset()
      return
    out.pathError = error
    if (not eligible or not out.anchored or not self.progress_ns or stamp - self.progress_ns > 350_000_000
        or not 20 <= distance <= 180 or max(probs[1], probs[2]) >= .45
        or not .10 <= abs(error) <= .35 or near * error <= 0 or far * error <= 0
        or not .025 <= abs(near) <= abs(error) <= abs(far) <= .50):
      return
    self.support = previous + 1 if previous and abs(self.error - error) <= .08 else 1
    self.error = error
    out.support = self.support
    if self.support >= 4:
      out.diagnostic = 5

  def observe(self, model, sm, main, extra, buf, warp, ready, now):
    nav = sm['carrotMan']
    if not self.mode or nav.xTurnInfo != 6 or not 1 <= nav.xDistToTurn <= 300:
      if self.last is not None:
        self.reset()
      return
    cs, cal = sm['carState'], sm['liveCalibration']
    if (not ready or len(cal.height) != 1 or not 1. <= cal.height[0] <= 1.9
        or not all(sm.valid[k] and sm.alive[k] and 0 < sm.logMonoTime[k] <= now < sm.logMonoTime[k] + age for k, age in
                   (('carState', 150_000_000), ('carControl', 150_000_000), ('carrotMan', 350_000_000), ('liveCalibration', 2_000_000_000)))
        or not all(0 < f.timestamp_sof <= f.timestamp_eof <= now < f.timestamp_eof + 150_000_000 for f in (main, extra))
        or abs(main.timestamp_sof - extra.timestamp_sof) > 10_000_000
        or not cs.canValid or cs.canTimeout or cs.gearShifter != car.CarState.GearShifter.drive or cs.naviRoundabout
        or cs.standstill or not 0. < cs.vEgo <= 120/3.6 or cs.leftBlinker or cs.rightBlinker or cs.steeringPressed
        or cs.gasPressed or cs.brakePressed or cs.leftBlindspot or cs.rightBlindspot):
      self.reset()
      out = model.init('hiPassGuide')
      out.mode, out.distance, out.diagnostic = self.mode, nav.xDistToTurn, 1
      return
    eligible = sm['carControl'].latActive and 15/3.6 <= cs.vEgo <= 70/3.6 and cs.vEgo > self.min_speed
    self.update(model, main.frame_id, main.timestamp_eof, nav.xDistToTurn, eligible,
                lambda: paint_rows(buf, warp, cal.height[0], blue=True))
