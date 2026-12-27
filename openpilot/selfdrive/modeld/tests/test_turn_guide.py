from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import HybridLaneEstimator
from openpilot.selfdrive.modeld.turn_guide import CONNECTED, GREEN, PINK, WAITING, Sample, TurnGuide, entrance, follow, paint_rows


def road(*, lane=2, count=4, prob=.8, bend=0., path=.036, desire='none'):
  m = log.ModelDataV2.new_message()
  m.meta.lanePosition = {'currentLane': lane, 'laneCount': count, 'confidencePercent': 65}
  m.meta.desire = desire
  m.laneLineProbs = [0., prob, prob, 0.]
  xs = list(range(33))
  m.laneLines = [{'x': xs, 'y': [offset - bend*x*x for x in xs]} for offset in (-5.1, -1.7, 1.7, 5.1)]
  m.position = {'x': xs, 'y': [-path*x*x for x in xs]}
  return m


def image(bend=0., chroma=(109, 110), offset=0., width=.38, other=None):
  # Paint in camera space, independently of the observer grid. Nonzero UV
  # padding and a row stride larger than the camera width catch layout errors.
  w, h, stride, focal = 1344, 760, 1408, 425.25
  uv = stride * (h+8)
  pixels = np.full(uv + stride*h//2, 128, dtype=np.uint8)
  pixels[:uv] = 55
  chroma_plane = pixels[uv:].reshape(h//2, stride//2, 2)
  v, u = np.ogrid[0:h:2, 0:stride:2]
  x = focal * 1.24 / np.maximum(1, v+1 - h/2)
  y = (u+1 - w/2) * x / focal
  chroma_plane[abs(y + bend*x*x - offset) < width/2] = chroma
  if other is not None:
    chroma_plane[abs(y + bend*x*x - other) < width/2] = chroma
  warp = np.array([[focal/455, 0, w/2-256*focal/455], [0, focal/455, h/2-151.8*focal/455], [0, 0, 1.]])
  return NS(width=w, height=h, stride=stride, uv_offset=uv, data=pixels), warp


def rows(**kw):
  return paint_rows(*image(**kw), 1.24)


@pytest.mark.parametrize('chroma,color', [((109, 110), GREEN), ((141, 158), PINK)])
def test_nv12_projected_stripes(chroma, color):
  mark = entrance(road(), rows(offset=.2, chroma=chroma))
  assert mark[0] == color and mark[1] == pytest.approx(.2, abs=.04)
  points = follow(rows(offset=.2, bend=.015, chroma=chroma), mark)
  assert points == pytest.approx([-.015*x*x for x in range(3, 11)], abs=.06)
  assert follow(rows(offset=.2, bend=.015, chroma=chroma, other=.78), mark) is None


@pytest.mark.parametrize('kw', [{'chroma': (128, 128)}, {'chroma': (90, 190)}, {'width': 4.},
                                {'offset': 3.4}, {'offset': .4, 'other': -.4}, {'width': .04}])
def test_reject_neutral_red_non_stripe_wrong_lane_and_fork(kw):
  assert entrance(road(), rows(**kw)) is None


@pytest.mark.parametrize('field,value', [('height', 761), ('width', 2464), ('stride', 124), ('uv_offset', 0),
                                          ('data', b'bad'), ('data', None)])
def test_no_read_outside_layout(field, value):
  buf, mat = image()
  setattr(buf, field, value)
  assert paint_rows(buf, mat, 1.24) is None


def test_no_bad_projection():
  buf, mat = image()
  assert paint_rows(buf, mat, float('nan')) is None
  assert paint_rows(buf, mat*0, 1.24) is None
  assert paint_rows(buf, mat[0], 1.24) is None


class Sequence:
  def __init__(self, mode=2, min_steer_speed=0.):
    self.tracker = TurnGuide(min_steer_speed)
    self.tracker.select(mode)
    self.frame = 0
    self.straight = rows()
    self.bend = rows(bend=.015)

  def step(self, model=None, speed=5., yaw=-.2, left=True, active=True, blocked=False, override=False,
           steer=55., scan=None, dt=0., skip=0):
    self.frame += 1 + skip
    s = Sample(self.frame, 1. + .05*self.frame + dt, speed, yaw, left, active, blocked, override, steer, speed == 0)
    if model is None:
      model = road(prob=.03, desire='turnLeft')
    self.tracker.update(model, s, lambda: self.bend if scan is None else scan)
    return model.turnGuide

  def stop(self, lane=2, count=4, wait=40, left=True):
    for _ in range(10):
      self.step(road(lane=lane, count=count), yaw=0., left=left, scan=self.straight)
    for _ in range(wait):
      result = self.step(road(lane=3, count=5), speed=0., yaw=0., left=left, active=False, scan=self.straight)
    return result

  def turn(self):
    for _ in range(10):
      result = self.step()
    return result


@pytest.mark.parametrize('mode', [1, 2])
def test_wait_and_follow_after_stopped_lane_changes(mode):
  seq = Sequence(mode)
  out = seq.stop(wait=1830)
  assert (out.phase, out.entryLane, out.entryCount, out.color) == (WAITING, 2, 4, GREEN)
  for _ in range(3):
    assert seq.step().curvature == 0
  out = seq.turn()
  assert out.mode == mode and out.entryLane == 2 and out.matches == 13
  assert out.centerY == pytest.approx(-.96, abs=.05)
  assert out.curvature == pytest.approx(-.02933, abs=.002)
  assert out.pathError == pytest.approx(1.344, abs=.05)


@pytest.mark.parametrize('kwargs', [{'lane': 1}, {'count': 1}, {'left': False}, {'wait': 12}])
def test_wrong_approach_never_arms(kwargs):
  seq = Sequence()
  seq.stop(**kwargs)
  assert seq.turn().curvature == 0.


def test_idle_diagnostics_and_failed_scan_do_not_grant_support():
  seq = Sequence()
  for i in range(10):
    out = seq.step(road(), yaw=0., scan=seq.straight)
    assert (out.diagnostic, out.phase, out.curvature) == (3 if i < 5 else 2, 0, 0.)
  # Three good samples, then an unreadable image. Require four fresh votes.
  for i in range(11, 42):
    model = road()
    seq.frame = i
    sample = Sample(i, 1. + .05*i, 0., 0., True, False, False, False, 0., True)
    seq.tracker.update(model, sample, lambda i=i: None if i == 24 else seq.straight)
    out = model.turnGuide
    assert out.phase == WAITING and out.curvature == 0.
    assert out.diagnostic == (4 if i == 41 else 5)
    assert out.color == (GREEN if i == 41 else 0)
  assert seq.step(override=True).diagnostic == 1


def test_no_stop_no_permission():
  seq = Sequence()
  assert seq.turn().curvature == 0.
  seq.stop()
  assert seq.turn().curvature < 0
  seq.tracker.select(1)
  assert seq.turn().curvature == 0.
  seq.tracker.select(0)
  seq.stop()
  assert seq.turn().mode == 0


def test_small_stopped_camera_gap_preserves_only_lane():
  seq = Sequence()
  assert seq.stop().color == GREEN
  out = seq.step(road(), speed=0., yaw=0., skip=2, scan=seq.straight)
  assert out.phase == WAITING and out.entryLane == 2 and out.color == 0
  for _ in range(20):
    out = seq.step(road(), speed=0., yaw=0., scan=seq.straight)
  assert out.color == GREEN
  assert seq.step(road(), speed=0., yaw=0., skip=8).phase == 0
  assert seq.turn().curvature == 0.


def test_crawl_is_not_a_stop_and_last_approach_samples_count():
  seq = Sequence()
  for _ in range(10):
    seq.step(road(lane=3, count=4), speed=.4)
  for _ in range(5):
    seq.step(road(lane=2, count=3), speed=.25)
  for _ in range(6):
    assert seq.step(road(lane=2, count=3), speed=.16).phase == 0
  out = seq.step(road(lane=3, count=4), speed=0., yaw=0., scan=seq.straight)
  assert out.phase == WAITING and (out.entryLane, out.entryCount) == (2, 3)


def test_sensor_estimate_can_arm_without_oem_lane_data():
  seq = Sequence()
  est = HybridLaneEstimator()
  for _ in range(20):
    p = est.update(left_road_edge_m=5.1, right_road_edge_m=5.1, lane_width_m=3.4,
                   left_lane_available=True, right_lane_available=True, v_ego=4.)
    assert p.source == 'sensor'
    m = road(lane=p.current_lane, count=p.total_lanes)
    m.meta.lanePosition.confidencePercent = round(p.confidence*100)
    m.meta.lanePosition.sensorEstimate = True
    seq.step(m, speed=4., yaw=0.)
  for _ in range(40):
    out = seq.step(road(), speed=0., yaw=0., scan=seq.straight)
  assert (out.entryLane, out.entryCount) == (2, 3)
  assert seq.turn().curvature < 0


def test_min_steer_speed_keeps_observation_only_until_lateral_begins():
  seq = Sequence(min_steer_speed=3.1)
  seq.stop()
  for v in np.linspace(.6, 3.2, 30):
    out = seq.step(road(), speed=v, active=False, yaw=0., steer=0., scan=seq.straight)
    assert out.entryLane == 2 and out.matches and out.support == 0 and out.curvature == 0.
  for k in range(1, 5):
    out = seq.step(speed=3.5, scan=rows(bend=.015*k/4))
    assert out.entryLane == 2 and out.curvature == 0.
  assert seq.turn().curvature < 0
  assert seq.step(speed=2.9, active=False).curvature == 0.
  assert seq.turn().curvature == 0.


@pytest.mark.parametrize('v,yaw', [(3.5, 0.), (2.9, -.25), (2.9, 0.)])
def test_late_activation_or_turn_before_min_speed_disarms(v, yaw):
  seq = Sequence(min_steer_speed=3.1)
  seq.stop()
  for _ in range(102):
    out = seq.step(road(), speed=v, active=False, yaw=yaw, steer=0., scan=seq.straight)
    assert out.curvature == 0.
  assert seq.turn().curvature == 0.


def test_speed_limit_above_guide_range_never_allows_assistance():
  seq = Sequence(min_steer_speed=13.4)
  seq.stop()
  assert seq.turn().curvature == 0.


@pytest.mark.parametrize('change', [{'override': True}, {'skip': 1}, {'dt': -.05}, {'dt': .4},
                                   {'active': False}, {'speed': 12.}, {'steer': float('nan')}, {'yaw': float('nan')},
                                   {'left': False}, {'model': road(desire='turnRight')}])
def test_cancel_cannot_rearm_while_moving(change):
  seq = Sequence()
  seq.stop()
  assert seq.turn().curvature < 0
  assert seq.step(**change).curvature == 0.
  assert seq.turn().curvature == 0.


@pytest.mark.parametrize('change', [{'blocked': True}, {'steer': 3}, {'speed': 2.4}, {'model': road(desire='none')},
                                   {'model': road(prob=.9, desire='turnLeft')}, {'model': road(prob=.1, desire='turnLeft', path=.015)},
                                   {'model': road(prob=.1, desire='turnLeft', path=float('nan'))}])
def test_no_reduction_when_evidence_is_weak(change):
  seq = Sequence()
  seq.stop()
  assert seq.turn().curvature < 0
  assert seq.step(**change).curvature == 0.


def test_lost_stripe_and_replaced_color_fail_immediately():
  seq = Sequence()
  seq.stop()
  assert seq.turn().curvature < 0
  for scan in (rows(chroma=(143, 158), bend=.015), rows(chroma=(128, 128)), rows(bend=.015, other=.50)):
    assert seq.step(scan=scan).matches == 0
    for _ in range(3):
      assert seq.step().curvature == 0
    assert seq.step().curvature < 0


def test_no_jump_across_gap_or_late_reacquisition():
  seq = Sequence()
  seq.stop()
  assert seq.turn().curvature < 0
  assert seq.step(scan=rows(chroma=(128, 128))).matches == 0
  shifted = rows(bend=.015, offset=.5)
  for _ in range(11):
    assert seq.step(scan=shifted).matches == 0
  assert seq.turn().phase == 0


def test_straight_or_blocked_matches_never_prime_the_ramp():
  seq = Sequence()
  seq.stop()
  assert seq.turn().curvature < 0
  for _ in range(10):
    out = seq.step(blocked=True)
    assert out.matches >= 10 and out.support == 0 and out.curvature == 0
  for i in range(1, 5):
    out = seq.step()
    assert out.support == i and (out.curvature < 0) == (i == 4)


def test_only_first_forward_intersection_is_used():
  seq = Sequence()
  seq.stop()
  seq.turn()
  m = road(prob=.03, desire='turnLeft')
  for i in range(13, 33):
    m.position.x[i] = 25 - i
  assert seq.step(m).curvature < 0
  m = road(prob=.03, desire='turnLeft')
  m.position.x[3] = 2
  assert seq.step(m).support == 0


def test_exit_pair_follows_paint_not_original_number():
  seq = Sequence()
  seq.stop()
  for _ in range(64):
    seq.step()
  for _ in range(4):
    m = road(lane=1, count=2, bend=.015, desire='turnLeft')
    out = seq.step(m)
    assert out.curvature == 0
  assert out.exitPair == 2 and out.phase == CONNECTED and out.entryLane == 2
  assert seq.turn().curvature == 0


@pytest.mark.parametrize('case', ['stale', 'missing_sof', 'skew', 'bad_height', 'can_timeout', 'stale_control'])
def test_real_wire_and_observation_freshness(case):
  g = TurnGuide()
  g.select(2)
  buf, warp = image()
  cs = car.CarState.new_message(canValid=True, gearShifter='drive', leftBlinker=True, vEgo=4.)
  class Messages(dict):
    pass
  sm = Messages(carState=cs, carControl=car.CarControl.new_message(latActive=True),
                liveCalibration=log.LiveCalibrationData.new_message(height=[1.24]))
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  for i in range(60):
    stamp = 2_000_000_000 + 50_000_000*i
    sm.logMonoTime = dict.fromkeys(sm, stamp)
    if i == 10:
      cs.vEgo = 0.
      cs.standstill = True
    frame = NS(frame_id=i, timestamp_eof=stamp, timestamp_sof=stamp-25_000_000)
    m = road()
    g.observe(m, sm, frame, frame, buf, warp, 0., True, stamp+50_000_000)
  with log.ModelDataV2.from_bytes(m.to_bytes()) as wire:
    assert wire.turnGuide.entryLane == 2 and wire.turnGuide.color == GREEN
  stamp += 50_000_000
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  extra = NS(frame_id=60, timestamp_eof=stamp, timestamp_sof=stamp-25_000_000)
  frame = NS(**vars(extra))
  if case == 'missing_sof':
    frame.timestamp_sof = extra.timestamp_sof = 0
  if case == 'skew':
    extra.timestamp_sof -= 15_000_000
  if case == 'bad_height':
    sm['liveCalibration'].height = [float('nan')]
  if case == 'can_timeout':
    cs.canTimeout = True
  if case == 'stale_control':
    sm.logMonoTime['carControl'] -= 125_000_000
  g.observe(road(), sm, frame, extra, buf, warp, 0., True, stamp+(151_000_000 if case == 'stale' else 50_000_000))
  assert g.entry is None
