from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.modeld.hipass_guide import HiPassGuide, stripe
from openpilot.selfdrive.modeld.tests.test_turn_guide import image, road
from openpilot.selfdrive.modeld.turn_guide import paint_rows

BLUE = (143, 110)
NOW = 10_000_000_000


def scan(**kw):
  return paint_rows(*image(**{'chroma': BLUE, **kw}), 1.24, blue=True)


@pytest.mark.parametrize('kw', [{'chroma': (128, 128)}, {'chroma': (105, 109)}, {'chroma': (141, 158)}, {'width': 2.},
                                {'offset': 1.7}, {'offset': -.2, 'other': .85}, {'width': .12}, {'bend': .018}])
def test_ignore_other_paint_reflections_boundaries_and_forks(kw):
  assert stripe(scan(**kw)) is None
  assert stripe(scan(offset=.1)) == pytest.approx([.1]*8, abs=.04)


def drive(n=11, mode=2, weak_from=5, progress=True):
  h = HiPassGuide(0.)
  h.select(mode)
  rows = scan()
  for i in range(n):
    m = road(prob=.2 if i >= weak_from else .9, path=.003)
    h.update(m, i, NOW+i*50_000_000, 120-i if progress else 120, True, lambda: rows)
  return h, m


@pytest.mark.parametrize('mode', [1, 2])
def test_anchored_tracking_and_reset(mode):
  h, m = drive(mode=mode)
  g = m.hiPassGuide
  assert g.mode == mode and g.anchored and g.diagnostic == 5 and g.support == 6 and g.matches == 11
  assert g.pathError == pytest.approx(-.192, abs=.04)
  assert m.action.desiredCurvature == 0
  h.select(3-mode)
  assert not h.matches and not h.anchor_ns


@pytest.mark.parametrize('case', ['weak', 'expired', 'frozen', 'off', 'bad_mode', 'not_enough'])
def test_no_unverified_lock(case):
  opts = {'weak': {'weak_from': 0}, 'expired': {'n': 23}, 'frozen': {'progress': False},
          'off': {'mode': 0}, 'bad_mode': {'mode': 3}, 'not_enough': {'n': 8}}
  _, m = drive(**opts[case])
  assert m.hiPassGuide.diagnostic != 5


@pytest.mark.parametrize('case', ['jump', 'repeat', 'frame_gap', 'fork', 'missing', 'route', 'override', 'clock', 'changed_lane',
                                  'turn', 'reverse_path', 'invalid_path', 'strong', 'bad_probability'])
def test_no_reuse(case):
  h, _ = drive()
  m = road(prob=.2, path=.003)
  f, t, d = 11, NOW+550_000_000, 109
  rows = scan()
  if case == 'jump':
    rows = scan(offset=.3)
  if case == 'repeat':
    f = 10
  if case == 'frame_gap':
    f = 12
  if case == 'clock':
    t -= 100_000_000
  if case == 'fork':
    rows[3].append((1, .7))
  if case == 'missing':
    rows[6] = []
  if case == 'route':
    d = 250
  if case == 'changed_lane':
    m.meta.laneChangeState = 'preLaneChange'
  if case == 'turn':
    m.meta.desire = 'turnLeft'
  if case == 'reverse_path':
    m = road(prob=.2, path=-.003)
  if case == 'invalid_path':
    m.position.x[4] = float('nan')
  if case == 'strong':
    m.laneLineProbs[1] = .8
  if case == 'bad_probability':
    m.laneLineProbs[1] = float('nan')
  h.update(m, f, t, d, case != 'override', lambda: rows)
  assert m.hiPassGuide.support <= 1 and m.hiPassGuide.diagnostic != 5


@pytest.mark.parametrize('case', ['valid', 'no_nav', 'expired_nav', 'expired_car', 'bad_can', 'late', 'skew', 'brake',
                                  'driver', 'blink', 'blind', 'inactive', 'slow', 'fast', 'min_speed', 'uncalibrated'])
def test_camera_to_message(case):
  class SM(dict):
    pass
  cs = car.CarState.new_message(gearShifter='drive', canValid=case != 'bad_can',
                                 vEgo=3. if case == 'slow' else 25. if case == 'fast' else 12.,
                                 steeringPressed=case == 'driver', brakePressed=case == 'brake',
                                 leftBlinker=case == 'blink', rightBlindspot=case == 'blind')
  sm = SM(carState=cs, carControl=NS(latActive=case != 'inactive'), liveCalibration=NS(height=[1.24]),
          carrotMan=NS(xTurnInfo=4 if case == 'no_nav' else 6))
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  h = HiPassGuide(15. if case == 'min_speed' else 0.)
  h.select(2)
  buf, warp = image(chroma=BLUE)
  for i in range(11):
    t = NOW+i*50_000_000
    sm['carrotMan'].xDistToTurn = 110-i
    sm.logMonoTime = dict.fromkeys(sm, t)
    if case == 'expired_nav':
      sm.logMonoTime['carrotMan'] -= 500_000_000
    if case == 'expired_car':
      sm.logMonoTime['carState'] -= 250_000_000
    main = NS(frame_id=i, timestamp_sof=t-15_000_000, timestamp_eof=t)
    extra = NS(timestamp_sof=t-(30_000_000 if case == 'skew' else 15_000_000), timestamp_eof=t)
    m = road(prob=.9 if i < 5 else .2, path=.003)
    h.observe(m, sm, main, extra, buf, warp, case != 'uncalibrated', t+(200_000_000 if case == 'late' else 50_000_000))
  if case == 'no_nav':
    assert not m._has('hiPassGuide')
  assert (m.hiPassGuide.diagnostic == 5) == (case == 'valid')
