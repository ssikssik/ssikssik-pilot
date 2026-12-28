from copy import deepcopy
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.ssikssik.signal_paint import paint_rows
from openpilot.selfdrive.ssikssik.signal_paint_stop import PaintStop, paint_distance
from openpilot.selfdrive.ssikssik.signal_stop_prepare import SignalStopPrepare
from openpilot.selfdrive.ssikssik.signal_stop_prepare_runtime import publish_prepare_observation
from openpilot.selfdrive.ssikssik.tests.test_signal_stop_prepare import observation, planner_class, inputs, REPO

CAMERA = (0., 0., 0., 1.2)


def road(distance, *, bar=True, zebra=True):
  # Project a 50 cm transverse stripe and a crossing 2.5 m behind it.
  img = np.full((760, 1344, 3), 52, np.uint8)
  scale = 1141.5
  def row(x):
    return round(380+1.2*scale/x)
  if bar:
    img[row(distance+.5):row(distance), 390:954] = 191
  if zebra:
    for y in range(-6, 6):
      left = round(672+(y-.25)*scale/(distance+3.5))
      right = round(672+(y+.25)*scale/(distance+3.5))
      img[row(distance+5.5):row(distance+2.5), max(left, 0):max(0, right)] = 181
  return img


def frame(t, d, pixels=False):
  o = observation(t)
  l = o['tracks'][0]
  l['box'] = [592, 240, 632, 260]
  o['tracks'].append(dict(l, id=2, box=[712, 240, 752, 260]))
  if d is not None:
    rows = paint_rows(road(d)) if pixels else [380+1369.8/d-.5, 380+1369.8/(d+.65)+.5, 240, 380+1369.8/(d+3.), 1141.5/(d+3.)]
    if rows:
      o['paint'] = rows
  return o


def tick(stop, t, o, speed=5., **changes):
  kwargs = {'enabled': True, 'entry': True, 'straight': True, 'calibration': CAMERA}
  kwargs.update(changes)
  stop.update(o, t, speed, **kwargs)
  return stop.target


@pytest.mark.parametrize('d', [10., 12., 14., 16., 18., 19., 20.5, 21.5])
def test_projected_bar_and_zebra_return_near_edge(d):
  assert paint_distance(paint_rows(road(d)), CAMERA) == pytest.approx(d, abs=.35)


@pytest.mark.parametrize('d', [20., 22., 24.])
def test_one_pixel_line_does_not_authorize_braking(d):
  assert paint_rows(road(d)) is None


@pytest.mark.parametrize('bad', ['bar', 'zebra', 'colour', 'broad', 'narrow', 'size', 'glare', 'duplicate'])
def test_single_marking_or_ambiguous_scene_cannot_locate_line(bad):
  img = road(16., bar=bad != 'bar', zebra=bad != 'zebra')
  if bad == 'colour':
    img[:, :, 1] = 0
  if bad == 'broad':
    img[460:496] = 198
  if bad == 'narrow':
    img[:, :635] = 52
  if bad == 'size':
    img = img[::2]
  if bad == 'glare':
    img[:, :] = 240
  if bad == 'duplicate':
    img[474:479] = 185
  assert paint_rows(img) is None


def test_observer_transport_and_planner_with_no_model_stop(tmp_path):
  cls, _ = planner_class((REPO/'openpilot/selfdrive/ssikssik/ssikssik_functions.py').read_text(encoding='utf-8'))
  planner = cls(stop_prepare=SignalStopPrepare())
  sm = inputs(speed=5., distance=160.)
  sm['modelV2'].velocity.x = [5.]*33
  (tmp_path/'stop_prepare_enabled').write_text('1')
  path = tmp_path/'prepare'
  for i in range(12):
    t = i*.05
    record = frame(t, 20.-5.*t, True)
    publish_prepare_observation(dict(record, timestamp_eof=round(t*1e9)), tmp_path, path)
    planner.update(sm, 60., 'acc', prepare_observation=json.loads(path.read_text()), prepare_context={
      'now': t, 'drive': True, 'valid': True, 'enabled': True, 'actuate': True, 'turning': False, 'paint_camera': CAMERA, 'paint_enabled': True})
    assert planner.stop_dist == 1000.
  assert planner.paint_stop.target == pytest.approx(11.75, abs=.3)
  sm['carState'].gasPressed = True
  planner.update(sm, 60., 'acc')
  assert planner.paint_stop.target is None


def ready():
  stop = PaintStop()
  for i in range(9):
    t = i*.05
    tick(stop, t, frame(t, 20.-5*t))
  assert stop.target == pytest.approx(12.5)
  return stop


@pytest.mark.parametrize('fault', ['lamp', 'line', 'mixed', 'raw', 'yellow', 'template', 'dim', 'blink', 'same',
                                   'session', 'age', 'jump', 'fast', 'invalid', 'replay', 'override', 'future',
                                   'wrong_camera', 'turn', 'disabled', 'height', 'far', 'clock', 'drop', 'warp'])
def test_stale_ambiguous_or_unsafe_constraints_cannot_brake(fault):
  stop = ready()
  o = deepcopy(frame(.45, 17.75))
  a, b = o['tracks']
  args = {}
  if fault == 'lamp':
    o['tracks'].pop()
  if fault == 'line':
    o['paint'] = None
  if fault == 'mixed':
    b['state'] = 'green'
  if fault == 'raw':
    b['evidence']['raw'] = 'green'
  if fault == 'yellow':
    b['evidence']['raw'] = 'yellow'
  if fault == 'template':
    b['evidence']['source'] = 'causal_template'
  if fault == 'dim':
    b['evidence']['red_score'] = .3
  if fault == 'blink':
    b['age'] = .1
  if fault == 'same':
    b['id'] = a['id']
  if fault == 'session':
    o['session'] = 'new'
  if fault == 'age':
    o['timestamp'] -= .3
  if fault == 'jump':
    o['paint'] = frame(.45, 12.)['paint']
  if fault == 'fast':
    args['speed'] = 10.1
  if fault == 'invalid':
    args['speed'] = float('nan')
  if fault == 'replay':
    o['frame_id'] = 400
  if fault == 'override':
    args['override'] = True
  if fault == 'future':
    o['timestamp'] = .46
  if fault == 'wrong_camera':
    o['size'] = [1928, 1208]
  if fault == 'turn':
    args['straight'] = False
  if fault == 'disabled':
    args['enabled'] = False
  if fault == 'height':
    args['calibration'] = (0., 0., 0., float('nan'))
  if fault == 'far':
    o['paint'][0] = 400.
  if fault == 'clock':
    args['t'] = .35
  if fault == 'drop':
    o = None
  if fault == 'warp':
    o['paint'][4] *= 2
  assert tick(stop, args.pop('t', .45), o, **args) is None


@pytest.mark.parametrize('scenario', ['frozen', 'late', 'duplicate', 'lead', 'no_paint', 'slow', 'no_calibration'])
def test_confirmation_requires_feasible_approach(scenario):
  stop = PaintStop()
  for i in range(20):
    t = .05*i
    d = 12.-5*t if scenario == 'late' else 20.-5*t
    o = frame(t, d)
    if scenario == 'late':
      o = frame(t, 12.-5*t, pixels=True)
    if scenario == 'frozen':
      o = frame(t, 20.)
    if scenario == 'duplicate':
      o = frame(0., 20.)
    if scenario == 'no_paint':
      del o['paint']
    assert tick(stop, t, o, speed=.4 if scenario == 'slow' else 5.,
                entry=scenario != 'lead', calibration=None if scenario == 'no_calibration' else CAMERA) is None


@pytest.mark.parametrize(('initial', 'expected'), [(17., None), (18., 10.5)])
def test_camera_clearance_and_response_time_must_both_fit(initial, expected):
  stop = PaintStop()
  for i in range(9):
    t = i*.05
    tick(stop, t, frame(t, initial-5.*t))
  if expected is None:
    assert stop.target is None
  else:
    assert stop.target == pytest.approx(expected)


def test_target_reaches_zero_even_when_paint_leaves_view_and_red_is_lost_at_rest():
  stop = ready()
  previous = stop.target
  for i in range(1, 116):
    t = i*.05
    v = max(0., 5.-t*5./5.6)
    d = 4.+14.*(v/5.)**2
    target = tick(stop, t+.4, frame(t+.4, d if d>10 else None), v)
    assert target is not None and 0 <= target <= previous
    previous = target
  assert stop.hold and stop.target == 0.
  for i in range(300):
    assert tick(stop, 6.2+i*.05, None, 0.) == 0.
  assert tick(stop, 22., None, 0., override=True) is None


def test_final_constraint_never_weakens_other_braking():
  import ast
  tree = ast.parse((REPO/'openpilot/selfdrive/controls/lib/longitudinal_planner.py').read_text())
  method = next(f for f in ast.walk(tree) if isinstance(f, ast.FunctionDef) and f.name == 'apply_paint_stop')
  ns = {}
  exec(compile(ast.Module([method], []), '<planner>', 'exec'), ns)
  p = NS(output_should_stop=False, output_a_target=-1.5, output_v_target_now=3., a_desired=.1, coasting=NS(reset=lambda: None))
  ns['apply_paint_stop'](p, False, 2.)
  assert p.output_v_target_now == 2. and p.output_a_target == -1.5 and p.a_desired == 0.
  ns['apply_paint_stop'](p, True, .1)
  assert p.output_should_stop and p.output_v_target_now == 0. and p.output_a_target == -1.5


@pytest.mark.parametrize(('missing', 'expected'), [([4, 5], True), ([3, 4, 5, 6, 7], False), ([7, 8, 9, 10], False)])
def test_no_start_on_missing_stripes_even_if_red_pair_continues(missing, expected):
  stop = PaintStop()
  for i in range(11):
    t = i*.05
    target = tick(stop, t, frame(t, None if i in missing else 20.-5*t))
    if i in missing:
      assert target is None
  assert (target is not None) == expected


def test_persistent_lamps_do_not_rearm_after_override():
  stop = ready()
  for k in range(101):
    t = .45+k*.05
    assert tick(stop, t, frame(t, 20.-.25*(k % 25)), override=k == 0) is None


@pytest.mark.parametrize(('mode', 'switch', 'allowed'), [(0, True, False), (1, True, False), (2, False, False), (2, True, True)])
def test_the_switch_and_signal_mode_are_both_required(monkeypatch, mode, switch, allowed):
  from openpilot.selfdrive.ssikssik import signal_mode
  monkeypatch.setattr(signal_mode, '_params', NS(get_int=lambda key: mode, get_bool=lambda key: key == 'SignalPaintStop' and switch))
  monkeypatch.setattr(signal_mode, '_mode', 0)
  monkeypatch.setattr(signal_mode, '_next_read', 0.)
  monkeypatch.setattr(signal_mode, '_paint', False)
  assert signal_mode.paint_enabled() is allowed
