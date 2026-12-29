import pytest

from openpilot.selfdrive.ssikssik.signal_red_stop import RedStop
from openpilot.selfdrive.ssikssik.tests.test_signal_night_prepare import night_obs, release_pair
from openpilot.selfdrive.ssikssik.tests.test_signal_stop_prepare import observation


def retained_turn():
  gate = RedStop()
  for i in range(8):
    gate.update(observation(i * .05), i * .05 + .1, eligible=True, model_stop=True, turning_path=False)
  turn = {'eligible': True, 'model_stop': False, 'turning_path': True, 'transition': True}
  assert gate.update(observation(.4), .5, **turn)
  o = observation(.45)
  o['tracks'][0]['evidence'].update(source='causal_template', match_score=.98)
  return gate, turn, o


@pytest.mark.parametrize('w,h,valid', [(32, 8, True), (50, 12.5, True), (40, 7.9, False), (51, 10, False), (480, 10, False)])
def test_template_dimensions_must_match_the_direct_lamp(w, h, valid):
  gate, turn, o = retained_turn()
  o['tracks'][0]['box'] = [687-w/2, 265-h/2, 687+w/2, 265+h/2]
  assert gate.update(o, .55, **turn) == valid
  if not valid:
    assert not gate.update(observation(.5), .6, **turn)


@pytest.mark.parametrize('key,value', [('id', 1.9), ('id', '1'), ('id', True), ('age', False), ('observations', 3.9),
                                       ('quality', True), ('red_score', '0.8'), ('green_score', False),
                                       ('frame_id', '1110'), ('frame_id', 1120.9)])
def test_invalid_signal_numbers_cannot_extend_a_turn_or_night_release(key, value):
  gate, turn, o = retained_turn()
  night, context = release_pair()
  n = night_obs(1.10)
  for packet in (o, n):
    t = packet['tracks'][0]
    target = packet if key == 'frame_id' else t if key in t else t['evidence']
    target[key] = value
  assert not gate.update(o, .55, **turn)
  d = night.update(1.18, n, **context)
  assert not (d.active or d.ease_only or d.recovering)
  assert not night.update(1.23, night_obs(1.15), **context).ease_only


@pytest.mark.parametrize('score', [True, '0.97', float('nan'), float('inf')])
def test_template_requires_a_numeric_match_score(score):
  gate, turn, o = retained_turn()
  o['tracks'][0]['evidence']['match_score'] = score
  assert not gate.update(o, .55, **turn)


@pytest.mark.parametrize('separation,distinct', [(0., False), (2.99, False), (3., True), (10., True)])
def test_night_release_needs_two_distinct_cores_even_when_housings_overlap(separation, distinct):
  gate, context = release_pair()
  n = night_obs(1.10)
  a = n['tracks'][0]['box']
  n['tracks'][1]['box'] = [a[0]+separation, a[1], a[2]+separation, a[3]]
  d = gate.update(1.18, n, **context)
  assert (d.reason == 'night_release') == distinct
  assert d.recovering == d.ease_only == distinct and not d.active
  if not distinct:
    assert not gate.update(1.23, night_obs(1.15), **context).ease_only
