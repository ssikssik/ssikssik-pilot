import json

import pytest

from openpilot.selfdrive.ssikssik.signal_start_guard import SignalStartGuard, publish_start_observation
from tools.signal_analysis.replay_signal_assist import planner_class, REPO  # noqa: TID251
from tools.signal_analysis.test_signal_assist_planner import inputs  # noqa: TID251


def main():
  return {'id': 1, 'box': [650, 270, 694, 292], 'raw': 'red', 'night': 'core'}


def low():
  return {'id': 2, 'box': [660, 380, 680, 390], 'raw': 'red', 'night': 'template'}


def green():
  return {'id': 3, 'box': [666, 276, 690, 288], 'raw': 'green', 'night': 'core'}


def observation(i, *tracks):
  return {'timestamp': i*.1, 'frame_id': i, 'session': 'road', 'tracks': list(tracks)}


def step(g, i, *tracks, go=True, **kwargs):
  obs = observation(i, *tracks)
  obs.update(kwargs)
  return g.update(i*.1+.1, obs, enabled=True, valid=True, drive=True, gas=False,
                  speed=0., departure=True, model_go=go)


def held():
  g = SignalStartGuard()
  for i in range(20):
    d = step(g, i, main(), low(), dict(green(), id=8, box=[654, 276, 678, 288]))
    if i >= 2:
      assert d.hold and not d.released
  for i in range(20, 30):
    d = step(g, i, dict(main(), night='template'), low())
    assert d.hold
  return g


def test_stationary_night_change_needs_fresh_lens_and_model_confirmation():
  g = held()
  for i in range(30, 40):
    assert step(g, i, green(), low()).hold
  for _ in range(30):
    assert step(g, 39, green(), low()).hold
  d = step(g, 40, green(), low())
  assert d.released and d.green_confirmed and d.reason == 'night_transition'
  assert not step(g, 41, green(), low()).released
  assert step(g, 42, main(), low()).hold


@pytest.mark.parametrize('fault', ['new_red', 'competing_core', 'side', 'arrow', 'red_return', 'green_conflict',
                                    'moved', 'other_id', 'weak', 'restart', 'gap', 'old', 'no_model', 'interrupted_model',
                                    'red_jump', 'same_id', 'duplicate', 'unknown', 'template_green', 'malformed'])
def test_ambiguous_or_stale_transition_stays_held(fault):
  g = held()
  for i in range(30, 41):
    a, b, extra, kwargs = green(), low(), [], {}
    if fault == 'new_red':
      b['id'] = 4
    if fault == 'competing_core':
      b['night'] = 'core'
    if fault == 'side':
      a['box'] = [700, 276, 724, 288]
    if fault == 'arrow':
      a['box'] = [654, 276, 678, 288]
    if fault == 'red_return' and i == 39:
      extra.append(main())
    if fault == 'green_conflict':
      extra.append(dict(a, id=10))
    if fault == 'moved' and i == 38:
      a['box'] = [665, 276, 689, 288]
    if fault == 'other_id' and i > 37:
      a['id'] = 4
    if fault == 'weak':
      a.pop('night')
    if fault == 'restart':
      kwargs['session'] = 'new'
    if fault == 'gap':
      i += 5
    if fault == 'old':
      kwargs['timestamp'] = i*.1-.6
    if fault == 'red_jump':
      b['box'] = [659, 380, 679, 390]
    if fault == 'same_id':
      a['id'] = 1
    if fault == 'duplicate':
      a['id'] = 2
    if fault == 'unknown' and i == 39:
      a['raw'] = 'unknown'
    if fault == 'template_green':
      a['night'] = 'template'
    if fault == 'malformed':
      a['box'] = []
    go = fault != 'no_model' and not (fault == 'interrupted_model' and i == 37)
    d = step(g, i, a, b, *extra, go=go, **kwargs)
    assert d.hold and not d.released and not d.green_confirmed


@pytest.mark.parametrize('override', ['none', 'brakePressed', 'leftBlinker', 'rightBlinker', 'softHoldActive', 'model_stop', 'turn', 'lead'])
def test_planner_requires_independent_straight_departure(override):
  cls, _ = planner_class((REPO/'openpilot/selfdrive/ssikssik/ssikssik_functions.py').read_text(encoding='utf-8'))
  p = cls(start_guard=SignalStartGuard())
  sm = inputs()
  sm['carState'].standstill = True
  sm['modelV2'].position.x = [0.]*33
  sm['modelV2'].velocity.x = [0.]*33
  released = []
  for i in range(45):
    if i >= 20 and override != 'model_stop':
      sm['modelV2'].position.x = [2.*i for i in range(33)]
      sm['modelV2'].velocity.x = [0.] + [10.]*32
      if override == 'turn':
        sm['modelV2'].position.y[-1] = 5.
      elif override == 'lead':
        sm['radarState'].leadTwo.status = True
      elif override != 'none':
        setattr(sm['carState'], override, True)
    p.update(sm, 80., 'acc', start_observation=observation(i, main() if i < 20 else green(), low()),
             start_context={'now': i*.1+.1, 'enabled': True, 'valid': True, 'drive': True})
    if p.start_decision.released:
      released.append(i)
  if override == 'none':
    assert len(released) == 1 and released[0] >= 30 and not p.start_decision.hold
  else:
    assert not released and p.start_decision.hold


def test_transport_requires_verified_current_colour(tmp_path):
  (tmp_path/'start_guard_enabled').write_text('1')
  path = tmp_path/'out'
  evidence = {'raw': 'green', 'source': 'night_lamp_core', 'green_score': .9, 'red_score': .0, 'quality': .9}
  track = dict(green(), evidence=evidence, age=0, observations=6)
  record = {'timestamp_eof': 1000, 'frame_id': 1, 'session': 's', 'tracks': [
    track, dict(track, age=.1), dict(track, evidence=dict(evidence, red_score=.1)),
    dict(track, evidence=dict(evidence, quality=.69)), dict(track, observations=1)]}
  publish_start_observation(record, tmp_path, path)
  assert [t.get('night') for t in json.loads(path.read_text())['tracks']] == ['core', None, None, None, None]


def test_one_unconfirmed_red_or_lost_model_on_a_duplicate_blocks_release():
  for conflict in (True, False):
    g = held()
    for i in range(30, 40):
      assert step(g, i, green(), low()).hold
    if conflict:
      assert step(g, 40, green(), low(), dict(main(), id=4, raw='unknown', night='conflict')).hold
    else:
      assert step(g, 39, green(), low(), go=False).hold
    assert step(g, 41, green(), low()).hold


def test_initial_creep_requires_prior_release():
  for released in (False, True):
    g = held()
    for i in range(30, 40 + int(released)):
      step(g, i, green(), low())
    d = g.update(4.2, observation(41, green(), low()), enabled=True, valid=True, drive=True, gas=False, speed=.2,
                 departure=True, model_go=True)
    assert d.hold != released and not d.released
