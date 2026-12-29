from copy import deepcopy

import numpy as np
import pytest

from openpilot.selfdrive.ssikssik.signal_stop_prepare import SignalStopPrepare, night_lamp_support, road_corridor
from openpilot.selfdrive.ssikssik.tests.test_signal_stop_prepare import context, geometry, observation
from tools.signal_analysis.replay_signal_assist import planner_class, REPO  # noqa: TID251 -- repository-level analysis tools
from tools.signal_analysis.test_signal_assist_planner import inputs  # noqa: TID251


def night_obs(t, ids=(1, 2), source='night_lamp_core'):
  o = observation(t)
  o['tracks'] = []
  for i, tid in enumerate(ids):
    tr = deepcopy(observation(t)['tracks'][0])
    # Inferred housings overlap; actual compact lamps do not.
    x, d = 650+10*i, 3
    tr.update(id=tid, box=[x-d/2, 300-d, x+3.5*d, 300+d])
    tr['evidence'].update(source=source, core_diameter=d, match_score=.95)
    o['tracks'].append(tr)
  return o


def ctx():
  return dict(context(), night_geometry=lambda box: (80., 190.))


def primed():
  gate = SignalStopPrepare()
  for i in range(8):
    d = gate.update(i*.1+.12, night_obs(i*.1), **ctx())
  assert d.active and d.distance_range is None
  assert d.evidence_kind == 'night_lamp_group' and d.support_interval == (80., 190.)
  return gate


def test_two_distinct_lamps_need_time_and_have_no_stop_distance():
  gate = SignalStopPrepare()
  sounds = []
  for i in range(12):
    t = i*.1
    d = gate.update(t+.12, night_obs(t), **ctx())
    assert d.active == (i >= 6)
    assert d.distance_range is None and d.support_interval == (80., 190.)
    sounds.append(d.entered)
  assert sum(sounds) == 1


@pytest.mark.parametrize('ids', [(1,), (1, 1), (1, 2, 3, 4, 5)])
def test_one_duplicate_or_excess_lamps_cannot_establish(ids):
  gate = SignalStopPrepare()
  for i in range(12):
    assert not gate.update(i*.1+.12, night_obs(i*.1, ids), **ctx()).active


@pytest.mark.parametrize('change', ['overlap', 'row', 'scale', 'quality', 'green_score', 'diameter', 'missing_geometry'])
def test_bad_lamp_group_cannot_enter(change):
  gate = SignalStopPrepare()
  for i in range(12):
    o, c = night_obs(i*.1), ctx()
    t = o['tracks'][1]
    if change == 'overlap':
      t['box'] = o['tracks'][0]['box']
    if change == 'row':
      t['box'][1] += 30
      t['box'][3] += 30
    if change == 'scale':
      t['evidence']['core_diameter'] = 10
    if change == 'quality':
      t['evidence']['quality'] = .49
    if change == 'green_score':
      t['evidence']['green_score'] = .09
    if change == 'diameter':
      t['evidence']['core_diameter'] = 30
    if change == 'missing_geometry':
      c['night_geometry'] = lambda b: None
    assert not gate.update(i*.1+.12, o, **c).active


def test_alternating_direct_and_current_pixel_template_keeps_identity():
  gate = SignalStopPrepare()
  for i in range(12):
    o = night_obs(i*.1)
    o['tracks'][i % 2]['evidence']['source'] = 'causal_template'
    d = gate.update(i*.1+.12, o, **ctx())
  assert d.active


def test_templates_cannot_start_or_refresh_the_direct_anchor():
  gate = SignalStopPrepare()
  for i in range(12):
    assert not gate.update(i*.1+.12, night_obs(i*.1, source='causal_template'), **ctx()).active
  gate = primed()
  for t in (.8, .9, 1., 1.1):
    assert gate.update(t+.12, night_obs(t, source='causal_template'), **ctx()).active
  assert not gate.update(1.21+.12, night_obs(1.21, source='causal_template'), **ctx()).active


@pytest.mark.parametrize('source', ['night_lamp_core', 'causal_template'])
def test_invalid_new_box_cannot_borrow_prior_valid_core(source):
  gate = primed()
  o = night_obs(.8, source=source)
  for tr in o['tracks']:
    tr['box'][1] -= 20
    tr['box'][3] += 20
  assert not gate.update(.92, o, **ctx()).active


def test_malformed_night_box_fails_closed():
  gate = primed()
  o = night_obs(.8)
  o['tracks'][0]['box'] = []
  assert not gate.update(.92, o, **ctx()).active
  assert not gate.histories


@pytest.mark.parametrize('change', ['id', 'session', 'match', 'jump', 'scale', 'raw', 'state'])
def test_template_cannot_borrow_or_corrupt_anchor(change):
  gate = primed()
  o = night_obs(.8, source='causal_template')
  if change == 'session':
    o['session'] = 'restart'
  for tr in o['tracks']:
    if change == 'id':
      tr['id'] += 10
    if change == 'match':
      tr['evidence']['match_score'] = .89
    if change == 'jump':
      tr['box'][0] += 30
      tr['box'][2] += 30
    if change == 'scale':
      tr['box'][2] += 10
    if change == 'raw':
      tr['evidence']['raw'] = 'unknown'
    if change == 'state':
      tr['state'] = 'unknown'
  assert not gate.update(.92, o, **ctx()).active


def test_green_immediately_cancels_and_discards_red_confirmation():
  gate = primed()
  o = night_obs(.8)
  green = deepcopy(o['tracks'][0])
  green.update(id=3, state='unknown')
  green['evidence'].update(raw='green', source='causal_template')
  o['tracks'].append(green)
  assert gate.update(.92, o, **ctx()).reason == 'night_green_conflict'
  assert not gate.histories and not gate.night_anchors
  assert not gate.update(1.02, night_obs(.9), **ctx()).active


def test_brief_unknown_is_inactive_but_can_resume_same_pair():
  gate = primed()
  empty = night_obs(.8, ())
  assert gate.update(.92, empty, **ctx()).reason == 'night_waiting'
  d = gate.update(1.02, night_obs(.9), **ctx())
  assert d.active and not d.entered
  # A new pair cannot inherit a disappeared pair's confirmation.
  assert not gate.update(1.12, night_obs(1., (3, 4)), **ctx()).active


def test_long_unknown_and_capture_outage_discard_confirmation():
  gate = primed()
  for t in (.8, .9, 1., 1.1):
    assert not gate.update(t+.12, night_obs(t, ()), **ctx()).active
  assert not gate.update(1.32, night_obs(1.2), **ctx()).active
  assert not primed().update(1.12, night_obs(1.), **ctx()).active


def test_350ms_is_capture_deadline_and_duplicates_never_add_votes():
  gate = primed()
  stamp = gate.last_capture
  assert gate.update(1.04, night_obs(stamp), **ctx()).active
  assert not gate.update(1.051, night_obs(stamp), **ctx()).active
  gate = SignalStopPrepare()
  for t in (.12, .2, .3, .34):
    assert not gate.update(t, night_obs(0.), **ctx()).active
  assert all(count == 1 for since, count in gate.histories.values())


@pytest.mark.parametrize('key,value', [('enabled', False), ('valid', False), ('drive', False), ('speed', 82/3.6),
  ('lead', True), ('gas', True), ('brake', True), ('turning', True), ('model_stopping', True), ('entry_allowed', False)])
def test_context_remains_authoritative(key, value):
  c = ctx()
  c[key] = value
  gate = primed()
  assert not gate.update(.92, night_obs(.8), **c).active
  assert not gate.histories and not gate.night_anchors


def test_direction_support_uses_height_and_uncertainty_not_inferred_width():
  g = geometry()
  # The full housing range would be extremely far for a 12px inferred box.
  b = night_obs(0.)['tracks'][0]['box']
  support = night_lamp_support(b, **g)
  assert support is not None
  # Same ray, different inferred box width gives identical direction support.
  x, y = b[0]+.125*(b[2]-b[0]), (b[1]+b[3])/2
  assert night_lamp_support([x-5, y-10, x+35, y+10], **g) == support
  assert night_lamp_support([650, 400, 662, 406], **g) is None  # below road horizon
  assert night_lamp_support([1000, 300, 1012, 306], **g) is None  # lateral
  g['lane_probs'] = [.1]*4
  g['edge_stds'] = [.8, .8]
  assert night_lamp_support(b, **g) is not None
  args = {k:g[k] for k in ('edges', 'edge_stds', 'lane_lines', 'lane_probs', 'lane_stds')}
  assert road_corridor(np.array([80.]), **args) is None  # legacy contract unchanged
  corridor = road_corridor(np.array([80.]), **args, uncertainty_inset=True)
  assert corridor[0][0] == pytest.approx(-2.1) and corridor[1][0] == pytest.approx(2.1)
  g['edge_stds'] = [1.1, 1.1]
  assert night_lamp_support(b, **g) is None


@pytest.mark.parametrize('kind', ['nan', 'reversed', 'short', 'conflict'])
def test_no_extrapolation_or_invalid_geometry(kind):
  g = geometry()
  if kind == 'nan':
    g['rpy'][1] = float('nan')
  if kind == 'reversed':
    for c in (*g['edges'], *g['lane_lines']):
      c.x = c.x[::-1]
  if kind == 'short':
    for c in (*g['edges'], *g['lane_lines']):
      c.x = c.x/20
  if kind == 'conflict':
    g['lane_lines'][1].y = np.full(33, 8.)
    g['lane_lines'][2].y = np.full(33, 11.6)
  assert night_lamp_support(night_obs(0.)['tracks'][0]['box'], **g) is None


@pytest.mark.parametrize('actuate', [False, True])
def test_actual_planner_night_handover_and_observation_only(actuate):
  cls, _ = planner_class((REPO/'openpilot/selfdrive/ssikssik/ssikssik_functions.py').read_text(encoding='utf-8'))
  p = cls(stop_prepare=SignalStopPrepare())
  sm = inputs(speed=15., distance=160.)
  for i in range(20):
    t = i*.05
    p.update(sm, 80., 'acc', prepare_observation=night_obs(t), prepare_context={
      'now': t+.12, 'enabled': True, 'valid': True, 'drive': True, 'turning': False,
      'geometry': lambda b: None, 'night_geometry': lambda b: (80., 190.), 'actuate': actuate})
  assert p.prepare_decision.active and p.prepare_control_active == actuate
  assert (p.xState.name == 'e2eStopPrepare') == actuate
  assert p.stop_dist == 1000. and p.prepare_decision.distance_range is None
  sm['modelV2'].position.x = [25*i/32 for i in range(33)]
  sm['modelV2'].velocity.x = [15.]+[0.]*32
  for i in range(20):
    t = 1.+i*.05
    p.update(sm, 80., 'acc', prepare_observation=night_obs(t), prepare_context={
      'now': t+.12, 'enabled': True, 'valid': True, 'drive': True, 'turning': False,
      'geometry': lambda b: None, 'night_geometry': lambda b: (80., 190.), 'actuate': actuate})
  assert p.xState.name == 'e2eStop' and not p.prepare_decision.active


def tracked_pair():
  gate = SignalStopPrepare()
  for i in range(8):
    o = night_obs(i*.05)
    if i == 2:  # 2 px beyond the row limit, then immediately back in line
      o['tracks'][1]['box'] = [658.5, 305, 670.5, 311]
    d = gate.update(i*.05+.08, o, **ctx())
    assert d.ease_only == (i >= 6)
    assert not d.entered and not d.active
  assert gate.histories[1][1] == 7
  return gate


def test_pair_jitter_neither_votes_nor_extends_support():
  gate = tracked_pair()
  for i in range(8, 15):
    o = night_obs(i*.05)
    o['tracks'][1]['box'] = [658.5, 305, 670.5, 311]
    d = gate.update(i*.05+.08, o, **ctx())
    assert not d.active
  assert not d.ease_only and not gate.histories


@pytest.mark.parametrize('failure', ['green', 'template', 'replacement', 'age', 'geometry', 'brake', 'lead', 'gap', 'session', 'turning'])
def test_positive_cap_cannot_be_established_or_renewed_by_ambiguous_input(failure):
  gate = tracked_pair()
  o, c = night_obs(.4), ctx()
  if failure in ('brake', 'lead', 'turning'):
    c[failure] = True
  elif failure == 'template':
    o = night_obs(.4, source='causal_template')
  elif failure == 'replacement':
    o = night_obs(.4, ids=(1, 3))
  elif failure == 'age':
    o['tracks'][0]['age'] = .1
  elif failure == 'green':
    o['tracks'][0]['evidence']['raw'] = 'green'
  elif failure == 'gap':
    o = night_obs(.8)
  elif failure == 'session':
    o['session'] = 'new'
  elif failure == 'geometry':
    c['night_geometry'] = lambda b: None
    d = gate.update(.48, o, **c)
    assert d.recovering and d.ease_only and not d.active
    for i in range(5, 9):
      d = gate.update(i*.1+.08, night_obs(i*.1), **c)
    assert not d.ease_only and not d.active
    return
  d = gate.update(o['timestamp']+.08, o, **c)
  assert not d.active and not d.ease_only and not d.recovering


def test_positive_cap_keeps_braking_and_releases_gradually():
  from openpilot.selfdrive.ssikssik.signal_stop_prepare import PrepareAccel
  cap = PrepareAccel()
  assert cap.apply(.6, .3, .1, True, ease_only=True) == pytest.approx(.15)
  assert cap.apply(.6, .02, .1, True, ease_only=True) == 0.
  assert cap.apply(-1., 0., .1, True, ease_only=True) == -1.
  assert cap.apply(.6, 0., .1, True, ease_only=True, recovering=True) == pytest.approx(.1)
  assert cap.apply(.6, 0., .1, False, ease_only=True) == .6


@pytest.mark.parametrize('change', ['unknown', 'low_score', 'other_color'])
def test_dropout_recovery_needs_both_valid_direct_colours(change):
  gate = tracked_pair()
  o = night_obs(.4)
  lamp = o['tracks'][1]
  if change == 'unknown':
    lamp['state'] = 'unknown'
  elif change == 'low_score':
    lamp['evidence']['red_score'] = .1
  else:
    lamp['evidence']['green_score'] = .3
  d = gate.update(.48, o, **dict(ctx(), night_geometry=lambda _: None))
  assert not d.active and not d.ease_only


def test_dense_pair_hands_easing_to_braking_only_on_strict_geometry():
  from openpilot.selfdrive.ssikssik.signal_stop_prepare import PrepareAccel
  cap = PrepareAccel()
  gate = tracked_pair()
  for i in range(8, 11):
    d = gate.update(i*.05+.08, night_obs(i*.05), **ctx())
    assert d.active == (i == 10)
  assert d.entered and d.distance_range is None
  a = cap.apply(.4, .13, .05, True, ease_only=True)
  assert cap.apply(.4, a, .05, d.active) == 0.
  assert cap.apply(.4, 0., .05, d.active) == pytest.approx(-.0125)
  c = dict(ctx(), night_geometry=lambda b: None, night_follow=lambda b: (80., 120.))
  for i in range(11, 17):
    d = gate.update(i*.05+.08, night_obs(i*.05), **c)
    assert d.active == (i <= 15)
    assert d.recovering == (i == 16)
    assert not d.entered and d.distance_range is None
    assert gate.last_night_support == .5
  gate = tracked_pair()
  for i in range(8, 20):
    assert not gate.update(i*.05+.08, night_obs(i*.05), **c).active


@pytest.mark.parametrize('bad', ['single', 'disjoint', 'row', 'green', 'template', 'third', 'replacement', 'lost', 'pedal'])
def test_night_follow_never_borrows_another_lamp(bad):
  gate = primed()
  o = night_obs(.8)
  c = dict(ctx(), night_geometry=lambda b: None, night_follow=lambda b: (80., 120.))
  if bad == 'single':
    o['tracks'].pop()
  elif bad == 'disjoint':
    c['night_follow'] = lambda b: (80., 120.) if b[0] < 655 else (125., 155.)
  elif bad == 'row':
    o['tracks'][1]['box'] = [658.5, 320, 670.5, 326]
  elif bad == 'green':
    o['tracks'][0]['evidence']['raw'] = 'green'
  elif bad == 'template':
    o = night_obs(.8, source='causal_template')
  elif bad == 'third':
    o = night_obs(.8, ids=(1, 2, 3))
  elif bad == 'replacement':
    o = night_obs(.8, ids=(1, 3))
  elif bad == 'lost':
    c['night_follow'] = lambda b: None
  elif bad == 'pedal':
    c['brake'] = True
  assert not gate.update(.88, o, **c).active


def test_night_follow_projection_is_narrower_and_still_needs_both_lanes():
  g = geometry()
  g.update(edges=[], edge_stds=[], lane_probs=[.6]*4, lane_stds=[.6]*4)
  b = night_obs(0.)['tracks'][0]['box']
  assert night_lamp_support(b, **g) is None
  assert night_lamp_support(b, **g, continuation=True) is not None
  g['lane_stds'][1] = .71
  assert night_lamp_support(b, **g, continuation=True) is None
  g['lane_stds'][1] = .5
  g['lane_probs'][2] = .54
  assert night_lamp_support(b, **g, continuation=True) is None
  g.update(lane_probs=[.9]*4, lane_stds=[.2]*4)
  side = [756, 297, 768, 303]
  assert night_lamp_support(side, **g) is not None
  assert night_lamp_support(side, **g, continuation=True) is None


def test_slow_camera_fifth_vote_still_eases_before_braking():
  from openpilot.selfdrive.ssikssik.signal_stop_prepare import PrepareAccel
  gate = SignalStopPrepare()
  cap = PrepareAccel()
  previous = .4
  for i in range(19):
    o = night_obs((i//3)*.15)
    d = gate.update(i*.05+.08, o, **ctx())
    assert d.active == (i >= 12)
    assert d.ease_entry == (i == 12)
    assert not d.ease_only
    previous = cap.apply(.4, previous, .05, d.active, ease_entry=d.ease_entry)
    if i < 12:
      assert previous == .4
    elif i == 12:
      assert previous == pytest.approx(.325)
    elif i == 17:
      assert previous == 0.
  assert previous == pytest.approx(-.0125)
  assert PrepareAccel().apply(-1., .2, .05, True, ease_entry=True) == -1.


def release_pair():
  gate = primed()
  c = dict(ctx(), night_geometry=lambda _: None)
  for stamp in (.8, .9):
    assert gate.update(stamp + .08, night_obs(stamp), **dict(c, night_follow=lambda _: (80., 120.))).active
  d = gate.update(1.08, night_obs(1.), **c)
  assert d.recovering and d.ease_only and not d.active
  return gate, c


def test_braking_pair_unwinds_only_positive_accel_after_geometry_history_expires():
  from openpilot.selfdrive.ssikssik.signal_stop_prepare import PrepareAccel
  gate, c = release_pair()
  cap = PrepareAccel()
  a = 0.
  for i in range(1, 9):
    t = 1. + i * .05
    d = gate.update(t + .08, night_obs(t, ids=(1, 2, 3)), **c)
    assert d.recovering and d.ease_only and not d.active and not d.entered
    assert d.track_ids == (1, 2) and d.distance_range is None
    assert not gate.histories and not gate.active
    a = cap.apply(.5, a, .05, True, ease_only=True, recovering=True)
    assert a == pytest.approx(i * .05)
    assert cap.apply(-1.2, a, .05, True, ease_only=True, recovering=True) == -1.2
  assert not gate.update(1.53, night_obs(1.45), **c).ease_only
  # A new strict observation must confirm from scratch.
  assert not gate.update(1.58, night_obs(1.5), **ctx()).active


@pytest.mark.parametrize('veto', ['gas', 'brake', 'lead', 'turning', 'valid', 'new_id', 'green', 'template',
                                  'weak', 'jump', 'session', 'duplicate', 'reordered', 'mode', 'stale'])
def test_positive_release_cannot_restart_or_survive_a_veto(veto):
  gate, c = release_pair()
  o, now = night_obs(1.10), 1.18
  t = o['tracks'][1]
  if veto in c:
    c[veto] = veto != 'valid'
  elif veto == 'new_id':
    t['id'] = 5
  elif veto == 'green':
    o['tracks'].append(dict(t, id=3, state='green'))
  elif veto == 'template':
    t['evidence']['source'] = 'causal_template'
  elif veto == 'weak':
    t['evidence']['quality'] = .1
  elif veto == 'jump':
    t['box'] = [740, 297, 752, 303]
  elif veto == 'session':
    o['session'] = 'restart'
  elif veto == 'duplicate':
    o['tracks'].append(t)
  elif veto == 'mode':
    gate.reset('mode_change')
  elif veto == 'stale':
    now = 1.46
  else:
    o = night_obs(.9)
  d = gate.update(now, o, **c)
  assert not (d.active or d.ease_only or d.recovering)
  assert not gate.update(now + .05, night_obs(now), **dict(ctx(), night_geometry=lambda _: None)).ease_only


@pytest.mark.parametrize('extra', [1, 2, 3])
def test_braking_pair_jitter_never_renews_the_last_strict_row(extra):
  gate = primed()
  before = dict(gate.histories)
  for stamp in (.8, .9, 1.):
    o = night_obs(stamp)
    o['tracks'][1]['box'] = [658.5, 303+extra, 670.5, 309+extra]
    d = gate.update(stamp+.12, o, **ctx())
    if extra <= 2 and stamp < 1.:
      assert d.active and not d.entered and d.reason == 'night_follow'
      assert gate.histories == before and gate.last_night_support == pytest.approx(.7)
    else:
      assert not d.active and not d.ease_only and not gate.histories


@pytest.mark.parametrize('veto', ['stale', 'mixed', 'duplicate'])
def test_release_needs_continuity_from_the_first_handoff(veto):
  gate = primed()
  o = night_obs(.8)
  if veto in ('mixed', 'duplicate'):
    other = deepcopy(o['tracks'][1])
    if veto == 'mixed':
      other.update(id=3, state='green', box=[100, 296, 112, 302])
    o['tracks'].append(other)
  c = dict(ctx(), night_geometry=lambda _: None)
  gate.update(1.03 if veto == 'stale' else .88, o, **c)
  for t in (.95, 1.1, 1.2):
    d = gate.update(t+.1, night_obs(t), **c)
  assert not d.active and not d.ease_only


@pytest.mark.parametrize('shift,first', [(32, 1.), (33, 1.), (120, .8)])
def test_release_checks_first_handoff_against_last_strict_pair(shift, first):
  gate = primed()
  c = dict(ctx(), night_geometry=lambda _: None)
  for i in range(8, 14):
    t = i / 10
    o = night_obs(t)
    if t >= first:
      for track in o['tracks']:
        track['box'][0] += shift
        track['box'][2] += shift
    d = gate.update(t + .08, o, **dict(c, night_follow=lambda _: (80., 120.)))
    if i < 10:
      assert d.active
    elif i >= 11:
      assert not d.active
      assert d.ease_only == (shift == 32)
      assert (d.reason == 'night_release') == (shift == 32)
