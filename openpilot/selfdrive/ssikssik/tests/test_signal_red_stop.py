import pytest

from openpilot.selfdrive.ssikssik.signal_red_stop import RedStop
from openpilot.selfdrive.ssikssik.signal_start_guard import SignalStartGuard
from openpilot.selfdrive.ssikssik.signal_stop_prepare import SignalStopPrepare
from openpilot.selfdrive.ssikssik.tests.test_signal_stop_prepare import observation
from tools.signal_analysis.replay_signal_assist import planner_class, REPO  # noqa: TID251
from tools.signal_analysis.test_signal_assist_planner import inputs  # noqa: TID251


def step(p, sm, i, *, actuate=True, turning=False, valid=True, path=-8.):
  now = i*.05
  sm['modelV2'].position.y[-1] = path
  p.update(sm, 80., 'acc', prepare_observation=observation(now),
           prepare_context={'now': now, 'enabled': True, 'drive': True, 'valid': valid, 'actuate': actuate, 'turning': turning})


def approach():
  cls, _ = planner_class((REPO/'openpilot/selfdrive/ssikssik/ssikssik_functions.py').read_text(encoding='utf-8'))
  p = cls(stop_prepare=SignalStopPrepare(), start_guard=SignalStartGuard())
  sm = inputs(speed=7., distance=24.)
  sm['carState'].leftBlinker = True
  sm['modelV2'].velocity.x = [7.] + [0.]*32
  for i in range(10):
    step(p, sm, i, path=0.)
  assert p.xState.name == 'e2eStop' and 10. < p.stop_dist < 24.
  sm['modelV2'].position.x = [55.*j/32 for j in range(33)]
  sm['modelV2'].velocity.x[-1] = 2.
  return p, sm


def test_red_approach_preserves_the_line_until_standstill():
  p, sm = approach()
  for i in range(10, 80):
    distance = p.stop_dist
    speed = max(0., 7.-(i-10)*.11)
    sm['carState'].vEgo = sm['carState'].vEgoCluster = speed
    step(p, sm, i)
    if speed >= .3:
      assert p.stop_dist == pytest.approx(max(0., distance-speed*.05))
      assert p.trafficState.name == 'red'
      assert p.xState.name == 'e2eStop'
    else:
      assert p.xState.name == 'e2eStopped' and p.v_cruise == 0.
  sm['carState'].gasPressed = True
  step(p, sm, 80)
  assert p.xState.name == 'e2eCruise'


@pytest.mark.parametrize('veto', ['gas', 'brake', 'turning', 'steering', 'lead', 'second', 'observe', 'invalid',
                                   'straight', 'fast', 'missing', 'detection', 'distance'])
def test_retention_does_not_override_other_inputs(veto):
  p, sm = approach()
  car, radar = sm['carState'], sm['radarState']
  car.gasPressed = veto == 'gas'
  car.brakePressed = veto == 'brake'
  car.steeringAngleDeg = 90. if veto == 'steering' else 0.
  radar.leadOne.status = veto == 'lead'
  radar.leadTwo.status = veto == 'second'
  radar.leadTwo.dRel = 80.
  if veto == 'fast':
    sm['modelV2'].velocity.x[-1] = 10.
  if veto == 'missing':
    sm['modelV2'].position.x[-1] = float('nan')
  if veto == 'detection':
    p.trafficLightDetectMode = 0
  if veto == 'distance':
    p.actual_stop_distance = 0.
  step(p, sm, 10, actuate=veto != 'observe', valid=veto != 'invalid', turning=veto == 'turning',
       path=0. if veto == 'straight' else -8.)
  if veto == 'straight':
    # A new straight stop still belongs to the model and may refine the line.
    reference, base = approach()
    step(reference, base, 10, path=0., actuate=False)
    assert p.stop_dist == reference.stop_dist and p.trafficState.name == 'red'
  else:
    assert p._red_stop.confirmed is None
    assert p.stop_dist >= 1000.


@pytest.mark.parametrize('bad', ['session', 'jump', 'late', 'future', 'reordered', 'duplicate', 'green', 'mixed',
                                 'template', 'weak', 'age', 'replace', 'gap', 'malformed', 'outside'])
def test_only_fresh_same_direct_red_preserves_distance(bad):
  gate = RedStop()
  for i in range(8):
    assert not gate.update(observation(i*.05), i*.05, eligible=True, model_stop=True, turning_path=False)
  assert gate.confirmed is not None
  o = observation(.4)
  t = o['tracks'][0]
  if bad == 'session':
    o['session'] = 'new'
  elif bad == 'jump':
    t['box'] = [630, 260, 670, 270]
  elif bad == 'late':
    o['timestamp'] = .1
  elif bad == 'future':
    o['timestamp'] = .41
  elif bad == 'reordered':
    o['frame_id'] -= 100
  elif bad == 'duplicate':
    o['tracks'].append(t)
  elif bad in ('green', 'mixed'):
    o['tracks'].append(dict(observation(.4, 'green')['tracks'][0], id=2, state='unknown' if bad == 'mixed' else 'green'))
  elif bad == 'template':
    t['evidence']['source'] = 'causal_template'
  elif bad == 'weak':
    t['evidence']['red_score'] = .1
  elif bad == 'age':
    t['age'] = .1
  elif bad == 'replace':
    t['id'] += 1
  elif bad == 'gap':
    o = observation(.6)
  elif bad == 'malformed':
    t['box'] = []
  elif bad == 'outside':
    t['box'] = [900, 220, 940, 240]
  assert not gate.update(o, .6 if bad == 'gap' else .4, eligible=True, model_stop=False, turning_path=True)
  assert not gate.update(observation(.65), .65, eligible=True, model_stop=False, turning_path=True)


def test_camera_cannot_create_or_renew_the_model_deadline():
  gate = RedStop()
  for i in range(10):
    assert not gate.update(observation(0.), i*.02, eligible=True, model_stop=True, turning_path=False)
  assert not gate.update(observation(.2), .2, eligible=True, model_stop=False, turning_path=True)
  for i in range(5, 100):
    t = i*.05
    kept = gate.update(observation(t), t, eligible=True, model_stop=i <= 12, turning_path=i > 12)
    assert kept == (12 < i <= 92)
