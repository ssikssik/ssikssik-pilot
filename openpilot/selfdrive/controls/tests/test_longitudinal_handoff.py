import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.longitudinal_handoff import ModelHandoff


M = 1_000_000_000
LAST = M - 40_000_000


class Samples(dict):
  def __init__(self):
    cs = car.CarState.new_message()
    cs.canValid, cs.gearShifter = True, 'drive'
    model = log.ModelDataV2.new_message()
    for name, fields in (('position', 'xyzt'), ('velocity', 'xyz'), ('acceleration', 'x'),
                         ('orientation', 'xz'), ('orientationRate', 'z')):
      for axis in fields:
        setattr(getattr(model, name), axis, list(map(float, range(33))))
    super().__init__(carState=cs, modelV2=model, liveTracks=car.RadarData.new_message(), radarState=log.RadarState.new_message())
    names = (*self, 'carControl', 'selfdriveState', 'controlsState')
    self.seen = dict.fromkeys(names, True)
    self.valid = self.seen.copy()
    self.updated = dict.fromkeys(names, False)
    self.updated['modelV2'] = True
    self.logMonoTime = dict.fromkeys(names, LAST)
    self.logMonoTime.update(modelV2=M - 50_000_000, radarState=LAST - 1)

  def all_checks(self, services):
    return all(self.valid[k] for k in services)


def start():
  sm, h = Samples(), ModelHandoff()
  assert not h.update(sm, radar_acc=True, lead_ready=True, run=True, last_source=0, now=LAST + 100_000)
  sm.logMonoTime['modelV2'] = M
  return sm, h


def offer(sm, h):
  assert not h.update(sm, radar_acc=True, lead_ready=True, run=False, last_source=LAST, now=M + 1_000_000)
  sm.updated.update(modelV2=False, liveTracks=True, radarState=True)
  sm.logMonoTime.update(radarState=M + 2_000_000, liveTracks=M + 10_000_000)
  sm['radarState'].mdMonoTime = M


def claim(sm, h, now=M + 10_500_000, radar_acc=True, lead_ready=False, run=False, last_source=LAST):
  return h.update(sm, radar_acc=radar_acc, lead_ready=lead_ready, run=run, last_source=last_source, now=now)


def test_deferred_model_is_consumed_once():
  sm, h = start()
  offer(sm, h)
  assert claim(sm, h, M + 15_000_000)
  assert not claim(sm, h, M + 15_000_000)


@pytest.mark.parametrize('kwargs', [
  {'now': M + 15_000_001}, {'now': M + 9_999_999}, {'last_source': M - 24_999_999},
  {'radar_acc': False}, {'lead_ready': True}, {'run': True},
])
def test_expired_or_normal_poll_clears_the_offer(kwargs):
  sm, h = start()
  offer(sm, h)
  assert not claim(sm, h, **kwargs)
  assert not claim(sm, h)


@pytest.mark.parametrize('mutate', [
  lambda sm: sm.updated.update(modelV2=True),
  lambda sm: sm.updated.update(radarState=False),
  lambda sm: sm.updated.update(liveTracks=False),
  lambda sm: sm.valid.update(modelV2=False),
  lambda sm: sm.seen.update(carControl=False),
  lambda sm: sm.logMonoTime.update(radarState=M + 10_000_001),
  lambda sm: sm.logMonoTime.update(controlsState=M + 15_000_000),
  lambda sm: sm.logMonoTime.update(selfdriveState=M - 90_000_000),
  lambda sm: setattr(sm['radarState'], 'mdMonoTime', M - 1),
  lambda sm: setattr(sm['radarState'].radarErrors, 'radarFault', True),
  lambda sm: setattr(sm['liveTracks'].errors, 'canError', True),
  lambda sm: setattr(sm['carState'], 'gearShifter', 'unknown'),
  lambda sm: setattr(sm['carState'], 'gearShifter', 'sport'),
  lambda sm: setattr(sm['carState'], 'canTimeout', True),
  lambda sm: setattr(sm['carState'], 'vehicleSensorsInvalid', True),
  lambda sm: setattr(sm['modelV2'].velocity, 'x', [0.0] * 32),
  lambda sm: setattr(sm['modelV2'].position, 't', [0.0] * 33),
  lambda sm: setattr(sm['modelV2'].action, 'desiredAcceleration', float('nan')),
])
def test_bad_input_cannot_reuse_the_model(mutate):
  sm, h = start()
  offer(sm, h)
  mutate(sm)
  assert not claim(sm, h)


@pytest.mark.parametrize('mutate', [
  lambda sm: sm.updated.update(liveTracks=True),
  lambda sm: sm.logMonoTime.update(modelV2=M - 20_000_000),
  lambda sm: sm.valid.update(radarState=False),
  lambda sm: setattr(sm['carState'], 'gearShifter', 'reverse'),
  lambda sm: setattr(sm['carState'], 'gearShifter', 'manumatic'),
])
def test_only_a_healthy_model_only_poll_can_arm(mutate):
  sm, h = start()
  mutate(sm)
  offer(sm, h)
  sm.valid.update(radarState=True)
  sm.logMonoTime.update(modelV2=M)
  sm['carState'].gearShifter = 'drive'
  assert not claim(sm, h)
