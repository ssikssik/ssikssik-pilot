"""EV4 speed feedback while a fresh plan reverses its acceleration request."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib import longcontrol as lc
from openpilot.selfdrive.controls.tests.test_longcontrol_hyundai_tuning import make_cp


@pytest.fixture
def drive(monkeypatch):
  monkeypatch.setattr(lc, 'Params', lambda: SimpleNamespace(get_float=lambda _: -50))
  cp = make_cp()
  cp.carFingerprint = 'KIA_EV4'
  cs = car.CarState.new_message(canValid=True, gearShifter='drive', vEgo=20., vCluRatio=.96, vCruise=90.)
  plan = log.LongitudinalPlan.new_message(allowThrottle=True, cruiseTarget=90., aTarget=.5, vTargetNow=19.8, jTargetNow=1.,
                                         longitudinalPlanSource='cruise')
  radar = log.RadarState.new_message()
  ctrl = lc.LongControl(cp)

  def step(n=1, *, active=True, fresh=True, age=0., **kwargs):
    for _ in range(n):
      result = ctrl.update(active, cs, plan, (-3.5, 2.), age, radar, plan_valid=fresh, **kwargs)
    return result[0]

  return cs, plan, radar, step


def test_feedback_moves_toward_target_without_exceeding_it(drive):
  cs, plan, _, step = drive
  assert step() == pytest.approx(.30, abs=1e-5)
  assert step(30) == pytest.approx(.42, abs=1e-5)
  plan.jTargetNow = .2
  assert step() == pytest.approx(.33, abs=1e-5)
  cs.aEgo = .49
  assert step() == pytest.approx(.31, abs=1e-5)
  plan.vTargetNow, plan.aTarget, plan.jTargetNow = 20.2, -.5, -1.
  assert step() == pytest.approx(-.42, abs=1e-5)
  plan.vTargetNow = 19.8
  assert step() == pytest.approx(-.70, abs=1e-5)


@pytest.mark.parametrize('field,value', [
  ('allowThrottle', False), ('xState', 3), ('trafficState', 1), ('signalAssistAction', 1), ('fcw', True),
  ('jTargetNow', -1.), ('smoothLeadStop', True), ('cruiseCoastingTarget', 10.), ('longitudinalPlanSource', 'lead0'),
  ('hasLead', True), ('cruiseTarget', 78.), ('aTarget', .15),
])
def test_no_extra_throttle_on_restricted_or_braking_plan(drive, field, value):
  _, plan, _, step = drive
  setattr(plan, field, value)
  expected = 0. if plan.fcw else plan.aTarget - .2
  assert step(40) == pytest.approx(expected, abs=1e-5)


@pytest.mark.parametrize('interruption', ['inactive', 'gasPressed', 'brakePressed', 'standstill', 'paddlePause'])
def test_warning_release_cannot_survive_a_control_interruption(drive, interruption):
  cs, plan, _, step = drive
  plan.fcw = True
  plan.vTargetNow = cs.vEgo
  assert step() == 0.
  plan.fcw = False
  if interruption == 'inactive':
    step(active=False)
  else:
    setattr(cs, interruption, True)
    step()
    setattr(cs, interruption, False)
  assert step() == pytest.approx(.5)


@pytest.mark.parametrize('field,value', [
  ('vCluRatio', 0.), ('gearShifter', 'reverse'), ('canValid', False), ('standstill', True), ('parkingBrake', True),
  ('brakeHoldActive', True), ('gasPressed', True), ('brakePressed', True), ('paddlePause', True), ('aEgo', .6),
])
def test_vehicle_interlocks(drive, field, value):
  cs, _, _, step = drive
  setattr(cs, field, value)
  output = step(40)
  if field == 'brakePressed':
    assert output < 0.
    cs.brakePressed = False
    assert step() == pytest.approx(.30, abs=1e-5)
  else:
    assert output == pytest.approx(.30, abs=1e-5)


@pytest.mark.parametrize('case', ['close', 'closing', 'slow', 'decelerating', 'cut_in', 'merge', 'vision', 'second', 'fault', 'opening'])
def test_only_clear_opening_lead(drive, case):
  _, plan, radar, step = drive
  lead = radar.leadOne
  plan.hasLead = lead.status = True
  lead.radar, lead.radarTrackId = case != 'vision', 32
  lead.dRel = 12.5 if case == 'close' else 45.
  lead.vRel, lead.vLead = (-1.5 if case == 'closing' else 2.), (19. if case == 'slow' else 22.)
  lead.aLeadK = -.4 if case == 'decelerating' else .4
  radar.leadTwo.status = case == 'second'
  radar.radarErrors.radarFault = case == 'fault'
  radar.closingMerge = case == 'merge'
  radar.leadCutInRisk.status = case == 'cut_in'
  assert step(40) == pytest.approx(.42 if case == 'opening' else .3, abs=1e-5)
  lead.status = plan.hasLead = False
  assert step() == pytest.approx(.3, abs=1e-5)


@pytest.mark.parametrize('block', [{'active': False}, {'fresh': False}, {'radar_valid': False}, {'age': .2},
                                   {'radar_age': .2}, {'curve_kph': 80.}, {'lane_changing': True}])
def test_rearm_after_gap_or_lower_cap(drive, block):
  _, _, _, step = drive
  assert step(40) > .4
  assert step(**block) < .31
  assert step() == pytest.approx(.30, abs=1e-5)
  assert step(200) > .4


@pytest.mark.parametrize('age', [.05, .3, -.1])
@pytest.mark.parametrize('field', ['radarStateMonoTime', 'modelMonoTime', 'plan', 'radar'])
def test_reject_old_inputs_even_if_plan_just_arrived(age, field):
  plan = log.LongitudinalPlan.new_message(modelMonoTime=950_000_000)
  plan.deprecated.radarStateMonoTime = 950_000_000
  stamp = int((1 - age) * 1e9)
  if field == 'modelMonoTime':
    plan.modelMonoTime = stamp
  if field == 'radarStateMonoTime':
    plan.deprecated.radarStateMonoTime = stamp
  assert lc.ev4_transition_inputs_fresh(plan, stamp if field == 'plan' else 980_000_000,
                                         stamp if field == 'radar' else 970_000_000, 1_000_000_000) == (age == .05)
