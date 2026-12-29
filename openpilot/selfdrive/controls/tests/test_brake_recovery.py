"""Only positive speed overshoot after sustained, measured communication braking."""
import math
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.brake_recovery import BrakeRecovery, communication_sample
from openpilot.selfdrive.controls.tests.test_longcontrol_hyundai_tuning import make_cp

MS = 1_000_000


def sample(stamp, braking):
  return stamp, stamp, stamp, braking


class Source(dict):
  def __init__(self):
    super().__init__(selfdriveState=log.SelfdriveState.new_message(active=True, enabled=True, state='softDisabling',
                                                                 alertType='commIssue/softDisable'),
                     carState=car.CarState.new_message(vEgo=18., aEgo=-.7, vCruise=90., canValid=True, gearShifter='drive'))
    self.valid = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, 1000 * MS)


def test_state_owns_braking_even_with_lingering_alert_text():
  sm = Source()
  assert communication_sample(sm, 1000 * MS) == sample(1000 * MS, True)
  sm['selfdriveState'].state = 'enabled'
  assert communication_sample(sm, 1050 * MS) == (1050 * MS, 1000 * MS, 1000 * MS, False)
  assert communication_sample(sm, 1050 * MS + 1) is None
  assert communication_sample(sm, 1000 * MS - 1) is None
  sm['selfdriveState'].state = 'softDisabling'
  sm['selfdriveState'].alertType = 'driverDistracted/softDisable'
  assert communication_sample(sm, 1000 * MS) is None


@pytest.mark.parametrize('field', ['active', 'enabled', 'carState', 'selfdriveState'])
def test_invalid_observations(field):
  sm = Source()
  if field in sm.valid:
    sm.valid[field] = False
  else:
    setattr(sm['selfdriveState'], field, False)
  assert communication_sample(sm, 1000 * MS) is None


def braking(duration=300, previous=-.6, accel=-.7):
  recovery = BrakeRecovery()
  cs = Source()['carState']
  cs.aEgo = accel
  for t in range(1000, 1001 + duration, 10):
    assert recovery.update(sample(t * MS, True), cs, previous, True, False) == 0.
  return recovery, cs


@pytest.mark.parametrize('duration,previous,accel', [(290, -.7, -.7), (300, -.1, -.7), (300, -.7, -.1),
                                                    (300, math.nan, -.7), (300, -.7, math.inf)])
def test_both_requested_and_measured_braking_are_needed(duration, previous, accel):
  recovery, cs = braking(duration, previous, accel)
  assert recovery.update(sample(1310 * MS, False), cs, -.6, True, True) == 0.


@pytest.mark.parametrize('field,value', [
  ('canValid', False), ('vehicleSensorsInvalid', True), ('canTimeout', True), ('gearShifter', 'reverse'), ('vEgo', 4.99),
  ('vEgo', math.nan), ('aEgo', math.nan), ('parkingBrake', True), ('brakeHoldActive', True), ('regenBraking', True),
  ('gasPressed', True), ('brakePressed', True), ('paddlePause', True), ('standstill', True), ('softHoldActive', 1),
  ('paddleStopActive', True), ('cruiseCancelState', True), ('activateCruise', -1),
])
def test_interruption_drops_history(field, value):
  recovery, cs = braking()
  original = getattr(cs, field)
  setattr(cs, field, value)
  assert recovery.update(sample(1310 * MS, False), cs, -.6, True, True) == 0.
  setattr(cs, field, original)
  assert recovery.update(sample(1320 * MS, False), cs, -.6, True, True) == 0.


@pytest.mark.parametrize('stamp,available,ready', [
  (1300, True, True), (1299, True, True), (1351, True, True), (1310, False, True), (1310, True, False),
])
def test_missing_or_non_monotonic_recovery(stamp, available, ready):
  recovery, cs = braking()
  assert recovery.update(sample(stamp * MS, False), cs, -.6, available, ready) == 0.
  assert recovery.update(sample((stamp + 10) * MS, False), cs, -.6, True, True) == 0.


def test_time_bounded_fade_and_repeated_fault():
  recovery, cs = braking()
  for age in range(0, 6020, 10):
    w = recovery.update(sample((1310 + age) * MS, False), cs, .8, True, True)
    assert w == pytest.approx(.75 * max(0., min(1., (6000 - age) / 2000)))
  assert recovery.last == 0
  recovery, cs = braking()
  assert recovery.update(sample(1310 * MS, False), cs, -.6, True, True) == .75
  assert recovery.update(sample(1320 * MS, True), cs, -.6, True, False) == 0.
  assert recovery.update(sample(1330 * MS, False), cs, -.6, True, True) == 0.


def test_feedback_ceiling_never_adds_braking():
  for a in (-1., 0., .3, .8, 1.2, 1.6):
    for err in (-2., -.1, 0., .3, 1.2):
      for output in (-3., -.1, 0., .3, .9, 1.1, 1.3, 1.8):
        limit = BrakeRecovery.limit(.75, a, err, output)
        if output <= max(1.1, a + .3) or a <= 0. or err <= 0.:
          assert math.isinf(limit)
        else:
          assert max(1.1, a + .3) <= limit < output


@pytest.mark.parametrize('vehicle,expected', [('KIA_EV4', 1.275), ('GENESIS_GV80', 1.8)])
def test_real_controller_only_limits_extra_propulsion(monkeypatch, vehicle, expected):
  monkeypatch.setattr(longcontrol, 'Params', lambda: SimpleNamespace(get_float=lambda _: -50.))
  cp = make_cp()
  cp.carFingerprint = vehicle
  ctrl = longcontrol.LongControl(cp)
  cs = Source()['carState']
  plan = log.LongitudinalPlan.new_message(allowThrottle=True, cruiseTarget=90., aTarget=-.7, vTargetNow=18., jTargetNow=0.,
                                         longitudinalPlanSource='cruise')
  radar = log.RadarState.new_message()

  def tick(t, forced=False):
    return ctrl.update(True, cs, plan, (-3., 2.), 0., radar, plan_valid=not forced, radar_valid=not forced,
                       recovery_sample=sample(t * MS, forced))

  for t in range(1000, 1350, 10):
    assert tick(t, True)[0] == pytest.approx(-.7)
  plan.aTarget, plan.vTargetNow = .8, 19.
  assert tick(1350)[:2] == pytest.approx((expected, .8))
  plan.aTarget, plan.vTargetNow = -1., 17.5
  assert tick(1360)[:2] == pytest.approx((-1.5, -1.))
  plan.fcw, plan.aTarget, plan.vTargetNow = True, .8, 19.
  assert tick(1370)[0] == pytest.approx(0. if vehicle == 'KIA_EV4' else 1.8)

@pytest.mark.parametrize('service', ['carState', 'selfdriveState'])
@pytest.mark.parametrize('steps', [[1280, 1280, 1280], [1280, 1270, 1300], [1260, 1290, 1300]])
def test_repeated_or_reversed_source_cannot_earn_time(service, steps):
  recovery, cs = braking(270)
  sm = Source()
  for t, source in zip((1280, 1290, 1300), steps, strict=True):
    sm.logMonoTime = dict.fromkeys(sm, t * MS)
    sm.logMonoTime[service] = source * MS
    assert recovery.update(communication_sample(sm, t * MS), cs, -.7, True, False) == 0.
  assert recovery.update(sample(1310 * MS, False), cs, -.7, True, True) == 0.


@pytest.mark.parametrize('fault', ['radarFault', 'wrongConfig', 'canError', 'radarUnavailableTemporary'])
def test_radar_fault_on_release_clears_the_guard(monkeypatch, fault):
  monkeypatch.setattr(longcontrol, 'Params', lambda: SimpleNamespace(get_float=lambda _: -50.))
  cp = make_cp()
  cp.carFingerprint = 'KIA_EV4'
  ctrl = longcontrol.LongControl(cp)
  ctrl.brake_recovery, cs = braking()
  plan = log.LongitudinalPlan.new_message(allowThrottle=True, cruiseTarget=90., aTarget=.8, vTargetNow=19.)
  radar = log.RadarState.new_message()
  setattr(radar.radarErrors, fault, True)
  output = ctrl.update(True, cs, plan, (-3., 2.), 0., radar, plan_valid=True, recovery_sample=sample(1310 * MS, False))
  assert output[0] == pytest.approx(1.8)
  assert ctrl.brake_recovery.last == 0
