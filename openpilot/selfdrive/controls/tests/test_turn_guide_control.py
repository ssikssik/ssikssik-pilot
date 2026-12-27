from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.controls.lib.turn_guide import guide_target
from openpilot.selfdrive.controls.tests.test_lateral_startup_control import control_fixture

NOW = 10_000_000_000


def example():
  m = log.ModelDataV2.new_message(timestampEof=NOW-60_000_000)
  m.meta.desire = 'turnLeft'
  m.laneLineProbs = [0., .05, .03, 0.]
  m.turnGuide = {'mode': 2, 'phase': 2, 'matches': 12, 'support': 10, 'entryLane': 2, 'entryCount': 4, 'color': 1,
                 'centerY': -.96, 'curvature': -1.92/(64 + .96**2), 'pathError': .9}
  cs = car.CarState.new_message(gearShifter='drive', canValid=True, vEgo=5., leftBlinker=True, steeringAngleDeg=80.)
  return m, cs, NS(get_int=lambda key: 2)


@pytest.mark.parametrize('speed', [2.5, 4., 5., 7., 8.3])
@pytest.mark.parametrize('raw', [-.074, -.05, -.035, -.031, -.014, -.006, 0., .008, .045])
def test_never_add_or_reverse(raw, speed):
  m, cs, params = example()
  cs.vEgo = speed
  result = guide_target(raw, m, cs, NOW, params)
  if raw >= -.032:
    assert result == raw
  else:
    assert raw < result <= raw * .9 + 1e-9
    assert result-raw <= .0040001
    assert (result-raw)*speed**2 <= .120001


@pytest.mark.parametrize('field,value', [
  ('steeringPressed', True), ('leftBlinker', False), ('rightBlinker', True), ('leftBlindspot', True), ('rightBlindspot', True),
  ('canValid', False), ('canTimeout', True), ('steeringAngleDeg', 176.), ('steeringAngleDeg', -30.), ('standstill', True),
  ('vEgo', 8.5), ('vEgo', float('nan')), ('gasPressed', True), ('brakePressed', True), ('gearShifter', 'reverse'),
  ('naviMotorway', True), ('vehicleNaviControlledAccessRoad', True), ('naviRoundabout', True)])
def test_live_veto(field, value):
  m, cs, params = example()
  setattr(cs, field, value)
  assert guide_target(-.06, m, cs, NOW, params) == -.06


@pytest.mark.parametrize('field,value', [('mode', 0), ('mode', 1), ('phase', 3), ('entryLane', 1), ('entryCount', 1),
                                         ('color', 0), ('exitPair', 2), ('matches', 3), ('support', 3), ('support', 13),
                                         ('curvature', float('nan')), ('curvature', -.01),
                                         ('centerY', float('inf')), ('curvature', 0.), ('pathError', -.9)])
def test_missing_or_untrusted_guide(field, value):
  m, cs, params = example()
  setattr(m.turnGuide, field, value)
  assert guide_target(-.06, m, cs, NOW, params) == -.06


def test_freshness_mode_and_ramp():
  m, cs, params = example()
  assert guide_target(-.06, m, cs, NOW + 90_000_000, params) == -.06
  assert guide_target(-.06, m, cs, NOW - 61_000_000, params) == -.06
  assert guide_target(-.06, m, cs, NOW, NS(get_int=lambda key: 1)) == -.06
  m.turnGuide.support = 4
  assert guide_target(-.06, m, cs, NOW, params) == pytest.approx(-.06 + .004/6)
  m.laneLineProbs = [0., .50, .03, 0.]
  assert guide_target(-.06, m, cs, NOW, params) == -.06
  m.laneLineProbs = [0., .05, .03, 0.]
  m.meta.desire = 'none'
  assert guide_target(-.06, m, cs, NOW, params) == -.06
  m.meta.desire, m.meta.laneChangeState = 'turnLeft', 'preLaneChange'
  assert guide_target(-.06, m, cs, NOW, params) == -.06


@pytest.mark.parametrize('px', [False, True])
@pytest.mark.parametrize('case', ['active', 'monitor', 'stale', 'driver'])
@pytest.mark.parametrize('brand,fingerprint,steering', [
  ('hyundai', 'KIA_EV4', 'angle'), ('hyundai', 'KIA_EV6', 'torque'), ('hyundai', 'GENESIS_GV80', 'torque'),
  ('toyota', 'TOYOTA_PRIUS', 'torque'), ('tesla', 'TESLA_MODEL_Y', 'angle'), ('volkswagen', 'VOLKSWAGEN_ID4', 'angle'),
  ('other', 'UNLISTED', 'torque'),
])
def test_selected_target_in_full_loop(px, case, brand, fingerprint, steering):
  control, step = control_fixture()
  sm = control.sm
  cp = control.CP.as_builder()
  cp.brand, cp.carFingerprint, cp.steerControlType = brand, fingerprint, steering
  cp.openpilotLongitudinalControl = True
  control.CP = cp.as_reader()
  if steering == 'angle':
    control.LaC = LatControlAngle(control.CP, control.CI)
  if brand == 'volkswagen':
    control.is_vw_meb = True
    control.calibrated_pose = None
    control.meb_curvature_pid = NS(reset=lambda: None, update=lambda *a, **kw: 0.)
  control.force_decel = lambda: False
  sm['longitudinalPlan'] = log.LongitudinalPlan.new_message()
  sm.valid['longitudinalPlan'] = sm.alive['longitudinalPlan'] = sm.freq_ok['longitudinalPlan'] = True
  sm['selfdriveState'].active = sm['selfdriveState'].enabled = True
  m, cs, _ = example()
  sm['modelV2'], sm['carState'] = m, cs
  cs.latEnabled, cs.carrotCruise = True, 1
  cs.steeringPressed = case == 'driver'
  m.action.desiredCurvature = -.05
  m.action.parallaxMode, m.action.parallaxCurvature = (2 if px else 0), -.06
  if case == 'monitor':
    m.turnGuide.mode = 1
  if case == 'stale':
    m.timestampEof = NOW - 210_000_000
  control.params.get_int = lambda key: 2 if key in ('WideTurnGuide', 'SsikssikCruiseMode') else 0
  sm.logMonoTime = dict.fromkeys(sm, NOW - 50_000_000)
  sm.recv_time = dict.fromkeys(sm, 9.95)
  cc, _ = step()
  assert cc.latActive
  selected = px and case not in ('driver', 'stale')
  assert control.parallax_lat_active == selected
  expected = -.06 if selected else -.05
  assert control.desired_curvature_target == pytest.approx(expected + (.004 if case == 'active' else 0))
  assert m.action.desiredCurvature == pytest.approx(-.05)
  assert m.action.parallaxCurvature == pytest.approx(-.06)
