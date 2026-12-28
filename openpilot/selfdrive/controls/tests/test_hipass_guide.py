import pytest

from openpilot.cereal import car, custom, log
from openpilot.selfdrive.controls.lib.hipass_guide import hipass_target
from openpilot.selfdrive.controls.tests.test_lateral_readiness import Messages
from openpilot.selfdrive.controls.tests.test_lateral_startup_control import control_fixture

NOW = 10_000_000_000


def inputs(sm, sign=1):
  m = log.ModelDataV2.new_message(timestampEof=NOW-50_000_000, laneLineProbs=[0., .1, .1, 0.])
  m.hiPassGuide = {'mode': 2, 'diagnostic': 5, 'distance': 100, 'anchored': True,
                   'centerY': sign*.02, 'pathError': sign*.20, 'matches': 15, 'support': 9}
  cs = car.CarState.new_message(gearShifter='drive', canValid=True, vEgo=12., latEnabled=True, carrotCruise=1)
  sm['modelV2'], sm['carState'], sm['carrotMan'] = m, cs, custom.CarrotMan.new_message(xTurnInfo=6, xDistToTurn=99)
  sm.valid['carrotMan'] = sm.alive['carrotMan'] = sm.freq_ok['carrotMan'] = True
  sm.logMonoTime = dict.fromkeys(sm, NOW-50_000_000)
  sm.recv_time = dict.fromkeys(sm, 9.95)
  return m, cs


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('speed', [5., 12., 19.])
@pytest.mark.parametrize('raw', [-.01, 0., .0002, .001, .006, .025, .03])
def test_limits(sign, speed, raw):
  sm = Messages()
  m, cs = inputs(sm, sign)
  cs.vEgo = speed
  sm.get_int = lambda key: 2
  r = hipass_target(raw*sign, m, cs, sm, NOW, sm)*sign
  if .0005 < raw <= .025:
    assert .92*raw-1e-9 <= r < raw and (raw-r)*speed**2 <= .080001 and raw-r <= .0006001
  else:
    assert r == raw


@pytest.mark.parametrize('case', ['monitor', 'live_off', 'stale_car', 'stale_model', 'future', 'stale_nav', 'cancel', 'passed',
                                  'invalid', 'turn', 'lane_change', 'anchor', 'wrong_side', 'bad_error', 'strong', 'short',
                                  'steeringPressed', 'gasPressed', 'brakePressed', 'leftBlinker', 'rightBlindspot', 'canTimeout'])
def test_immediate_veto(case):
  sm = Messages()
  m, cs = inputs(sm)
  sm.get_int = lambda key: 0 if case == 'live_off' else 2
  if case == 'monitor':
    m.hiPassGuide.mode = 1
  if case == 'stale_car':
    sm.logMonoTime['carState'] = NOW-160_000_000
  if case == 'stale_model':
    m.timestampEof = NOW-150_000_000
  if case == 'future':
    m.timestampEof = NOW+1
  if case == 'stale_nav':
    sm.logMonoTime['carrotMan'] = NOW-350_000_000
  if case == 'cancel':
    sm['carrotMan'].xTurnInfo = 4
  if case == 'passed':
    sm['carrotMan'].xDistToTurn = 0
  if case == 'invalid':
    sm.valid['carrotMan'] = False
  if case == 'turn':
    m.meta.desire = 'turnRight'
  if case == 'lane_change':
    m.meta.laneChangeState = 'preLaneChange'
  if case == 'anchor':
    m.hiPassGuide.anchored = False
  if case == 'wrong_side':
    m.hiPassGuide.centerY = -.1
  if case == 'bad_error':
    m.hiPassGuide.pathError = float('nan')
  if case == 'strong':
    m.laneLineProbs[1] = .9
  if case == 'short':
    m.hiPassGuide.matches = 10
  if case in car.CarState.schema.fields:
    setattr(cs, case, True)
  assert hipass_target(.006, m, cs, sm, NOW, sm) == .006


@pytest.mark.parametrize('mode', [0, 1, 2])
@pytest.mark.parametrize('px', [False, True])
def test_selected_request_in_control_loop(mode, px):
  ctrl, step = control_fixture()
  sm = ctrl.sm
  ctrl.force_decel = lambda: False
  sm['longitudinalPlan'] = log.LongitudinalPlan.new_message()
  sm.valid['longitudinalPlan'] = sm.alive['longitudinalPlan'] = sm.freq_ok['longitudinalPlan'] = True
  sm['selfdriveState'].active = sm['selfdriveState'].enabled = True
  m, _ = inputs(sm)
  m.hiPassGuide.mode = mode
  m.action.desiredCurvature = .005
  m.action.parallaxMode, m.action.parallaxCurvature = (2 if px else 0), .006
  ctrl.params.get_int = lambda key: mode if key == 'HiPassGuide' else 2 if key == 'SsikssikCruiseMode' else 0
  cc, _ = step()
  assert cc.latActive
  raw = .006 if ctrl.parallax_lat_active else .005
  assert ctrl.desired_curvature_target == pytest.approx(raw * (.92 if mode == 2 else 1.))
