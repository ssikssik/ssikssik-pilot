from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.navigation import map_client
from openpilot.selfdrive.navigation.renderer import MapRenderer
from openpilot.selfdrive.navigation.tests.test_vehicle_navi_route import _FakeMapboxArchive, _gps, _inst
from openpilot.selfdrive.navigation.vehicle_navi_route import VehicleNaviRouteSynthesizer


class SM(dict):
  pass


def make_client(side=2):
  step = _inst('turn', 'right' if side == 2 else 'left', 30.)
  cs = NS(canValid=True, vehicleNaviRightBranchConfirmed=False, vehicleNaviControlledAccessRoad=False, gearShifter='drive', vEgo=4., yawRate=0., steeringPressed=False,
          vehicleNaviTurnSource=1, vehicleNaviTurnDisplayType=0x43 if side == 2 else 0x46,
          vehicleNaviTurnInfo=side, vehicleNaviCurveRouteState=1, vehicleNaviTurnDistance=30.,
          vehicleNaviTurnDistanceUnconfirmed=False, leftBlinker=side == 1, rightBlinker=side == 2,
          leftBlindspot=False, rightBlindspot=False)
  event = log.Event.new_message()
  branch = event.init('navMissingBranch')
  branch.routeId, branch.mapMonoTime, branch.turnInfo = 123, 10_000_000_000, side
  with log.Event.from_bytes(event.to_bytes()) as reader:
    branch = NS(**reader.navMissingBranch.to_dict())
  sm = SM(navRoute=NS(coordinates=[], carrotRouteId=123), navInstructionCarrot=step,
          carrotMan=NS(vehicleNaviAvailable=True, externalRouteActive=False), carState=cs, navMissingBranch=branch)
  sm.valid = dict.fromkeys(sm, True)
  client = map_client.MapInput()
  client._params = NS(get=lambda key: b'2')
  client.client = NS(is_connected=lambda: True, recv=lambda _: NS(width=256, height=256, data=bytes(65536)),
                     timestamp_eof=10_000_000_000, timestamp_sof=123)
  return client, sm


def camera(t, sign=1, sigma=.4):
  e = log.Event.new_message(valid=True)
  m = e.init('modelV2')
  m.timestampEof = int((t - .04) * 1e9)
  m.roadEdgeStds = [sigma, sigma]
  x = np.arange(33, dtype=float)
  m.roadEdges = [dict(x=x.tolist(), y=(offset + sign * .025 * x**2).tolist()) for offset in (-3., 3.)]
  return e


def tick(monkeypatch, client, sm, t, d, stale=None):
  monkeypatch.setattr(map_client.time, 'monotonic', lambda: t)
  sm.logMonoTime = {k: int((t - (.9 if k == stale else .01)) * 1e9) for k in sm}
  sm.recv_time = dict.fromkeys(sm, t - .01)
  sm['carState'].vehicleNaviStockTbtMonoTime = int((t - (.6 if stale == 'tbt' else .1)) * 1e9)
  sm['carState'].vehicleNaviTurnDistance = d
  sm['navInstructionCarrot'].allManeuvers[0].distance = d
  return client.update(NS(views={'nav_map': None}), sm, sm['carState'].vEgo)['navigation']


def approach(monkeypatch, client, sm, sign=1, sigma=.4):
  for i in range(101):
    now = 4.99 + i * .05
    assert not tick(monkeypatch, client, sm, now, 30. - i * .2).any()
    client.observe_camera(camera(now, sign, sigma))


@pytest.mark.parametrize('side,command', [(1, 15), (2, 10)])
def test_command_only_on_matching_blank_frame_and_no_rearm(monkeypatch, side, command):
  client, sm = make_client(side)
  sign = 1 if side == 2 else -1
  approach(monkeypatch, client, sm, sign)
  out = tick(monkeypatch, client, sm, 10.05, 9.8)
  assert out[command] == 1. and out[-1] == pytest.approx(.0976)
  for i in range(1, 30):
    now = 10.05 + .05 * i
    client.observe_camera(camera(now, sign))
    client.client.timestamp_eof = sm['navMissingBranch'].mapMonoTime = int(now * 1e9)
    out = tick(monkeypatch, client, sm, now, 9.8 - .2 * i)
    if i >= 9:
      assert not out.any()


@pytest.mark.parametrize('case', ['direction', 'straight', 'uncertain', 'stale_camera', 'wrong_map', 'valid_map', 'old_map',
                                  'external', 'stale_stock', 'stale_tbt', 'unknown', 'reroute', 'override', 'blindspot', 'opposite',
                                  'route', 'missing_event', 'zero', 'speed', 'invalid_source', 'reverse', 'restart'])
def test_fail_closed(monkeypatch, case):
  client, sm = make_client()
  approach(monkeypatch, client, sm, {'direction': -1, 'straight': 0}.get(case, 1), 2. if case == 'uncertain' else .5)
  cs = sm['carState']
  if case == 'wrong_map':
    sm['navMissingBranch'].mapMonoTime += 1
  elif case == 'valid_map':
    client.client.recv = lambda _: NS(width=256, height=256, data=bytes([1]) * 65536)
  elif case == 'old_map':
    client.client.timestamp_eof = sm['navMissingBranch'].mapMonoTime = 9_000_000_000
  elif case == 'external':
    sm['carrotMan'].externalRouteActive = True
  elif case == 'unknown':
    cs.vehicleNaviTurnDistanceUnconfirmed = True
  elif case == 'reroute':
    cs.vehicleNaviCurveRouteState = 2
  elif case == 'override':
    cs.steeringPressed = True
  elif case == 'blindspot':
    cs.rightBlindspot = True
  elif case == 'opposite':
    cs.leftBlinker = True
  elif case == 'route':
    sm['navRoute'].carrotRouteId = 456
  elif case == 'missing_event':
    sm.valid['navMissingBranch'] = False
  elif case == 'speed':
    cs.vEgo = 12.
  elif case == 'invalid_source':
    cs.vehicleNaviTurnSource = 2
  elif case == 'reverse':
    cs.gearShifter = 'reverse'
  elif case == 'restart':
    client.unmapped.reset()
  assert not tick(monkeypatch, client, sm, 10.15 if case == 'stale_camera' else 10.05, 0. if case == 'zero' else 9.8,
                  {'stale_stock': 'carState', 'stale_tbt': 'tbt'}.get(case)).any()


def test_only_isolated_street_is_eligible():
  road = ([(0, -150), (0, 150)], 'street', 'none', False)
  synth = VehicleNaviRouteSynthesizer()
  for extra, expected in [([], 2), ([([(100, 10), (0, 10)], 'street', 'none', True)], 0),
                          ([([(-100, 10), (100, 10)], 'street', 'bridge', False)], 0)]:
    assert synth.synthesize(_gps(), _inst('turn', 'right', 10.), MapRenderer(_FakeMapboxArchive([road, *extra])), now=10.) is None
    assert synth.missing_branch == expected
  synth.reset()
  assert not synth.missing_branch


def test_small_stock_rounding_correction_requires_new_camera_frames(monkeypatch):
  client, sm = make_client()
  approach(monkeypatch, client, sm)
  assert not tick(monkeypatch, client, sm, 10.04, 12.3).any()
  for i in range(3):
    now = 10.09 + .05 * i
    assert not tick(monkeypatch, client, sm, now, 11.9 - i * .2).any()
    client.observe_camera(camera(now))
  assert tick(monkeypatch, client, sm, 10.24, 11.3)[10] == 1
  sm['carState'].steeringPressed = True
  client.observe_camera(camera(10.24))
  assert not tick(monkeypatch, client, sm, 10.29, 11.1).any()
  sm['carState'].steeringPressed = False
  client.observe_camera(camera(10.29))
  assert not tick(monkeypatch, client, sm, 10.34, 10.9).any()


def test_existing_curve_is_not_an_unmapped_branch():
  road = ([(0, -100), (0, 8), (40, 85)], 'street', 'none', False)
  synth = VehicleNaviRouteSynthesizer()
  assert synth.synthesize(_gps(), _inst('turn', 'right', 10.), MapRenderer(_FakeMapboxArchive([road])), now=10.) is None
  assert not synth.missing_branch


@pytest.mark.parametrize('case', ['entrance', 'no_branch', 'lost_branch', 'translation', 'left', 'shoulder', 'brief', 'flat_right',
                                  'stale', 'unstable', 'override', 'blindspot', 'lost_camera', 'short'])
def test_right_entrance_on_continuing_street(monkeypatch, case):
  client, sm = make_client()
  cs = sm['carState']
  cs.vehicleNaviRightBranchConfirmed = case != 'no_branch'
  for i in range(101):
    now = 4.99 + i * .05
    assert not tick(monkeypatch, client, sm, now, 30. - i * .2).any()
    e = camera(now, 0)
    x = np.linspace(0., 14. if case == 'short' else 32., 33)
    flare = np.clip((15. - x) / 11., 0., 1.)
    left, right = np.full(33, -2.7), np.full(33, 1.8)
    if case == 'unstable' and i % 2:
      right += 1.
    if i >= (97 if case == 'brief' else 94):
      if case == 'translation':
        left += 1.
        right += 1.
      elif case == 'left':
        left -= 1.4 * flare
      elif case == 'flat_right':
        right += .9
        left += .4 - .8 * flare
      elif case == 'shoulder':
        right += 1.4
      else:
        left -= .4 * flare
        right += .9 * flare
    e.modelV2.roadEdges = [dict(x=x.tolist(), y=y.tolist()) for y in (left, right)]
    e.valid = not (case == 'lost_camera' and i == 99)
    client.observe_camera(e)
  cs.steeringPressed = case == 'override'
  cs.rightBlindspot = case == 'blindspot'
  if case == 'lost_branch':
    cs.vehicleNaviRightBranchConfirmed = False
  result = tick(monkeypatch, client, sm, 10.2 if case == 'stale' else 10.05, 9.8)
  assert bool(result[10]) == (case == 'entrance')


def test_only_opted_in_missing_branch_gets_faster_refresh():
  from openpilot.selfdrive.navigation.mapsd import next_render_interval
  assert next_render_interval(.01, False, True, True) == .2
  assert next_render_interval(.06, False, True, True) == pytest.approx(.6)
  assert next_render_interval(.01, False, False, True) == 1.
  assert next_render_interval(.01, False, True, False) == 1.
  assert next_render_interval(.01, True, False, False) == .1
