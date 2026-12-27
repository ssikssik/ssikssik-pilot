import time
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from openpilot.selfdrive.ssikssik.ssikssik_serv import SsikssikServ
from openpilot.selfdrive.ssikssik.tests.test_external_navigation_priority import navigation_update as navigation_fixture

navigation_update = navigation_fixture


@pytest.fixture
def guided_fork(navigation_update, monkeypatch):
  serv, _, _ = navigation_update
  serv.update_params = lambda: None
  serv.update_auto_turn = SsikssikServ.update_auto_turn.__get__(serv)
  serv.vehicleNaviRouteDrive = True
  serv.autoTurnControl = 2
  serv.autoTurnControlSpeedTurn = 30
  serv.autoTurnControlTurnEnd = 5
  serv.autoTurnMapChange = 0
  serv.nRoadLimitSpeed = 60
  serv.mapbox_nav_active = False

  class SubMaster(dict):
    alive = {"carState": True, "selfdriveState": True, "carControl": True, "navInstruction": False}
    valid = alive.copy()
    recv_time = dict.fromkeys(alive, 10.)

  cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=15., vehicleNaviTurnSource=2, vehicleNaviTurnInfo=-1,
                        vehicleNaviCurveRoadAllowed=True, vehicleNaviCurveRouteActive=True, vehicleNaviCurveRouteState=1,
                        vehicleNaviAdasisForkSide=2, vehicleNaviAdasisForkDistance=150.)
  sm = SubMaster(carState=cs, carControl=SimpleNamespace(longActive=True),
                 selfdriveState=SimpleNamespace(enabled=True, distanceTraveled=0.))
  sent = {}
  pm = SimpleNamespace(send=lambda name, message: sent.update({name: message}))
  monkeypatch.setattr(time, "monotonic", lambda: 10.)

  def update():
    serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")
    return sent["carrotMan"].carrotMan

  return serv, sm, cs, update


@pytest.mark.parametrize(("side", "info", "label"), [(1, 3, "fork left"), (2, 4, "fork right")])
def test_atc_consumes_selected_fork_without_rewriting_tbt(guided_fork, side, info, label):
  serv, sm, cs, update = guided_fork
  cs.vehicleNaviAdasisForkSide = side
  out = update()
  assert out.vehicleNaviAtcActive and (out.xTurnInfo, out.atcType) == (info, label)
  assert cs.vehicleNaviTurnInfo == -1
  sm["carControl"].longActive = False
  out = update()
  assert out.vehicleNaviAtcActive and out.vehicleNaviAtcBlocked and out.atcType == "none"
  assert out.xTurnInfo == info
  sm["selfdriveState"].enabled = False
  sm["carControl"].latActive = True
  serv.vehicleNaviAllowWithoutLong = True
  assert update().atcType == label
  cs.vehicleNaviAdasisForkDistance = 37.
  sm["carControl"].longActive = True
  assert not update().vehicleNaviAtcActive


@pytest.mark.parametrize("reason", ["no_route", "no_atc", "stale", "can", "disabled", "timeout",
                                    "no_path", "uncertain", "near", "wrong_road", "expired", "route_reset", "stationary"])
def test_no_inferred_fork_when_unavailable(guided_fork, reason):
  serv, sm, cs, update = guided_fork
  serv.vehicleNaviRouteDrive = reason != "no_route"
  serv.autoTurnControl = 0 if reason == "no_atc" else 2
  sm.recv_time["carControl"] = 9. if reason == "stale" else 10.
  sm["selfdriveState"].enabled = reason != "disabled"
  sm.valid["selfdriveState"] = reason != "expired"
  cs.canValid = reason != "can"
  cs.canTimeout = reason == "timeout"
  cs.vehicleNaviCurveRouteActive = reason != "no_path"
  cs.vehicleNaviTurnDistanceUnconfirmed = reason == "uncertain"
  cs.vehicleNaviCurveRoadAllowed = reason != "wrong_road"
  cs.vehicleNaviCurveRouteState = 2 if reason == "route_reset" else 1
  cs.vehicleNaviAdasisForkDistance = 80. if reason == "near" else 150.
  cs.vEgo = 0. if reason == "stationary" else 15.
  assert not update().vehicleNaviAtcActive


@pytest.mark.parametrize("source", [1, 2])
def test_explicit_or_city_turn_has_priority(guided_fork, source):
  _, _, cs, update = guided_fork
  cs.vehicleNaviTurnSource = source
  cs.vehicleNaviTurnInfo = 1
  cs.vehicleNaviTurnDistance = 130.
  assert update().xTurnInfo == 1


@pytest.mark.parametrize("source", [1, 2])
@pytest.mark.parametrize("reason", ["long_off", "stale", "invalid", "brake"])
def test_stock_turn_keeps_guidance_and_speed_plan(guided_fork, source, reason):
  _, sm, cs, update = guided_fork
  cs.vehicleNaviTurnSource, cs.vehicleNaviTurnInfo, cs.vehicleNaviTurnDistance = source, 2, 35.
  active = update()
  assert active.vehicleNaviAtcRequiresLong and active.atcType != "none"
  sm["carControl"].longActive = reason != "long_off"
  sm.recv_time["carControl"] = 9. if reason == "stale" else 10.
  sm.valid["carControl"] = reason != "invalid"
  cs.brakePressed = reason == "brake"
  blocked = update()
  assert blocked.vehicleNaviAtcBlocked and blocked.atcType == "none"
  assert (blocked.xTurnInfo, blocked.xDistToTurn, blocked.desiredSpeed) == (2, 35, active.desiredSpeed)


@pytest.mark.parametrize("source", ["mapbox_nav_active", "external_navigation_active"])
def test_never_replaces_external_guidance(guided_fork, source):
  serv, sm, cs, _ = guided_fork
  setattr(serv, source, True)
  serv._apply_vehicle_navi_tbt(cs, sm=sm)
  assert not serv.vehicle_navi_tbt_active


@pytest.mark.parametrize(("mode", "expected"), [(1, "fork right"), (2, "fork right"), (3, "none")])
def test_respects_existing_atc_modes_and_distance_end(guided_fork, mode, expected):
  serv, _, cs, update = guided_fork
  serv.autoTurnControl = mode
  assert update().atcType == expected
  cs.vehicleNaviAdasisForkDistance = 80.
  result = update()
  assert not result.vehicleNaviAtcActive and result.atcType == "none" and result.xTurnInfo == -1
