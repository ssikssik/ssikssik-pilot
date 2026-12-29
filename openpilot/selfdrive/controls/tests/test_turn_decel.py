"""Fresh stock turn + sustained stop approach. No independent braking authority."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.turn_decel import city_turn
from openpilot.selfdrive.controls.tests.test_longcontrol_hyundai_tuning import make_cp


@pytest.fixture
def approach(monkeypatch):
  monkeypatch.setattr(longcontrol, "Params", lambda: NS(get_float=lambda _: -50.))
  cp = make_cp()
  cp.carFingerprint = "KIA_EV4"
  ctrl = longcontrol.LongControl(cp)
  cs = car.CarState.new_message(canValid=True, gearShifter="drive", vEgo=5.156, vCruise=50.,
                                vehicleNaviTurnDisplayType=0x45, vehicleNaviTurnInfo=-1, vehicleNaviTurnSource=1,
                                vehicleNaviTurnNoticeDistance=20., vehicleNaviTurnNoticeSpeedValid=True, vehicleNaviAvailable=True)
  plan = log.LongitudinalPlan.new_message(longitudinalPlanSource="cruise", allowThrottle=True, xState=3,
                                         cruiseTarget=25., aTarget=-.5, vTargetNow=5.156, jTargetNow=.35)
  nav = NS(desiredSource="hda_atc", desiredSpeed=25, externalRouteActive=False, vehicleNaviAtcBlocked=False,
           vehicleNaviAtcActive=False, xDistToTurn=0, xTurnInfo=-1)
  radar = log.RadarState.new_message()
  clock = NS(ns=1_000_000_000)

  def tick(count=1, *, age=0, car_age=0, dt=10_000_000, plan_valid=True, **kwargs):
    for _ in range(count):
      clock.ns += dt
      cue = city_turn(cs, nav, clock.ns, clock.ns-age, clock.ns-car_age)
      result = ctrl.update(True, cs, plan, (-3.5, 2.), 0., radar, plan_valid=plan_valid, turn_cue=cue, **kwargs)
    return result

  return cs, nav, plan, radar, tick


@pytest.mark.parametrize("icon,info", [(0x45, -1), (0x44, 12), (0x46, 1), (0x43, 2)])
def test_confirmed_braking_before_a_close_turn_prevents_speed_error_relaunch(approach, icon, info):
  cs, nav, plan, _, tick = approach
  cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnInfo = icon, info
  if icon != 0x45:
    cs.vehicleNaviTurnDistance = 20.
  if info in (1, 2):
    nav.vehicleNaviAtcActive, nav.xDistToTurn, nav.xTurnInfo = True, 20, info
  assert tick(25)[0] == pytest.approx(-.5)
  plan.xState, plan.trafficState, plan.vTargetNow, plan.aTarget = 2, 2, 5.413, -.122
  accel, target, jerk = tick(78)
  assert accel == 0. and target == pytest.approx(-.122) and jerk == 0.
  plan.aTarget = .08
  assert tick(44) == (0., 0., 0.)
  assert tick(78)[0] == 0.
  assert tick()[0] == pytest.approx(.01)
  assert tick(50)[0] == pytest.approx(.337, abs=1e-5)
  plan.vTargetNow, plan.aTarget = cs.vEgo, -2.5
  assert tick()[0] == pytest.approx(-2.5)


@pytest.mark.parametrize("change", [
  "green", "confirmed_go", "mixed", "blocked", "external", "missing_notice", "unconfirmed", "wrong_source",
  "stale", "future", "old_car", "repeat_clock", "gap", "lead", "cut_in", "pedal", "fcw", "wrong_gear",
  "other_turn", "new_distance", "missing_plan", "motorway", "lane_change", "other_limit", "timeout", "roundabout",
])
def test_drop_immediately_and_cannot_resume_on_the_old_approach(approach, change):
  cs, nav, plan, radar, tick = approach
  tick(25)
  plan.xState, plan.vTargetNow, plan.aTarget = 2, 5.413, .08
  assert tick()[0] == 0.
  changes = {
    "green": (plan, "signalObservationColor", 2), "confirmed_go": (plan, "signalAssistAction", 3),
    "mixed": (plan, "signalObservationColor", 3), "blocked": (nav, "vehicleNaviAtcBlocked", True),
    "external": (nav, "externalRouteActive", True), "missing_notice": (cs, "vehicleNaviTurnNoticeSpeedValid", False),
    "unconfirmed": (cs, "vehicleNaviTurnDistanceUnconfirmed", True), "wrong_source": (cs, "vehicleNaviTurnSource", 2),
    "lead": (radar.leadTwo, "status", True), "cut_in": (radar.leadCutInRisk, "status", True), "pedal": (cs, "gasPressed", True),
    "fcw": (plan, "fcw", True), "wrong_gear": (cs, "gearShifter", "unknown"), "other_turn": (cs, "vehicleNaviTurnDisplayType", 0x43),
    "new_distance": (cs, "vehicleNaviTurnNoticeDistance", 30.), "motorway": (cs, "naviMotorway", True),
    "other_limit": (nav, "desiredSource", "hda_bump"), "timeout": (cs, "canTimeout", True), "roundabout": (cs, "naviRoundabout", True),
  }
  if change in changes:
    obj, key, value = changes[change]
    old = getattr(obj, key)
    setattr(obj, key, value)
    if change == "fcw":
      assert tick() == (0., 0., 0.)
    else:
      assert tick()[0] > .30
    setattr(obj, key, old)
  else:
    kw = {"stale": {"age": 200_000_001}, "old_car": {"car_age": 100_000_001}, "future": {"age": -1},
          "repeat_clock": {"dt": 0}, "gap": {"dt": 50_000_001}, "missing_plan": {"plan_valid": False},
          "lane_change": {"lane_changing": True}}
    assert tick(**kw[change])[0] > .30
  if change == "fcw":
    assert tick()[0] == pytest.approx(.009)
    assert tick(39)[0] > .30  # only the FCW release remains, not the previous turn limit
  else:
    assert tick()[0] > .30


def test_passing_warning_rejects_positive_request_even_without_a_usable_turn_clock(approach):
  cs, _, plan, _, tick = approach
  plan.xState, plan.aTarget, plan.vTargetNow = 2, .95, cs.vEgo + .05
  plan.fcw = True
  assert tick(10, plan_valid=False, lane_changing=True) == (0., 0., 0.)
  for invalid in (float("inf"), float("-inf"), float("nan")):
    plan.jTargetNow = invalid
    a, target, jerk = tick(plan_valid=False, lane_changing=True)
    assert a == target == 0.
    assert not math.isfinite(jerk)
  plan.jTargetNow = .35
  plan.vTargetNow = cs.vEgo - 1.2
  assert tick(plan_valid=False, lane_changing=True) == pytest.approx((-.25, 0., 0.), abs=1e-5)
  plan.aTarget, plan.vTargetNow = -2.5, cs.vEgo
  assert tick(plan_valid=False, lane_changing=True)[0] == pytest.approx(-2.5)
  plan.fcw, plan.aTarget = False, .95
  assert tick(lane_changing=True) == pytest.approx((.009, .009, 0.))
  assert tick(49, lane_changing=True)[0] == pytest.approx(.45)
  plan.fcw = True
  assert tick()[0] == 0.
  plan.fcw, plan.aTarget = False, -.5
  assert tick(150)[0] == pytest.approx(-.5)
  plan.aTarget = .05
  assert tick()[0] == pytest.approx(.05)


@pytest.mark.parametrize("icon,info,prior", [(0x45, -1, 2), (0x44, 12, 1)])
@pytest.mark.parametrize("conflict", ["active", "direction", "distance", "held_turn"])
def test_notice_cannot_inherit_another_maneuver(approach, icon, info, prior, conflict):
  cs, nav, plan, _, tick = approach
  cs.vehicleNaviTurnDisplayType, cs.vehicleNaviTurnInfo = icon, info
  if icon == 0x44:
    cs.vehicleNaviTurnDistance = 20.
  tick(25)
  plan.xState, plan.vTargetNow, plan.aTarget = 2, 5.413, .08
  assert tick()[0] == 0.
  nav.vehicleNaviAtcActive = conflict in ("active", "held_turn")
  nav.xTurnInfo = prior if conflict in ("direction", "held_turn") else -1
  nav.xDistToTurn = 100 if conflict in ("distance", "held_turn") else 0
  assert tick()[0] > .3
  nav.vehicleNaviAtcActive, nav.xTurnInfo, nav.xDistToTurn = False, -1, 0
  assert tick()[0] > .3


def test_one_negative_plan_does_not_arm_the_release_hold(approach):
  _, _, plan, _, tick = approach
  plan.aTarget = .2
  tick(25)
  plan.aTarget = -.5
  tick(5)
  plan.xState, plan.vTargetNow, plan.aTarget = 2, 5.413, .08
  assert tick()[0] > .3


def test_no_stop_approach_or_no_confirmed_10_oclock_distance(approach):
  cs, _, plan, _, tick = approach
  plan.xState, plan.vTargetNow, plan.aTarget = 2, 5.413, -.122
  assert tick(100)[0] == pytest.approx(.135, abs=1e-5)
  plan.xState, cs.vehicleNaviTurnNoticeDistance = 3, -1.
  assert tick(100)[0] == pytest.approx(.135, abs=1e-5)
