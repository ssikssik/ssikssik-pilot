from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.controls.lib.lead_margin import LeadMargin


class Sample(dict):
  def __init__(self):
    super().__init__(carState=car.CarState.new_message(canValid=True, gearShifter="drive", vEgo=17.),
                     carControl=car.CarControl.new_message(longActive=True),
                     radarState=log.RadarState.new_message(), modelV2=log.ModelDataV2.new_message(),
                     selfdriveState=log.SelfdriveState.new_message(enabled=True, active=True),
                     controlsState=log.ControlsState.new_message())
    self.valid = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, 1_000_000_000)
    self["radarState"].leadOne = {"status": True, "radar": True, "radarTrackId": 3, "dRel": 15., "vRel": -2., "vLead": 15., "yRel": -.2}

  def tick(self, gate, target=-.8, desired=21., enabled=True, minimum=-3.5):
    t = max(self.logMonoTime.values())
    out = gate.apply(self, t, target, desired, enabled, minimum)
    self.logMonoTime = dict.fromkeys(self, t + 50_000_000)
    return out


def test_no_extra_ramp_when_the_planner_is_already_increasing_braking():
  s, g = Sample(), LeadMargin()
  for _ in range(10):
    s.tick(g)
  assert s.tick(g, target=-.83) == -.83
  # Only .0015 of the upstream .0175 m/s² step remains after a .016 base change.
  assert s.tick(g, target=-.846) == pytest.approx(-.8475)
  assert s.tick(g, target=-1.) == pytest.approx(-1.0015)
  assert s.tick(g, target=-1., enabled=False) == -1.


def test_same_radar_confirmation_ramp_release_and_limits():
  s, g = Sample(), LeadMargin()
  for _ in range(10):
    assert s.tick(g) == -.8
  assert s.tick(g) == pytest.approx(-.8035)
  for _ in range(30):
    s.tick(g)
  assert s.tick(g) == pytest.approx(-.89)
  assert s.tick(g, desired=14.) == pytest.approx(-.8845)
  assert s.tick(g, minimum=-.85) == pytest.approx(-.85)
  assert s.tick(g) == pytest.approx(-.8535)
  assert s.tick(g, target=-2.2) == -2.2
  assert s.tick(g, target=.1) == .1
  assert s.tick(g, enabled=False) == -.8 and g.track == -1


@pytest.mark.parametrize("key", ["carState", "radarState", "controlsState", "carControl", "selfdriveState", "modelV2"])
@pytest.mark.parametrize("fault", ["invalid", "stale", "future"])
def test_missing_freshness_immediately_clears_trim(key, fault):
  s, g = Sample(), LeadMargin()
  for _ in range(15):
    s.tick(g)
  assert g.trim > 0.
  t = s.logMonoTime[key]
  s.valid[key] = fault != "invalid"
  s.logMonoTime[key] += {"stale": -150_000_000, "future": 1, "invalid": 0}[fault]
  assert g.apply(s, t, -.8, 21., True, -2.) == -.8
  assert g.track == -1 and g.trim == 0.


@pytest.mark.parametrize("service,attr,value", [
  ("carState", "canValid", False), ("carState", "vehicleSensorsInvalid", True), ("carState", "canTimeout", True),
  ("carState", "gearShifter", "reverse"), ("carState", "gasPressed", True), ("carState", "brakePressed", True),
  ("carState", "leftBlinker", True), ("carState", "rightBlinker", True), ("carState", "standstill", True),
  ("carState", "parkingBrake", True), ("carState", "brakeHoldActive", True), ("carState", "vEgo", 22.),
  ("carState", "doorOpen", True), ("carState", "seatbeltUnlatched", True), ("carState", "softHoldActive", 1),
  ("carControl", "longActive", False), ("carControl", "actuators.parallaxActive", True),
  ("selfdriveState", "enabled", False), ("selfdriveState", "active", False), ("selfdriveState", "experimentalMode", True),
  ("radarState", "leadOne.radar", False), ("radarState", "leadOne.radarTrackId", 11),
  ("radarState", "leadOne.vLead", 0.), ("radarState", "leadOne.dRel", float("nan")),
  ("radarState", "leadOne.yRel", 1.3), ("radarState", "leadOne.vRel", -17.),
  ("radarState", "radarErrors.radarFault", True), ("radarState", "leadCutInRisk.status", True),
  ("radarState", "closingMerge", True),
])
def test_driver_control_health_and_target_changes(service, attr, value):
  s, g = Sample(), LeadMargin()
  for _ in range(16):
    s.tick(g)
  assert g.trim > 0.
  obj = s[service]
  if "." in attr:
    parent, attr = attr.split(".")
    obj = getattr(obj, parent)
  setattr(obj, attr, value)
  assert s.tick(g) == -.8 and g.trim == 0.


@pytest.mark.parametrize("change", [{"vRel": -.2}, {"dRel": 20.75}, {"status": False}, {"dRel": 55.}, {"radarTrackId": -1}])
def test_no_request_outside_deficit_or_closing(change):
  g = LeadMargin()
  lead = NS(**dict({"status": True, "radar": True, "radarTrackId": 1, "dRel": 15., "vRel": -2., "yRel": 0., "vLead": 15.}, **change))
  for i in range(30):
    assert g.step((i+1)*50_000_000, -.8, lead, 17., 21., -2.) == -.8


def test_repeated_radar_does_not_charge_and_gaps_reset():
  s, g = Sample(), LeadMargin()
  lead = s["radarState"].leadOne
  for _ in range(15):
    s.tick(g)
  t, trim = g.last, g.trim
  for _ in range(30):
    assert g.step(t, -.8, lead, 17., 21., -2.) == -.8 - trim
  assert g.step(t + 150_000_001, -.8, lead, 17., 21., -2.) == -.8
  assert g.step(t, -.8, lead, 17., 21., -2.) == -.8 and g.first == t
  assert g.step(t, -.8, lead, 17., 21., float("nan")) == -.8 and g.track == -1


@pytest.mark.parametrize("lateral,target,expected", [(0., -.08, -.10), (.9, -.8, -.845), (-.9, -.8, -.845), (1.19, -.8, -.8015)])
def test_ev4_limits_small_targets_and_tapers_before_lane_loss(lateral, target, expected):
  s, g = Sample(), LeadMargin()
  for _ in range(40):
    s.tick(g)
  s["radarState"].leadOne.yRel = lateral
  assert s.tick(g, target=target) == pytest.approx(expected)
  assert s.tick(g, enabled=False, target=target) == target
