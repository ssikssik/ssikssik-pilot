import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from opendbc.car import drive_profiles as profiles
from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.tests.test_lane_change_acceleration import load_accel_limiter
from openpilot.selfdrive.controls.tests.test_longcontrol_hyundai_tuning import make_cp


def test_vehicle_table():
  raw = json.loads(Path(profiles.__file__).with_suffix(".json").read_text())
  for name, row in raw.items():
    assert name and profiles.drive_profile(name) == profiles.DriveProfile(**row) != profiles.DriveProfile()
  profile = profiles.drive_profile("KIA_EV4")
  assert profile.turn_brake_guard and profile.require_drive_gear
  assert profile.accel_transitions and profile.poll_live_tracks
  assert profile.early_route_turn and profile.narrow_curve and profile.propulsion_guard and profile.lead_margin
  assert profile.hyundai_angle_damping and profile.hyundai_pass_recovery and profile.hyundai_wrapped_nav
  assert profile.hyundai_steering_release_only
  assert not profiles.drive_profile("KIA_EV6").hyundai_steering_release_only
  assert profile.hyundai_stop_motion and profile.hyundai_lead_restart and profile.closing_merge_coast
  assert profile.prefer_second_lane and profile.lane_clear_s == .8 and profile.route_notice
  assert (profile.lane_change_rise_mps3, profile.ignored_lead_cap_mps2) == (.9, .8)
  gv80 = profiles.drive_profile("GENESIS_GV80")
  assert not gv80.turn_brake_guard and not gv80.require_drive_gear
  assert not gv80.accel_transitions and not gv80.poll_live_tracks
  assert gv80.early_route_turn and gv80.narrow_curve and gv80.propulsion_guard and gv80.lead_margin
  assert gv80.closing_merge_coast and gv80.prefer_second_lane and gv80.lane_clear_s == .8 and gv80.jetlink_handback
  assert (gv80.lane_change_rise_mps3, gv80.ignored_lead_cap_mps2) == (.9, .8)
  assert not (gv80.route_notice or gv80.turn_apex or gv80.hyundai_city_signal or gv80.hyundai_angle_damping or
              gv80.hyundai_pass_recovery or gv80.hyundai_steering_release_only or gv80.hyundai_stop_motion or
              gv80.hyundai_lead_restart or gv80.hyundai_wrapped_nav)


@pytest.mark.parametrize("name", ["", None, "KIA_EV4 ", "kia_ev4", "KIA_EV4_UNKNOWN", "OTHER"])
def test_exact_match_only(name):
  assert profiles.drive_profile(name) == profiles.DriveProfile()


@pytest.mark.parametrize("row", [None, [], {"propulsion_guard": 1}, {"unknown": True}, {"lane_clear_s": True},
                                 {"lane_change_rise_mps3": .5}, {"ignored_lead_cap_mps2": .4}, {"prefer_second_lane": True},
                                 {"hyundai_city_signal": True}, {"lane_clear_s": -1}, {"lane_clear_s": float("nan")}])
def test_invalid_profile_is_disabled(row):
  assert profiles._decode(row) == profiles.DriveProfile()


def register(monkeypatch, **options):
  monkeypatch.setitem(profiles._PROFILES, "TEST_CAR", profiles._decode(options))


def test_another_car_can_use_accel_limits_without_enabling_steering_or_lane_changes(monkeypatch):
  register(monkeypatch, lane_change_rise_mps3=.6, ignored_lead_cap_mps2=.4)
  cp = NS(carFingerprint="TEST_CAR", openpilotLongitudinalControl=True)
  p = NS(CP=cp, mpc=NS(mode="acc", source="cruise"), dt=.05, fcw=False, output_should_stop=False,
         output_a_target=1.2, output_j_target_now=2., output_v_target_now=24.2, a_desired=1.2, _lane_change_accel_releasing=False)
  cs = NS(vEgo=24., gasPressed=False, brakePressed=False)
  state = NS(lane_change_accel_boost=True, lane_change_ignore_lead_active=True)
  limit = load_accel_limiter()
  limit(p, cs, state, .39, False)
  assert p.output_a_target == pytest.approx(.4)
  p.output_a_target = 1.2
  limit(p, cs, state, 0., False)
  assert p.output_a_target == pytest.approx(.03)
  cp.openpilotLongitudinalControl = False
  p.output_a_target = 1.2
  limit(p, cs, state, 0., False)
  assert p.output_a_target == 1.2
  assert not profiles.drive_profile("TEST_CAR").early_route_turn
  assert not DesireHelper(fingerprint="TEST_CAR", has_rear_bsm=True).ev4_lane_checks


def test_another_car_can_use_propulsion_guard_only_with_longitudinal_control(monkeypatch):
  monkeypatch.setattr(longcontrol, 'Params', lambda: NS(get_float=lambda _: -50))
  cp = make_cp()
  cp.carFingerprint = "TEST_CAR"
  assert longcontrol.LongControl(cp).gas_release_lead_guard is None
  register(monkeypatch, propulsion_guard=True)
  assert longcontrol.LongControl(cp).gas_release_lead_guard is not None
  cp.openpilotLongitudinalControl = False
  assert longcontrol.LongControl(cp).gas_release_lead_guard is None


def test_lane_profile_does_not_grant_bsm_or_native_lamp_authority(monkeypatch):
  register(monkeypatch, lane_clear_s=1., prefer_second_lane=True)
  helper = DesireHelper(fingerprint="TEST_CAR", has_rear_bsm=False)
  assert helper.ev4_lane_checks and helper.fork_cancel is not None
  assert not helper.auto_lane_allowed
  assert not helper.drive_profile.hyundai_city_signal
  assert not helper.drive_profile.hyundai_wrapped_nav
  assert not helper.drive_profile.hyundai_angle_damping


def test_unwrapped_nav_lane_profile_uses_sensor_fallback_without_relaxing_wrapped_nav():
  from openpilot.selfdrive.controls.lib.desire_lib.lane_estimator import LanePositionEstimate

  gv80 = DesireHelper(fingerprint="GENESIS_GV80", has_rear_bsm=True)
  ev4 = DesireHelper(fingerprint="KIA_EV4", has_rear_bsm=True)
  cs = NS(canValid=True, vehicleNaviCurrentLane=0, vehicleNaviLaneCount=0, vehicleNaviMappedLaneCount=3,
          vehicleNaviControlledAccessRoad=False, naviMotorway=False, vehicleNaviCurveRoadAllowed=False,
          leftLaneLine=10)
  gv80.lane_position = ev4.lane_position = LanePositionEstimate(current_lane=3, total_lanes=3, confidence=0.82, source="sensor")
  assert gv80._second_lane_position(cs) == (3, 3)
  assert ev4._second_lane_position(cs) == (0, 0)

  gv80.left.lane_available = gv80.left.lane_change_available = True
  ev4.left.lane_available = ev4.left.lane_change_available = True
  assert gv80._overtake_lane_confirmed(cs)
  assert not ev4._overtake_lane_confirmed(cs)

  cs.leftLaneLine = 20  # yellow centerline on ordinary road stays blocked
  assert not gv80._overtake_lane_confirmed(cs)

  # Highway lane 1 estimated by multi-sensor fallback blocks dusk 20/25 overtake toward median.
  cs.vehicleNaviControlledAccessRoad = True
  gv80.lane_position = LanePositionEstimate(current_lane=1, total_lanes=3, confidence=0.80, source="sensor")
  assert not gv80._overtake_lane_confirmed(cs)
  gv80.lane_position = LanePositionEstimate(current_lane=2, total_lanes=3, confidence=0.80, source="sensor")
  assert gv80._overtake_lane_confirmed(cs)

  for confidence, source, lanes in ((0.7, "sensor", 3), (0.9, "sensor", 4), (0.9, "unknown", 3)):
    gv80.lane_position = LanePositionEstimate(current_lane=2, total_lanes=lanes, confidence=confidence, source=source)
    assert not gv80._overtake_lane_confirmed(cs)
