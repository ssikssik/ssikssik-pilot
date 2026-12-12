from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.lead2_predecel import (
  LEAD2_MAX_ACCEL_LIMIT,
  LEAD2_MAX_ACCEL_STEP,
  LEAD2_MAX_T_FOLLOW_ADD_S,
  LEAD2_MIN_ACCEL_LIMIT,
  LEAD2_MIN_T_FOLLOW_ADD_S,
  Lead2PreDecelTracker,
  apply_lead2_predecel_accel_limit,
)


def _lead(d_rel=35.0, y_rel=0.0, v_lead=18.0, a_lead=0.0, status=True):
  return SimpleNamespace(
    status=status,
    dRel=d_rel,
    yRel=y_rel,
    vLead=v_lead,
    vLeadK=v_lead,
    aLead=a_lead,
    aLeadK=a_lead,
  )


def _pt(
  d_rel=75.0,
  y_rel=0.0,
  v_rel=0.0,
  a_rel=0.0,
  src="frontRadar",
  track_id=10,
):
  return SimpleNamespace(
    radarSource=src,
    trackId=track_id,
    dRel=d_rel,
    yRel=y_rel,
    vRel=v_rel,
    aRel=a_rel,
  )


def _tracks(*pts):
  return SimpleNamespace(points=list(pts))


def _model(xs=(0.0, 50.0, 100.0, 150.0), ys=(0.0, 0.0, 0.0, 0.0)):
  return SimpleNamespace(position=SimpleNamespace(x=list(xs), y=list(ys)))


def _step(
  tracker: Lead2PreDecelTracker,
  t_s: float,
  pts=(),
  *,
  enabled=True,
  reset_state=False,
  dt=0.05,
  v_ego=18.0,
  a_ego=0.0,
  gas_pressed=False,
  blinker_active=False,
  lane_change_active=False,
  lead_one=None,
  model_msg=None,
):
  return tracker.update(
    enabled=enabled,
    reset_state=reset_state,
    dt=dt,
    v_ego=v_ego,
    a_ego=a_ego,
    gas_pressed=gas_pressed,
    blinker_active=blinker_active,
    lane_change_active=lane_change_active,
    lead_one=_lead() if lead_one is None else lead_one,
    live_tracks=_tracks(*pts),
    live_tracks_ns=int(round(t_s * 1e9)),
    model_msg=_model() if model_msg is None else model_msg,
  )


def _prime_and_brake(tracker: Lead2PreDecelTracker, *, start_t=10.0, a_l2=-2.2, y_rel=0.0, l1_y=0.0, model_msg=None):
  # 0.55 s steady cruising at 18 m/s (>= 0.40 s moving history)
  t = start_t
  v_ego = 18.0
  v_l2 = 18.0
  lead_one = _lead(d_rel=35.0, y_rel=l1_y, v_lead=18.0, a_lead=0.0)
  for _ in range(12):
    d = _step(
      tracker, t, [_pt(d_rel=75.0, y_rel=y_rel, v_rel=v_l2 - v_ego, a_rel=0.0)],
      v_ego=v_ego, lead_one=lead_one, model_msg=model_msg,
    )
    assert not d.active
    t += 0.05

  # Now brake sharply for 0.60 s
  last = None
  for _ in range(12):
    v_l2 = max(0.0, v_l2 + a_l2 * 0.05)
    last = _step(
      tracker, t, [_pt(d_rel=72.0, y_rel=y_rel, v_rel=v_l2 - v_ego, a_rel=a_l2)],
      v_ego=v_ego, lead_one=lead_one, model_msg=model_msg,
    )
    t += 0.05
  return last, t


def test_moving_then_braking_l2_activates_with_bounded_gentle_response():
  tracker = Lead2PreDecelTracker()
  decision, _ = _prime_and_brake(tracker, a_l2=-2.2)

  assert decision.active
  assert not decision.holding
  assert decision.accel_limit is not None
  assert LEAD2_MIN_ACCEL_LIMIT <= decision.accel_limit <= LEAD2_MAX_ACCEL_LIMIT
  assert 0.0 < decision.t_follow_offset <= LEAD2_MAX_T_FOLLOW_ADD_S
  assert decision.a_lead == pytest.approx(-2.2)


def test_stationary_clutter_never_triggers():
  tracker = Lead2PreDecelTracker()
  t = 10.0
  for i in range(40):
    # Stationary object (v_lead = 0 m/s -> v_rel = -18 m/s) with fake negative aRel
    d = _step(
      tracker, t,
      [_pt(d_rel=75.0 - 0.5 * i, v_rel=-18.0 - 0.1 * i, a_rel=-3.0, track_id=99)],
      v_ego=18.0,
    )
    assert not d.active
    assert d.accel_limit is None
    assert d.t_follow_offset == 0.0
    t += 0.05


def test_arel_spike_without_velocity_drop_is_rejected():
  tracker = Lead2PreDecelTracker()
  t = 10.0
  for _ in range(12):
    _step(tracker, t, [_pt(v_rel=-1.0, a_rel=0.0)], v_ego=18.0)
    t += 0.05

  # Constant velocity (dv/dt == 0) despite noisy aRel == -2.5
  for _ in range(15):
    d = _step(tracker, t, [_pt(v_rel=-1.0, a_rel=-2.5)], v_ego=18.0)
    assert not d.active
    t += 0.05


def test_ego_accelerating_while_l2_cruises_does_not_false_trigger():
  tracker = Lead2PreDecelTracker()
  t = 10.0
  v_ego = 16.0
  v_l2 = 16.0
  for _ in range(12):
    _step(tracker, t, [_pt(v_rel=0.0, a_rel=0.0)], v_ego=v_ego, a_ego=0.0)
    t += 0.05

  # Ego accelerates at +1.8 m/s^2 while L2 holds constant speed -> aRel == -1.8, physical aL2 == 0.0
  for _ in range(15):
    v_ego += 1.8 * 0.05
    d = _step(
      tracker, t,
      [_pt(v_rel=v_l2 - v_ego, a_rel=-1.8)],
      v_ego=v_ego,
      a_ego=1.8,
      lead_one=_lead(v_lead=v_ego, a_lead=1.8),
    )
    assert not d.active
    t += 0.05


def test_curved_road_dpath_sign_matches_model_right_positive_and_radar_left_positive():
  # Right-curving road: modelV2.position.y is +right (+3.0 m at 75 m), radar yRel is +left (-3.0 m)
  curve_model = _model(xs=(0.0, 35.0, 75.0, 120.0), ys=(0.0, 1.0, 3.0, 6.0))

  tracker_in_lane = Lead2PreDecelTracker()
  decision_in_lane, _ = _prime_and_brake(
    tracker_in_lane, y_rel=-3.0, l1_y=-2.2, model_msg=curve_model,
  )
  assert decision_in_lane.active

  # Adjacent lane on the opposite side (yRel = +3.0 -> dPath = +6.0 m) must be rejected
  tracker_adj = Lead2PreDecelTracker()
  decision_adj, _ = _prime_and_brake(
    tracker_adj, y_rel=3.0, l1_y=2.2, model_msg=curve_model,
  )
  assert not decision_adj.active


def test_scc_source_and_diverging_faster_l2_are_ignored():
  tracker_scc = Lead2PreDecelTracker()
  t = 10.0
  v_l2 = 18.0
  for _ in range(12):
    _step(tracker_scc, t, [_pt(src="scc", v_rel=0.0, a_rel=0.0)])
    t += 0.05
  for _ in range(12):
    v_l2 -= 2.5 * 0.05
    d = _step(tracker_scc, t, [_pt(src="scc", v_rel=v_l2 - 18.0, a_rel=-2.5)])
    assert not d.active
    t += 0.05

  # L2 much faster than L1 (24 m/s vs 18 m/s) -> diverging, not converging
  tracker_fast = Lead2PreDecelTracker()
  t = 10.0
  v_l2 = 26.0
  for _ in range(12):
    _step(tracker_fast, t, [_pt(v_rel=v_l2 - 18.0, a_rel=0.0)])
    t += 0.05
  for _ in range(12):
    v_l2 -= 1.8 * 0.05
    d = _step(tracker_fast, t, [_pt(v_rel=v_l2 - 18.0, a_rel=-1.8)])
    assert not d.active
    t += 0.05


@pytest.mark.parametrize("override_kwargs", [
  {"gas_pressed": True},
  {"blinker_active": True},
  {"lane_change_active": True},
  {"v_ego": 25.0 / 3.6},
  {"lead_one": _lead(status=False)},
  {"reset_state": True},
  {"enabled": False},
])
def test_immediate_release_on_driver_override_or_ineligible_state(override_kwargs):
  tracker = Lead2PreDecelTracker()
  active_decision, t = _prime_and_brake(tracker)
  assert active_decision.active
  prev_tf = active_decision.t_follow_offset

  released = _step(tracker, t, [_pt(v_rel=-4.0, a_rel=-2.5)], **override_kwargs)
  assert not released.active
  assert released.accel_limit is None
  assert released.t_follow_offset <= prev_tf


def test_brief_occlusion_hold_and_early_release_when_l1_accelerates_away():
  tracker = Lead2PreDecelTracker()
  active_decision, t = _prime_and_brake(tracker)
  assert active_decision.active

  # L2 transiently occluded by L1 -> holds gently
  held = _step(tracker, t, [])
  assert held.active
  assert held.holding
  assert held.accel_limit is not None

  # Early release if L1 accelerates cleanly away
  released = _step(
    tracker, t + 0.05, [],
    v_ego=18.0,
    lead_one=_lead(d_rel=40.0, v_lead=20.5, a_lead=0.9),
  )
  assert not released.active
  assert released.accel_limit is None

  # Separate run: hold expires naturally after 1.0 s
  tracker2 = Lead2PreDecelTracker()
  _, t2 = _prime_and_brake(tracker2)
  for _ in range(25):
    last = _step(tracker2, t2, [])
    t2 += 0.05
  assert not last.active
  assert last.accel_limit is None


def test_duplicate_timestamp_does_not_double_count_history_or_debounce():
  tracker = Lead2PreDecelTracker()
  # Repeat identical live_tracks_ns 20 times -> moving_s must stay 0.0
  for _ in range(20):
    d = _step(tracker, 10.0, [_pt(v_rel=-2.0, a_rel=-2.5)])
    assert not d.active


def test_leaving_lane_gate_decays_braking_debounce():
  tracker = Lead2PreDecelTracker()
  t = 10.0
  v_l2 = 18.0
  for _ in range(12):
    _step(tracker, t, [_pt(v_rel=0.0, a_rel=0.0)])
    t += 0.05

  # 4 frames braking in-lane (0.20 s < 0.25 s debounce)
  for _ in range(4):
    v_l2 -= 2.2 * 0.05
    d = _step(tracker, t, [_pt(y_rel=0.0, v_rel=v_l2 - 18.0, a_rel=-2.2)])
    assert not d.active
    t += 0.05

  # Moves into adjacent lane for 0.20 s -> braking_s decays back toward 0
  for _ in range(4):
    v_l2 -= 2.2 * 0.05
    d = _step(tracker, t, [_pt(y_rel=3.5, v_rel=v_l2 - 18.0, a_rel=-2.2)])
    assert not d.active
    t += 0.05

  # Returning for a single frame (0.05 s) must not immediately trigger
  v_l2 -= 2.2 * 0.05
  d = _step(tracker, t, [_pt(y_rel=0.0, v_rel=v_l2 - 18.0, a_rel=-2.2)])
  assert not d.active


def test_apply_lead2_predecel_accel_limit_bounds_step_and_never_relaxes_tighter_limit():
  assert apply_lead2_predecel_accel_limit(1.5, 0.5, None) == pytest.approx(1.5)
  # Smooth step down from a_desired=0.5 toward -0.10 by at most LEAD2_MAX_ACCEL_STEP
  assert apply_lead2_predecel_accel_limit(1.5, 0.5, -0.10) == pytest.approx(0.5 - LEAD2_MAX_ACCEL_STEP)
  # Must NOT relax an already tighter limit (e.g. cut-in predecel at -0.15)
  assert apply_lead2_predecel_accel_limit(-0.15, 0.0, 0.05) == pytest.approx(-0.15)
  assert apply_lead2_predecel_accel_limit(-0.15, 0.0, -0.25) == pytest.approx(-0.15)
  # When already braking below the cap, keeps the cap at predecel_limit
  assert apply_lead2_predecel_accel_limit(1.5, -0.5, 0.05) == pytest.approx(0.05)
  assert LEAD2_MIN_T_FOLLOW_ADD_S < LEAD2_MAX_T_FOLLOW_ADD_S
