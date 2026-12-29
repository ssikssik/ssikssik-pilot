"""Execute the production MPC update with a recording solver on Windows too."""

import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_cutout import cutout_obstacle_relief
from openpilot.selfdrive.controls.lib.longitudinal_gap_recovery import LeadGapState, gap_reference, displayed_follow_distance
from openpilot.selfdrive.controls.lib.longitudinal_braking_gap import LeadComfortState, braking_gap_reference, comfort_path_has_reserve
from openpilot.selfdrive.ssikssik.radar_motion.lane_change_gap import GapLead, LaneChangeGapPlan
from openpilot.selfdrive.controls.lib.longitudinal_preview import (
  LEAD_RELEASE_A_CHANGE_FACTOR, LEAD_RELEASE_JERK_FACTOR, LeadAccelResponseState, get_lead_accel_mpc_request, lead_release_strength,
)
from openpilot.selfdrive.ssikssik.traffic_stop import get_traffic_stop_distance_adjust, get_traffic_stop_obstacle_distance


def run_update(*, confidence=0., mode="acc", reset=False, enabled=True, second_distance=100., stop_x=1000., lane_change=None, selected_status=True,
               lead_tau=None, jerk_factor=1., comfort_brake=2.5, t_follow=1.45, lc_boost=False, lc_ignore_lead=False,
               v_cruise=20., navi_decel=False, restore_follow=False, force_decel=False, tesla_stop=None,
               lead_fields=None, second_status=None, radar_fields=None, plan_fields=None, boundary_allowed=True, track_frames=0):
  path = Path(__file__).resolve().parents[2] / "controls/lib/longitudinal_mpc_lib/long_mpc.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  mpc = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "LongitudinalMpc")
  methods = [node for node in mpc.body if isinstance(node, ast.FunctionDef)
             and node.name in ("update", "update_predicted_danger_margin", "process_lead", "extrapolate_lead", "set_weights")]
  fcw = [node for node in tree.body if isinstance(node, ast.ClassDef) and node.name in ("_FcwLead", "FcwBoundary")]
  helpers = [node for node in tree.body if isinstance(node, ast.FunctionDef)
             and node.name in ("get_stopped_equivalence_factor", "get_safe_obstacle_distance", "desired_follow_distance", "get_a_change_cost",
                               "_navi_cruise_boundary")]
  times = np.array([10.*(i/12)**2 for i in range(13)])
  namespace = {"np": np, "math": math, "log": NS(LongitudinalPersonality=NS(standard=1)),
                   "COMFORT_BRAKE": 2.5, "STOP_DISTANCE": 6., "ACCEL_MIN": -3.5, "N": 12,
                   "T_IDXS": times, "T_IDXS_LST": times.tolist(), "T_DIFFS": np.diff(times, prepend=0.),
                   "FCW_IDXS": times<5., "PRED_DANGER_IDXS": (times>.2)&(times<3.),
                   "SOURCES": ["lead0", "lead1", "cruise", "e2e"], "LEAD_DANGER_FACTOR": .8,
                   "A_CHANGE_COST_STARTING": 10., "COST_E_DIM": 5, "CRASH_DISTANCE": .25,
                   "A_CHANGE_COST": 200., "X_EGO_OBSTACLE_COST": 5.,
                   "X_EGO_COST": 0., "V_EGO_COST": 0., "A_EGO_COST": 0.,
                   "LIMIT_COST": 1e6, "DANGER_ZONE_COST": 100., "LEAD_ACCEL_TAU": 1.5,
                   "LEAD_ACCEL_MIN_TRACK_FRAMES": 3,
                   "gap_reference": gap_reference, "displayed_follow_distance": displayed_follow_distance,
                   "braking_gap_reference": braking_gap_reference,
                   "comfort_path_has_reserve": comfort_path_has_reserve,
                   "get_lead_accel_mpc_request": get_lead_accel_mpc_request,
                   "lead_release_strength": lead_release_strength,
                   "LEAD_RELEASE_A_CHANGE_FACTOR": LEAD_RELEASE_A_CHANGE_FACTOR,
                   "LEAD_RELEASE_JERK_FACTOR": LEAD_RELEASE_JERK_FACTOR,
                   "get_traffic_stop_distance_adjust": get_traffic_stop_distance_adjust,
                   "get_traffic_stop_obstacle_distance": get_traffic_stop_obstacle_distance,
                   "cutout_obstacle_relief": cutout_obstacle_relief, "LaneChangeGapPlan": LaneChangeGapPlan}
  jerk_cost = next(node for node in tree.body if isinstance(node, ast.Assign)
                   and any(isinstance(target, ast.Name) and target.id == 'J_EGO_COST' for target in node.targets))
  lc_boost_constants = [node for node in tree.body if isinstance(node, ast.Assign)
                        and any(isinstance(target, ast.Name) and target.id.startswith(('LC_BOOST_', 'NAVI_DECEL_')) for target in node.targets)]
  exec(compile(ast.Module(body=[jerk_cost]+lc_boost_constants+fcw+helpers+methods, type_ignores=[]), str(path), "exec"), namespace)
  lead = NS(status=selected_status, radar=True, radarTrackId=50, dRel=25., vRel=-1., vLead=14.,
            aLeadK=-.5 if lead_tau is None else -2., aLeadTau=1.5 if lead_tau is None else lead_tau,
            modelProb=.99, cutOutTime=1., cutOutConfidence=confidence)
  second = NS(**(vars(lead) | {"dRel": second_distance, "radarTrackId": 51, "cutOutConfidence": 0.}))
  if second_status is not None:
    second.status = second_status
  vars(lead).update(lead_fields or {})
  radar = NS(leadOne=lead, leadTwo=second, closingMerge=False, leadCutInRisk=NS(status=False), leadsCutIn=[],
             radarErrors=NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False))
  vars(radar).update(radar_fields or {})
  ssikssik = NS(comfort_brake=comfort_brake, stop_distance=6., v_cruise=v_cruise, stop_dist=stop_x, mode=mode, myDrivingMode=3,
              trafficStopDistanceAdjust=0., trafficStopModelLeadOffset=0., leadAccelResponse=0,
              get_T_FOLLOW=lambda *a, **kw:t_follow, jerk_factor=jerk_factor, lane_change_accel_boost=lc_boost,
              lane_change_ignore_lead_active=lc_ignore_lead, navi_decel_active=navi_decel, lane_change_restore_follow=restore_follow)
  ssikssik.prepare_control_active = ssikssik.lane_change_active = False
  ssikssik.signal_observation_color = 0
  ssikssik.lane_change_gap = LaneChangeGapPlan()
  vars(ssikssik).update(plan_fields or {})
  if lane_change is not None:
    ssikssik.lane_change_gap = lane_change
    ssikssik.dynamicTFollowLC = .9
  self = NS(dt=.05, lead_response_state=LeadAccelResponseState(), x0=np.array([0., 15., 0.]), source="lead0", mode=mode, max_a=1.5, cruise_min_a=-1.2,
            fcw_boundary=namespace["FcwBoundary"](),
            lead_gap_states=(LeadGapState(), LeadGapState()), lead_gap_margins=np.zeros((13,2)),
            lead_comfort_states=(LeadComfortState(), LeadComfortState()),
            params=np.zeros((13,8)), prev_a=np.zeros(13), yref=np.zeros((13,6)),
            solver=NS(set=lambda *a:None), set_weights=lambda *a,**kw:None, crash_cnt=0, solution_status=0,
            x_sol=np.column_stack([15.*times, np.full(13,15.), np.zeros(13)]), run=lambda:None)
  def process_lead(l):
    distance, speed = (l.dRel, l.vLead) if l.status else (50., 25.)
    return np.column_stack([distance + speed * times, np.full(13, speed)]), speed
  self.process_lead = process_lead
  self.weight_calls = []
  self.set_cost_weights = lambda *args:self.weight_calls.append(args)
  self.set_weights = lambda *args, **kwargs:namespace['set_weights'](self, *args, **kwargs)
  if lead_tau is not None:
    self.extrapolate_lead = namespace['extrapolate_lead']
    self.process_lead = lambda lead:namespace['process_lead'](self, lead)
  self.update_predicted_danger_margin=lambda *a:namespace["update_predicted_danger_margin"](self,*a)
  arrays=[np.zeros(13) for _ in range(4)]
  namespace["update"](self, ssikssik, reset, radar, v_cruise, *arrays, cutout_relief_enabled=enabled,
                      force_decel=force_decel, tesla_stop_distance=tesla_stop, navi_boundary_allowed=boundary_allowed,
                      lead_track_frames=(track_frames, 0))
  return self, times


@pytest.mark.parametrize('jerk_factor,comfort_brake,t_follow', [(.5, 2., .9), (1., 2.5, 1.45), (2., 3., 2.)])
def test_faster_lead_decay_attack_changes_obstacle_not_configured_comfort(jerk_factor, comfort_brake, t_follow):
  from openpilot.selfdrive.ssikssik.radar_motion.lead_dynamics import LeadAccelTau

  state = LeadAccelTau()
  for i in range(6):
    state.update(-2., -4., i * .05)
  settings = {'jerk_factor': jerk_factor, 'comfort_brake': comfort_brake, 't_follow': t_follow, 'enabled': False}
  baseline, _ = run_update(lead_tau=1.5 * .9**6, **settings)
  changed, _ = run_update(lead_tau=state.tau, **settings)
  # Execute production obstacle extrapolation and the MPC update/weight code.
  # The recording solver cannot establish closed-loop braking or ride comfort.
  assert np.any(changed.params[:,2] < baseline.params[:,2])
  assert np.all(changed.params[:,2] <= baseline.params[:,2])
  np.testing.assert_array_equal(changed.params[:,[0,1,3,4,5,6,7]], baseline.params[:,[0,1,3,4,5,6,7]])
  assert changed.weight_calls == baseline.weight_calls
  assert changed.a_change_cost == baseline.a_change_cost
  assert changed.jerk_cost_factor == baseline.jerk_cost_factor


def test_lane_change_metadata_never_adds_a_braking_obstacle():
  target = GapLead(70, 8., -3.5, -5., 10., -1.)
  changed, _ = run_update(lane_change=LaneChangeGapPlan(True, 50, (target,)))
  baseline, _ = run_update()
  np.testing.assert_array_equal(changed.params, baseline.params)
  assert changed.source == baseline.source


def test_lane_change_never_stacks_old_cutout_relief():
  baseline, _ = run_update(lane_change=LaneChangeGapPlan(active=True))
  changed, _ = run_update(confidence=1., lane_change=LaneChangeGapPlan(active=True))
  np.testing.assert_array_equal(changed.params, baseline.params)


@pytest.mark.parametrize('kwargs', [{}, {'second_distance': 10.}, {'stop_x': 5.}, {'selected_status': False}])
def test_restore_follow_keeps_both_leads_and_stop_and_disables_boost(kwargs):
  baseline, _ = run_update(**kwargs)
  for ignore in (True, False):
    guarded, _ = run_update(**kwargs, confidence=1., lc_boost=True, lc_ignore_lead=ignore, restore_follow=True)
    np.testing.assert_array_equal(guarded.params, baseline.params)
    assert guarded.source == baseline.source
    assert not guarded.lane_change_boost
    assert guarded.a_change_cost == baseline.a_change_cost


def test_acc_changes_only_post_clearance_obstacle_and_keeps_collision_diagnostics():
  baseline, times = run_update()
  changed, _ = run_update(confidence=1.)
  np.testing.assert_array_equal(changed.params[times<=1.3], baseline.params[times<=1.3])
  assert np.any(changed.params[:,2] > baseline.params[:,2])
  np.testing.assert_array_equal(changed.params[:,[0,1,3,4,5,6,7]], baseline.params[:,[0,1,3,4,5,6,7]])
  assert changed.predicted_danger_margin == baseline.predicted_danger_margin
  assert changed.crash_cnt == baseline.crash_cnt


@pytest.mark.parametrize("kwargs", ({"mode": "blended"}, {"reset": True}, {"enabled": False}, {"second_distance": 10.}, {"stop_x": 5.}))
def test_other_obstacles_modes_and_disengagement_keep_control(kwargs):
  baseline, _ = run_update(**kwargs)
  changed, _ = run_update(confidence=1., **kwargs)
  np.testing.assert_array_equal(changed.params, baseline.params)


@pytest.mark.parametrize("gas,reset,force,stop,expected", ((False, False, False, False, True),
  (True, False, False, False, False), (False, True, False, False, False),
  (False, False, True, False, False), (False, False, False, True, False)))
def test_planner_blocks_relief_on_override_or_stopping(gas, reset, force, stop, expected):
  path = Path(__file__).resolve().parents[2] / "controls/lib/longitudinal_planner.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  expression = next(node.value for node in ast.walk(tree) if isinstance(node, ast.keyword) and node.arg == "cutout_relief_enabled")
  assert eval(compile(ast.Expression(expression), str(path), "eval"), {
    "reset_state": reset, "sm": {"carState": NS(gasPressed=gas)}, "force_slow_decel": force,
    "self": NS(output_should_stop=stop)}) == expected


@pytest.mark.parametrize("target", [
  GapLead(54, .024222489, -5.1492157, -22.24, 4.962929, 0.),
  GapLead(34, 12.730197, -5.1194372, -25.89, .2098045, 2.379832),
  GapLead(32, 14.815691, -5.0282063, -25.91, .1125565, 1.579011),
  GapLead(50, 13.482925, -5.2167411, -25.70, .0661392, 2.278994),
])
def test_recorded_roadside_returns_cannot_brake_without_selected_leads(target):
  # Recorded incident values, including near-zero longitudinal range and
  # stationary returns five metres to the right. Metadata cannot inject them.
  actual, _ = run_update(selected_status=False, lane_change=LaneChangeGapPlan(active=True, targets=(target,)))
  expected, _ = run_update(selected_status=False)
  np.testing.assert_array_equal(actual.params, expected.params)
  assert actual.source == expected.source == 'cruise'


@pytest.mark.parametrize('lead_present,boost,enabled,expected', [
  (False, True, True, True),    # cruise source after the handoff: faster ramp
  (False, False, True, False),  # setting off
  (False, True, False, False),  # gas / reset / stopping blocks
  (True, True, True, False),    # still following the departing lead without credit
])
def test_lane_change_boost_lowers_only_smoothing_costs(lead_present, boost, enabled, expected):
  mpc, _ = run_update(selected_status=lead_present, lc_boost=boost, enabled=enabled)
  base, _ = run_update(selected_status=lead_present, lc_boost=False, enabled=enabled)
  assert mpc.lane_change_boost == expected
  weights, constraints = mpc.weight_calls[-1]
  base_weights, base_constraints = base.weight_calls[-1]
  assert list(constraints) == list(base_constraints)
  assert list(weights[:4]) == list(base_weights[:4])  # obstacle/state costs untouched
  if expected:
    assert weights[4] == pytest.approx(base_weights[4] * 0.15)
    assert weights[5] == pytest.approx(base_weights[5] * 0.35)
  else:
    assert list(weights) == list(base_weights)
  assert np.array_equal(mpc.params[:, 2], base.params[:, 2])  # obstacles identical


def test_lane_change_ignore_lead_releases_lead0_and_keeps_lead1_and_stop():
  # With a close leadOne (25 m), normal mode follows lead0; ignore-lead releases lead0 so cruise wins + boost activates.
  base, _ = run_update(selected_status=True, lc_boost=True, lc_ignore_lead=False)
  ign, _ = run_update(selected_status=True, lc_boost=True, lc_ignore_lead=True)
  assert base.source == 'lead0'
  assert ign.source == 'cruise'
  assert ign.lane_change_boost is True
  assert np.all(ign.params[:, 2] > base.params[:, 2])

  # Even with ignore-lead active, a closer leadTwo (lead1) or stop obstacle still constrains the MPC.
  ign_l2, _ = run_update(selected_status=True, second_distance=20., lc_boost=True, lc_ignore_lead=True)
  assert ign_l2.source == 'lead1'
  ign_stop, _ = run_update(selected_status=True, stop_x=15., lc_boost=True, lc_ignore_lead=True)
  assert ign_stop.source == 'e2e'


@pytest.mark.parametrize('v_cruise,navi_decel,lead_present,expected', [
  (12.0, True, False, True),    # cruise slowing for camera/bump: boost tracking
  (12.0, False, False, False),  # ordinary cruise decel: unchanged
  (15.0, True, False, False),   # already at target speed: no boost
  (12.0, True, True, False),    # lead0 closer than cruise: lead owns braking
])
def test_navi_decel_boost_sharpens_cruise_obstacle_tracking_only_while_slowing(v_cruise, navi_decel, lead_present, expected):
  mpc, _ = run_update(selected_status=lead_present, v_cruise=v_cruise, navi_decel=navi_decel)
  base, _ = run_update(selected_status=lead_present, v_cruise=v_cruise, navi_decel=False)
  assert mpc.navi_decel_boost is expected
  weights, constraints = mpc.weight_calls[-1]
  base_weights, base_constraints = base.weight_calls[-1]
  assert list(constraints) == list(base_constraints)
  if expected:
    assert weights[0] == pytest.approx(base_weights[0] * 3.5)
    assert weights[4] == pytest.approx(base_weights[4] * 0.15)
    assert weights[5] == pytest.approx(base_weights[5] * 0.35)
  else:
    assert list(weights) == list(base_weights)


def _nav_lead(distance=43.35, navi_decel=True, lead_fields=None, second_status=False, track_frames=3, **kwargs):
  # 15 m/s ego, 1.45 s, 6 m stop. Cruise obstacle 72.75 m, lead adds 30.0 (old) or 28.8 m.
  return run_update(v_cruise=12., navi_decel=navi_decel, second_status=second_status, track_frames=track_frames,
                    lead_fields={'dRel': distance, 'vLead': 12., 'vRel': -3.} | (lead_fields or {}), **kwargs)[0]


@pytest.mark.parametrize('distance,source,boost', [
  (42., 'lead0', False), (42.75, 'lead0', False), (42.7501, 'lead0', True),
  (43.35, 'lead0', True), (43.95, 'lead0', True), (44., 'cruise', True),
])
def test_navigation_boundary_changes_cost_only(distance, source, boost):
  ordinary = _nav_lead(distance, navi_decel=False)
  actual = _nav_lead(distance)
  assert actual.source == ordinary.source == source
  assert actual.navi_decel_boost is boost
  np.testing.assert_array_equal(actual.params, ordinary.params)
  np.testing.assert_array_equal(actual.base_desired_distances, ordinary.base_desired_distances)
  assert actual.base_desired_distances[0] == pytest.approx(72.75 - 28.8)
  assert actual.weight_calls == _nav_lead(44., navi_decel=boost).weight_calls


@pytest.mark.parametrize('kwargs', [
  {'enabled': False}, {'reset': True}, {'mode': 'blended'}, {'force_decel': True}, {'tesla_stop': 100.},
  {'boundary_allowed': False}, {'track_frames': 1}, {'track_frames': 2},
  {'stop_x': 90.}, {'second_status': True}, {'second_status': True, 'second_distance': 15.},
  {'lead_fields': {'radar': False}}, {'lead_fields': {'radarTrackId': -1}}, {'lead_fields': {'vRel': math.nan}},
  {'radar_fields': {'radarErrors': NS(canError=True)}}, {'radar_fields': {'closingMerge': True}},
  {'radar_fields': {'leadsCutIn': [NS()]}}, {'radar_fields': {'leadCutInRisk': NS(status=True)}},
  {'confidence': .5}, {'lc_boost': True}, {'restore_follow': True}, {'lane_change': LaneChangeGapPlan(active=True)},
  {'plan_fields': {'prepare_control_active': True}}, {'plan_fields': {'signal_observation_color': 1}},
  {'plan_fields': {'lane_change_active': True}},
])
def test_navigation_boundary_respects_existing_guards(kwargs):
  actual = _nav_lead(**kwargs)
  ordinary = _nav_lead(navi_decel=False, **kwargs)
  assert actual.navi_decel_boost is False
  assert actual.source == ordinary.source
  assert actual.weight_calls == ordinary.weight_calls
  np.testing.assert_array_equal(actual.params, ordinary.params)
