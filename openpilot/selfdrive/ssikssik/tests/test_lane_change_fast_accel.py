import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.ev4_overtake import radar_fault
from openpilot.selfdrive.controls.lib.longitudinal_fast_radar import FAST_RADAR_MAX_SELECTION_AGE_S, FastRadarOverlay, RadarStateOverride
from openpilot.selfdrive.ssikssik.radar_motion.lane_change_gap import LaneChangeGapTracker, CHECK_TIMES
from openpilot.selfdrive.ssikssik.ssikssik_man_input import LANE_CHANGE_BOOST_HOLD_S

V_EGO = 25.0
T_FOLLOW = 0.7
STOP_DISTANCE = 5.0
MAX_ACCEL = 0.8


def radar_lead(distance, speed, lateral=0.0, track=1, accel=0.0, status=True):
  return NS(status=status, radar=True, radarTrackId=track, dRel=distance, yRel=lateral,
            vRel=speed - V_EGO, vLead=speed, aLeadK=accel)


def simulate(*, fast=True, lead_distance=60.0, lead_speed=21.0, direction=-1, yaw=0.04, blindspot=False,
             path_reentry=False, second=None, side=None, swap_primary_at=None, second_from=None, frames=50):
  """EV4-like overtake: ego yaws toward the destination at `yaw` rad/s while the
  departing lead stays in its lane (radar yRel left-positive, model y right-positive)."""
  tracker = LaneChangeGapTracker()
  heading = ego_y = 0.0
  plans, leads = [], []
  for i in range(frames):
    t = 10.0 + i * 0.05
    if i:
      ego_y += V_EGO * math.sin(heading + direction * yaw * 0.025) * 0.05
      heading += direction * yaw * 0.05
    distance = lead_distance + (lead_speed - V_EGO) * i * 0.05
    radar_y = -(0.0 - ego_y - distance * math.sin(heading)) / math.cos(heading)
    times = np.linspace(0, 4, 81)
    world_y = direction * (3.6 - (3.6 - direction * ego_y) * np.exp(-times))
    if path_reentry:
      world_y[times > 2.0] = 0.0
    xs = V_EGO * times
    ys = (world_y - ego_y - xs * math.sin(heading)) / math.cos(heading)
    track = 9 if swap_primary_at is not None and i >= swap_primary_at else 1
    primary = radar_lead(distance, lead_speed, radar_y, track=track)
    secondary = second if second_from is None or i >= second_from else None
    plans.append(tracker.update(
      now=t, direction=direction, v_ego=V_EGO, yaw_rate=direction * yaw,
      path_t=tuple(times), path_x=tuple(xs), path_y=tuple(ys),
      primary=primary, secondary=secondary, blindspot=blindspot, side_lead=side, fast=fast,
    ))
    leads.append(primary)
  return plans, leads


def credit(plan, primary):
  return plan.credit(primary, CHECK_TIMES, V_EGO, MAX_ACCEL, T_FOLLOW, STOP_DISTANCE, 1.0)


def test_clear_destination_lane_grants_full_follow_release_in_fast_mode_only():
  plans, leads = simulate(fast=True)
  assert plans[-1].confidence == 1.0, plans[-1].reason
  values = credit(plans[-1], leads[-1])
  assert values.max() == pytest.approx(T_FOLLOW * V_EGO)
  assert values[0] == 0.0  # the current obstacle never steps

  slow, slow_leads = simulate(fast=False)
  assert all(p.confidence == 0.0 for p in slow)
  assert not np.any(credit(slow[-1], slow_leads[-1]))


def test_fast_credit_starts_well_before_radar_handoff():
  plans, leads = simulate(fast=True)
  first = next(i for i, (p, l) in enumerate(zip(plans, leads, strict=True)) if np.any(credit(p, l)))
  assert first * 0.05 <= 1.0  # EV4 logs: radard handed off leadOne after 2.0-3.3 s


def test_credit_ramps_in_without_a_step():
  plans, leads = simulate(fast=True)
  amounts = [credit(p, l).max() for p, l in zip(plans, leads, strict=True)]
  first = next(i for i, a in enumerate(amounts) if a > 0.0)
  assert amounts[first] < 0.5 * T_FOLLOW * V_EGO
  assert amounts[first + 3] == pytest.approx(T_FOLLOW * V_EGO)


@pytest.mark.parametrize('distance,speed', [(14.6, 24.6), (20.0, 24.7), (25.0, 20.0)])
def test_close_departing_lead_is_not_released_while_still_in_lane(distance, speed):
  plans, leads = simulate(fast=True, lead_distance=distance, lead_speed=speed, frames=30)
  for plan, lead in zip(plans, leads, strict=True):
    if plan.clearance_s == 0.0:
      assert not np.any(credit(plan, lead))


@pytest.mark.parametrize('kwargs', [{'blindspot': True}, {'path_reentry': True}, {'yaw': 0.0}])
def test_blindspot_reentry_and_no_motion_never_grant_credit(kwargs):
  plans, leads = simulate(fast=True, **kwargs)
  assert not any(np.any(credit(p, l)) for p, l in zip(plans, leads, strict=True))


def test_slower_close_destination_lead_blocks_and_faster_one_allows():
  slower = radar_lead(12.0, 18.0, lateral=3.5, track=1105)
  plans, leads = simulate(fast=True, side=slower)
  assert not np.any(credit(plans[-1], leads[-1]))

  faster = radar_lead(12.0, 30.0, lateral=3.5, track=1105)
  plans, leads = simulate(fast=True, side=faster)
  assert np.any(credit(plans[-1], leads[-1]))
  assert plans[-1].targets[-1].radarTrackId == 1105


@pytest.mark.parametrize('speed,distance,allowed', [
  (28., 12., False), (28., 12.2, True),  # still opening at 3 s, 12.132 m needed
  (26., 40., False), (26., 40.4, True),  # starts faster but ego catches up, 40.355 m needed
  (23., 79., False), (23., 80., True),   # closing from the start, 79.98 m needed
])
def test_fast_credit_keeps_the_stricter_gap_at_each_predicted_speed(speed, distance, allowed):
  side = radar_lead(distance, speed, lateral=3.5, track=1105)
  plans, leads = simulate(fast=True, side=side)
  assert plans[-1].confidence == 1.0
  assert credit(plans[-1], leads[-1]).max() == pytest.approx(T_FOLLOW * V_EGO if allowed else 0.0)


def test_destination_lead_appearing_mid_manoeuvre_is_checked_not_fatal():
  far_target = radar_lead(120.0, 26.0, lateral=3.5, track=2)
  plans, leads = simulate(fast=True, second=far_target, second_from=20)
  assert np.any(credit(plans[-1], leads[-1]))


def test_departing_lead_replacement_revokes_for_rest_of_manoeuvre():
  plans, leads = simulate(fast=True, swap_primary_at=30)
  assert np.any(credit(plans[25], leads[25]))
  assert all(not np.any(credit(p, l)) for p, l in zip(plans[30:], leads[30:], strict=True))


def test_fast_credit_never_exceeds_following_time_part():
  plans, leads = simulate(fast=True, lead_distance=80.0, lead_speed=24.0)
  for plan, lead in zip(plans, leads, strict=True):
    assert credit(plan, lead).max() <= T_FOLLOW * V_EGO + 1e-9


def test_production_adapter_passes_side_lead_only_in_fast_mode():
  path = Path(__file__).resolve().parents[1] / 'ssikssik_functions.py'
  source = path.read_text(encoding='utf-8')
  tree = ast.parse(source)
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_update_lane_change_gap')
  text = ast.get_source_segment(source, method)
  assert "radar.leadLeft if direction == -1 else radar.leadRight) if fast else None" in text
  assert "fast=fast" in text


def _accel_helpers():
  path = Path(__file__).resolve().parents[1] / 'ssikssik_functions.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  names = ('ramp_lane_change_accel_scale', 'lane_change_accel_limit')
  body = [n for n in tree.body if isinstance(n, ast.Assign)
          and any(isinstance(t, ast.Name) and t.id.startswith('LANE_CHANGE_ACCEL_') for t in n.targets)]
  body += [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
  namespace = {}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), namespace)
  return namespace


@pytest.mark.parametrize('user,expected', [(0.7, 1.05), (0.8, 1.2), (1.0, 1.2), (1.6, 1.6), (0.0, 0.0)])
def test_lane_change_raises_low_accel_ceilings_but_never_lowers_high_ones(user, expected):
  ns = _accel_helpers()
  assert ns['lane_change_accel_limit'](user, 1.0) == user
  assert ns['lane_change_accel_limit'](user, 1.5) == pytest.approx(expected)


def test_lane_change_accel_scale_ramps_in_and_out_without_steps():
  ns = _accel_helpers()
  ramp, scale, dt = ns['ramp_lane_change_accel_scale'], 1.0, 0.05
  rising = []
  for _ in range(20):
    scale = ramp(scale, True, dt)
    rising.append(scale)
  assert rising[0] < 1.1 and rising[-1] == pytest.approx(1.5)
  assert sum(1 for s in rising if s < 1.5) == pytest.approx(9, abs=1)  # ~0.5 s
  falling = []
  for _ in range(40):
    scale = ramp(scale, False, dt)
    falling.append(scale)
  assert all(b <= a for a, b in zip(falling, falling[1:], strict=False))
  assert falling[0] > 1.45 and falling[-1] == 1.0
  assert sum(1 for s in falling if s > 1.0) == pytest.approx(29, abs=1)  # ~1.5 s


def _ignore_lead_helpers():
  path = Path(__file__).resolve().parents[1] / 'ssikssik_functions.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  consts = [n for n in tree.body if isinstance(n, ast.Assign)
            and any(isinstance(t, ast.Name) and t.id.startswith('LANE_CHANGE_IGNORE_LEAD_') for t in n.targets)]
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SsikssikPlanner')
  methods = [n for n in cls.body if isinstance(n, ast.FunctionDef)
             and n.name in ('_reset_lane_change_ignore_lead', '_update_lane_change_ignore_lead', 'protect_lane_change_follow')]
  lc_state = NS(off='off', preLaneChange='preLaneChange', laneChangeStarting='laneChangeStarting', laneChangeFinishing='laneChangeFinishing')
  lc_dir = NS(none='none', left='left', right='right')
  ns = {'np': np, 'LaneChangeState': lc_state, 'LaneChangeDirection': lc_dir, 'LANE_CHANGE_BOOST_HOLD_S': LANE_CHANGE_BOOST_HOLD_S,
        'FAST_RADAR_MAX_SELECTION_AGE_S': FAST_RADAR_MAX_SELECTION_AGE_S, 'radar_fault': radar_fault}
  exec(compile(ast.Module(body=consts + methods, type_ignores=[]), str(path), 'exec'), ns)
  return ns, lc_state, lc_dir


@pytest.mark.parametrize('distance,closing,accel,restore,coast', [
  (15.94, 1.82, 0., True, True),  # EV4 442/27, repeated right change
  (12.55, 1.54, 0., True, True),  # after cancellation, before driver braking
  (16., .5, -1.5, True, True),
  (16., .5, 0., False, False),
  (12., -2., 0., True, False),
  (19., .5, 0., False, False),
  (65., 8.4, 0., False, False),
])
def test_projected_gap_restores_follow_and_rechecks_each_selected_lead(distance, closing, accel, restore, coast):
  protect = _ignore_lead_helpers()[0]['protect_lane_change_follow']
  planner = NS(lane_change_accel_boost=True, lane_change_ignore_lead_active=True, _lane_change_accel_scale=1.5)
  lead = radar_lead(distance, V_EGO - closing, accel=accel)

  class SM(dict):
    valid = alive = {'carState': True, 'modelV2': True, 'radarState': True}
    logMonoTime = {'carState': 10**9, 'modelV2': 10**9, 'radarState': 10**9}

  sm = SM(carState=NS(vEgo=V_EGO), radarState=NS(leadOne=lead))
  protect(planner, sm, enabled=True)
  assert planner.lane_change_restore_follow is restore
  assert planner.lane_change_closing is coast
  if not restore and closing > .2:
    assert planner.lane_change_follow_margin == pytest.approx(distance - 1.5 * closing - 14.)
  else:
    assert planner.lane_change_follow_margin is None
  assert planner.lane_change_ignore_lead_active is not restore
  assert planner.lane_change_accel_boost is not restore
  assert planner._lane_change_accel_scale == (1.0 if restore else 1.5)

  # No retained obstacle on track handoff or disappearance.
  for replacement in (radar_lead(60., 24., track=3), radar_lead(0., 0., status=False)):
    sm['radarState'].leadOne = replacement
    planner.lane_change_accel_boost = True
    protect(planner, sm, enabled=True)
    assert not planner.lane_change_closing and not planner.lane_change_restore_follow


@pytest.mark.parametrize('reason', ['invalid', 'stale', 'nan', 'vision', 'disabled', 'expired',
                                    'radarFault', 'canError', 'wrongConfig', 'radarUnavailableTemporary'])
def test_no_extra_braking_for_unconfirmed_lead_or_after_boost_window(reason):
  protect = _ignore_lead_helpers()[0]['protect_lane_change_follow']
  planner = NS(lane_change_accel_boost=reason != 'expired', lane_change_ignore_lead_active=False,
               _lane_change_accel_scale=1.5, lane_change_restore_follow=True, lane_change_closing=True)

  class SM(dict):
    valid = alive = {'carState': True, 'modelV2': True, 'radarState': reason != 'invalid'}
    logMonoTime = {'carState': 10**9, 'modelV2': 10**9, 'radarState': 0 if reason == 'stale' else 10**9}

  lead = radar_lead(12., 23.)
  lead.radar = reason != 'vision'
  if reason == 'nan':
    lead.vRel = math.nan
  sm = SM(carState=NS(vEgo=V_EGO), radarState=NS(leadOne=lead))
  sm['radarState'].radarErrors = NS(**{reason: True})
  protect(planner, sm, enabled=reason != 'disabled')
  assert not planner.lane_change_closing
  assert planner.lane_change_restore_follow == (reason not in ('disabled', 'expired'))


@pytest.mark.parametrize('car_ns,live_ns', [
  (1_300_000_000, 1_300_000_000),  # both selections 300 ms behind the car
  (1_000_000_000, 1_160_000_000),  # live trigger already rejected the old selection
  (1_300_000_000, 1_050_000_000),  # car is newer even with a timely overlay
])
def test_jointly_old_model_and_radar_cannot_add_deceleration(car_ns, live_ns):
  from openpilot.cereal import car, log

  protect = _ignore_lead_helpers()[0]['protect_lane_change_follow']
  planner = NS(lane_change_accel_boost=True, lane_change_ignore_lead_active=True, _lane_change_accel_scale=1.5)
  radar = log.RadarState.new_message()
  radar.leadOne = {'status': True, 'radar': True, 'radarTrackId': 32, 'dRel': 12., 'vRel': -2., 'vLead': V_EGO - 2.}
  data = car.RadarData.new_message()
  data.points = [{'trackId': 32, 'measured': True, 'dRel': 12., 'vRel': -2.}]
  overlay = FastRadarOverlay(0.)
  overlay.observe_radar_state(radar, 950_000_000, True)
  overlay.observe_radar_state(radar, 1_000_000_000, True)
  result = overlay.build(radar, data, V_EGO, 1_000_000_000, live_ns, radar_state_valid=True, live_tracks_valid=True)
  assert result.lead_one_reason == ('active' if live_ns == 1_050_000_000 else 'selectionStale')

  class SM(dict):
    valid = alive = {'carState': True, 'modelV2': True, 'radarState': True, 'liveTracks': True}
    logMonoTime = {'carState': car_ns, 'modelV2': 10**9, 'radarState': 10**9, 'liveTracks': live_ns}

  sm = SM(carState=NS(vEgo=V_EGO), radarState=radar)
  protect(planner, RadarStateOverride(sm, result.radar_state), enabled=True)
  assert planner.lane_change_restore_follow
  assert not planner.lane_change_closing
  assert not planner.lane_change_ignore_lead_active and not planner.lane_change_accel_boost


def test_independent_ignore_is_guarded_even_without_acceleration_boost():
  protect = _ignore_lead_helpers()[0]['protect_lane_change_follow']
  planner = NS(lane_change_accel_boost=False, lane_change_ignore_lead_active=True, _lane_change_accel_scale=1.0)

  class SM(dict):
    valid = alive = {'carState': True, 'modelV2': True, 'radarState': True}
    logMonoTime = {'carState': 10**9, 'modelV2': 10**9, 'radarState': 10**9}

  sm = SM(carState=NS(vEgo=V_EGO), radarState=NS(leadOne=radar_lead(15.94, V_EGO - 1.82)))
  protect(planner, sm, enabled=True)
  assert planner.lane_change_restore_follow and planner.lane_change_closing
  assert not planner.lane_change_ignore_lead_active and not planner.lane_change_accel_boost


@pytest.mark.parametrize('release', ['lost', 'handoff', 'stale', 'invalid', 'pause', 'rewind', 'override', 'slow', 'opening', 'clear'])
def test_closing_protection_outlasts_boost_only_during_continuous_same_lead_closure(release):
  protect = _ignore_lead_helpers()[0]['protect_lane_change_follow']
  planner = NS(lane_change_accel_boost=True, lane_change_ignore_lead_active=False, _lane_change_accel_scale=1.0,
               _lane_change_boost_hold=.05)
  lead = radar_lead(13.2, V_EGO - 1.44, track=32)

  class SM(dict):
    valid = {'carState': True, 'modelV2': True, 'radarState': True}
    alive = valid.copy()

  sm = SM(carState=NS(vEgo=V_EGO), radarState=NS(leadOne=lead))

  def step(i, enabled=True):
    sm.logMonoTime = dict.fromkeys(sm.valid, 10**9 + i * 50_000_000)
    if release == 'stale' and i == 10:
      sm.logMonoTime['radarState'] -= 300_000_000
    protect(planner, sm, enabled)

  step(0)
  assert planner.lane_change_closing
  planner._lane_change_boost_hold = 0.
  for i in range(1, 10):
    lead.dRel -= .07
    step(i)
    assert planner.lane_change_closing and planner.lane_change_restore_follow
    assert not planner.lane_change_accel_boost and not planner.lane_change_ignore_lead_active
    assert planner._lane_change_boost_hold == 0.

  if release == 'lost':
    lead.status = False
  elif release == 'handoff':
    lead.radarTrackId = 33
  elif release == 'invalid':
    sm.valid['radarState'] = False
  elif release == 'slow':
    sm['carState'].vEgo = 7.
  elif release == 'opening':
    lead.vLead, lead.vRel = V_EGO + 1., 1.
  elif release == 'clear':
    lead.dRel = 30.
  step(14 if release == 'pause' else 7 if release == 'rewind' else 10, enabled=release != 'override')
  assert not planner.lane_change_closing and not planner.lane_change_restore_follow

  # A reused ID cannot re-arm the expired lane-change guard.
  sm['carState'].vEgo = V_EGO
  sm.valid['radarState'] = True
  sm['radarState'].leadOne = radar_lead(12., V_EGO - 2., track=32)
  step(15 if release == 'pause' else 11)
  assert not planner.lane_change_closing and not planner.lane_change_restore_follow


def test_lane_change_ignore_lead_activates_immediately_and_enforces_safety_guards():

  ns, lc_state, lc_dir = _ignore_lead_helpers()

  class DummyPlanner:
    def __init__(self):
      self.lane_change_ignore_lead = True
      self.t_follow_last = 1.0
      self.stop_distance = 6.0
      self._reset_lane_change_ignore_lead = lambda: ns['_reset_lane_change_ignore_lead'](self)
      self._reset_lane_change_ignore_lead()

  class SM(dict):
    def __init__(self, data, t_s):
      super().__init__(data)
      self.valid = dict.fromkeys(data, True)
      self.alive = dict.fromkeys(data, True)
      self.logMonoTime = {k: int(t_s * 1e9) for k in data}

  def step(p, t_s, *, state=lc_state.laneChangeStarting, direction=lc_dir.left, blinker=(False, False),
           v_ego=24.0, lead=None, side=None, second=None, left_bsd=False, brake=False, atc_type="none", x_dist=0.0):
    if lead is None:
      lead = radar_lead(20.0, 22.0, track=38)
    sm = SM({
      'carState': NS(vEgo=v_ego, leftBlinker=blinker[0], rightBlinker=blinker[1],
                     leftBlindspot=left_bsd, rightBlindspot=False, brakePressed=brake),
      'modelV2': NS(meta=NS(laneChangeState=state, laneChangeDirection=direction)),
      'radarState': NS(leadOne=lead, leadTwo=second, leadLeft=side, leadRight=None, leadsLeft=[], leadsRight=[]),
      'carrotMan': NS(atcType=atc_type, xDistToTurn=x_dist),
    }, t_s)
    ns['_update_lane_change_ignore_lead'](p, RadarStateOverride(sm, sm['radarState']))
    return p.lane_change_ignore_lead_active

  # 1. Activates on frame 1 of laneChangeStarting even before CAN blinker lights up (e.g., auto-overtake).
  p = DummyPlanner()
  assert step(p, 10.0) is True
  # 2. Blindspot immediately revokes, clearing resumes while still departing the same lead.
  assert step(p, 10.2, left_bsd=True) is False
  assert step(p, 10.4, left_bsd=False) is True
  # 3. Hard braking, close gap (<max(14m, 0.55*v)), high closing (>3.5 m/s), low TTC (<2.8 s),
  #    ATC right exit move (3c7 s12), or close/slower target-lane car immediately revokes.
  assert step(p, 10.6, lead=radar_lead(20.0, 22.0, track=38, accel=-2.5)) is False
  assert step(p, 10.8, v_ego=19.0, lead=radar_lead(12.5, 17.2, track=38)) is False  # 3c7 s32 close city LC
  assert step(p, 11.0, v_ego=30.0, lead=radar_lead(20.0, 25.0, track=38)) is False  # close range: closing 5 m/s > 3.5 m/s
  # Pre-emptive highway left overtake (>=30 m, TTC >= 3.5 s, closing <= 10 m/s) ignores the slower lead without braking.
  assert step(p, 11.02, v_ego=30.6, lead=radar_lead(65.0, 22.2, track=38)) is True
  # Far-closing relaxation is strictly limited to left overtakes with >= 3.5 s TTC and <= 10 m/s closing speed.
  assert step(p, 11.04, v_ego=30.6, lead=radar_lead(30.0, 21.6, track=38)) is False  # TTC 3.33 s < 3.5 s
  assert step(p, 11.06, v_ego=33.0, lead=radar_lead(65.0, 22.0, track=38)) is False  # closing 11 m/s > 10 m/s
  assert step(p, 11.08, direction=lc_dir.right, v_ego=30.6, lead=radar_lead(65.0, 22.2, track=38)) is False
  assert step(p, 11.1, direction=lc_dir.right, atc_type="fork right prepare", x_dist=576.0) is False  # 3c7 s12
  assert step(p, 11.2, side=radar_lead(20.0, 21.0, track=99)) is False
  # A target-lane car pulling away rapidly (> v_ego + 2 m/s, 3c7 s05) with >= 12 m clearance does not falsely block.
  assert step(p, 11.3, v_ego=26.0, lead=radar_lead(19.0, 25.5, track=38), side=radar_lead(17.2, 35.5, track=99)) is True
  assert step(p, 11.4, side=radar_lead(90.0, 26.0, track=99)) is True
  # 4. Track handoff (new destination-lane lead) permanently ends ignore for this maneuver.
  assert step(p, 11.6, lead=radar_lead(45.0, 25.0, track=77)) is False
  assert step(p, 11.8, lead=radar_lead(20.0, 22.0, track=38)) is False
  # 5. Timeout (>3.5 s) and laneChangeFinishing revoke ignore.
  p2 = DummyPlanner()
  assert step(p2, 20.0) is True
  assert step(p2, 23.4) is True
  assert step(p2, 23.6) is False
  p3 = DummyPlanner()
  assert step(p3, 30.0) is True
  assert step(p3, 30.5, state=lc_state.laneChangeFinishing) is False
  # 6. Toggle off disables completely.
  p4 = DummyPlanner()
  p4.lane_change_ignore_lead = False
  assert step(p4, 40.0) is False
