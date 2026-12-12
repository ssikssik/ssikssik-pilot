import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import LaneChangeGapTracker, CHECK_TIMES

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
  path = Path(__file__).resolve().parents[1] / 'carrot_functions.py'
  source = path.read_text(encoding='utf-8')
  tree = ast.parse(source)
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_update_lane_change_gap')
  text = ast.get_source_segment(source, method)
  assert "radar.leadLeft if direction == -1 else radar.leadRight) if fast else None" in text
  assert "fast=fast" in text


def _accel_helpers():
  path = Path(__file__).resolve().parents[1] / 'carrot_functions.py'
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
  path = Path(__file__).resolve().parents[1] / 'carrot_functions.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  consts = [n for n in tree.body if isinstance(n, ast.Assign)
            and any(isinstance(t, ast.Name) and t.id.startswith('LANE_CHANGE_IGNORE_LEAD_') for t in n.targets)]
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'CarrotPlanner')
  methods = [n for n in cls.body if isinstance(n, ast.FunctionDef)
             and n.name in ('_reset_lane_change_ignore_lead', '_update_lane_change_ignore_lead')]
  lc_state = NS(off='off', preLaneChange='preLaneChange', laneChangeStarting='laneChangeStarting', laneChangeFinishing='laneChangeFinishing')
  lc_dir = NS(none='none', left='left', right='right')
  ns = {'np': np, 'LaneChangeState': lc_state, 'LaneChangeDirection': lc_dir}
  exec(compile(ast.Module(body=consts + methods, type_ignores=[]), str(path), 'exec'), ns)
  return ns, lc_state, lc_dir


def test_lane_change_ignore_lead_activates_immediately_and_enforces_safety_guards():
  from openpilot.selfdrive.controls.lib.longitudinal_fast_radar import RadarStateOverride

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
      self.valid = {k: True for k in data}
      self.alive = {k: True for k in data}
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
