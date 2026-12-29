from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, custom, log
from openpilot.selfdrive.controls.lib.accel_transitions import AccelTransitions, TransitionClock, selected_goal


def test_descheduling_between_clock_reads_retries_once_without_dropping_a_limit():
  clock = TransitionClock()
  assert clock.read(lambda: 10., lambda: 10_000_000_000) == 10_000_000_000
  mono = iter([10.05, 10.056, 10.0561, 10.0562])
  boot = iter([10_050_000_000, 10_056_150_000])
  assert clock.read(lambda: next(mono), lambda: next(boot)) == int(10.0562 * 1e9)
  late = iter([10.1, 10.102, 10.102, 10.104])
  assert clock.read(lambda: next(late), lambda: 10_102_000_000) == 0


@pytest.mark.parametrize('prior', [0, 85_000_000, 147_000_000, 36_000_000_000_000])
def test_message_clock_quarantines_a_new_suspend_but_accepts_prior_offset(prior):
  clock = TransitionClock()
  start = 10_000_000_000
  assert clock.sample(start, start + prior) == start
  now = start + 10_000_000
  assert clock.sample(now, now + prior + 1_000) == now
  resume = now + 10_000_000
  offset = prior + 2_000_000_000
  for dt in [0, 10_000_000, 200_000_001, 500_000_000]:
    assert clock.sample(resume + dt, resume + dt + offset) == 0
  now = resume + 500_000_001
  assert clock.sample(now, now + offset) == now
  assert clock.sample(now, now + offset) == 0
  assert clock.sample(start, start + prior) == 0


def step(limiter, frame, request, *, goal=None, bump=False, speed=8., want=56., stamp=None, margin=None, fcw=False):
  now = 1_000_000_000 + frame * 50_000_000
  approach = (now if stamp is None else stamp, bump, want, goal)
  return limiter.step(now, request, speed + .25, speed, -.9, .9, .8, approach, margin, fcw)


def approaching():
  limiter = AccelTransitions()
  for i in range(8):
    assert step(limiter, i, -1.2, goal=(25., 6. - i * .5), bump=True, want=25.) == (-1.2, 8.25)
  return limiter


def test_turn_after_bump_limits_release_and_speed_feedback_but_keeps_stronger_braking():
  limiter = approaching()
  turn = (25.5, 130.)
  assert step(limiter, 8, -.9, goal=turn) == pytest.approx((-1.125, 7.955))
  for i in range(9, 34):
    accel, speed = step(limiter, i, min(1., -.9 + .115 * (i - 8)), goal=turn)
    assert accel <= .35 and speed <= 8.
  assert accel == pytest.approx(.35)
  assert step(limiter, 34, -2., goal=turn)[0] == -2.
  assert step(limiter, 35, -1.5, goal=turn)[0] == -1.5


def released_bump():
  limiter = AccelTransitions()
  for i in range(8):
    step(limiter, i, 0., goal=(25., 5.), bump=True, want=25.)
  return limiter


def test_declining_bump_approach_defers_existing_speed_trim_release_for_200_ms():
  limiter = released_bump()
  goal = (25., 120.)
  assert step(limiter, 8, .6, goal=goal)[0] == pytest.approx(.35)
  for i in range(9, 13):
    request = .1 - .01 * (i - 9)
    assert step(limiter, i, request, goal=goal) == pytest.approx((request, 8.2))
    assert limiter.speed_trim == pytest.approx(max(0., .05 - (i - 8) * .0175))
    assert limiter.positive_error == pytest.approx(.25 - limiter.speed_trim)
  assert step(limiter, 13, .06, goal=goal) == pytest.approx((.06, 8.2175))
  assert step(limiter, 14, -1.5, goal=goal)[0] == -1.5


def test_same_bump_cap_returning_after_200_ms_unwinds_only_one_radar_tick():
  limiter = released_bump()
  stamp = limiter.stamp
  for ms, request in [(70, .4), (50, .349), (50, .348), (50, .347), (50, .346), (25, .36)]:
    stamp += ms * 1_000_000
    _, speed = limiter.step(stamp, request, 8.25, 8., 0., .9, .8, (stamp, False, 40., (25., 120.)))
    if ms == 50:
      assert speed == pytest.approx(8.18)
  assert limiter.recovering
  assert speed == pytest.approx(8.18 + .35 * .025)


def test_deferred_bump_feedback_does_not_keep_lead_handoff_or_reverse_braking():
  limiter = released_bump()
  samples = [(.4, .25), (.3, .25), (.25, .25), (.2, .25), (.15, .25),
             (.16, .08), (-.18, .04), (.015, .02), (.06, .09)]
  outputs = []
  for i, (request, error) in enumerate(samples, 8):
    now = 1_000_000_000 + i * 50_000_000
    approach = (now, False, 40., (25., 125. - .4 * i))
    a, _ = limiter.step(now, request, 8. + error, 8., 0., .9, .8, approach, takeover=i == 13)
    outputs.append(a)
  assert outputs[-3:] == pytest.approx([-.18, -.105, -.03])
  assert not limiter.handoff


@pytest.mark.parametrize('accel', [-.4, -.5, -.9, -2., -4.])
def test_post_bump_speed_drift_changes_only_current_positive_feedback(accel):
  limiter = released_bump()
  now = 1_400_000_000
  approach = (now, True, 38., (25., 40.))
  a, v = limiter.step(now, .2, 8.25, 8., accel, .9, .8, approach)
  assert 0. < a < .1
  assert v == pytest.approx(8.2 - min(.25 * a, .025 * max(0., min(1.5, -accel - .5))))
  assert limiter.speed_trim == pytest.approx(.05)
  assert limiter.positive_error == pytest.approx(.2)
  # No new trim follows a lost route or turns a brake request into propulsion.
  assert step(limiter, 9, -.7) == pytest.approx((-.7, 8.2175))
  assert not limiter.active


def test_wait_for_selected_next_bump_and_keep_cap_across_turn_handoff():
  limiter = approaching()
  for i in range(8, 29):
    assert step(limiter, i, -.05, want=33.) == (-.05, 8.25)
  assert 0. < step(limiter, 29, 1., bump=True, goal=(25., 85.))[0] < .35
  handoff = approaching()
  for i in range(8, 13):
    step(handoff, i, -.1, goal=(25., 80.))
  assert step(handoff, 13, .8, bump=True, goal=(25., 30.))[0] <= .1
  # A nearer target leaves less time for propulsion.
  near = step(approaching(), 8, .8, goal=(25., 40.))[0]
  far = step(approaching(), 8, .8, goal=(25., 130.))[0]
  assert 0. <= near < far <= .35


@pytest.mark.parametrize('goal', [None, (25., 146.), (29., 110.), (25., 4.)])
def test_normal_release_unchanged_without_a_near_slow_goal(goal):
  assert step(approaching(), 8, .8, goal=goal) == (.8, 8.25)


def test_stale_repeated_late_and_unarmed_observations_cannot_start_a_cap():
  turn = (25., 110.)
  assert step(approaching(), 8, 1., goal=turn, stamp=1_000_000_000) == (1., 8.25)
  assert step(approaching(), 12, 1., goal=turn) == (1., 8.25)
  limiter = AccelTransitions()
  for i in range(5):
    step(limiter, i, -.7, bump=True, goal=(25., 5.), want=25., stamp=1_000_000_000)
  assert step(limiter, 5, 1., goal=turn) == (1., 8.25)
  late = approaching()
  for i in range(8, 35):
    step(late, i, -.25, want=55.)
  assert step(late, 35, 1., goal=turn) == (1., 8.25)


def test_follow_taper_prevents_first_tick_drop_and_does_not_delay_new_braking():
  limiter = AccelTransitions()
  assert step(limiter, 1, .8) == (.8, 8.25)
  assert step(limiter, 2, .8, margin=1.05) == pytest.approx((.725, 8.20))
  assert step(limiter, 3, .96, margin=.65, fcw=True)[0] == pytest.approx(.725)
  assert step(limiter, 4, -.8, fcw=True) == (-.8, 8.25)
  assert step(limiter, 5, .9, margin=10.) == (.9, 8.25)
  assert step(limiter, 6, -1.3, margin=.2) == (-1.3, 8.25)


def test_clear_pass_does_not_create_a_dip_before_boost_release():
  limiter = AccelTransitions()
  for frame, room in enumerate([4., 3., 2.2, 1.9, 1.61, 1.5, None, None]):
    assert step(limiter, frame, .8, margin=room) == (.8, 8.25)


def test_source_release_recovers_gradually_without_rearming_or_suppressing_braking():
  limiter = approaching()
  for i in range(8, 24):
    step(limiter, i, 1., goal=(25., 110.))
  last_a, last_v = step(limiter, 24, 1., goal=(25., 110.))
  for i in range(25, 70):
    accel, speed = step(limiter, i, 1.)
    assert last_a <= accel <= last_a + .025001
    assert last_v <= speed <= last_v + .017501
    last_a, last_v = accel, speed
  assert (last_a, last_v) == (1., 8.25)


def test_missing_ambiguous_or_unselected_warnings_are_never_promoted():
  nav = custom.CarrotMan.new_message(desiredSource='hda_atc', desiredSpeed=56, vehicleNaviAtcActive=True,
                                    xTurnInfo=2, xDistToTurn=130)
  assert selected_goal(nav, 0.) is None
  item = {'source': 'hda_atc', 'distanceM': 130., 'speedKph': 56.8, 'targetKph': 25.}
  nav.decelerationCandidates = [item]
  assert selected_goal(nav, 0.) == (25., 130.)
  for override in ({'source': 'hda_bump'}, {'targetKph': 0.}, {'distanceM': 150.}, {'targetKph': float('nan')}, {'speedKph': 60.}):
    nav.decelerationCandidates = [item | override]
    assert selected_goal(nav, 0.) is None
  nav.decelerationCandidates = [item, item]
  assert selected_goal(nav, 0.) is None
  nav.decelerationCandidates = [item]
  nav.externalRouteActive = True
  assert selected_goal(nav, 0.) is None


@pytest.mark.parametrize('reason', ['gas', 'brake', 'hold', 'invalid', 'gear', 'inactive', 'lead', 'merge', 'cut', 'signal', 'stop', 'profile',
                                    'unregistered', 'regen', 'paddle', 'timeout'])
def test_control_overrides_and_hazards_clear_history(reason):
  class SM(dict):
    valid = alive = {'carrotMan': False}
    logMonoTime = {'carState': 1_400_000_000}

    def all_checks(self, keys):
      return reason != 'invalid'

  cs = car.CarState.new_message(gearShifter='unknown' if reason == 'gear' else 'drive', canValid=True, vEgo=8.,
                                regenBraking=reason == 'regen', paddlePause=reason == 'paddle', canTimeout=reason == 'timeout',
                                gasPressed=reason == 'gas', brakePressed=reason == 'brake', brakeHoldActive=reason == 'hold')
  radar = log.RadarState.new_message(closingMerge=reason == 'merge')
  radar.leadCutInRisk.status = reason == 'cut'
  sm = SM(carState=cs, radarState=radar, carControl=NS(longActive=reason != 'inactive'), selfdriveState=NS(enabled=True))
  profile = NS(propulsion_guard=reason != 'profile', accel_transitions=reason != 'unregistered', lane_change_rise_mps3=.9,
               ignored_lead_cap_mps2=.8)
  planner = NS(mpc=NS(mode='acc', source='lead0' if reason == 'lead' else 'cruise', solution_status=0),
               output_should_stop=reason == 'stop', fcw=False, coasting_target=0., _model_course_active=False,
               output_a_target=.9, output_v_target_now=8.25)
  driving = NS(prepare_control_active=reason == 'signal', start_decision=None, soft_hold_active=0, lane_change_active=False,
               lane_change_ignore_lead_active=False, lane_change_follow_margin=.1)
  limiter = approaching()
  assert limiter.update(sm, profile, planner, driving, False, 1_400_000_000) == (.9, 8.25)
  assert not limiter.since and not limiter.active and not limiter.recovering


@pytest.mark.parametrize('goal', [(35., 59.), (25., 140.), (35., 140.)])
def test_new_or_faster_goal_releases_only_the_old_bump_limit(goal):
  state = approaching()
  for i in range(8, 26):
    step(state, i, 1., goal=(25., 60.))
  last = state.previous
  for i in range(26, 86):
    accel, speed = step(state, i, 1., goal=goal)
    assert not state.active and not state.release
    assert last <= accel <= last + .025001
    last = accel
  assert (last, speed) == (1., 8.25)


def test_position_jitter_and_rounding_can_transfer_to_a_selected_turn_but_not_drift():
  state = approaching()
  step(state, 8, -.1, want=42., goal=(25., 60.), bump=True)
  step(state, 9, .8, goal=(25.49, 62.84))
  assert state.active
  step(state, 10, .8, goal=(25.49, 66.))
  assert state.active
  step(state, 11, .8, goal=(25.49, 66.01))
  assert not state.active


@pytest.mark.parametrize('gap', [200_000_000, 200_000_001, 250_000_000])
def test_repeated_valid_navigation_cannot_hide_a_gap_at_release(gap):
  state = AccelTransitions()
  for i in range(9):
    step(state, i, -.9, goal=(25., 6.), bump=True, want=25., stamp=min(1_200_000_000, 1_000_000_000 + i * 50_000_000))
  accel, _ = step(state, 9, 0., goal=(25., 60.), stamp=1_200_000_000 + gap)
  assert state.active == (gap <= 200_000_000)
  assert accel == (-.5 if state.active else 0.)


def handoff_context():
  class SM(dict):
    valid = alive = {'carrotMan': False}
    logMonoTime = {'carState': 2_700_000_000}

    def all_checks(self, keys):
      return True

  cs = car.CarState.new_message(gearShifter='drive', canValid=True, vEgo=8.)
  sm = SM(carState=cs, radarState=log.RadarState.new_message(), carControl=NS(longActive=True), selfdriveState=NS(enabled=True))
  profile = NS(propulsion_guard=True, accel_transitions=True, lane_change_rise_mps3=.9, ignored_lead_cap_mps2=.8)
  planner = NS(mpc=NS(mode='acc', source='cruise', solution_status=0), output_should_stop=False, fcw=False, coasting_target=0.,
               _model_course_active=False, output_a_target=1., output_v_target_now=8.25, _signal_prepare_accel=NS(easing=False))
  drive = NS(prepare_control_active=False, prepare_decision=None, start_decision=None, soft_hold_active=0,
             lane_change_active=False, lane_change_ignore_lead_active=False)
  state = approaching()
  for i in range(8, 34):
    step(state, i, 1., goal=(25., 130.))
  assert state.previous == pytest.approx(.35)
  return state, sm, profile, planner, drive


def test_suspend_forgets_pending_bump_limit_before_new_publications():
  state, sm, profile, planner, drive = handoff_context()
  now = state.stamp
  assert state.clock.sample(now, now + 147_000_000) == now
  stamp = state.clock.sample(now + 10_000_000, now + 2_157_000_000)
  assert state.update(sm, profile, planner, drive, False, stamp) == (1., 8.25)
  assert not state.active and not state.speed_trim and not state.recovering
  assert state.clock.sample(now + 100_000_000, now + 2_247_000_000) == 0


@pytest.mark.parametrize('owner, expected', [
  ('ease', .275), ('prepare', .3375), ('recover', .375), ('lead0', .375), ('lead1', .375),
  ('closing', .3125), ('cut', .35), ('risk', .35), ('predecel', .35), ('course', .35),
])
def test_handoff_and_release_do_not_restore_the_raw_plan_or_pid_speed_error_at_once(owner, expected):
  state, sm, profile, planner, drive = handoff_context()
  if owner in ('ease', 'prepare', 'recover'):
    drive.prepare_control_active = True
    drive.prepare_decision = NS(recovering=owner == 'recover')
    planner._signal_prepare_accel.easing = owner == 'ease'
    planner.output_v_target_now = 8.01
  elif owner in ('lead0', 'lead1'):
    planner.mpc.source = owner
  elif owner == 'closing':
    sm['radarState'].closingMerge = True
  elif owner == 'risk':
    sm['radarState'].leadCutInRisk.status = True
  elif owner == 'cut':
    sm['radarState'].init('leadsCutIn', 1)
  elif owner == 'course':
    planner._model_course_active = True
  raw = planner.output_a_target
  now = sm.logMonoTime['carState']
  accel, speed = state.update(sm, profile, planner, drive, False, now, predecel=owner == 'predecel')
  assert accel == pytest.approx(expected) and 8. <= speed <= 8.017501
  assert planner.output_a_target == raw
  _, sm, profile, planner, drive = handoff_context()
  for i in range(1, 60):
    sm.logMonoTime['carState'] = now + i * 50_000_000
    a, v = state.update(sm, profile, planner, drive, False, sm.logMonoTime['carState'])
    assert accel <= a <= accel + .025001
    assert speed <= v <= speed + .017501
    accel, speed = a, v
  assert (accel, speed) == (1., 8.25)


@pytest.mark.parametrize('abort', ['gas', 'brake', 'invalid', 'gap', 'backward', 'blocked', 'disabled', 'emergency'])
def test_intervention_or_gap_cannot_reuse_a_previous_limit_and_stronger_braking_wins(abort):
  state, sm, profile, planner, drive = handoff_context()
  drive.prepare_control_active = True
  drive.prepare_decision = NS(recovering=False)
  sm['carState'].gasPressed = abort == 'gas'
  sm['carState'].brakePressed = abort == 'brake'
  sm['carState'].canValid = abort != 'invalid'
  sm['carControl'].longActive = abort != 'disabled'
  now = sm.logMonoTime['carState'] = state.stamp + {'backward': -1, 'gap': 150_000_001}.get(abort, 50_000_000)
  if abort == 'emergency':
    planner.output_a_target, planner.output_v_target_now = -2.5, 7.875
  assert state.update(sm, profile, planner, drive, abort == 'blocked', now) == (planner.output_a_target, planner.output_v_target_now)
  if abort != 'emergency':
    assert not state.handoff and not state.active and not state.recovering


@pytest.mark.parametrize('prior', [-1.25, .9])
@pytest.mark.parametrize('demand', [0., -1.7])
def test_a_brief_zero_or_forced_brake_neither_releases_a_turn_nor_creates_another_brake(prior, demand):
  _, sm, profile, planner, drive = handoff_context()
  state = approaching()
  step(state, 8, prior, goal=(25., 130.))
  assert state.active
  sm.valid = sm.alive = {'carrotMan': True}
  sm['carrotMan'] = custom.CarrotMan.new_message(desiredSource='hda_atc', desiredSpeed=56, vehicleNaviAtcActive=True,
                                                xTurnInfo=2, xDistToTurn=130)
  sm['carrotMan'].decelerationCandidates = [{'source': 'hda_atc', 'distanceM': 130., 'speedKph': 56., 'targetKph': 25.}]
  now = sm.logMonoTime['carrotMan'] = sm.logMonoTime['carState'] = 1_450_000_000
  planner.output_a_target, planner.output_v_target_now = demand, 8. + demand * .05
  assert state.update(sm, profile, planner, drive, False, now, predecel=True) == (demand, planner.output_v_target_now)
  assert state.active
  for i in range(1, 21):
    stamp = sm.logMonoTime['carrotMan'] = sm.logMonoTime['carState'] = now + i * 50_000_000
    planner.output_a_target, planner.output_v_target_now = .1 if i == 1 else 1., 8.25
    accel, speed = state.update(sm, profile, planner, drive, False, stamp)
    assert accel <= .35 and speed <= 8.
    if i == 1:
      assert accel == pytest.approx(.045)


@pytest.mark.parametrize('guard', ['pedal', 'brake', 'invalid', 'hold', 'inactive', 'stop', 'reset'])
def test_a_forced_zero_does_not_preserve_a_limit_past_an_override(guard):
  state, sm, profile, planner, drive = handoff_context()
  sm['carState'].gasPressed = guard == 'pedal'
  sm['carState'].brakePressed = guard == 'brake'
  sm['carState'].canValid = guard != 'invalid'
  sm['carState'].brakeHoldActive = guard == 'hold'
  sm['carControl'].longActive = guard != 'inactive'
  planner.output_should_stop = guard == 'stop'
  planner.output_a_target, planner.output_v_target_now = 0., 8.
  assert state.update(sm, profile, planner, drive, guard == 'reset', sm.logMonoTime['carState'], predecel=True) == (0., 8.)
  assert not state.active and not state.recovering and not state.handoff


@pytest.mark.parametrize('reason', ['blocked', 'profile', 'inactive', 'disabled', 'pedal', 'lead', 'signal', 'radar_fault'])
def test_rejected_paths_do_not_read_irrelevant_radar_fields(reason):
  state, sm, profile, planner, drive = handoff_context()
  # Deliberately omit all messages past the first applicable gate.
  if reason == 'blocked':
    sm = profile = None
  elif reason == 'profile':
    profile.accel_transitions = False
    sm = None
  elif reason == 'inactive':
    sm = {'carControl': NS(longActive=False)}
  elif reason == 'disabled':
    sm = {'carControl': NS(longActive=True), 'selfdriveState': NS(enabled=False)}
  elif reason == 'radar_fault':
    sm['radarState'] = NS(radarErrors=NS(canError=True))
  else:
    del sm['radarState']
    if reason == 'pedal':
      sm['carState'].gasPressed = True
    else:
      state.clear()
      planner.mpc.source = 'lead0' if reason == 'lead' else 'cruise'
      drive.prepare_control_active = reason == 'signal'
  assert state.update(sm, profile, planner, drive, reason == 'blocked', 2_700_000_000) == (1., 8.25)
  assert not state.recovering and not state.handoff and not state.active
