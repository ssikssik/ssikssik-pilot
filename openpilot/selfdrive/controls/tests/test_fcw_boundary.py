"""A supplemental lane-change warning needs three independent observations."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

START = 1_000_000_000
STEP = 50_000_000


@pytest.fixture
def boundary():
  m = pytest.importorskip("openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc")
  return m.FcwBoundary()


def radar(distance):
  lead = NS(status=True, radar=True, radarTrackId=4, modelProb=.97, dRel=distance, vRel=-2., vLead=18.,
            vLeadK=18., aLeadK=0., aLead=0., aRel=0., jLead=0., score=1., aLeadTau=1.5,
            dPath=0., yRel=0., vLat=0., cutOutConfidence=0., cutOutTime=0.)
  errors = NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)
  return NS(radarErrors=errors, leadOne=lead, leadTwo=NS(status=False), leadsCutIn=[],
            closingMerge=False, leadCutInRisk=NS(status=False))


def frame(boundary, state, stamps, count, gap, rate=3., *, car=None, solve=None):
  lead, ego = np.zeros((13, 2)), np.zeros((13, 3))
  lead[7:10, 0] = gap + 4., gap, gap - 4.
  ego[8, 1] = rate
  state.mdMonoTime = stamps[1]
  state.carStateMonoTime = stamps[2] if car is None else car
  boundary.receive(*stamps, state, 20., True)
  boundary.prepare(lead, ego)
  boundary.observe(stamps[0] if solve is None else solve, *stamps[1:], state, 20., count)


def sequence(boundary, gaps=(.35, .1, -.2), step=STEP):
  for i, gap in enumerate(gaps):
    t = START + step * i
    frame(boundary, radar(22. - 2. * i * step * 1e-9), (t, t, t), i, gap)
    if i < 2:
      assert not boundary.warning(t, t, t)
  return START + step * 2


@pytest.mark.parametrize("gaps, step", [
  ((.7, .1, -.2), STEP),
  ((.35, .25, -.2), STEP),
  ((.35, .1, .01), STEP),
  ((.35, -.3, -.2), STEP),
  ((.35, .1, -.2), STEP // 2),
  ((.45, .1, -.2), STEP * 2),
  ((.3, .1, -.2), STEP * 2 + 1),
])
def test_requires_near_prior_two_strict_strikes_and_predicted_overlap(boundary, gaps, step):
  t = sequence(boundary, gaps, step)
  assert not boundary.warning(t, t, t)


@pytest.mark.parametrize("first_age, last_age, solve_delay, publish_delay, expected", [
  (0, STEP, 0, 0, False),            # the same vehicle sample fused with two radar frames
  (0, STEP + 1, 0, 0, False),        # out of order
  (STEP + 1, 0, 0, 0, False),        # skipped >100 ms of vehicle samples
  (0, 10, 2 * STEP - 10, 2 * STEP - 10, True),
  (0, 10, 2 * STEP - 9, 2 * STEP - 9, False),
  (0, 10, 0, 2 * STEP - 9, False),   # expired between solve and publication
])
def test_fused_vehicle_sample_must_advance_and_stay_fresh(boundary, first_age, last_age, solve_delay, publish_delay, expected):
  frame(boundary, radar(22.), [START] * 3, 0, .35, car=START - first_age)
  frame(boundary, radar(21.9), [START + STEP] * 3, 1, .1)
  t = START + STEP * 2
  frame(boundary, radar(21.8), [t] * 3, 2, -.2, car=t - last_age, solve=t + solve_delay)
  if last_age + solve_delay > boundary.FRESH_NS:
    assert boundary.previous is None
  assert boundary.warning(t + publish_delay, t, t) == expected


@pytest.mark.parametrize("v_rel, expected", [(-3.001, False), (-3., True), (-1., True), (-.999, False), (-.21, False)])
def test_both_closing_speed_estimates_must_agree_within_sample_skew(boundary, v_rel, expected):
  frame(boundary, radar(22.), [START] * 3, 0, .35)
  frame(boundary, radar(21.9), [START + STEP] * 3, 1, .1)
  t = START + 2 * STEP
  last = radar(21.8)
  last.leadOne.vRel = v_rel
  frame(boundary, last, [t] * 3, 2, -.2)
  assert boundary.warning(t, t, t) == expected


@pytest.mark.parametrize("path, value", [
  ("leadOne.radarTrackId", 5), ("leadOne.status", False), ("leadOne.radar", False),
  ("leadOne.modelProb", .9), ("leadOne.cutOutConfidence", .1), ("leadOne.dPath", -1.),
  ("leadOne.yRel", 1.), ("leadOne.vLat", np.nan), ("leadOne.dRel", 22.), ("leadOne.dRel", 18.),
  ("leadOne.vRel", .1), ("leadOne.vLead", 20.), ("leadOne.aLeadK", np.nan), ("leadOne.aLeadTau", np.inf),
  ("leadOne.aLeadTau", 1.51), ("leadOne.vLeadK", np.nan), ("leadOne.aLead", np.nan),
  ("leadOne.vLeadK", 19.), ("leadOne.aLead", -.1), ("leadOne.aRel", np.nan), ("leadOne.jLead", np.nan),
  ("leadOne.score", np.nan), ("leadOne.cutOutTime", 1.5), ("leadOne.cutOutTime", np.nan),
  ("leadTwo.status", True), ("radarErrors.radarFault", True), ("radarErrors.canError", True),
  ("leadCutInRisk.status", True), ("leadsCutIn", [1]), ("closingMerge", True),
])
def test_rejects_changed_ambiguous_or_invalid_lead(boundary, path, value):
  state = radar(21.9)
  obj, _, attr = path.rpartition(".")
  setattr(getattr(state, obj) if obj else state, attr, value)
  frame(boundary, radar(22.), [START] * 3, 0, .35)
  frame(boundary, state, [START + STEP] * 3, 1, .1)
  t = START + STEP * 2
  frame(boundary, radar(21.8), [t] * 3, 2, -.2)
  assert not boundary.warning(t, t, t)


@pytest.mark.parametrize("index, delta", [(0, -1), (0, STEP * 2 + 1), (1, -STEP), (1, -STEP - 1), (2, -STEP)])
def test_skew_stale_repeated_or_reversed_clock_breaks_chain(boundary, index, delta):
  frame(boundary, radar(22.), [START] * 3, 0, .35)
  stamps = [START + STEP] * 3
  stamps[index] += delta
  frame(boundary, radar(21.9), stamps, 1, .1)
  t = START + STEP * 2
  frame(boundary, radar(21.8), [t] * 3, 2, -.2)
  assert not boundary.warning(t, t, t)


def test_departure_or_reset_cannot_reuse_prior_evidence(boundary):
  for reason in ("depart", "reset", "velocity", "lost_count"):
    frame(boundary, radar(22.), [START] * 3, 0, .35)
    state = radar(21.9)
    if reason == "depart":
      state.leadOne.yRel, state.leadOne.vLat = -.95, -2.
    if reason == "reset":
      boundary.clear()
    frame(boundary, state, [START + STEP] * 3, 0 if reason == "lost_count" else 1, .1, np.inf if reason == "velocity" else 3.)
    t = START + STEP * 2
    frame(boundary, radar(21.8), [t] * 3, 2, -.2)
    assert not boundary.warning(t, t, t)


def test_supplemental_warning_is_bound_to_one_fresh_plan(boundary):
  t = sequence(boundary)
  assert boundary.warning(t, t, t)
  assert not boundary.warning(t - 1, t, t)
  assert not boundary.warning(t + 1, t + 1, t)
  assert not boundary.warning(t + 1, t, t + 1)
  assert not boundary.warning(t + boundary.FRESH_NS + 1, t, t)
  boundary.observe(t, t, t, radar(21.8), 20., 2)
  assert not boundary.warning(t, t, t)


@pytest.mark.parametrize("case", ["baseline", "scc", "y_jump", "path_jump", "lateral"])
def test_only_a_continuous_physical_track_qualifies(boundary, case):
  for i, gap in enumerate((.35, .1, -.2)):
    state = radar(22. - i * .1)
    lead = state.leadOne
    side = .95 if i == 1 else -.95
    if case == "scc":
      lead.radarTrackId = 0
    elif case == "y_jump":
      lead.yRel = side
    elif case == "path_jump":
      lead.dPath = side
    elif case == "lateral":
      lead.yRel, lead.dPath, lead.vLat = .29 * i, -.29 * i, 1.
    frame(boundary, state, [START + i * STEP] * 3, i, gap)
  t = START + 2 * STEP
  assert boundary.warning(t, t, t) == (case in ("baseline", "lateral"))


@pytest.mark.parametrize("case", [
  "ten_hz", "healthy", "invalid", "fault", "new_id", "missing", "scc", "side", "cut_in", "away", "frozen",
  "wrong_model", "future_model", "zero_model", "old_car", "future_car", "zero_car", "old_radar",
])
def test_poll_without_a_solve_can_break_but_not_build_history(boundary, case):
  frame(boundary, radar(22.), [START] * 3, 0, .35)
  frame(boundary, radar(21.8), [START + 2 * STEP] * 3, 1, .1)
  t = START + 3 * STEP
  state = radar(21.7)
  model = {"future_model": t + 1, "zero_model": 0}.get(case, t)
  state.mdMonoTime = model - int(case == "wrong_model")
  state.carStateMonoTime = {"old_car": t - boundary.FRESH_NS - 1, "future_car": t + 1, "zero_car": 0}.get(case, t)
  now = t + boundary.FRESH_NS + 1 if case == "old_radar" else t
  if case == "fault":
    state.radarErrors.radarFault = True
  elif case == "new_id":
    state.leadOne.radarTrackId += 1
  elif case == "missing":
    state.leadOne.status = False
  elif case == "scc":
    state.leadOne.radarTrackId = 0
  elif case == "side":
    state.leadOne.yRel = .9
  elif case == "cut_in":
    state.leadsCutIn = [1]
  elif case == "away":
    state.leadOne.vRel = .1
  elif case == "frozen":
    state.leadOne.dRel = 21.8
  if case != "ten_hz":
    boundary.receive(now, model, t, state, 20., case != "invalid")
    assert not boundary.warning(t, t, t)
  end = t + STEP
  frame(boundary, radar(21.6), [end] * 3, 2, -.2)
  assert boundary.warning(end, end, end) == (case in ("ten_hz", "healthy"))


@pytest.mark.parametrize("case", ["valid", "no_poll", "other_model", "other_radar", "other_track", "bad_overlay"])
def test_solve_must_use_the_latest_matching_sources(boundary, case):
  frame(boundary, radar(22.), [START] * 3, 0, .35)
  frame(boundary, radar(21.9), [START + STEP] * 3, 1, .1)
  t = START + 2 * STEP
  state = radar(21.8)
  state.mdMonoTime = state.carStateMonoTime = t
  if case != "no_poll":
    boundary.receive(t, t, t, state, 20., True)
  if case == "other_track":
    state.leadOne.radarTrackId += 1
  elif case == "bad_overlay":
    state.leadOne.vRel = 0.
  lead, ego = np.zeros((13, 2)), np.zeros((13, 3))
  lead[7:10, 0] = 3.8, -.2, -4.2
  ego[8, 1] = 3.
  model = t - int(case == "other_model")
  stamp = t - int(case == "other_radar")
  boundary.prepare(lead, ego)
  boundary.observe(t, model, stamp, state, 20., 2)
  assert boundary.warning(t, model, stamp) == (case == "valid")
