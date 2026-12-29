from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_lib.ev4_overtake import ReturnGate
from openpilot.selfdrive.controls.tests.test_bus_lane_overtake import _car, _cm, _helper, _model, _radar

State = log.LaneChangeState


def _step(h, car, radar, *, valid=True):
  h.update(car, _model(), True, .1, _cm(), radar, assistant_valid=valid)


def _track(distance, relative, *, left=False):
  return SimpleNamespace(status=True, dRel=distance, vRel=relative, dPath=3.5 if left else -3.5)


def _queue(direction):
  h, car, radar = _helper(), _car(lane=2 if direction == "pass" else 1), _radar()
  h.keepRightLaneTime = 15
  if direction == "return":
    h.auto_overtake_return_pending = True
    h.auto_overtake_return_wait_timer = 5.
    h.auto_overtake_return_clear_timer = 3.
  elif direction == "keep":
    h.keep_right_lane1_timer = 15.
    h.keep_right_clear_timer = 3.
  for _ in range(25):
    _step(h, car, radar)
    if h.lane_change_state == State.preLaneChange:
      break
  assert h.lane_change_state == State.preLaneChange
  return h, car, radar


@pytest.mark.parametrize("mode, expected", [
  ("pass", log.LaneChangeDirection.left),
  ("return", log.LaneChangeDirection.right),
  ("keep", log.LaneChangeDirection.right),
])
def test_automatic_wait_alert_precedes_control_without_a_driver_blinker(mode, expected):
  h, car, radar = _queue(mode)
  assert not car.leftBlinker and not car.rightBlinker
  assert h.lane_change_alert_direction == expected
  assert h.lane_change_direction == log.LaneChangeDirection.none
  assert h.desire == log.Desire.none
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  assert h.lane_change_direction == expected
  assert h.lane_change_alert_direction == log.LaneChangeDirection.none


@pytest.mark.parametrize("distance, relative", [(43.8, -1.8), (69.8, -3.7), (70.1, -2.2), (82.7, -3.), (50.9, -.4)])
@pytest.mark.parametrize("source", ["leadsRight", "leadsRight2", "leadRight", "leadsCutIn", "vision"])
def test_return_waits_when_closing_on_right_lane(distance, relative, source):
  h, car, radar, model = _helper(), _car(v_kph=90.), _radar(), _model()
  obj = _track(distance, relative)
  if source == "vision":
    model.leadsV3 = [SimpleNamespace(prob=.9, x=[distance], y=[3.4], v=[car.vEgo + relative])]
  else:
    setattr(radar, source, obj if source == "leadRight" else [obj])
  assert not h._auto_overtake_return_right_safe(car, model, radar)
  assert h._auto_overtake_return_right_safe(car, _model(), _radar())


def test_return_wait_reports_first_live_gate_and_consecutive_clearance():
  h, car, radar = _helper(), _car(lane=1), _radar()
  h.auto_overtake_return_pending = True
  _step(h, car, radar)
  assert h.ev4_return_progress == (ReturnGate.MINIMUM, .05, .05)
  h.auto_overtake_return_wait_timer = 8.
  h.auto_overtake_return_clear_timer = 2.95
  car.rightBlindspot = True
  _step(h, car, radar)
  assert h.ev4_return_progress == (ReturnGate.BLINDSPOT, 8.05, 0.)
  car.rightBlindspot = False
  _step(h, car, radar)
  assert h.ev4_return_progress == pytest.approx((ReturnGate.DWELL, 8.1, .05))
  h.right.lane_line_info_mod = 1
  _step(h, car, radar)
  assert h.ev4_return_progress == pytest.approx((ReturnGate.LINE, 8.15, 0.))
  h.right.lane_line_info_mod = 0
  car.tbtRightRearBlocked = True
  _step(h, car, radar)
  assert h.ev4_return_progress[0] == ReturnGate.REAR
  car.tbtRightRearBlocked = False
  h.ev4_traffic.right_changed = True
  assert h._auto_overtake_return_gate(car, _model(), radar) == ReturnGate.CHANGED
  h.ev4_traffic.right_changed = False
  radar.ev4ReturnLead = SimpleNamespace(radar=True, status=True, radarTrackId=34, dRel=137., vRel=-6., dPath=-3.)
  assert h._auto_overtake_return_gate(car, _model(), radar) == ReturnGate.REPASS
  car.cruiseState.enabled = False
  _step(h, car, radar)
  assert h.ev4_return_progress == (0, 0., 0.)


@pytest.mark.parametrize("direction", ["return", "keep"])
def test_return_rechecks_right_and_requires_clear_interval(direction):
  h, car, radar = _queue(direction)
  radar.leadsRight = [_track(70., -2.2)]
  _step(h, car, radar)
  assert h.lane_change_state == State.off and not h.ssikssik_lane_change_count
  if direction == "return":
    assert h.ev4_return_progress[0] == ReturnGate.FRONT
  radar.leadsRight = [_track(75., 1.5)]
  # Retrying an aborted pass return also restarts its five-second minimum wait.
  for _ in range(99 if direction == "return" else 59):
    _step(h, car, radar)
    assert h.lane_change_state == State.off
  for _ in range(4):
    _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  assert h.lane_change_direction == log.LaneChangeDirection.right


@pytest.mark.parametrize("left", [False, True])
def test_projected_rear_track_beyond_display_range(left):
  h, car, radar = _helper(), _car(), _radar()
  clear = h._auto_overtake_left_safe if left else h._auto_overtake_return_right_safe
  obj = _track(-35., 8., left=left)
  setattr(radar, "leadsLeft2" if left else "leadsRight2", [obj])
  assert not clear(car, _model(), radar)
  obj.vRel = -2.
  assert clear(car, _model(), radar)


def test_pass_waits_for_left_car_to_pull_further_ahead():
  h, car, radar = _helper(), _car(v_kph=97.), _radar()
  radar.leadsLeft = [_track(34.3, 6.3, left=True)]
  assert not h._auto_overtake_left_safe(car, _model(), radar)
  radar.leadsLeft[0].dRel = 50.
  assert h._auto_overtake_left_safe(car, _model(), radar)


@pytest.mark.parametrize("distance, relative", [(125.9, -5.5), (105.4, -2.4), (27.1, 1.)])
def test_no_pass_for_distant_or_pulling_away_lead(distance, relative):
  h, car = _helper(), _car(v_kph=95.)
  h.autoOvertakeFastSpeedDiffKph = 7
  radar = _radar(v_lead_kph=95. + 3.6 * relative, d_rel=distance)
  radar.leadOne.vRel = relative
  for _ in range(125):
    _step(h, car, radar)
    assert not h.auto_overtake_in_progress
  assert h.auto_overtake_slow_timer == h.auto_overtake_fast_timer == 0.


@pytest.mark.parametrize("source", ["hda", "hda_section", "cam", "section", "school"])
def test_speed_limit_is_not_evidence_of_a_slow_lead(source):
  h, car, radar, nav = _helper(), _car(v_kph=83.5), _radar(v_lead_kph=83.), _cm()
  h.autoOvertakeFastSpeedDiffKph = 7
  nav.desiredSource, nav.desiredSpeed = source, 88
  for _ in range(125):
    h.update(car, _model(), True, .1, nav, radar)
    assert not h.auto_overtake_in_progress
  radar.leadOne.vLead = 70. / 3.6
  for _ in range(20):
    h.update(car, _model(), True, .1, nav, radar)
  assert h.auto_overtake_in_progress


@pytest.mark.parametrize("setting, cutoff", [(30, 77.), (40, 66.), (50, 55.), (70, 33.)])
@pytest.mark.parametrize("fast", [False, True])
def test_ev4_pass_uses_configured_speed_drop(setting, cutoff, fast):
  h, car = _helper(), _car(v_kph=cutoff, v_cruise_kph=110.)
  radar = _radar(v_lead_kph=cutoff - 3., d_rel=25.)
  h.autoOvertakeMaxDropPct = setting
  h.autoOvertakeFastSpeedDiffKph = 20 if fast else 0
  for _ in range(110):
    _step(h, car, radar)
    assert h.lane_change_state == State.off and not h.auto_overtake_in_progress
  assert not (h.auto_overtake_slow_timer or h.auto_overtake_fast_timer or h.auto_overtake_left_clear_timer)
  assert h.autoOvertakeMaxDropPct == setting
  car.vEgo += .1
  for _ in range(25 if fast else 110):
    _step(h, car, radar)
    if h.auto_overtake_in_progress:
      break
  assert h.auto_overtake_in_progress


@pytest.mark.parametrize("fast", [False, True])
def test_ev4_zero_disables_speed_drop_cutoff(fast):
  h, car = _helper(), _car(v_kph=35., v_cruise_kph=120.)
  h.autoOvertakeMaxDropPct = 0
  h.autoOvertakeFastSpeedDiffKph = 20 if fast else 0
  radar = _radar(v_lead_kph=32., d_rel=25.)
  for _ in range(25 if fast else 110):
    _step(h, car, radar)
    if h.auto_overtake_in_progress:
      break
  assert h.auto_overtake_in_progress


@pytest.mark.parametrize("speed, cruise", [(float("nan"), 30.), (float("inf"), 30.), (22., float("nan")), (22., float("inf")), (22., 0.)])
def test_ev4_zero_cutoff_still_rejects_invalid_speed(speed, cruise):
  h = _helper()
  h.autoOvertakeMaxDropPct = 0
  assert h._too_slow_to_pass(speed, cruise)


@pytest.mark.parametrize("direction, setting, expected", [
  ("pass", 0, log.LaneChangeDirection.left),
  ("pass", 40, log.LaneChangeDirection.none),
  ("pass", 50, log.LaneChangeDirection.left),
  ("return", 40, log.LaneChangeDirection.right),
  ("keep", 40, log.LaneChangeDirection.right),
])
def test_ev4_rechecks_speed_drop_only_before_starting_a_pass(direction, setting, expected):
  h, car, radar = _queue(direction)
  h.autoOvertakeMaxDropPct = setting
  car.vCruise = 255  # Unset, use stock cruise in m/s.
  car.cruiseState.speed = 110. / 3.6
  car.vEgo = 63.82 / 3.6
  radar.leadOne.dRel, radar.leadOne.vLead = 15.9, car.vEgo - .1
  _step(h, car, radar)
  if expected == log.LaneChangeDirection.none:
    assert h.lane_change_state == State.off and not h.auto_overtake_in_progress
    assert not h.ssikssik_lane_change_count and not h.auto_overtake_return_pending
  else:
    assert h.lane_change_state == State.laneChangeStarting
    assert h.lane_change_direction == expected


@pytest.mark.parametrize("loss", ["invalid", "can", "missing"])
def test_ev4_pending_return_does_not_survive_a_missing_input(loss):
  h, car, radar = _helper(), _car(lane=1), _radar()
  h.auto_overtake_return_pending = True
  h.auto_overtake_return_wait_timer = 13.65
  h.auto_overtake_return_clear_timer = 2.95
  car.canValid = loss != "can"
  _step(h, car, None if loss == "missing" else radar, valid=loss != "invalid")
  assert not h.auto_overtake_return_pending
  assert h.auto_overtake_return_wait_timer == h.auto_overtake_return_clear_timer == 0.
  car.canValid = True
  radar.leadOne.status = False
  for _ in range(140):
    _step(h, car, radar)
    assert not h.auto_overtake_return_in_progress and h.lane_change_state == State.off


@pytest.mark.parametrize("loss", ["starting", "finishing", "none"])
def test_ev4_interrupted_pass_finishes_with_cooldown_but_cannot_arm_return(loss):
  h, car, radar = _queue("pass")
  # A prior interruption must not disqualify a newly admitted, fully observed pass.
  h.ev4_pass_interrupted = True
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting and not h.ev4_pass_interrupted
  _step(h, car, radar, valid=loss != "starting")
  assert h.lane_change_state == State.laneChangeStarting
  h.lane_change_state = State.laneChangeFinishing
  h.lane_change_ll_prob = .995
  car.vehicleNaviCurrentLane = 1
  _step(h, car, radar, valid=loss != "finishing")
  assert h.lane_change_state not in (State.laneChangeStarting, State.laneChangeFinishing)
  assert h.auto_overtake_cooldown == h.autoOvertakeCooldown
  assert h.auto_overtake_return_pending == (loss == "none")


def test_ev4_drop_after_pass_started_does_not_interrupt_active_change():
  h, car, radar = _queue("pass")
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  car.vEgo = 63.82 / 3.6
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting and h.auto_overtake_in_progress


@pytest.mark.parametrize("fault", ["lost", "changed", "vision_only"])
def test_fast_pass_rechecks_confirmed_lead(fault):
  h, car, radar = _queue("pass")
  if fault == "lost":
    radar.leadOne.status = False
  elif fault == "changed":
    radar.leadOne.radarTrackId += 1
  else:
    radar.leadOne.radar = False
  _step(h, car, radar)
  assert not h.auto_overtake_in_progress and h.lane_change_state == State.off


@pytest.mark.parametrize("direction", ["pass", "return", "keep"])
@pytest.mark.parametrize("override", ["gasPressed", "brakePressed", "steeringPressed", "stale"])
def test_no_automatic_pulse_survives_override_or_stale_radar(direction, override):
  h, car, radar = _queue(direction)
  if override != "stale":
    setattr(car, override, True)
  for _ in range(130):
    _step(h, car, radar, valid=override != "stale")
    assert h.lane_change_state == State.off and not h.ssikssik_lane_change_count
  assert not (h.auto_overtake_in_progress or h.auto_overtake_return_in_progress or h.keep_right_in_progress)


@pytest.mark.parametrize("direction", ["pass", "return", "keep"])
@pytest.mark.parametrize("executing", [False, True])
def test_countersteer_cancels_both_automatic_paths(direction, executing):
  h, car, radar = _queue(direction)
  if executing:
    _step(h, car, radar)
    assert h.lane_change_state == State.laneChangeStarting
  car.steeringPressed, car.steeringTorque = True, -2. if direction == "pass" else 2.
  _step(h, car, radar)
  assert h.lane_change_state == State.off and not h.auto_overtake_return_pending
  car.steeringPressed, car.steeringTorque = False, 0.
  for _ in range(500):
    _step(h, car, radar)
    assert not (h.auto_overtake_in_progress or h.auto_overtake_return_in_progress or h.keep_right_in_progress)


def test_pedal_or_input_gap_does_not_abort_ongoing_lateral_move():
  h, car, radar = _queue("pass")
  _step(h, car, radar)
  car.gasPressed = True
  _step(h, car, radar, valid=False)
  assert h.lane_change_state == State.laneChangeStarting and h.auto_overtake_in_progress


@pytest.mark.parametrize("mode,direction", [("pass", "left"), ("return", "right"), ("keep", "none")])
def test_only_executing_auto_change_has_an_announcement_origin(mode, direction):
  h, car, radar = _queue(mode)
  assert not h.keep_right_lane_change and h.auto_overtake_direction == log.LaneChangeDirection.none
  _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  assert h.keep_right_lane_change == (mode == "keep")
  assert h.auto_overtake_direction == getattr(log.LaneChangeDirection, direction)


def test_keep_right_completion_observes_configured_pass_cooldown():
  h, car, radar = _queue("keep")
  _step(h, car, radar)
  h.lane_change_state = State.laneChangeFinishing
  h.lane_change_ll_prob = .995
  car.vehicleNaviCurrentLane = 2
  _step(h, car, radar)
  assert not h.keep_right_lane_change
  assert h.auto_overtake_cooldown == h.autoOvertakeCooldown
  for _ in range(80):
    _step(h, car, radar)
    assert not h.auto_overtake_in_progress
  for _ in range(50):
    _step(h, car, radar)
  assert h.auto_overtake_in_progress


@pytest.mark.parametrize("pending", [False, True])
def test_driver_holding_left_prevents_other_automatic_right_retry(pending):
  h, car, radar = _helper(), _car(lane=1), _radar()
  h.keepRightLaneTime = 15
  h.auto_overtake_return_pending = pending
  h.keep_right_lane1_timer = 0. if pending else 14.
  car.steeringPressed, car.steeringTorque = True, 2.
  _step(h, car, radar)
  car.steeringPressed, car.steeringTorque = False, 0.
  for _ in range(700):
    _step(h, car, radar)
    assert not h.auto_overtake_return_pending
    assert h.lane_change_state == State.off
  for _ in range(900):
    _step(h, car, radar)
    if h.lane_change_state == State.laneChangeStarting:
      break
  assert h.keep_right_in_progress and h.lane_change_direction == log.LaneChangeDirection.right


def test_manual_lever_still_works_during_automatic_hold():
  h, car, radar = _helper(), _car(), _radar()
  h.ev4_auto_lane_hold = 60.
  _step(h, car, radar)
  car.leftBlinker = True
  car.leftBlinkerStalkCount += 1
  for _ in range(4):
    _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting
  assert h.lane_change_direction == log.LaneChangeDirection.left and not h.auto_overtake_in_progress


def test_keep_right_checks_rear_approach_with_passing_disabled(monkeypatch):
  h, car, radar = _helper(), _car(lane=1), _radar()
  h.autoOvertakeEnabled = False
  h.keepRightLaneTime = 15
  for i in range(9):
    monkeypatch.setattr("time.monotonic", lambda i=i: 100. + i * .05)
    car.rightRearLongDist = 24.9 - i * .2
    _step(h, car, radar)
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)


def test_rightmost_lane_blocks_stale_return_despite_open_geometry():
  h, car, radar = _helper(), _car(lane=2, count=2), _radar()
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)
  car.vehicleNaviCurrentLane = 1
  assert h._auto_overtake_return_right_safe(car, _model(), radar)


def test_radar_fault_cancels_queued_keep_right():
  h, car, radar = _queue("keep")
  radar.radarErrors.radarFault = True
  _step(h, car, radar)
  assert not h.keep_right_in_progress and not h.ssikssik_lane_change_count
  assert h.lane_change_state == State.off


def test_countersteering_a_lamp_only_right_change_also_prevents_automatic_retry():
  h, car, radar = _helper(), _car(lane=1), _radar()
  h.keepRightLaneTime = 15
  _step(h, car, radar)
  car.rightBlinker = True
  for _ in range(4):
    _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting and not h.keep_right_in_progress
  car.steeringPressed, car.steeringTorque = True, 2.
  _step(h, car, radar)
  assert h.lane_change_state == State.off
  car.rightBlinker = car.steeringPressed = False
  car.steeringTorque = 0.
  for _ in range(500):
    _step(h, car, radar)
    assert not h.keep_right_in_progress


def _measured(track_id, distance, relative, *, left=False):
  obj = _track(distance, relative, left=left)
  obj.radar, obj.radarTrackId = True, track_id
  return obj


def _observe(h, car, radar, frame, *, valid=True):
  radar.mdMonoTime = 1_000_000_000 + frame * 50_000_000
  h.ev4_traffic.update(car, radar, valid)


def _pulling_away():
  h, car, radar = _helper(), _car(v_kph=96.), _radar()
  for frame in range(161):
    t = (frame - 160) * .05
    # The same vehicle is leaving the blind spot and pulling further ahead.
    radar.leadsLeft = [_measured(2126, 34. + 6.2*t + .3*t*t, 6.2 + .6*t, left=True)]
    _observe(h, car, radar, frame)
  return h, car, radar


@pytest.mark.parametrize("change", ["new_id", "jump", "stale", "drop", "fault", "blind", "cut_in", "rear", "slow"])
def test_left_gap_credit_requires_continuous_opening_and_clear_side(change):
  h, car, radar = _pulling_away()
  assert h._auto_overtake_left_safe(car, _model(), radar)
  lead = radar.leadsLeft[0]
  if change == "new_id":
    lead.radarTrackId += 1
  elif change == "jump":
    lead.dRel += 3.
  elif change == "drop":
    radar.leadsLeft = []
    _observe(h, car, radar, 161)
    radar.leadsLeft = [lead]
  elif change == "fault":
    radar.radarErrors.radarFault = True
    _observe(h, car, radar, 161)
    radar.radarErrors.radarFault = False
  elif change == "blind":
    car.leftBlindspot = True
    _observe(h, car, radar, 161)
    car.leftBlindspot = False
  elif change == "cut_in":
    radar.leadsCutIn = [_measured(83, 40., 4., left=True)]
  elif change == "rear":
    radar.leadsLeft2 = [_measured(19, -31., 8., left=True)]
  elif change == "slow":
    lead.vRel = 1.
  _observe(h, car, radar, 170 if change == "stale" else 162)
  assert not h._auto_overtake_left_safe(car, _model(), radar)


def test_current_gap_floor_still_applies_to_fast_departing_left_car():
  h, car, radar = _pulling_away()
  car.vEgo = 105. / 3.6
  assert not h._auto_overtake_left_safe(car, _model(), radar)


def test_replayed_frame_cannot_build_a_new_opening():
  h, car, radar = _helper(), _car(), _radar()
  for j in range(180):
    radar.leadsLeft = [_measured(51, 12. + .12*j, 3. + .02*j, left=True)]
    _observe(h, car, radar, 0)
  assert not h._auto_overtake_left_safe(car, _model(), radar)


@pytest.mark.parametrize("change", ["replacement", "missing", "closing", "invalid", "cut_in"])
def test_opening_right_track_does_not_lend_clearance_to_new_traffic(change):
  h, car, radar = _helper(), _car(v_kph=90.), _radar()
  for frame in range(41):
    radar.leadsRight = [_measured(42, 59. + frame * .15, 3.)]
    _observe(h, car, radar, frame)
  assert h._auto_overtake_return_right_safe(car, _model(), radar)
  if change == "replacement":
    radar.leadsRight[0].radarTrackId += 1
  elif change == "missing":
    radar.leadsRight = []
  elif change == "closing":
    radar.leadsRight[0].vRel = -1.
  elif change == "cut_in":
    radar.leadsCutIn = [_measured(81, 65., -1.)]
  _observe(h, car, radar, 41, valid=change != "invalid")
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)


def test_receding_doppler_does_not_override_observed_closure():
  h, car, radar = _helper(), _car(v_kph=90.), _radar()
  for frame in range(41):
    radar.leadsRight = [_measured(42, 79. - frame * .1, 1.)]
    _observe(h, car, radar, frame)
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)


@pytest.mark.parametrize("change", ["right_lane", "short_line", "weak_line", "near", "no_radar", "different_lead", "side_radar"])
def test_curved_lane_exclusion_requires_matching_ego_lead_and_preserves_vetoes(change):
  h, car, radar, model = _helper(), _car(v_kph=105.), _radar(d_rel=61.), _model()
  radar.leadOne.dPath = .2
  for line in model.laneLines:
    line.x = [0., 60., 120.]
    line.y.extend([line.y[0] + .55, line.y[0] + 1.1])
  lead = SimpleNamespace(prob=.99, x=[60.], y=[1.6], v=[26.5])
  model.leadsV3 = [lead]
  assert h._auto_overtake_return_right_safe(car, model, radar)
  if change == "right_lane":
    lead.y = [3.5]
  elif change == "short_line":
    model.laneLines[2].x = [0., 20., 40.]
  elif change == "weak_line":
    model.laneLineProbs[2] = .6
  elif change == "near":
    radar.leadOne.dRel = lead.x[0] = 30.
    lead.y[0] = 1.35
  elif change == "no_radar":
    radar.leadOne.radar = False
  elif change == "different_lead":
    radar.leadOne.dRel = 90.
  else:
    radar.leadsRight = [_measured(45, 61., -1.)]
  assert not h._auto_overtake_return_right_safe(car, model, radar)


@pytest.mark.parametrize("scenario", ["same", "renumbered", "changed", "reacquired", "same_after_dropout", "stale", "pedal"])
def test_countersteer_requires_a_new_closing_lead_before_early_rearm(scenario):
  h, car, radar = _queue("pass")
  radar.leadOne.dRel = 32.
  radar.leadOne.vRel = -1.
  radar.mdMonoTime = 1_000_000_000
  car.steeringPressed, car.steeringTorque = True, -2.
  _step(h, car, radar)
  assert h.ev4_auto_lane_hold == 60.
  car.steeringPressed = False
  car.steeringTorque = 0.
  for frame in range(1, 240):
    radar.mdMonoTime += 50_000_000
    if scenario in ("changed", "renumbered", "stale", "pedal"):
      radar.leadOne.radarTrackId = 38
    radar.leadOne.status = scenario not in ("reacquired", "same_after_dropout") or frame >= 60
    radar.leadOne.dRel = (32. if scenario in ("same", "renumbered", "same_after_dropout") else 54.) - frame * .05
    car.gasPressed = scenario == "pedal"
    _step(h, car, radar, valid=not (scenario == "stale" and frame == 150))
    if frame < 200:
      assert not h.auto_overtake_in_progress
  assert h.auto_overtake_in_progress == (scenario in ("changed", "reacquired"))
  if scenario == "same_after_dropout":
    assert h.ev4_auto_lane_hold > 40.


@pytest.mark.parametrize("evidence", ["passed", "drop_only", "no_bsd", "missing_bsd_input"])
def test_driver_cancelled_right_retry_needs_passage_and_new_wait(evidence):
  h, car, radar = _queue("return")
  car.tbtRearInputsAvailable = evidence != "missing_bsd_input"
  car.steeringPressed, car.steeringTorque = True, 2.
  radar.mdMonoTime = 1_000_000_000
  _step(h, car, radar)
  car.steeringPressed, car.steeringTorque = False, 0.
  for frame in range(1, 621):
    radar.mdMonoTime += 50_000_000
    radar.leadsRight = [_measured(91, 20. - frame * .2, -4.)] if frame < 95 and evidence != "drop_only" else []
    car.rightBlindspot = car.rightBlindspotOem = evidence != "no_bsd" and 90 <= frame < 130
    _step(h, car, radar)
    if frame < 550:
      assert not h.keep_right_in_progress and not h.auto_overtake_return_in_progress
    if h.keep_right_in_progress:
      break
  assert h.keep_right_in_progress == (evidence == "passed")


def test_left_closing_projection_preserves_full_ev4_buffer():
  h, car, radar = _helper(), _car(v_kph=90.), _radar()
  radar.leadsLeft = [_measured(73, 46., -2., left=True)]
  # The projected 40 m clears 1.2 s, but not the EV4 1.7 s buffer.
  assert not h._auto_overtake_left_safe(car, _model(), radar)


def test_only_sustained_right_separation_can_shorten_the_return_headway():
  h, car, radar = _helper(), _car(v_kph=99.), _radar()
  for frame in range(41):
    radar.leadsRight = [_measured(2846, 39. + frame * .2, 4.)]
    _observe(h, car, radar, frame)
  assert h._auto_overtake_return_right_safe(car, _model(), radar)
  radar.leadsCutIn = radar.leadsRight
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)
  radar.leadsCutIn = []
  radar.leadsRight[0].vRel = 1.8
  _observe(h, car, radar, 41)
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)


@pytest.mark.parametrize("replacement", [True, False])
def test_lost_rapidly_closing_right_target_delays_new_clear_interval(replacement):
  h, car, radar = _helper(), _car(v_kph=105.), _radar()
  radar.leadsRight = [_measured(3101, 96., -12.8)]
  _observe(h, car, radar, 0)
  radar.leadsRight = [_measured(3102, 120., 1.)] if replacement else []
  for frame in range(1, 43):
    _observe(h, car, radar, frame)
    assert h._auto_overtake_return_right_safe(car, _model(), radar) == (frame >= 41)


def test_curved_road_vision_distance_is_relative_to_the_camera():
  h, car, radar, model = _helper(), _car(v_kph=105.), _radar(d_rel=46.), _model()
  radar.leadOne.dPath = .2
  for line in model.laneLines:
    line.x = [0., 60.]
    line.y.append(line.y[0] + 1.)
  model.leadsV3 = [SimpleNamespace(prob=.99, x=[49.3], y=[1.7], v=[31.])]
  assert h._auto_overtake_return_right_safe(car, model, radar)
  model.leadsV3[0].x[0] = 42.7
  assert not h._auto_overtake_return_right_safe(car, model, radar)


@pytest.mark.parametrize("direction", ["pass", "return"])
@pytest.mark.parametrize("executing", [False, True])
def test_countersteer_keeps_ev4_hold_records_side_and_runs_shared_cleanup(direction, executing, monkeypatch):
  h, car, radar = _queue(direction)
  h.autoOvertakeCooldown, h.auto_overtake_cooldown = 120, 0.
  radar.mdMonoTime = 1_000_000_000
  if executing:
    _step(h, car, radar)
    assert h.lane_change_state == State.laneChangeStarting
    radar.mdMonoTime += 50_000_000
  calls = []
  original = h._cancel_lane_change_by_countersteer
  monkeypatch.setattr(h, "_cancel_lane_change_by_countersteer", lambda *a: (calls.append(a), original(*a)))
  car.steeringPressed, car.steeringTorque = True, -2. if direction == "pass" else 2.
  _step(h, car, radar)
  # EV4 keeps its own 60 s hold, which re-arms early after a traffic change, instead of the configured pass wait.
  assert h.ev4_auto_lane_hold == 60.
  assert h.ev4_traffic.cancel_side == (1 if direction == "pass" else 2)  # BLINKER_LEFT / BLINKER_RIGHT
  if not executing:
    assert h.auto_overtake_cooldown == 0.
  assert len(calls) == 1  # merge-left / ATC cancellation is recorded in the waiting phase too


@pytest.mark.parametrize("direction", ["pass", "return"])
@pytest.mark.parametrize("distance,active,allowed", [
  (0., False, False),
  (0., True, True),
  (-1., True, False),
  (19.9, True, False),
  (23., False, True),
  (24.9, True, False),
  (25., True, False),
  (float("nan"), True, False),
  (float("inf"), True, False),
])
def test_ev4_automatic_pass_requires_observable_rear_gap(direction, distance, active, allowed):
  h, car, radar = _queue(direction)
  car.ev4RearDisplayActive = active
  setattr(car, "leftRearLongDist" if direction == "pass" else "rightRearLongDist", distance)
  if allowed:
    for _ in range(16):
      _step(h, car, radar)
    assert h.lane_change_state == State.laneChangeStarting
  else:
    for _ in range(30):
      _step(h, car, radar)
      assert h.lane_change_state != State.laneChangeStarting


def test_ev4_loss_of_rear_evidence_breaks_clear_window():
  h, car, radar = _helper(), _car(), _radar()
  for _ in range(50):
    car.leftRearLongDist = 0.
    car.ev4RearDisplayActive = False
    _step(h, car, radar)
    assert h.lane_change_state == State.off
  car.ev4RearDisplayActive = True
  for _ in range(15):
    _step(h, car, radar)
    assert h.lane_change_state == State.off
  _step(h, car, radar)
  assert h.lane_change_state == State.preLaneChange


def test_ev4_receding_249_requires_active_display():
  h, car, radar = _helper(), _car(), _radar()
  car.ev4RearDisplayActive = True
  for d in (22.0, 23.0, 24.0, 24.6, 24.9):
    car.leftRearLongDist = d
    h.left._update_rear_far(d, False)
  assert h.left.rear_far_receded_out and not h.left.rear_far_blocked
  assert h._auto_overtake_left_safe(car, _model(), radar)
  car.ev4RearDisplayActive = False
  assert not h._auto_overtake_left_safe(car, _model(), radar)


@pytest.mark.parametrize("direction,mask", [("pass", 1), ("return", 2), ("keep", 2)])
@pytest.mark.parametrize("case", ["clear", "opposite", "saturated", "near", "lost", "bsd"])
def test_hda_off_object_observation(direction, mask, case):
  h, car, radar = _queue(direction)
  car.ev4RearDisplayActive = False
  car.ev4RearObjectClear = 3 - mask if case == "opposite" else mask
  side = "left" if direction == "pass" else "right"
  setattr(car, side + "RearLongDist", {"saturated": 25., "near": 9.}.get(case, 0.))
  setattr(car, side + "Blindspot", case == "bsd")
  for i in range(16):
    if case == "lost" and i == 0:
      car.ev4RearObjectClear = 0
    _step(h, car, radar)
    if case != "clear":
      assert h.lane_change_state != State.laneChangeStarting
  if case == "clear":
    assert h.lane_change_state == State.laneChangeStarting


@pytest.mark.parametrize("mask", [0, 1, 4, 6])
def test_keep_right_requires_continuous_right_rear_evidence(mask):
  h, car, radar = _helper(), _car(lane=1), _radar()
  h.keepRightLaneTime = 15
  h.keep_right_lane1_timer = 15.
  h.keep_right_clear_timer = 3.
  car.rightRearLongDist = 0.
  car.ev4RearDisplayActive = False
  car.ev4RearObjectClear = mask
  for _ in range(30):
    _step(h, car, radar)
    assert h.lane_change_state == State.off and not h.keep_right_in_progress
  assert h.keep_right_clear_timer == 0.
  car.ev4RearObjectClear = 2
  car.tbtRearInputsAvailable = False
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)
  car.tbtRearInputsAvailable = True
  assert h._auto_overtake_return_right_safe(car, _model(), radar)


def test_object_observation_interruption_restarts_pass_wait():
  h, car, radar = _helper(), _car(), _radar()
  car.ev4RearDisplayActive = False
  car.leftRearLongDist = 0.
  for mask, count in [(2, 50), (1, 12), (0, 1), (1, 15)]:
    car.ev4RearObjectClear = mask
    for _ in range(count):
      _step(h, car, radar)
      assert h.lane_change_state == State.off
  _step(h, car, radar)
  assert h.lane_change_state == State.preLaneChange


def test_ev4_startup_observation_is_independent_of_control():
  pairs = [(_helper(), _car(), _radar()) for _ in range(2)]
  for code, steps in [(5, 50), (2, 1), (5, 15), (5, 1)]:
    for _ in range(steps):
      for j, (h, car, radar) in enumerate(pairs):
        car.ev4RearDisplayActive = False
        car.ev4RearObjectClear = 0
        car.leftRearLongDist = 0.
        car.ev4RearDiagnostic = code if j else 0
        _step(h, car, radar)
        assert h.lane_change_state == State.off
        assert not h.auto_overtake_in_progress
        assert h.auto_overtake_left_clear_timer == 0.
        assert not h.ssikssik_lane_change_count
        assert not h.auto_overtake_cooldown
    assert pairs[0][0].ev4_pass_diagnostic != 5
    assert (pairs[1][0].ev4_pass_diagnostic == 5) == (code == 5 and steps != 15)
  for h, car, radar in pairs:
    car.ev4RearDiagnostic = 6
    car.ev4RearObjectClear = 1
    for _ in range(15):
      _step(h, car, radar)
      assert h.lane_change_state == State.off
    _step(h, car, radar)
    assert h.lane_change_state == State.preLaneChange
    assert h.ev4_pass_diagnostic == 6


def test_city_crossing_rearms_only_the_side_with_a_stable_divider():
  h, model = _helper(), _model()
  model.laneLineProbs = [.075, .315, .09, .01]
  for i in range(4):
    h._observe_city_boundaries(model, 10. + i * .05, True)
  assert h.city_recovery == [4, 4]
  model.laneLineProbs = [.9, .52, .1, .8]
  h._observe_city_boundaries(model, 10.20, True)
  assert h.city_recovery == [3, 4]
  model.laneLineProbs[1] = .45
  model.laneLineProbs[2] = .5
  h._observe_city_boundaries(model, 10.25, True)
  assert h.city_recovery == [4, 3]
  for i in range(4):
    h._observe_city_boundaries(model, 10.40 + i * .05, True)
    assert h.city_recovery == [4, 3 - i]


def test_inferred_city_boundary_history_requires_consecutive_valid_pairs():
  h, model = _helper(), _model()
  model.laneLineProbs = [.5, .9, .911, .035]
  for i in range(4):
    h._observe_city_boundaries(model, 10. + i * .05, True)
  assert h.city_boundary_frames == [4, 0]
  model.laneLineProbs = [.5] * 4
  h._observe_city_boundaries(model, 10.26, True)
  assert h.city_boundary_frames == [1, 1]
  model.laneLineProbs[2] = float("nan")
  h._observe_city_boundaries(model, 10.31, True)
  assert h.city_boundary_frames == [2, 0]
  h._observe_city_boundaries(model, 10.26, True)
  assert h.city_boundary_frames == [1, 0]
  h._observe_city_boundaries(model, 10.31, False)
  assert h.city_boundary_frames == [0, 0]
  model.laneLineProbs = [.99] * 3
  h._observe_city_boundaries(model, 10.36, True)
  assert h.city_boundary_frames == [0, 0]


@pytest.mark.parametrize("kind", ["return", "keep"])
def test_ev4_confirmed_far_right_lead_rechecks_queued_automatic_moves(kind):
  h, car, radar = _queue(kind)
  car.vEgo = 105.6 / 3.6
  lead = SimpleNamespace(radar=True, status=True, radarTrackId=34, dRel=137.1, yRel=8.35, vRel=-18.5 / 3.6, dPath=-2.97)
  radar.ev4ReturnLead = lead
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)
  _step(h, car, radar)
  assert h.lane_change_state == State.off
  assert not h.auto_overtake_direction and not h.keep_right_lane_change


@pytest.mark.parametrize("changes", [{"vRel": -1.1}, {"vRel": 1.}, {"status": False}, {"radar": False},
                                    {"radarTrackId": -1}, {"dPath": 3.}, {"dRel": 181.}, {"vRel": float("nan")}])
def test_ev4_return_observation_never_grants_or_spuriously_blocks(changes):
  h, car, radar = _helper(), _car(lane=1), _radar()
  radar.ev4ReturnLead = SimpleNamespace(**dict({"status": True, "radar": True, "radarTrackId": 34, "dRel": 137., "vRel": -6., "dPath": -3.}, **changes))
  assert h._auto_overtake_return_right_safe(car, _model(), radar)
  car.rightBlindspot = True
  assert not h._auto_overtake_return_right_safe(car, _model(), radar)


def test_ev4_sample_keeps_lamp_sources_settings_and_right_candidate_separate():
  from openpilot.cereal import car

  class Inputs(dict):
    logMonoTime = {"carState": 123, "radarState": 125}

  h = _helper()
  cs = car.CarState.new_message(vEgo=29., canValid=True, tbtRearInputsAvailable=True, ev4RearObjectClear=2)
  cs.blinkerLever, cs.ev4RearDiagnostic, cs.ev4RearObservationMonoTime = 1, 4, 80
  ctrl = car.CarControl.new_message(rightBlinker=True)
  radar = log.RadarState.new_message()
  radar.ev4ReturnLead = {"status": True, "radar": True, "radarTrackId": 34, "dRel": 137., "vRel": -5.2, "dPath": -3.}
  sm = Inputs(carState=cs, carControl=ctrl, radarState=radar)
  meta = log.ModelDataV2.new_message().meta
  h.ev4_return_progress = (int(ReturnGate.DWELL), 12., 1.25)
  h.ev4_change_end = 2
  h.publish_ev4_lane_decision(meta, sm, 2_000_000_000, True)
  d = meta.ev4LaneDecision
  assert (d.returnWaitReason, d.returnWaitSec, d.returnClearSec) == (2, 12., 1.25)
  assert d.laneChangeEnd == 2 and not d.manualBsdStart
  assert d.sampleMonoTime == 2_000_000_000 and d.carStateMonoTime == 123 and d.radarStateMonoTime == 125
  assert d.commandedLamps == 2 and d.driverBlinker == d.remoteLane == 0 and d.rearObjectClear == 2
  assert (d.blinkerLever, d.rearDisplayActive, d.rearDiagnostic, d.rearObservationMonoTime) == (1, False, 4, 80)
  assert d.wouldRepass and d.leadId == -1 and d.returnLeadId == 34 and d.inputValid and d.cooldownSec == 5
  h.ev4_lane_checks = False
  other = log.ModelDataV2.new_message().meta
  h.publish_ev4_lane_decision(other, sm, 2_000_000_000, True)
  assert not other._has("ev4LaneDecision")


@pytest.mark.parametrize("mode,bit", [("pass", 1), ("return", 2), ("keep", 2)])
@pytest.mark.parametrize("clear", [True, False])
def test_shared_object_gap_rechecked_before_entry(mode, bit, clear):
  h, car, radar = _queue(mode)
  car.rearGapCheckRequired = True
  car.ev4RearDisplayActive = False
  car.ev4RearObjectClear = bit if clear else 3 - bit
  _step(h, car, radar)
  assert (h.lane_change_state == State.laneChangeStarting) == clear


@pytest.mark.parametrize("bit", [1, 2])
def test_lever_assisted_entry_not_blocked_by_voluntary_object_gap_but_respects_signed_rear_gap(bit):
  h, car, radar = _helper(), _car(), _radar()
  h.ev4_auto_lane_hold = 60.
  car.rearGapCheckRequired = True
  car.ev4RearDisplayActive = False
  car.ev4RearObjectClear = 3 - bit
  _step(h, car, radar)
  if bit == 1:
    car.leftBlinker = True
    car.leftBlinkerStalkCount += 1
  else:
    car.rightBlinker = True
    car.rightBlinkerStalkCount += 1
  for _ in range(4):
    _step(h, car, radar)
  assert h.lane_change_state == State.laneChangeStarting

  # Signed rear radar veto still blocks lever-assisted entry without steering torque.
  h2, car2, radar2 = _helper(), _car(), _radar()
  h2.ev4_auto_lane_hold = 60.
  car2.rearGapCheckRequired = True
  car2.ev4RearDisplayActive = False
  car2.ev4RearObjectClear = bit
  radar2.rearGapBlocked = bit
  _step(h2, car2, radar2)
  if bit == 1:
    car2.leftBlinker = True
    car2.leftBlinkerStalkCount += 1
  else:
    car2.rightBlinker = True
    car2.rightBlinkerStalkCount += 1
  for _ in range(4):
    _step(h2, car2, radar2)
  assert h2.lane_change_state == State.preLaneChange


@pytest.mark.parametrize("bit", [1, 2])
def test_hda_saturated_far_clear_unblocks_driver_entry_and_reblocks_on_loss(bit):
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  h = DesireHelper(has_rear_bsm=True, fingerprint="KIA_EV4")
  h.laneChangeDelay = 0.0
  h.laneChangeNeedTorque = 0
  h.laneChangeBsd = 0
  h._update_params_periodic = lambda: None
  h.ev4_auto_lane_hold = 60.
  car, radar = _car(), _radar()
  model, cm = _model(), _cm()
  xs = [float(i) for i in range(33)]
  model.laneLines = [SimpleNamespace(x=xs, y=[y] * 33) for y in (-5.2, -1.75, 1.75, 5.2)]
  model.laneLineProbs = [0.9, 0.9, 0.9, 0.9]
  model.roadEdges = [SimpleNamespace(x=xs, y=[-8.5] * 33), SimpleNamespace(x=xs, y=[8.5] * 33)]
  car.leftLaneLine = 10
  car.rightLaneLine = 10
  car.ev4RearDisplayActive = True
  car.rearGapCheckRequired = False
  if bit == 1:
    car.leftRearLongDist = 25.0
    car.leftRearLatDist = 3.2
  else:
    car.rightRearLongDist = 25.0
    car.rightRearLatDist = 3.2
  car.ev4RearObjectClear = 0
  for _ in range(10):
    h.update(car, model, True, True, cm, radar, assistant_valid=True)
  if bit == 1:
    car.leftBlinker = True
    car.leftBlinkerStalkCount += 1
  else:
    car.rightBlinker = True
    car.rightBlinkerStalkCount += 1
  for _ in range(4):
    h.update(car, model, True, True, cm, radar, assistant_valid=True)
  side = h.left if bit == 1 else h.right
  assert side.rear_far_blocked
  assert h.lane_change_state == State.preLaneChange

  # Once ECAN confirms the saturated rear vehicle is far and safe, driver blinker proceeds.
  car.ev4RearObjectClear = bit
  for _ in range(4):
    h.update(car, model, True, True, cm, radar, assistant_valid=True)
  assert not side.rear_far_blocked
  assert h.lane_change_state == State.laneChangeStarting

  # Dropping ECAN far clearance while still saturated immediately re-blocks.
  car.ev4RearObjectClear = 0
  h.update(car, model, True, True, cm, radar, assistant_valid=True)
  assert side.rear_far_blocked
