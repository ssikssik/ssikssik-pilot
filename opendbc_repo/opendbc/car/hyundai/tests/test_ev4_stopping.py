from types import SimpleNamespace as NS

import pytest

from opendbc.car.hyundai.canfd_signals import Ev4StopMotion, ev4_stop_motion
from opendbc.car.hyundai.stopping import CanfdStopping, StopPhase
from opendbc.car.hyundai.tests.test_stopping import make_cs, send, step


def motion(frame, reverse=False, stationary=False, forward=False):
  return Ev4StopMotion(1_000_000_000 + frame * 20_000_000, reverse, stationary, forward)


def taper():
  ctrl = CanfdStopping()
  ctrl.final_taper = True
  return ctrl


def test_ev4_taper_carries_braking_across_stop_request_and_eases_at_rest():
  ctrl = taper()
  value = -.15
  for i in range(65):
    stopped = i >= 20
    cmd = step(ctrl, speed=.02 if stopped else .09, previous_value=value, ev4_motion=motion(i, stationary=stopped))
    assert cmd.stop_req == 1 and cmd.raw == cmd.value
    assert value <= cmd.value + 1e-9 <= value + .010001
    if i < 29:
      assert cmd.value == -.15
    value = cmd.value
  assert value == 0. and ctrl.phase == StopPhase.held


def test_ev4_weak_taper_after_pedal_release_rebuilds_braking_without_step():
  ctrl = taper()
  value = 0.
  for i in range(11):
    cmd = step(ctrl, speed=.15, previous_value=value, accel=-.02*(i+1), ev4_motion=motion(i))
    assert cmd.stop_req == 0 and cmd.raw == cmd.value
    assert value - .020001 <= cmd.value <= value
    value = cmd.value
  assert value == -.15


def test_ev4_reverse_needs_distinct_samples_and_scales_with_speed():
  ctrl = taper()
  for i in (0, 0, 0, 8):
    cmd = step(ctrl, speed=.10, previous_value=-.15, ev4_motion=motion(i, reverse=True))
    assert cmd.stop_req == 1 and cmd.value == -.15
  for i in range(9, 32):
    cmd = step(ctrl, speed=.14, previous_value=cmd.value, ev4_motion=motion(i, reverse=True))
    assert cmd.stop_req == 1 and -.5 <= cmd.value < -.15
  assert cmd.value == -.5
  for i in range(32, 72):
    cmd = step(ctrl, speed=.04, previous_value=cmd.value, ev4_motion=motion(i, reverse=True))
  assert cmd.value == pytest.approx(-.15)
  assert step(ctrl, held=True, ev4_motion=motion(72)).value == 0.
  assert step(ctrl, ev4_motion=motion(73, reverse=True)).value == 0.


@pytest.mark.parametrize("reset", ["driver", "departure", "missing", "forward"])
def test_ev4_reverse_history_does_not_cross_interruptions(reset):
  ctrl = taper()
  for i in (1, 2):
    step(ctrl, previous_value=-.15, ev4_motion=motion(i, reverse=True))
  cmd = step(ctrl, previous_value=-.15, active=reset != "driver", requested=reset != "departure",
             ev4_motion=None if reset == "missing" else motion(3))
  if reset in ("driver", "departure"):
    assert cmd is None
  elif reset == "missing":
    assert cmd.value == 0.
  assert step(ctrl, previous_value=-.15, ev4_motion=motion(4, reverse=True)).value == -.15


@pytest.mark.parametrize("skip", ["off", "other_car", "smooth_lead", "urgent", "held", "stationary"])
def test_ev4_handoff_does_not_override_existing_stop_modes(skip):
  ctrl = taper()
  ctrl.final_taper = skip != "off"
  cmd = step(ctrl, speed=.02, previous_value=0. if skip == "stationary" else -.15, held=skip == "held",
             accel=-1.2 if skip == "urgent" else -.5, smooth_lead_stop=skip == "smooth_lead",
             ev4_motion=None if skip == "other_car" else motion(1, stationary=skip == "stationary"))
  assert cmd.stop_req == 1 and cmd.raw == cmd.value == 0.


@pytest.mark.parametrize("camera", [True, False])
@pytest.mark.parametrize("block", ["none", "brakePressed", "gasPressed", "brakeHoldActive", "parkingBrake", "invalid", "reverse", "soft", "disabled"])
def test_ev4_packed_stop_keeps_driver_and_vehicle_interlocks(camera, block):
  cs, ctrl = make_cs(), taper()
  cs.ev4_stop_motion = motion(1)
  first = send(camera, ctrl, cs, previous_value=-.15)
  assert first["StopReq"] == 1 and first["aReqValue"] == pytest.approx(-.15)
  if block == "invalid":
    cs.out.canValid = False
  elif block == "reverse":
    cs.out.gearShifter = "reverse"
  elif block == "soft":
    cs.softHoldActive = 1
    cs.out.brakePressed = True
  elif block not in ("none", "disabled"):
    setattr(cs.out, block, True)
  final = send(camera, ctrl, cs, previous_value=-.15, enabled=block != "disabled")
  assert final["StopReq"] == int(block in ("none", "soft"))
  assert final["aReqRaw"] == final["aReqValue"] == pytest.approx(-.15 if block == "none" else 0.)


@pytest.mark.parametrize("direction", [0x00, 0x20, 0x50, 0x60, 0x80, 0x90, 0xa0, 0xaf, 0xf0])
def test_ev4_reverse_uses_both_direction_fields_only(direction):
  packets = {0xA0: bytes(7) + bytes([direction]) + bytes(16), 0x175: bytes(24), 0x60: bytes(32)}
  vals = {"WHEEL_SPEEDS": {}, "TCS": {"ESC_StdStillVal": 1}, "ESP_STATUS": {"AVH_Sta": 0}}
  now = 1_000_000_000
  parser = NS(bus_timeout=False, dat=packets, vl=vals, ts_nanos={k: {"COUNTER": now} for k in vals})
  assert ev4_stop_motion(parser, now) == Ev4StopMotion(now, direction in (0xa0, 0xaf), direction == 0, direction == 0x50)
  for name, address in zip(vals, packets, strict=True):
    parser.ts_nanos[name]["COUNTER"] = now - 60_000_001
    assert ev4_stop_motion(parser, now) is None
    parser.ts_nanos[name]["COUNTER"] = now
    saved = packets[address]
    packets[address] = saved[:-1]
    assert ev4_stop_motion(parser, now) is None
    packets[address] = saved
  parser.bus_timeout = True
  assert ev4_stop_motion(parser, now) is None


def ev4_stop_at(speed, *, forward=False):
  cs, ctrl = make_cs(), taper()
  cs.out.vEgo = cs.out.vEgoRaw = speed
  cs.out.wheelSpeeds = NS(fl=speed, fr=speed, rl=speed, rr=speed)
  cs.ev4_stop_motion = motion(1, stationary=not forward, forward=forward)
  return cs, ctrl


@pytest.mark.parametrize("camera", [True, False])
@pytest.mark.parametrize("speed", [.3001, .37, .495, .799])
def test_rolling_brake_handoff_does_not_taper_zero_or_credit_fast_restart(camera, speed):
  cs, ctrl = ev4_stop_at(speed, forward=True)
  value = 0.
  for i in range(36):
    cs.ev4_stop_motion = motion(i, forward=True)
    accel = -min(.504, .008 + i * .016)
    msg = send(camera, ctrl, cs, accel=accel, previous_value=value)
    assert msg["StopReq"] == 0
    assert msg["aReqRaw"] == pytest.approx(msg["aReqValue"])
    assert abs(msg["aReqValue"] - value) <= .02001
    assert max(-.5, accel) - .0051 <= msg["aReqValue"] <= min(0., max(-.15, accel) + .0051)
    value = msg["aReqValue"]
  assert -.5 <= value < -.15
  assert ctrl.ev4_extra_brake == 0.
  departure = send(camera, ctrl, cs, stopping=False, previous_value=value, previous_target=value, accel=.3, jerk_upper=1.)
  # Each SCC path keeps its ordinary restart ramp, with no extra release credit.
  normal = send(camera, taper(), cs, stopping=False, previous_value=value, previous_target=value, accel=.3, jerk_upper=1.)
  assert departure["aReqValue"] == pytest.approx(normal["aReqValue"])
  assert departure["JerkUpperLimit"] == 1.


@pytest.mark.parametrize("observation", [None, motion(1), motion(1, reverse=True), motion(1, stationary=True)])
def test_rolling_extension_requires_confirmed_forward_motion(observation):
  assert step(taper(), speed=.4, previous_value=0., ev4_motion=observation).value == 0.


@pytest.mark.parametrize("camera", [True, False])
@pytest.mark.parametrize("field", ["canTimeout", "regenBraking", "paddle_button_prev", "paddle_hold_frames"])
def test_rolling_entry_requires_clean_inputs_on_both_scc_layouts(camera, field):
  cs, ctrl = ev4_stop_at(.42, forward=True)
  setattr(cs.out if field in ("canTimeout", "regenBraking") else cs, field, True)
  for i in range(3):
    cs.ev4_stop_motion = motion(i, forward=True)
    assert send(camera, ctrl, cs, accel=-.5, previous_value=0.)["aReqValue"] == pytest.approx(0.)
    assert not ctrl.ev4_rolling_entry


def test_brake_rebuild_survives_taper_boundary_not_direction_loss_or_creep():
  ctrl, value = taper(), 0.
  speeds = [.79] * 10 + [.81] * 4 + [.79] * 15
  for i, v in enumerate(speeds):
    cmd = step(ctrl, speed=v, previous_value=value, ev4_motion=motion(i, forward=True))
    assert cmd.stop_req == 0 and 0. <= value - cmd.value <= .020001
    value = cmd.value
  assert value == -.5
  for i, speed in enumerate((.30, .31, .29, .1), start=len(speeds)):
    cmd = step(ctrl, speed=speed, previous_value=value, ev4_motion=motion(i, forward=True))
    assert 0. <= cmd.value - value <= .020001
    assert cmd.stop_req == int(speed == .1)
    value = cmd.value

  for lost in (None, motion(15, reverse=True), motion(15)):
    ctrl, value = taper(), 0.
    for i in range(20):
      obs = lost if i == 15 else motion(i, forward=True)
      cmd = step(ctrl, speed=.5, previous_value=value, ev4_motion=obs)
      if i >= 15:
        assert cmd.value >= value
      value = cmd.value


def test_brake_rebuild_does_not_tighten_an_existing_normal_taper():
  normal, ev4 = taper(), taper()
  value = -.4
  for i in range(180):
    kw = dict(speed=.45, previous_value=value, accel=-.5)
    expected = step(normal, **kw)
    assert step(ev4, ev4_motion=motion(i, forward=True), **kw) == expected
    value = expected.value
  assert value == -.15


def test_rolling_rebuild_obeys_weak_plan_and_both_jerk_limits():
  ctrl, prev = taper(), 0.
  for i in range(100):
    accel = -.24 if i < 60 else -.05
    cmd = step(ctrl, previous_value=prev, speed=.54, accel=accel, jerk_l=.25, jerk_u=.3, ev4_motion=motion(i, forward=True))
    assert -.005001 <= cmd.value - prev <= .006001
    if i in (59, 99):
      assert cmd.value == pytest.approx(accel)
    prev = cmd.value


def test_rolling_brake_respects_weaker_target_and_existing_stop_modes():
  cs, ctrl = ev4_stop_at(.42, forward=True)
  assert step(ctrl, speed=.42, previous_value=0., accel=.1, ev4_motion=cs.ev4_stop_motion).value == 0.
  cmd = step(ctrl, speed=.42, previous_value=0., accel=-.01, ev4_motion=cs.ev4_stop_motion)
  assert cmd.value == -.01
  assert step(ctrl, speed=.42, previous_value=-.01, active=False, ev4_motion=cs.ev4_stop_motion) is None
  assert step(ctrl, speed=.42, previous_value=0., held=True, ev4_motion=cs.ev4_stop_motion).value == 0.
  assert step(taper(), speed=.42, previous_value=0., accel=-1.2, ev4_motion=cs.ev4_stop_motion).raw == -1.2


@pytest.mark.parametrize("speed,forward", [(.03, False), (.09, True)])
def test_ev4_restart_releases_only_remaining_braking(speed, forward):
  cs, ctrl = ev4_stop_at(speed, forward=forward)
  previous = send(True, ctrl, cs, previous_value=-.15)["aReqValue"]
  for i, expected in enumerate((-.11, -.07, -.03, 0., .02, .04, .06)):
    cs.ev4_stop_motion = motion(2 + i, stationary=not forward, forward=forward)
    packet = send(True, ctrl, cs, stopping=False, previous_value=previous, accel=.3, jerk_upper=1.)
    assert packet["StopReq"] == 0 and packet["aReqRaw"] == pytest.approx(.3)
    assert packet["aReqValue"] == pytest.approx(expected)
    assert packet["JerkUpperLimit"] == (2. if i < 4 else 1.)
    previous = packet["aReqValue"]


def test_ev4_creep_restart_recovers_only_the_extra_pedal_handoff_braking():
  cs, ctrl = ev4_stop_at(.18, forward=True)
  previous = -.09
  for i in range(5):
    cs.ev4_stop_motion = motion(1 + i, forward=True)
    previous = send(True, ctrl, cs, previous_value=previous)["aReqValue"]
  assert previous == pytest.approx(-.15)
  for i, expected in enumerate((-.11, -.07, -.03, -.01, .01, .03)):
    cs.ev4_stop_motion = motion(6 + i, forward=True)
    packet = send(True, ctrl, cs, stopping=False, previous_value=previous, accel=.06, jerk_upper=1.)
    assert packet["aReqValue"] == pytest.approx(expected)
    assert packet["JerkUpperLimit"] == (2. if i < 3 else 1.)
    assert packet["aReqValue"] <= -.09 + (i + 1) * .02 + 1e-9
    previous = packet["aReqValue"]


@pytest.mark.parametrize("block", ["reverse", "mixed", "missing", "held", "off", "faster", "inconsistent", "no_stop",
                                   "no_demand", "tiny", "braking", "brakePressed", "gasPressed", "parkingBrake", "brakeHoldActive",
                                   "invalid", "reverse_gear", "soft", "override", "disabled"])
def test_ev4_restart_cancels_on_uncertain_direction_or_interruption(block):
  cs, ctrl = ev4_stop_at(.03)
  if block != "no_stop":
    send(True, ctrl, cs, previous_value=-.15)
  cs.ev4_stop_motion = motion(2, reverse=block == "reverse", stationary=block not in ("reverse", "mixed", "faster"),
                              forward=block == "faster")
  if block == "missing":
    cs.ev4_stop_motion = None
  elif block == "held":
    cs.canfdSccHoldActive = True
  elif block == "off":
    ctrl.final_taper = False
  elif block in ("faster", "inconsistent"):
    cs.out.wheelSpeeds.rr = .31 if block == "faster" else .08
  elif block == "invalid":
    cs.out.canValid = False
  elif block == "reverse_gear":
    cs.out.gearShifter = "reverse"
  elif block == "soft":
    cs.softHoldActive = 1
  elif block in ("brakePressed", "gasPressed", "parkingBrake", "brakeHoldActive"):
    setattr(cs.out, block, True)
  accel = {"no_demand": 0., "tiny": .003, "braking": -.1}.get(block, .2)
  packet = send(True, ctrl, cs, previous_value=-.15, stopping=False, accel=accel, jerk_upper=1.,
                enabled=block != "disabled", override=block == "override")
  blocked = block in ("brakePressed", "gasPressed", "parkingBrake", "brakeHoldActive", "invalid", "reverse_gear", "soft", "override", "disabled")
  assert packet["aReqValue"] == pytest.approx(0. if blocked else -.13)
  cs, _ = ev4_stop_at(.03)
  cs.ev4_stop_motion = motion(3, stationary=True)
  again = send(True, ctrl, cs, previous_value=-.13, stopping=False, accel=.2, jerk_upper=1.)
  assert again["aReqValue"] == pytest.approx(-.11)


@pytest.mark.parametrize("jerk", [0., 2., 2.4, 3., 5.])
def test_ev4_restart_preserves_zero_and_higher_jerk_limits(jerk):
  cs, ctrl = ev4_stop_at(.03)
  send(True, ctrl, cs, previous_value=-.15)
  cs.ev4_stop_motion = motion(2, stationary=True)
  packet = send(True, ctrl, cs, stopping=False, previous_value=-.15, accel=.2, jerk_upper=jerk)
  assert packet["JerkUpperLimit"] == pytest.approx(jerk)
  assert packet["aReqValue"] == pytest.approx(-.15 + jerk * .02, abs=.005)


@pytest.mark.parametrize("speed,previous", [(.09, -.26), (.18, -.15), (.18, -.25)])
def test_ev4_restart_leaves_stronger_and_unmodified_approach_braking_alone(speed, previous):
  cs, ctrl = ev4_stop_at(speed, forward=True)
  braking = send(True, ctrl, cs, previous_value=previous)
  cs.ev4_stop_motion = motion(2, forward=True)
  packet = send(True, ctrl, cs, stopping=False, previous_value=braking["aReqValue"], accel=.2, jerk_upper=1.)
  assert packet["JerkUpperLimit"] == pytest.approx(1.)
  assert packet["aReqValue"] == pytest.approx(braking["aReqValue"] + .02)


@pytest.mark.parametrize("interrupt", ["stop_again", "direction_lost", "reverse", "target_drop"])
def test_ev4_partial_release_stops_immediately_when_departure_is_interrupted(interrupt):
  cs, ctrl = ev4_stop_at(.03)
  send(True, ctrl, cs, previous_value=-.15)
  cs.ev4_stop_motion = motion(2, stationary=True)
  first = send(True, ctrl, cs, stopping=False, previous_value=-.15, accel=.2, jerk_upper=1.)
  assert first["aReqValue"] == pytest.approx(-.11)
  cs.ev4_stop_motion = motion(3, stationary=interrupt in ("stop_again", "target_drop"), reverse=interrupt == "reverse")
  target = -.3 if interrupt in ("stop_again", "target_drop") else .2
  packet = send(True, ctrl, cs, stopping=interrupt == "stop_again", previous_value=-.11, accel=target, jerk_upper=1.)
  assert packet["StopReq"] == int(interrupt == "stop_again")
  assert packet["aReqValue"] == pytest.approx(-.13 if target < 0. else -.09)
