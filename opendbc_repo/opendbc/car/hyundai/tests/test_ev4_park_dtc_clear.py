from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.hyundai.canfd_signals import ev4_park_clock
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.values import CAR, HyundaiFlags


def _make_cc(fingerprint, flags):
  cc = object.__new__(CarController)
  cc.car_fingerprint = fingerprint
  cc.CAN = SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
  cc.ev4_park_dtc_clear_enabled = (
    fingerprint == CAR.KIA_EV4 and
    bool(flags & HyundaiFlags.CANFD_HDA2) and
    bool(flags & HyundaiFlags.CAMERA_SCC)
  )
  cc.ev4_park_dtc_dirty = cc.ev4_park_dtc_clear_enabled
  cc.ev4_park_dtc_start_frame = None
  cc.ev4_park_sample = None
  cc.frame = 0
  return cc


def _state(*, gear=structs.CarState.GearShifter.park, standstill=True, enabled=False, lat_active=False):
  CC = SimpleNamespace(enabled=enabled, latActive=lat_active)
  wheels = SimpleNamespace(fl=0., fr=0., rl=0., rr=0.)
  CS = SimpleNamespace(out=SimpleNamespace(gearShifter=gear, standstill=standstill, canValid=True, canTimeout=False, wheelSpeeds=wheels),
                       ev4_stop_motion=SimpleNamespace(stationary=True))
  CS.accelerator = {"GEAR": 0}
  CS.cp = SimpleNamespace(bus=0, bus_timeout=False, dat={}, vl={"ACCELERATOR": CS.accelerator}, ts_nanos={})
  return CC, CS


def _poll(cc, CC, CS, *, gear=0, counter=None, age=None):
  now = 1_000_000_000 + cc.frame * 10_000_000
  data = bytearray(32)
  data[24] = gear
  data[2] = ((cc.frame // 2 + 126) % 128 if counter is None else counter) << 1
  CS.cp.dat[0x35] = bytes(data)
  CS.cp.ts_nanos["ACCELERATOR"] = {"GEAR": now - (cc.frame % 2 * 10_000_000 if age is None else age)}
  return cc._ev4_park_dtc_clear_msgs(CC, CS, now)


@pytest.mark.parametrize("invalid", ["missing", "direction", "invalid", "timeout", "rl", "fr", "fl", "rr", "nonfinite"])
def test_park_requires_confirmed_stop_throughout_sequence(invalid):
  cc = _make_cc(CAR.KIA_EV4, HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC)
  CC, CS = _state()
  assert not _poll(cc, CC, CS)
  if invalid == "missing":
    CS.ev4_stop_motion = None
  elif invalid == "direction":
    CS.ev4_stop_motion.stationary = False
  elif invalid == "invalid":
    CS.out.canValid = False
  elif invalid == "timeout":
    CS.out.canTimeout = True
  elif invalid == "nonfinite":
    CS.out.wheelSpeeds.rr = float('nan')
  else:
    setattr(CS.out.wheelSpeeds, invalid, 13 * 0.03125 / 3.6)
  cc.frame = 5
  assert not _poll(cc, CC, CS)
  assert cc.ev4_park_dtc_start_frame is None
  CC, CS = _state()
  for f in range(6, 12):
    cc.frame = f
    assert len(_poll(cc, CC, CS)) == (2 if f == 11 else 0)


def test_ev4_park_dtc_clear_sequence_and_rearm():
  cc = _make_cc(CAR.KIA_EV4, HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC)

  # Drive first without clearing -> stays dirty and emits nothing while in D
  CC, CS = _state(gear=structs.CarState.GearShifter.drive, standstill=False, enabled=True, lat_active=True)
  for f in range(30):
    cc.frame = f
    assert _poll(cc, CC, CS) == []

  # Shift to P while stopped & disengaged -> emits exact 4-step UDS sequence to 0x7C4(bus 0) & 0x730(bus 2)
  CC, CS = _state(gear=structs.CarState.GearShifter.park, standstill=True, enabled=False, lat_active=False)
  emitted = []
  for f in range(100, 140):
    cc.frame = f
    msgs = _poll(cc, CC, CS)
    if msgs:
      emitted.append((f - 100, msgs))

  assert [t for t, _ in emitted] == [5, 11, 16, 21]
  expected_payloads = [
    b"\x04\x14\xFF\xFF\xFF\x00\x00\x00",
    b"\x02\x10\x03\x00\x00\x00\x00\x00",
    b"\x04\x14\xFF\xFF\xFF\x00\x00\x00",
    b"\x02\x10\x01\x00\x00\x00\x00\x00",
  ]
  for (_, msgs), payload in zip(emitted, expected_payloads, strict=True):
    assert msgs == [(0x7C4, payload, 0), (0x730, payload, 2)]

  # Once cleared, stays silent in P until openpilot engages steering again
  assert cc.ev4_park_dtc_dirty is False
  for f in range(140, 200):
    cc.frame = f
    assert _poll(cc, CC, CS) == []

  # Re-engaging steering re-arms clear for the next park
  CC_eng, CS_drv = _state(gear=structs.CarState.GearShifter.drive, standstill=False, enabled=True, lat_active=True)
  cc.frame = 200
  assert _poll(cc, CC_eng, CS_drv) == []
  assert cc.ev4_park_dtc_dirty is True

  # Leaving P mid-sequence aborts cleanly and retries on next P
  for f in range(210, 222):  # runs steps 5 & 11 only
    cc.frame = f
    _poll(cc, CC, CS)
  assert cc.ev4_park_dtc_dirty is True
  cc.frame = 222
  assert _poll(cc, *_state(gear=structs.CarState.GearShifter.drive, standstill=True)) == []
  assert cc.ev4_park_dtc_start_frame is None
  assert cc.ev4_park_dtc_dirty is True


def test_ev4_park_dtc_clear_disabled_for_other_cars_or_non_camera_scc():
  cc_other = _make_cc(CAR.HYUNDAI_IONIQ_5, HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC)
  cc_no_cam = _make_cc(CAR.KIA_EV4, HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2)
  CC, CS = _state(gear=structs.CarState.GearShifter.park, standstill=True, enabled=False, lat_active=False)
  for cc in (cc_other, cc_no_cam):
    for f in range(30):
      cc.frame = f
      assert _poll(cc, CC, CS) == []


@pytest.mark.parametrize("failure", ["cold", "drive", "raw", "missing", "truncated", "future", "stale", "frozen", "jump", "timeout", "wrong_bus"])
def test_park_needs_fresh_physical_p_even_at_standstill(failure):
  cc = _make_cc(CAR.KIA_EV4, HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC)
  CC, CS = _state()
  commands = []
  for f in range(26):
    cc.frame = f
    if failure == "cold":
      CS.accelerator = None
    elif failure == "drive":
      CS.accelerator["GEAR"] = 5
    elif failure == "wrong_bus":
      CS.cp.bus = 2
    elif failure == "timeout":
      CS.cp.bus_timeout = True
    if failure in ("missing", "truncated"):
      CS.cp.dat[0x35] = bytes(16 if failure == "truncated" else 32)
      CS.cp.ts_nanos["ACCELERATOR"] = {"GEAR": 0 if failure == "missing" else 1_000_000_000}
      out = cc._ev4_park_dtc_clear_msgs(CC, CS, 1_000_000_000)
    else:
      counter = 4 if failure == "frozen" else f if failure == "jump" else None
      age = {"stale": 40_000_001, "future": -1}.get(failure)
      out = _poll(cc, CC, CS, gear=5 if failure == "raw" else 0, counter=counter, age=age)
    commands.extend(out)
  assert not commands


def test_drive_at_first_clear_aborts_and_restores_the_entire_park_sequence():
  cc = _make_cc(CAR.KIA_EV4, HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC)
  CC, CS = _state()
  sent = []
  for f in range(30):
    cc.frame = f
    if _poll(cc, CC, CS, gear=5 if f == 5 else 0):
      sent.append(f)
  assert sent == [11, 17, 22, 27]


def _batch(stamp, receive, count=1):
  return SimpleNamespace(firstCanMonoTime=stamp, lastCanMonoTime=stamp, receiveMonoTime=receive, canPacketCount=count)


@pytest.mark.parametrize("offset", [0, 15_000_000, 36_000_000_000_000])
def test_park_clock_handles_suspend_without_rebasing_a_stale_gear(offset):
  controller = _make_cc(CAR.KIA_EV4, HyundaiFlags.CANFD_HDA2 | HyundaiFlags.CAMERA_SCC)
  cc, cs = _state()
  commands = []
  for frame in range(24):
    controller.frame = frame
    apply = 1_000_000_000 + frame * 10_000_000
    boot = apply + offset
    current = _batch(boot - 2_000_000, apply - 1_000_000)
    previous = _batch(boot - 12_000_000, apply - 11_000_000)
    observed = ev4_park_clock(current, previous, apply, boot)
    assert observed == boot
    data = bytearray(32)
    data[2] = ((126 + frame // 2) % 128) << 1
    cs.cp.dat[0x35] = bytes(data)
    cs.cp.ts_nanos["ACCELERATOR"] = {"GEAR": current.lastCanMonoTime - (frame % 2) * 10_000_000}
    if controller._ev4_park_dtc_clear_msgs(cc, cs, observed):
      commands.append(frame)
  assert commands == [5, 11, 16, 21]


def test_park_clock_rejects_frozen_future_backlog_and_elapsed_time_in_both_clocks():
  receive, stamp = 1_000_000_000, 36_001_000_000_000
  packet = _batch(stamp, receive)
  prior = _batch(stamp - 10_000_000, receive - 10_000_000)
  assert ev4_park_clock(packet, prior, receive + 40_000_000, stamp + 40_000_000) == stamp + 40_000_000
  for elapsed in (-1, 40_000_001):
    assert not ev4_park_clock(packet, prior, receive + elapsed, stamp)
    assert not ev4_park_clock(packet, prior, receive, stamp + elapsed)
  for delta in (-1, 0, 40_000_001):
    assert not ev4_park_clock(packet, _batch(stamp - delta, receive - 1), receive, stamp)
    assert not ev4_park_clock(packet, _batch(stamp - 1, receive - delta), receive, stamp)
  for count in (0, 2):
    assert not ev4_park_clock(_batch(stamp, receive, count), prior, receive, stamp)
  # Single-packet replay uses the original timestamp for both clocks.
  replay = _batch(stamp, stamp)
  assert ev4_park_clock(replay, _batch(stamp - 1, stamp - 1), stamp, stamp) == stamp
  replay.firstCanMonoTime -= 1
  assert not ev4_park_clock(replay, prior, stamp, stamp)
