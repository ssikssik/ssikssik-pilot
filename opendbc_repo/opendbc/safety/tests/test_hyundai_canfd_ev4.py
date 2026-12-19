"""Exercise EV4 permissions with the real Panda RX, TX and camera FIFO hooks."""
from collections import Counter

import pytest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety.libsafety_py import ffi, libsafety as panda, make_CANPacket
from opendbc.safety.tests.test_hyundai_canfd_cluster import checksum

# libsafety's legacy forwarding wrapper takes only an address. Use its underlying
# packet hook to check the contents of the frame forwarded to the vehicle.
ffi.cdef("int safety_fwd_hook_packet(CANPacket_t *pkt); extern bool heartbeat_engaged;")
EV4 = 189 | HyundaiSafetyFlags.CANFD_EV4_ALT2
ALWAYS = HyundaiSafetyFlags.CANFD_EV4_ALWAYS_LATERAL
LENGTHS = {0x35: 32, 0x175: 24, 0xA0: 24, 0xEA: 24, 0x1AA: 16, 0x10B: 16}


def tx_angle(angle=100, active=2):
  data = bytearray(24)
  data[3] = active << 4
  data[4:6] = (angle & 0x3FFF).to_bytes(2, "little")
  data[6] = 40 if active == 2 else 0
  return panda.safety_tx_hook(make_CANPacket(0xCB, 0, data))


def tx_scc(value=1, raw=1, stop=0):
  data = bytearray(32)
  data[8] = 1 << 4
  data[16:19] = ((1023 + value) | ((1023 + raw) << 12)).to_bytes(3, "little")
  data[23] = stop
  return panda.safety_tx_hook(make_CANPacket(0x1A0, 0, data))


def forwarded_active():
  packet = make_CANPacket(0xCB, 2, bytes(24))
  assert panda.safety_fwd_hook_packet(packet) == 0
  return (packet[0].data[3] >> 4) & 3 == 2


class Inputs:
  def __init__(self, param=EV4 | ALWAYS, alt=1):
    assert panda.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param) == 0
    panda.init_tests()
    panda.set_alternative_experience(alt)
    self.counters = Counter()
    self.now = 0

  def rx(self, addr, *, button=0, brake=False, moving=True, gas=False, gear=5, bus=0, corrupt=False,
         extended=False, size=None, legacy=0, step=1):
    self.counters[addr] += step
    data = bytearray(LENGTHS[addr])
    data[2] = self.counters[addr] & 255
    if addr in (0x10B, 0x35):
      data[2] = ((data[2] << 1) | 1) & 255
    if addr == 0x10B:
      data[10] = button
    if addr == 0x1AA:
      data[4] = legacy << 4
    if addr == 0x35:
      data[5], data[24] = int(gas), gear
    if addr == 0xA0 and moving:
      data[8:16] = b"\x00\x05" * 4
    if addr == 0x175:
      data[10] = int(brake) << 1
    packet = make_CANPacket(addr, bus, checksum(addr, data)[:size])
    packet[0].extended = int(extended)
    packet[0].data[0] ^= int(corrupt)
    return panda.safety_rx_hook(packet)

  def tick(self, button=0, omit=None, dt=40000, **kwargs):
    self.now = (self.now + dt) & 0xffffffff
    panda.set_timer(self.now)
    for addr in LENGTHS:
      if addr != omit:
        assert self.rx(addr, button=button, **kwargs)


@pytest.mark.parametrize("button", [1, 2])
@pytest.mark.parametrize("always", [0, ALWAYS])
def test_separate_steering_and_cruise_grants(button, always):
  stream = Inputs(EV4 | always)
  assert not tx_angle()
  stream.tick()
  assert tx_angle() == bool(always)
  assert not tx_scc() and not panda.get_controls_allowed()
  stream.tick(button)
  assert not panda.get_controls_allowed()
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc() and tx_angle()
  for _ in range(130):  # also cross the 7-bit sequence rollover
    stream.tick(3)
    assert tx_angle() and tx_scc()


@pytest.mark.parametrize("button", [8, 0x88])
def test_main_clears_both_queues_until_new_intent(button):
  stream = Inputs()
  for b in [0, 1, 0]:
    stream.tick(b)
  assert tx_angle() and tx_angle() and forwarded_active() and tx_scc()
  stream.tick(button)
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_angle() and not tx_scc()
  assert not forwarded_active()
  stream.tick(0x80)
  stream.tick()
  assert not forwarded_active() and tx_angle() and not tx_scc()


@pytest.mark.parametrize("button", [4, 0x84])
@pytest.mark.parametrize("always", [0, ALWAYS])
def test_cancel_ends_cruise_but_keeps_always_lateral(button, always):
  # origin/main parity: CANCEL ends longitudinal authority only.
  stream = Inputs(EV4 | always)
  for b in [0, 1, 0]:
    stream.tick(b)
  assert tx_angle() and tx_angle() and forwarded_active() and tx_scc()
  stream.tick(button)
  # The existing always-on stream keeps its next camera frame while held.
  assert not panda.get_controls_allowed() and not tx_scc()
  assert forwarded_active() == bool(always)
  assert tx_angle() == bool(always)
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()
  assert tx_angle() == bool(always) and forwarded_active() == bool(always)
  assert not tx_angle(1751) and not tx_angle(-1751)
  # Releasing CANCEL is not a new cruise request; RES/SET still is.
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()
  stream.tick(1)
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc() and tx_angle()


@pytest.mark.parametrize("buttons", [[1, 0], [0, 1, 2, 0], [0, 2, 3, 0], [0, 1, 0x80, 0], [0, 0x81, 0], [0, 8, 0], [0, 0x80, 0]])
def test_unpaired_or_unrelated_buttons_do_not_engage(buttons):
  stream = Inputs()
  for b in buttons:
    stream.tick(b)
    assert not panda.get_controls_allowed() and not tx_scc()


def test_legacy_buttons_and_host_overlay_are_not_physical_inputs():
  stream = Inputs()
  stream.tick(legacy=1)
  stream.tick()
  for button in [2, 0]:
    data = bytearray(16)
    data[10] = button
    assert panda.safety_tx_hook(make_CANPacket(0x10B, 2, checksum(0x10B, data)))
    original = bytearray(16)
    original[2] = 7 if button else 9
    copy = make_CANPacket(0x10B, 0, checksum(0x10B, original))
    assert panda.safety_fwd_hook_packet(copy) == 2
    assert copy[0].data[10] == button
    assert stream.rx(0x10B)
    assert not panda.get_controls_allowed() and not tx_scc()


@pytest.mark.parametrize("fault", [dict(corrupt=True), dict(extended=True), dict(size=8), dict(step=0), dict(step=2)])
def test_malformed_or_skipped_release_is_not_recoverable(fault):
  stream = Inputs()
  stream.tick()
  stream.tick(1)
  stream.rx(0x10B, **fault)
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()


@pytest.mark.parametrize("addr", list(LENGTHS))
def test_loss_clears_authority_and_pending_commands(addr):
  stream = Inputs()
  for b in [0, 1, 0]:
    stream.tick(b)
  assert tx_angle() and tx_angle() and tx_scc()
  for _ in range(5):
    stream.tick(omit=addr)
  assert not tx_angle() and not forwarded_active() and not tx_scc()
  stream.tick()
  stream.tick()
  assert tx_angle() and not tx_scc() and not panda.get_controls_allowed()


@pytest.mark.parametrize("gear", [0, 6, 7, 3])
def test_no_grant_outside_drive(gear):
  stream = Inputs()
  for b in [0, 1, 0]:
    stream.tick(b, gear=gear)
    assert not tx_angle() and not tx_scc() and not panda.get_controls_allowed()


def test_inactive_packet_clears_pending_angles_and_brake_prevents_new_grant():
  stream = Inputs()
  stream.tick()
  assert tx_angle() and tx_angle() and tx_angle(active=1)
  assert not forwarded_active()
  stream.tick(2)
  stream.rx(0x175, brake=True)
  assert not tx_angle()
  stream.rx(0x175)
  stream.tick()
  assert not tx_scc() and tx_angle()
  stream.tick(moving=False)
  assert not tx_angle() and not forwarded_active()


@pytest.mark.parametrize("always", [0, ALWAYS])
@pytest.mark.parametrize("with_cruise", [False, True])
def test_brake_continues_only_existing_always_lateral(always, with_cruise):
  stream = Inputs(EV4 | always)
  stream.tick()
  if with_cruise:
    stream.tick(1)
    stream.tick()
    assert tx_scc() and tx_scc()
  if always or with_cruise:
    assert tx_angle() and tx_angle() and forwarded_active()
  stream.rx(0x175, brake=True)
  assert not panda.get_controls_allowed() and not tx_scc()
  # The first camera frame precedes the next host command.
  assert forwarded_active() == bool(always)
  camera = make_CANPacket(0x1A0, 2, bytes(32))
  assert panda.safety_fwd_hook_packet(camera) == 0
  assert not camera[0].data[8] and not any(camera[0].data[16:19])
  for button in [0, 1, 0, 2, 0]:
    stream.tick(button, brake=True)
    assert not panda.get_controls_allowed() and not tx_scc()
    assert tx_angle() == bool(always)
    assert not tx_angle(1751) and not tx_angle(-1751)
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()
  assert tx_angle() == bool(always)


@pytest.mark.parametrize("stop", ["inactive", "standstill", "gear", "main", "timeout", "relay", "crc", "stale_tx"])
def test_braking_cannot_start_or_restart_steering(stop):
  stream = Inputs()
  stream.tick(brake=True)
  assert not tx_angle()
  stream.tick()
  assert tx_angle() and tx_angle() and forwarded_active()
  stream.tick(brake=True, dt=10000)
  assert tx_angle()
  if stop == "inactive":
    assert tx_angle(active=1)
  elif stop == "standstill":
    stream.tick(brake=True, moving=False)
  elif stop == "gear":
    stream.tick(brake=True, gear=6)
  elif stop == "main":
    stream.tick(8, brake=True)
  elif stop == "timeout":
    for _ in range(4):
      stream.tick(brake=True, omit=0xEA)
  elif stop == "relay":
    panda.set_relay_malfunction(True)
  elif stop == "crc":
    assert not stream.rx(0x175, brake=True, corrupt=True)
  else:
    for _ in range(4):
      stream.tick(brake=True)
  assert not tx_angle() and not tx_scc()
  if stop == "relay":
    assert panda.safety_fwd_hook_packet(make_CANPacket(0xCB, 2, bytes(24))) == -1
    return
  assert not forwarded_active()
  stream.tick(brake=True)
  assert not tx_angle() and not tx_scc() and not forwarded_active()


def test_cancel_while_braking_keeps_existing_always_lateral():
  stream = Inputs()
  stream.tick()
  assert tx_angle() and tx_angle() and forwarded_active()
  stream.tick(brake=True, dt=10000)
  assert tx_angle()
  stream.tick(4, brake=True)
  assert tx_angle() and forwarded_active() and not tx_scc()
  stream.tick(brake=True)
  assert tx_angle() and not tx_scc() and not panda.get_controls_allowed()


def test_gas_policy_relay_fault_and_bounds_apply_without_cruise():
  for alt in (0, 1):
    stream = Inputs(alt=alt)
    stream.tick(gas=True)
    assert tx_angle() == bool(alt)
    assert not tx_scc()
    stream.tick()
    for angle in (-1751, -1750, 1750, 1751):
      assert tx_angle(angle) == (abs(angle) <= 1750)
    assert not panda.safety_tx_hook(make_CANPacket(0x12A, 0, bytes(16)))
    panda.set_relay_malfunction(True)
    assert not tx_angle() and not tx_scc()


def test_missing_profile_or_config_reset_does_not_retain_grants():
  for param in (EV4 | ALWAYS, EV4, 189 | ALWAYS, (EV4 | ALWAYS) & ~8):
    stream = Inputs(param)
    stream.tick()
    assert tx_angle() == (param == EV4 | ALWAYS)
    assert not panda.get_controls_allowed()
  # Switching from EV4 | ALWAYS to non-EV4 (189) resets EV4 state cleanly:
  # non-EV4 allows lateral steering without EV4's +-175 deg cap while keeping controls_allowed False.
  stream = Inputs(189)
  stream.tick()
  assert tx_angle() and tx_angle(1751)
  assert not panda.get_controls_allowed()


RESUME = ALTERNATIVE_EXPERIENCE.EV4_BRAKE_RESUME


@pytest.fixture
def brake_session():
  panda.heartbeat_engaged = False
  try:
    yield
  finally:
    panda.heartbeat_engaged = False


def begin_brake(alt=RESUME | 1, always=ALWAYS, *, engage=True, heartbeat=True, moving=True, duration=7):
  stream = Inputs(EV4 | always, alt)
  stream.tick()
  if engage:
    stream.tick(1)
    stream.tick()
    assert tx_scc()
  panda.heartbeat_engaged = heartbeat
  stream.tick(brake=True, moving=moving)
  assert not panda.get_controls_allowed() and not tx_scc()
  panda.heartbeat_engaged = False
  for _ in range(duration):
    stream.tick(brake=True, moving=moving)
    assert not panda.get_controls_allowed() and not tx_scc()
  return stream


@pytest.mark.usefixtures("brake_session")
@pytest.mark.parametrize("always", [0, ALWAYS])
@pytest.mark.parametrize("alt", [RESUME, RESUME | 1])
@pytest.mark.parametrize("moving", [True, False])
def test_resume_needs_both_release_and_new_host_engagement(always, alt, moving):
  stream = begin_brake(alt, always, moving=moving, duration=1385 if not moving else 7)
  stream.tick(moving=moving)
  assert not panda.get_controls_allowed() and not tx_scc()
  if always and moving:
    assert tx_angle() and tx_angle() and forwarded_active()
  else:
    assert not tx_angle()
  panda.heartbeat_engaged = True
  assert not tx_scc()  # TX cannot grant permission.
  stream.tick(moving=moving)
  assert panda.get_controls_allowed()
  if moving:
    assert tx_scc() and forwarded_active() == bool(always)
    if always:
      assert tx_angle() and tx_angle()
  else:
    assert tx_scc(0, 0, 1)
    assert not tx_scc() and not tx_scc(0, 0, 0) and not tx_scc(0, 1, 1) and not tx_scc(1, 0, 1)
  panda.heartbeat_engaged = False
  stream.tick(moving=moving)
  assert not panda.get_controls_allowed() and not tx_scc()
  assert forwarded_active() == bool(always and moving)
  panda.heartbeat_engaged = True
  stream.tick(moving=moving)
  assert not panda.get_controls_allowed() and not tx_scc()


@pytest.mark.usefixtures("brake_session")
@pytest.mark.parametrize("condition", [
  "opt_out", "no_grant", "no_host", "short", "expired", "stale_host", "late_host", "gas", "shift", "stopped",
  "cancel", "main", "res", "set", "counter", "crc", "rx_timeout", "host_without_brake", "rebrake", "cancel_after",
])
def test_ev4_brake_resume_rejects_interrupted_or_unconfirmed_session(condition):
  stream = begin_brake(alt=1 if condition == "opt_out" else RESUME | 1, engage=condition != "no_grant",
                       heartbeat=condition != "no_host", duration={"short": 1, "expired": 1500}.get(condition, 7))
  if condition in ("cancel", "main", "res", "set"):
    stream.tick({"cancel": 4, "main": 8, "res": 1, "set": 2}[condition], brake=True)
    stream.tick(brake=True)
  elif condition == "gas":
    stream.rx(0x35, gas=True)
    stream.rx(0x35)
  elif condition == "shift":
    stream.rx(0x35, gear=6)
    stream.rx(0x35)
  elif condition == "counter":
    stream.rx(0x175, brake=True, step=2)
  elif condition == "crc":
    assert not stream.rx(0x175, brake=True, corrupt=True)
  elif condition == "rx_timeout":
    for _ in range(4):
      stream.tick(brake=True, omit=0xEA)
  elif condition == "stale_host":
    panda.heartbeat_engaged = True
  elif condition == "host_without_brake":
    stream = Inputs(alt=RESUME | 1)
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()
  if condition == "late_host":
    for _ in range(4):
      stream.tick()
  elif condition == "rebrake":
    stream.tick(brake=True)
    stream.tick()
  elif condition == "cancel_after":
    stream.tick(4)
  elif condition == "stopped":
    stream.rx(0xA0, moving=False)
  panda.heartbeat_engaged = True
  for _ in range(8):
    stream.tick(moving=condition != "stopped")
    assert not panda.get_controls_allowed() and not tx_scc()


@pytest.mark.usefixtures("brake_session")
def test_hold_cannot_issue_acceleration_or_leave_a_grant_after_a_gas_tap():
  stream = begin_brake(moving=False, duration=25)
  stream.tick(moving=False)
  panda.heartbeat_engaged = True
  stream.tick(moving=False)
  assert tx_scc(0, 0, 1) and not tx_scc()
  stream.tick(moving=False, gas=True)
  stream.tick(moving=False)
  assert not panda.get_controls_allowed() and not tx_scc()
  stream.tick(1)
  stream.tick()
  assert tx_scc()


@pytest.mark.parametrize("always", [0, ALWAYS])
def test_synthetic_regen_inhibits_cruise_and_revokes_always_lateral(always):
  stream = Inputs(EV4 | always)
  try:
    for b in [0, 1, 0]:
      stream.tick(b)
    assert panda.get_controls_allowed() and tx_scc() and tx_angle() and tx_angle() and forwarded_active()

    # Toggling synthetic regen immediately blocks TX and drops pending commands on RX.
    panda.set_regen_braking_for_test(True)
    assert not tx_scc() and not tx_angle()
    assert stream.rx(0x175)
    assert not panda.get_controls_allowed() and panda.get_regen_braking_prev()
    assert not tx_scc() and not tx_angle() and not forwarded_active()

    # While regen is active, physical RES/SET cycles cannot grant cruise or angle.
    for b in [1, 0, 2, 0]:
      stream.tick(b)
      assert not panda.get_controls_allowed() and not tx_scc() and not tx_angle() and not forwarded_active()

    # Clearing regen does not restore cruise; always-lateral resumes only if configured.
    panda.set_regen_braking_for_test(False)
    stream.tick()
    assert not panda.get_controls_allowed() and not tx_scc()
    assert tx_angle() == bool(always)

    # A button press interrupted by regen cannot engage on release.
    stream.tick(1)
    panda.set_regen_braking_for_test(True)
    assert stream.rx(0x175)
    panda.set_regen_braking_for_test(False)
    stream.tick()
    assert not panda.get_controls_allowed() and not tx_scc()

    # A fresh RES cycle re-engages once regen is clear.
    stream.tick(1)
    stream.tick()
    assert panda.get_controls_allowed() and tx_scc() and tx_angle() and tx_angle() and forwarded_active()

    # Unlike brake_pressed alone, regen also revokes active brake-continuation always-lateral.
    if always:
      stream.tick(brake=True, dt=10000)
      assert not panda.get_controls_allowed() and not tx_scc() and tx_angle() and forwarded_active()
      panda.set_regen_braking_for_test(True)
      assert stream.rx(0x175, brake=True)
      assert not tx_angle() and not forwarded_active()
      panda.set_regen_braking_for_test(False)
      stream.tick(brake=True)
      assert not tx_angle() and not forwarded_active()
  finally:
    panda.set_regen_braking_for_test(False)


@pytest.mark.usefixtures("brake_session")
@pytest.mark.parametrize("stage", ["braking", "wait_host", "active"])
def test_synthetic_regen_blocks_ev4_brake_resume(stage):
  try:
    stream = begin_brake()
    if stage == "braking":
      panda.set_regen_braking_for_test(True)
      assert stream.rx(0x175, brake=True)
      panda.set_regen_braking_for_test(False)
      assert stream.rx(0x175, brake=True)
      stream.tick()
      panda.heartbeat_engaged = True
      for _ in range(8):
        stream.tick()
        assert not panda.get_controls_allowed() and not tx_scc()
    elif stage == "wait_host":
      stream.tick()
      assert not panda.get_controls_allowed() and not tx_scc()
      panda.set_regen_braking_for_test(True)
      panda.heartbeat_engaged = True
      stream.tick()
      assert not panda.get_controls_allowed() and not tx_scc() and not tx_angle()
      panda.set_regen_braking_for_test(False)
      for _ in range(4):
        stream.tick()
        assert not panda.get_controls_allowed() and not tx_scc()
    else:
      stream.tick()
      panda.heartbeat_engaged = True
      stream.tick()
      assert panda.get_controls_allowed() and tx_scc() and tx_angle() and tx_angle() and forwarded_active()
      panda.set_regen_braking_for_test(True)
      stream.tick()
      assert not panda.get_controls_allowed() and not tx_scc() and not tx_angle() and not forwarded_active()
      panda.set_regen_braking_for_test(False)
      for _ in range(4):
        stream.tick()
        assert not panda.get_controls_allowed() and not tx_scc()
  finally:
    panda.set_regen_braking_for_test(False)


def _raw_ev4_accel(raw_counter, *, gas=False, gear=5):
  data = bytearray(32)
  data[2] = raw_counter & 0xFF
  data[5], data[24] = int(gas), gear
  return make_CANPacket(0x35, 0, checksum(0x35, data))


def test_ev4_accelerator_step2_rollover_and_faults():
  # Real KIA EV4 0x35 (ACCELERATOR, 50 Hz) increments byte[2] by +2 (odd: 253->255->1->3).
  stream = Inputs()
  stream.counters[0x35] = 123  # next 3 ticks produce raw 249, 251, 253
  for b in [0, 1, 0]:
    stream.tick(b)
  assert panda.get_controls_allowed() and tx_scc() and tx_angle()

  # Cross the real 253->255->1->3 rollover at 50 Hz while keeping the other EV4 RX IDs fresh.
  for raw in (255, 1, 3, 5, 7, 9):
    stream.tick(omit=0x35, dt=20000)
    assert panda.safety_rx_hook(_raw_ev4_accel(raw))
  assert panda.get_controls_allowed() and tx_scc() and tx_angle()

  # Fault: raw +0 stalls, +6 skips >=2 7-bit steps (+3 shifted, beyond global +1||+2 RxCheck grace),
  # and +1 repeats the shifted counter (33>>1 == 32>>1). Five consecutive bad 0x35 frames trip MAX_WRONG_COUNTERS.
  for bad_seq in (
    [9, 9, 9, 9, 9, 9],        # stuck (+0)
    [11, 17, 23, 29, 35, 41],  # skipped >=2 frames (+6 raw == +3 shifted)
    [32, 33, 33, 33, 33, 33],  # raw +1 repeats shifted counter
  ):
    stream = Inputs()
    for b in [0, 1, 0]:
      stream.tick(b)
    assert panda.get_controls_allowed() and tx_scc() and tx_angle()
    # Sync to first counter in sequence, then inject 5 bad transitions within freshness window.
    panda.safety_rx_hook(_raw_ev4_accel(bad_seq[0]))
    results = []
    for c in bad_seq[1:]:
      stream.tick(omit=0x35, dt=20000)
      results.append(panda.safety_rx_hook(_raw_ev4_accel(c)))
    assert not results[-1], bad_seq
    assert not panda.get_controls_allowed() and not tx_scc() and not tx_angle()


GAS_RESUME = ALTERNATIVE_EXPERIENCE.EV4_GAS_RESUME


def begin_gas_tap(alt=GAS_RESUME | RESUME | 1, always=ALWAYS, *, moving=True, duration=3, engage_before=False):
  stream = Inputs(EV4 | always, alt)
  stream.tick(moving=moving)
  stream.tick(moving=moving)
  if engage_before:
    stream.tick(1, moving=moving)
    stream.tick(moving=moving)
    assert panda.get_controls_allowed() and tx_scc()
  for _ in range(duration):
    stream.tick(gas=True, moving=moving)
  return stream


@pytest.mark.usefixtures("brake_session")
@pytest.mark.parametrize("always", [0, ALWAYS])
@pytest.mark.parametrize("alt", [GAS_RESUME | 1, GAS_RESUME | RESUME | 1])
def test_ev4_gas_tap_resume_needs_short_tap_and_new_host_engagement(always, alt):
  stream = begin_gas_tap(alt, always, duration=3)
  assert not panda.get_controls_allowed() and not tx_scc()
  if always:
    assert tx_angle() and tx_angle() and forwarded_active()
  # Release gas -> arms WAIT_HOST, not yet allowed until host heartbeat rises.
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()
  panda.heartbeat_engaged = True
  assert not tx_scc()  # TX cannot grant permission by itself.
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc()
  assert forwarded_active() == bool(always)
  if always:
    assert tx_angle() and tx_angle()
  # Subsequent gas tap while engaged (+10 km/h) keeps controls_allowed intact without revoking cruise.
  for _ in range(3):
    stream.tick(gas=True)
    assert panda.get_controls_allowed() and not tx_scc()
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc()
  # Disengage from host revokes authority; stale/repeated heartbeat without a new tap cannot re-engage.
  panda.heartbeat_engaged = False
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()
  panda.heartbeat_engaged = True
  stream.tick()
  assert not panda.get_controls_allowed() and not tx_scc()
  # A fresh gas tap after pausing re-engages cleanly.
  panda.heartbeat_engaged = False
  stream.tick()
  for _ in range(2):
    stream.tick(gas=True)
  stream.tick()
  panda.heartbeat_engaged = True
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc()


@pytest.mark.usefixtures("brake_session")
@pytest.mark.parametrize("condition", [
  "opt_out_flag", "opt_out_disengage_on_gas", "already_allowed", "stale_host", "long_press",
  "late_host", "stopped", "stop_at_release", "brake_during", "brake_after", "regen_during",
  "regen_after", "shift", "cancel_before", "cancel_then_lfa", "main_before", "button_during",
  "counter", "crc", "rx_timeout", "host_without_tap", "soft_hold_release",
])
def test_ev4_gas_tap_resume_rejects_invalid_or_interrupted_taps(condition):
  if condition == "soft_hold_release":
    stream = begin_brake(alt=GAS_RESUME | RESUME | 1, moving=False, duration=25)
    stream.tick(moving=False)
    panda.heartbeat_engaged = True
    stream.tick(moving=False)
    assert tx_scc(0, 0, 1) and not tx_scc()
    panda.heartbeat_engaged = False
    stream.tick(moving=False, gas=True)
    stream.tick(moving=True, gas=True)
    stream.tick(moving=True)
    panda.heartbeat_engaged = True
    for _ in range(6):
      stream.tick(moving=True)
      assert not panda.get_controls_allowed() and not tx_scc()
    return

  alt = {
    "opt_out_flag": RESUME | 1,
    "opt_out_disengage_on_gas": GAS_RESUME,
  }.get(condition, GAS_RESUME | RESUME | 1)
  stream = Inputs(EV4 | ALWAYS, alt)
  stream.tick(moving=condition != "stopped")
  stream.tick(moving=condition != "stopped")

  try:
    if condition in ("cancel_before", "cancel_then_lfa", "main_before"):
      stream.tick(4 if condition != "main_before" else 8)
      stream.tick()
      if condition == "cancel_then_lfa":
        # LFA re-enables always-lateral only; cruise_cancelled stays latched until physical RES/SET.
        stream.tick(0x80)
        stream.tick()
        assert tx_angle() and not panda.get_controls_allowed()
    elif condition == "already_allowed":
      stream.tick(1)
      stream.tick()
      assert panda.get_controls_allowed()
    elif condition == "stale_host":
      panda.heartbeat_engaged = True

    if condition != "host_without_tap":
      ticks = 12 if condition == "long_press" else 3
      for i in range(ticks):
        if condition == "brake_during" and i == 1:
          stream.tick(gas=True, brake=True)
        elif condition == "regen_during" and i == 1:
          panda.set_regen_braking_for_test(True)
          stream.tick(gas=True)
          panda.set_regen_braking_for_test(False)
        elif condition == "shift" and i == 1:
          stream.tick(gas=True, gear=6)
        elif condition == "button_during" and i == 1:
          stream.tick(3, gas=True)
        elif condition == "counter" and i == 1:
          stream.rx(0x35, gas=True, step=2)
          stream.tick(gas=True, omit=0x35)
        elif condition == "crc" and i == 1:
          assert not stream.rx(0x35, gas=True, corrupt=True)
          stream.tick(gas=True)
        elif condition == "rx_timeout" and i == 1:
          for _ in range(4):
            stream.tick(gas=True, omit=0xEA)
        else:
          stream.tick(gas=True, moving=condition != "stopped")

      if condition == "already_allowed":
        # Already allowed before tap -> release keeps existing grant; test verifies no unintended revocation.
        stream.tick()
        assert panda.get_controls_allowed()
        return

      stream.tick(moving=condition not in ("stopped", "stop_at_release"))
      assert not panda.get_controls_allowed() and not tx_scc()

      if condition == "late_host":
        for _ in range(5):
          stream.tick()
      elif condition == "brake_after":
        stream.tick(brake=True)
        stream.tick()
      elif condition == "regen_after":
        panda.set_regen_braking_for_test(True)
        stream.tick()
        panda.set_regen_braking_for_test(False)

    panda.heartbeat_engaged = True
    for _ in range(6):
      stream.tick(moving=condition not in ("stopped", "stop_at_release"))
      assert not panda.get_controls_allowed() and not tx_scc()

    # Physical RES after CANCEL clears cruise_cancelled and allows a later gas tap after pausing.
    if condition in ("cancel_before", "cancel_then_lfa"):
      panda.heartbeat_engaged = False
      stream.tick(1)
      stream.tick()
      assert panda.get_controls_allowed()
      stream.tick(brake=True)
      assert not panda.get_controls_allowed()
      stream.tick()
      for _ in range(2):
        stream.tick(gas=True)
      stream.tick()
      panda.heartbeat_engaged = True
      stream.tick()
      assert panda.get_controls_allowed() and tx_scc()
  finally:
    panda.set_regen_braking_for_test(False)
