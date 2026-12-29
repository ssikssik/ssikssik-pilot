"""Exercise EV4 permissions with the real Panda RX, TX and camera FIFO hooks."""
from collections import Counter

import pytest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety.libsafety_py import ffi, libsafety as panda, make_CANPacket
from opendbc.safety.tests.test_hyundai_canfd_cluster import checksum

# libsafety's legacy forwarding wrapper takes only an address. Use its underlying
# packet hook to check the contents of the frame forwarded to the vehicle.
ffi.cdef("int safety_fwd_hook_packet(CANPacket_t *pkt);")
EV4 = 189 | HyundaiSafetyFlags.CANFD_EV4_ALT2
ALWAYS = HyundaiSafetyFlags.CANFD_EV4_ALWAYS_LATERAL
LENGTHS = {0x35: 32, 0x175: 24, 0xA0: 24, 0xEA: 24, 0x1AA: 16, 0x10B: 16}


def tx_angle(angle=100, active=2):
  data = bytearray(24)
  data[3] = active << 4
  data[4:6] = (angle & 0x3FFF).to_bytes(2, "little")
  data[6] = 40 if active == 2 else 0
  return panda.safety_tx_hook(make_CANPacket(0xCB, 0, data))


def tx_scc(value=1, raw=1, stop=0, mode=1):
  data = bytearray(32)
  data[8] = mode << 4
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
  assert not panda.get_controls_allowed()
  stream.tick(button)
  assert not panda.get_controls_allowed()
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc() and tx_angle()
  for _ in range(130):  # also cross the 7-bit sequence rollover
    stream.tick(3)
    assert tx_angle() and tx_scc()


@pytest.mark.parametrize("button", [4, 0x84, 8, 0x88])
@pytest.mark.parametrize("always", [0, ALWAYS])
def test_cancel_and_main_end_cruise_but_keep_always_lateral(button, always):
  # Like other Hyundai/Kia cars, CANCEL and MAIN end longitudinal authority only.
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
  assert not panda.get_controls_allowed()
  assert tx_angle() == bool(always) and forwarded_active() == bool(always)
  assert not tx_angle(1751) and not tx_angle(-1751)
  # Releasing CANCEL or MAIN is not a new cruise request; neither is LFA. RES/SET still is.
  stream.tick(0x80)
  stream.tick()
  assert not panda.get_controls_allowed()
  stream.tick(1)
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc() and tx_angle()


@pytest.mark.parametrize("buttons", [[1, 0], [0, 1, 2, 0], [0, 2, 3, 0], [0, 1, 0x80, 0], [0, 0x81, 0], [0, 8, 0], [0, 0x80, 0]])
def test_unpaired_or_unrelated_buttons_do_not_engage(buttons):
  stream = Inputs()
  for b in buttons:
    stream.tick(b)
    assert not panda.get_controls_allowed()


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
    assert not panda.get_controls_allowed()


@pytest.mark.parametrize("fault", [dict(corrupt=True), dict(extended=True), dict(size=8), dict(step=0), dict(step=2)])
def test_malformed_or_skipped_release_is_not_recoverable(fault):
  stream = Inputs()
  stream.tick()
  stream.tick(1)
  stream.rx(0x10B, **fault)
  stream.tick()
  assert not panda.get_controls_allowed()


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
  assert tx_angle() and not panda.get_controls_allowed()


@pytest.mark.parametrize("gear", [0, 6, 7, 3])
def test_no_grant_outside_drive(gear):
  stream = Inputs()
  for b in [0, 1, 0]:
    stream.tick(b, gear=gear)
    assert not tx_angle() and not tx_scc() and not panda.get_controls_allowed()


@pytest.mark.parametrize("vgear", [1, 2, 3, 4, 5, 6])
def test_ev4_vgs_drive_grant_requires_exact_signature(vgear):
  stream = Inputs()
  stream.tick()
  assert tx_angle()
  # Valid VGS: byte24=12, byte4&7=5 (D), byte31&7 in 1..6 keeps drive grant alive.
  stream.counters[0x35] += 1
  data = bytearray(32)
  data[2] = ((stream.counters[0x35] << 1) | 1) & 255
  data[4], data[24], data[31] = 5, 12, vgear
  assert panda.safety_rx_hook(make_CANPacket(0x35, 0, checksum(0x35, data)))
  assert tx_angle()

  # Any malformed VGS signature (shift != 5, vgear == 0 or 7, or byte24 != 12) drops drive grant.
  for bad_shift, bad_b24, bad_vg in ((0, 12, vgear), (7, 12, vgear), (5, 12, 0), (5, 12, 7), (5, 4, vgear)):
    stream.counters[0x35] += 1
    bad = bytearray(32)
    bad[2] = ((stream.counters[0x35] << 1) | 1) & 255
    bad[4], bad[24], bad[31] = bad_shift, bad_b24, bad_vg
    assert panda.safety_rx_hook(make_CANPacket(0x35, 0, checksum(0x35, bad)))
    assert not tx_angle() and not tx_scc() and not panda.get_controls_allowed()
    # Restore valid VGS before next negative case
    stream.counters[0x35] += 1
    ok = bytearray(32)
    ok[2] = ((stream.counters[0x35] << 1) | 1) & 255
    ok[4], ok[24], ok[31] = 5, 12, vgear
    assert panda.safety_rx_hook(make_CANPacket(0x35, 0, checksum(0x35, ok)))
    assert tx_angle()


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
  assert not panda.get_controls_allowed() and tx_angle()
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
  assert not panda.get_controls_allowed()
  assert tx_angle() == bool(always)


@pytest.mark.parametrize("stop", ["inactive", "standstill", "gear", "timeout", "relay", "crc", "stale_tx"])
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


def test_cancel_does_not_keep_a_stale_angle_stream():
  stream = Inputs()
  for b in [0, 1, 0]:
    stream.tick(b)
  assert tx_angle() and tx_scc()
  for _ in range(3):  # no new host angle for 120 ms
    stream.tick()
  stream.tick(4)
  assert not panda.get_controls_allowed() and not forwarded_active()
  # A fresh host command may still start the always-on stream again.
  stream.tick()
  assert tx_angle() and tx_angle() and forwarded_active()


def test_cancel_while_braking_keeps_existing_always_lateral():
  stream = Inputs()
  stream.tick()
  assert tx_angle() and tx_angle() and forwarded_active()
  stream.tick(brake=True, dt=10000)
  assert tx_angle()
  stream.tick(4, brake=True)
  assert tx_angle() and tx_angle() and forwarded_active() and not tx_scc()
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
    assert not panda.get_controls_allowed()
    assert tx_angle() == bool(always)

    # A button press interrupted by regen cannot engage on release.
    stream.tick(1)
    panda.set_regen_braking_for_test(True)
    assert stream.rx(0x175)
    panda.set_regen_braking_for_test(False)
    stream.tick()
    assert not panda.get_controls_allowed()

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


OTHER = 189  # the same camera-SCC CAN-FD car without the EV4 profile


@pytest.mark.parametrize("param", [EV4, EV4 | ALWAYS, OTHER])
@pytest.mark.parametrize("action", ["none", "stopped", "stopped_gas_tap", "gas_tap", "long_gas", "brake_release", "stopped_brake_release"])
def test_host_cruise_command_engages_like_other_hyundai_kia(param, action):
  # Pedal and automatic engagement are host decisions on every Hyundai/Kia car.
  stream = Inputs(param)
  moving = not action.startswith("stopped")
  for _ in range(2):
    stream.tick(moving=moving)
  for _ in range({"stopped_gas_tap": 3, "gas_tap": 3, "long_gas": 30}.get(action, 0)):
    stream.tick(moving=moving, gas=True)
  if action.endswith("brake_release"):
    for _ in range(20):
      stream.tick(moving=moving, brake=True)
  stream.tick(moving=moving)
  assert not panda.get_controls_allowed()  # an input alone never engages
  assert tx_scc(0, 0, 0, mode=0) and not panda.get_controls_allowed()
  assert tx_scc() and panda.get_controls_allowed()
  stream.tick(moving=moving)
  assert panda.get_controls_allowed() and tx_scc() and tx_scc(0, 0, 1)


@pytest.mark.parametrize("param", [EV4 | ALWAYS, OTHER])
def test_gas_override_keeps_cruise_like_other_hyundai_kia(param):
  stream = Inputs(param)
  stream.tick()
  assert tx_scc()
  for _ in range(3):
    stream.tick(gas=True)
    assert panda.get_controls_allowed() and tx_scc(0, 0, 0, mode=2)
  stream.tick()
  assert panda.get_controls_allowed() and tx_scc()


@pytest.mark.parametrize("blocked", ["startup", "brake", "gear", "regen", "stale", "relay", "disengage_on_gas", "cancel", "main"])
def test_host_cruise_command_still_needs_ev4_interlocks(blocked):
  stream = Inputs(alt=0 if blocked == "disengage_on_gas" else 1)
  try:
    if blocked != "startup":
      stream.tick()
    if blocked == "stale":
      for _ in range(4):
        stream.tick(omit=0xEA)
    elif blocked == "relay":
      panda.set_relay_malfunction(True)
    elif blocked == "regen":
      panda.set_regen_braking_for_test(True)
      stream.tick()
    elif blocked != "startup":
      stream.tick(**{"brake": dict(brake=True), "gear": dict(gear=6), "disengage_on_gas": dict(gas=True),
                     "cancel": dict(button=4), "main": dict(button=8)}[blocked])
    for mode in (1, 2, 4):
      assert not tx_scc(mode=mode) and not panda.get_controls_allowed()
  finally:
    panda.set_regen_braking_for_test(False)


@pytest.mark.parametrize("value,raw", [(251, 0), (0, 251), (-401, 0), (0, -401)])
def test_rejected_acceleration_does_not_leave_a_grant(value, raw):
  stream = Inputs()
  stream.tick()
  assert not tx_scc(value, raw) and not panda.get_controls_allowed()


@pytest.mark.parametrize("param", [EV4 | ALWAYS, OTHER])
def test_brake_ends_cruise_until_the_host_engages_again(param):
  stream = Inputs(param)
  stream.tick()
  assert tx_scc() and tx_scc()
  stream.tick(brake=True)
  assert not panda.get_controls_allowed()
  camera = make_CANPacket(0x1A0, 2, bytes(32))
  assert panda.safety_fwd_hook_packet(camera) == 0 and not any(camera[0].data[16:19])
  stream.tick()
  assert not panda.get_controls_allowed()
  assert tx_scc() and panda.get_controls_allowed()
