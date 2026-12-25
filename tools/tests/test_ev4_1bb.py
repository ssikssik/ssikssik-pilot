"""Native Panda forwarding tests. All timestamps are synthetic MCU microseconds."""
import ctypes
import os
from pathlib import Path
import shlex
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
EV4 = 189 | 8192
EMPTY = b"\xff\xff" + bytes(30)


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  temp = tmp_path_factory.mktemp("ev4-1bb")
  source = temp / "forward.c"
  source.write_text("""
#include "hyundai_canfd_alt_buttons.c"
EXPORT int route(int bus, uint32_t now, int addr, int len, uint8_t *data, int flags) {
  CANPacket_t pkt = packet(addr, bus, len, data);
  timer.CNT = now;
  pkt.extended = flags & 1;
  pkt.fd = !(flags & 2);
  pkt.returned = (flags >> 2) & 1;
  pkt.rejected = (flags >> 3) & 1;
  int dest = safety_fwd_hook(&pkt);
  return memcmp(pkt.data, data, len) == 0 ? dest : -99;
}
""")
  safety = ROOT / "opendbc_repo/opendbc/safety"
  lib = temp / "forward.so"
  subprocess.run([*shlex.split(os.getenv("CC", "cc")), "-shared", "-fPIC", "-O1", f"-I{safety}/tests",
                  f"-I{safety}", f"-I{ROOT}/panda/board", f"-I{ROOT}/panda", source, "-o", lib], check=True)
  hooks = ctypes.CDLL(str(lib))
  hooks.route.argtypes = [ctypes.c_int, ctypes.c_uint32, ctypes.c_int, ctypes.c_int, ctypes.c_char_p, ctypes.c_int]
  return hooks


def send(lib, bus, now, data=EMPTY, addr=0x1BB, flags=0):
  return lib.route(bus, now & 0xFFFFFFFF, addr, len(data), data, flags)


def arm(lib, start=0, param=EV4):
  lib.alt2_test_init(param)
  for i in range(2):
    assert send(lib, 0, start + i * 50000) == 2
    assert send(lib, 2, start + i * 50000 + 1000) == 0
  assert send(lib, 0, start + 100000) == 2


@pytest.mark.parametrize("param", [EV4, EV4 | 16384, 189])
@pytest.mark.parametrize("start", [0, 2**32 - 100500])
def test_latch_suppresses_only_camera_to_vehicle(native, param, start):
  arm(native, start, param)
  expected = -1 if param != 189 else 0
  # Any phase within 150 ms of a live bus-0 source is suppressed on bus 2,
  # while bus 0 -> bus 2 always forwards.
  assert send(native, 2, start + 101000) == expected
  assert send(native, 2, start + 125000) == expected
  assert send(native, 0, start + 150000) == 2
  assert send(native, 2, start + 175000) == expected
  # Silent bus 0 beyond 150 ms immediately restores bus 2 -> bus 0 forwarding.
  assert send(native, 2, start + 300000) == expected
  assert send(native, 2, start + 300001) == 0
  assert send(native, 2, start + 350000) == 0


@pytest.mark.parametrize("bus", [0, 2])
@pytest.mark.parametrize("change", [{"flags": 1}, {"flags": 2}, {"flags": 4}, {"flags": 8},
                                     {"data": EMPTY[:24]}, {"data": EMPTY + bytes(16)}] +
                                    [{"data": EMPTY[:i] + bytes([EMPTY[i] ^ 1]) + EMPTY[i+1:]} for i in range(32)])
def test_unrecognized_frame_immediately_unlatches(native, bus, change):
  arm(native)
  assert send(native, 2, 101000) == -1
  if bus == 0:
    assert send(native, 0, 150000, **change) == 2
    assert send(native, 2, 151000) == 0
  else:
    assert send(native, 2, 125000, **change) == 0
    assert send(native, 2, 145000) == 0
  # Must observe three fresh consecutive 20 Hz bus-0 frames before re-latching.
  for i in range(2):
    assert send(native, 0, 200000 + i * 50000) == 2
    assert send(native, 2, 200000 + i * 50000 + 1000) == 0
  assert send(native, 0, 300000) == 2
  assert send(native, 2, 301000) == -1


@pytest.mark.parametrize("period,expected", [(29999, 0), (30000, -1), (50000, -1), (70000, -1), (70001, 0), (100000, 0)])
def test_arming_cadence_bounds(native, period, expected):
  native.alt2_test_init(EV4)
  assert send(native, 0, 0) == 2
  assert send(native, 0, 50000) == 2
  assert send(native, 0, 50000 + period) == 2
  assert send(native, 2, 50000 + period + 20000) == expected


@pytest.mark.parametrize("cam_period", [49300, 50700])
def test_independent_clock_phase_drift_and_crossover(native, cam_period):
  """Two independent 20 Hz clocks drifting across 0..50 ms stay suppressed across phase wraps."""
  native.alt2_test_init(EV4)
  # Start with bus 2 arriving before bus 0 (reverse order) and drift across >2 full 50 ms periods.
  events = [(i * 50000 + 17000, 0) for i in range(220)] + [(j * cam_period, 2) for j in range(220)]
  events.sort()
  b0_seen = 0
  suppressed = 0
  forwarded_after_arm = 0
  for ts, bus in events:
    dest = send(native, bus, ts)
    if bus == 0:
      assert dest == 2
      b0_seen += 1
    elif b0_seen >= 3:
      assert dest == -1
      suppressed += 1
    else:
      assert dest == 0
      forwarded_after_arm += 1
  assert suppressed >= 210
  assert forwarded_after_arm <= 3


def test_burst_cannot_arm_or_keep_latch(native):
  native.alt2_test_init(EV4)
  # Rapid bus-0 bursts (<30 ms) never arm the latch.
  for i in range(10):
    assert send(native, 0, i * 5000) == 2
  assert send(native, 2, 60000) == 0

  # Once armed, an abnormal sub-20 ms bus-0 burst immediately unlatches and requires fresh arming.
  arm(native, start=100000)
  assert send(native, 2, 210000) == -1
  assert send(native, 0, 219999) == 2
  assert send(native, 2, 225000) == 0
  # Exact 20 ms refresh keeps the latch alive.
  arm(native, start=500000)
  assert send(native, 0, 620000) == 2
  assert send(native, 2, 650000) == -1
  assert send(native, 0, 670000) == 2
  assert send(native, 2, 820000) == -1
  assert send(native, 2, 820001) == 0


def test_restart_unrelated_id_and_tx_blocked(native):
  arm(native)
  assert send(native, 2, 101000) == -1
  native.alt2_test_init(EV4)
  assert send(native, 2, 102000) == 0
  arm(native, start=200000)
  assert send(native, 2, 300001, addr=0x1BA) == 0
  assert send(native, 2, 300002) == -1
  assert native.alt2_test_tx(0x1BB, 0, 32, EMPTY, 300003) == 0


def test_sustained_stream_jitter_and_source_loss_recovery(native):
  arm(native)
  now = 100000
  for i in range(3, 303):
    now = i * 50000
    assert send(native, 0, now) == 2
    assert send(native, 2, now + 22000) == -1
  # One or two missed vehicle frames (<=150 ms gap) stay suppressed without leak-rearm bursts.
  assert send(native, 2, now + 50000) == -1
  assert send(native, 2, now + 100000) == -1
  assert send(native, 0, now + 150000) == 2
  assert send(native, 2, now + 170000) == -1
  # Silence >150 ms without bus 2 arriving also resets the latch when bus 0 returns.
  t_resume = now + 150000 + 150001
  assert send(native, 0, t_resume) == 2
  assert send(native, 2, t_resume + 1000) == 0
  assert send(native, 0, t_resume + 50000) == 2
  assert send(native, 2, t_resume + 51000) == 0
  assert send(native, 0, t_resume + 100000) == 2
  assert send(native, 2, t_resume + 101000) == -1


def test_camera_only_source_never_suppressed(native):
  native.alt2_test_init(EV4)
  for i in range(100):
    assert send(native, 2, i * 50000) == 0
