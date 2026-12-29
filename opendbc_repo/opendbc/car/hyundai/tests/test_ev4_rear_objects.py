from binascii import crc_hqx

import pytest

from opendbc.car.hyundai.ev4_rear_objects import Ev4RearObjects


def frame(addr, data, bus):
  crc = crc_hqx(data[2:] + addr.to_bytes(2, "little"), 0) ^ {16: 0x041D, 24: 0x819D, 32: 0x9F5B}[len(data)]
  return addr, crc.to_bytes(2, "little") + data[2:], bus


def scan(i, side=1, witness=True, other=None, frozen=False):
  t = (100 + i) * 100_000_000
  bsd = bytearray.fromhex("aaef3903800000880300000000000000000100000000000f")
  packets = []
  for k in (0, 1):
    bsd[2] = (250 + 2*i + k) % 256
    if i < 5 and witness:
      bsd[3 if side == 1 else 4] |= 64 if side == 1 else 1
    corner = bytes([0, 0, bsd[2], 2]) + bytes(12)
    packets.append((t - (1-k)*50_000_000, [frame(442, bytes(bsd), 2), frame(0x36A, corner, 0)]))
  objects = [(300 if frozen else 300 + i % 10, 0)]
  if i < 5 and witness:
    objects.append((-150 + i*3, 35*side))
  if other:
    objects.append(other)
  frames = []
  for addr in range(475, 479):
    z = ((250+i) % 256) << 16
    for bit in (31, 92, 145, 199):
      if objects:
        x, y = objects.pop(0)
        z |= (42 << (bit-7)) | ((x & 4095) << bit) | ((y & 2047) << (bit+12))
      else:
        z |= 2047 << bit
    frames.append(frame(addr, z.to_bytes(32, "little"), 0))
  packets.append((t, frames))
  return packets


@pytest.mark.parametrize("side", [1, -1])
def test_side_specific_history_and_approach(side):
  o = Ev4RearObjects()
  other_bit = 2 if side == 1 else 1
  for i in range(26):
    p = scan(i, side)
    o.update(p)
    # Opposite unoccupied side clears at i==20 (21st scan); BSD-occupied side clears at i==25 (21 scans after i==4).
    expected = 0 if i < 20 else (other_bit if i < 25 else 3)
    assert o.mask(p[-1][0]) == expected
  assert not o.mask(p[-1][0]+150_000_001)
  # -45 m adjacent-lane vehicle blocks only that side; -90 m stays clear.
  p = scan(26, side, other=(-900, 34*side))
  o.update(p)
  assert o.mask(p[-1][0]) == 3
  p = scan(27, side, other=(-450, 34*side))
  o.update(p)
  assert o.mask(p[-1][0]) == other_bit


@pytest.mark.parametrize("mode", ["crc", "partial", "counter", "bus", "duplicate", "timeout"])
def test_unreliable_source(mode):
  o = Ev4RearObjects()
  for i in range(27):
    p = scan(i, witness=False)
    if i == 26:
      if mode == "crc":
        p[-1][1][-1] = (478, bytes(32), 0)
      if mode == "counter":
        p = scan(27)
      if mode == "partial":
        p[-1][1].pop()
      if mode == "bus":
        p[-1][1][-1] = (*p[-1][1][-1][:2], 1)
      if mode == "duplicate":
        p[-1][1].insert(0, p[-1][1][0])
      if mode == "timeout":
        p = [(p[-1][0]+200_000_000, p[-1][1])]
    o.update(p)
  assert not o.mask(p[-1][0])


def test_stage2_bsd_and_full_scan_veto():
  o = Ev4RearObjects()
  for i in range(26):
    p = scan(i, side=-1)
    o.update(p)
  assert o.mask(p[-1][0]) == 3
  # Stage-2 right BSD warning (INDICATOR_RIGHT_TWO = 2) clears right side only.
  p = scan(26, side=-1, witness=False)
  bsd = bytearray(p[0][1][0][1])
  bsd[4] = 2
  p[0][1][0] = frame(442, bytes(bsd), 2)
  bsd[2] = (bsd[2] + 1) % 256
  p[1][1][0] = frame(442, bytes(bsd), 2)
  o.update(p)
  assert o.mask(p[-1][0]) == 1
  # Full 16-slot scan clears both sides.
  p = scan(27, side=-1, witness=False)
  full_frames = []
  idx = 0
  for addr in range(475, 479):
    z = ((250 + 27) % 256) << 16
    for bit in (31, 92, 145, 199):
      x = 300 + idx * 10
      z |= (42 << (bit - 7)) | ((x & 4095) << bit) | (0 << (bit + 12))
      idx += 1
    full_frames.append(frame(addr, z.to_bytes(32, "little"), 0))
  p[-1] = (p[-1][0], full_frames)
  o.update(p)
  assert o.mask(p[-1][0]) == 0
  # Healthy stream recovers after 21 clear scans, but CRC fault wipes clearance.
  for i in range(28, 50):
    p = scan(i, side=-1, witness=False)
    o.update(p)
  assert o.mask(p[-1][0]) == 3
  bad = scan(50, side=-1, witness=False)
  bad[-1][1][-1] = (478, bytes(32), 0)
  o.update(bad)
  assert o.mask(bad[-1][0]) == 0


def corner(counter, flags=2):
  return frame(0x36A, bytes([0, 0, counter, flags]) + bytes(12), 0)


@pytest.mark.parametrize("side,flags,expected", [(1, 18, 2), (1, 10, 1), (-1, 18, 2), (-1, 10, 1), (1, 26, 0)])
def test_corner_warning_between_lists(side, flags, expected):
  o = Ev4RearObjects()
  for i in range(26):
    o.update(scan(i, side))
  t = o.stamp
  assert o.mask(t) == 3
  o.update([(t + 50_000_000, [corner(46, flags)])])
  assert o.mask(t + 50_000_000) == expected
  o.update([(t + 80_000_000, [corner(47)])])
  assert o.mask(t + 80_000_000) == expected


@pytest.mark.parametrize("bad", [corner(45), corner(47), corner(46, 0), (0x36A, bytes(16), 0), (0x36A, bytes(8), 0)])
def test_invalid_corner_revokes_clearance(bad):
  o = Ev4RearObjects()
  for i in range(26):
    o.update(scan(i))
  t = o.stamp
  assert o.mask(t) == 3
  o.update([(t + 50_000_000, [bad])])
  assert o.mask(t + 50_000_000) == 0


def test_missing_corner_cannot_be_replaced_by_another_bus():
  o = Ev4RearObjects()
  for i in range(30):
    p = scan(i)
    if i >= 26:
      for _, frames in p[:2]:
        frames[1] = (*frames[1][:2], 1)
    o.update(p)
    if i == 25:
      assert o.mask(o.stamp) == 3
  assert not o.mask(o.stamp)


def test_continuous_corner_stream_stays_clear_but_loss_revokes():
  o = Ev4RearObjects()
  for i in range(30):
    p = scan(i, witness=False)
    o.update(p)
  assert o.mask(p[-1][0]) == 3
  # A lost ECAN corner counter must revoke clearance, even when both flags are off.
  p = scan(30, witness=False)
  p[0][1].pop()
  o.update(p)
  assert o.mask(p[-1][0]) == 0


def test_healthy_radar_clears_without_witness_or_moving_objects():
  o = Ev4RearObjects()
  for i in range(22):
    o.update(scan(i, witness=False, frozen=True))
    expected = 3 if i >= 20 else 0
    assert o.mask(o.stamp) == expected
  assert o.left_diagnostic(o.stamp) == 6
  assert o.observation_time(o.stamp) == min(o.stamp, o.corner_stamp, o.bsd_stamp)
  assert o.observation_time(o.stamp - 1) == 0
  assert o.observation_time(o.stamp + 150_000_001) == 0
  assert o.left_diagnostic(o.stamp + 150_000_001) == 1
  o.update([(o.stamp + 50_000_000, [corner(38, 18)])])
  assert o.left_diagnostic(o.stamp + 50_000_000) == 2
  assert o.mask(o.stamp + 50_000_000) == 2


def test_same_lane_rear_and_far_lateral_do_not_veto_on_empty_front():
  def scan_objs(i, objs):
    t = (100 + i) * 100_000_000
    bsd = bytearray.fromhex("aaef3903800000880300000000000000000100000000000f")
    packets = []
    for k in (0, 1):
      bsd[2] = (250 + 2*i + k) % 256
      c = bytes([0, 0, bsd[2], 2]) + bytes(12)
      packets.append((t - (1-k)*50_000_000, [frame(442, bytes(bsd), 2), frame(0x36A, c, 0)]))
    rem = list(objs)
    frames = []
    for addr in range(475, 479):
      z = ((250+i) % 256) << 16
      for bit in (31, 92, 145, 199):
        if rem:
          x, y = rem.pop(0)
          z |= (42 << (bit-7)) | ((x & 4095) << bit) | ((y & 2047) << (bit+12))
        else:
          z |= 2047 << bit
      frames.append(frame(addr, z.to_bytes(32, "little"), 0))
    packets.append((t, frames))
    return packets

  # Completely empty road clears both sides after 21 healthy scans.
  o = Ev4RearObjects()
  for i in range(21):
    o.update(scan_objs(i, []))
  assert o.mask(o.stamp) == 3
  # Same-lane trailing car (-35 m, +0.2 m) does not block either side.
  o.update(scan_objs(21, [(-350, 2)]))
  assert o.mask(o.stamp) == 3
  # Far-lateral vehicle (-10 m, -7.0 m) does not block right side.
  o.update(scan_objs(22, [(-100, -70)]))
  assert o.mask(o.stamp) == 3
  # Adjacent-lane vehicle (-10 m, -3.5 m) blocks right side only.
  o.update(scan_objs(23, [(-100, -35)]))
  assert o.mask(o.stamp) == 1
  # Near-centerline rear vehicle (-3.0 m, +0.2 m) blocks both sides.
  o.update(scan_objs(24, [(-30, 2)]))
  assert o.mask(o.stamp) == 0


@pytest.mark.parametrize("side,bit", [(1, 1), (-1, 2)])
@pytest.mark.parametrize("fault", ["closer", "stopped", "jump", "lateral", "slow", "missing", "bsd", "corner", "second", "partial", "crc"])
def test_single_opening_track(side, bit, fault):
  o = Ev4RearObjects()
  for i in range(21):
    p = scan(i, witness=False, other=(-280-2*i, side*35))
    o.update(p)
    assert bool(o.mask(p[-1][0]) & bit) == (i == 20)
  assert not o.mask(p[-1][0] + 150_000_001)
  x, y = {"closer": (-319, 35), "stopped": (-320, 35), "jump": (-350, 35), "lateral": (-322, 42)}.get(fault, (-322, 35))
  p = scan(21, witness=False, other=None if fault == "missing" else (x, side*y))
  if fault in ("bsd", "corner"):
    idx = int(fault == "corner")
    addr, data, bus = p[0][1][idx]
    d = bytearray(data)
    if idx:
      d[3] |= 16 if side == 1 else 8
    else:
      d[3 if side == 1 else 4] |= 64 if side == 1 else 1
    p[0][1][idx] = frame(addr, d, bus)
  elif fault == "second":
    addr, data, bus = p[-1][1][1]
    z = int.from_bytes(data, 'little') & ~(((1 << 30) - 1) << 24)
    z |= 42 << 24 | (-180 & 4095) << 31 | (side*36 & 2047) << 43
    p[-1][1][1] = frame(addr, z.to_bytes(32, 'little'), bus)
  elif fault == "partial":
    p[-1][1].pop()
  elif fault == "crc":
    p[-1][1][-1] = (478, bytes(32), 0)
  o.update(p)
  if fault == "slow":
    for i in range(22, 27):
      p = scan(i, witness=False, other=(-322-(i-21), side*35))
      o.update(p)
  assert not o.mask(p[-1][0]) & bit


def test_short_history_and_floor():
  o = Ev4RearObjects()
  for i in range(30):
    p = scan(i, witness=False, other=(-260-2*i, 34))
    o.update(p)
    assert not o.mask(p[-1][0]) & 1


def _scan_with_objs(i, objs, *, bsd_mode=3, drop_first=False):
  t = (100 + i) * 100_000_000
  bsd = bytearray.fromhex("aaef3903800000880300000000000000000100000000000f")
  bsd[3] = (bsd[3] & ~63) | bsd_mode
  packets = []
  for k in (0, 1):
    bsd[2] = (250 + 2 * i + k) % 256
    c = bytes([0, 0, bsd[2], 2]) + bytes(12)
    packets.append((t - (1 - k) * 50_000_000, [frame(442, bytes(bsd), 2), frame(0x36A, c, 0)]))
  rem = list(objs)
  frames = []
  for addr in range(475, 479):
    z = ((250 + i) % 256) << 16
    for bit in (31, 92, 145, 199):
      if rem:
        x, y = rem.pop(0)
        z |= (42 << (bit - 7)) | ((x & 4095) << bit) | ((y & 2047) << (bit + 12))
      else:
        z |= 2047 << bit
    frames.append(frame(addr, z.to_bytes(32, "little"), 0))
  if drop_first:
    frames = frames[1:]
  packets.append((t, frames))
  return packets


def test_incomplete_scan_recovers_without_livelock():
  o = Ev4RearObjects()
  for i in range(21):
    p = _scan_with_objs(i, [])
    o.update(p)
  assert o.mask(p[-1][0]) == 3
  # Dropping 0x1DB leaves pending={0x1DC, 0x1DD, 0x1DE}, revoking clearance immediately.
  p = _scan_with_objs(21, [], drop_first=True)
  o.update(p)
  assert o.mask(p[-1][0]) == 0
  assert o.left_diagnostic(p[-1][0]) == 1
  # Subsequent complete scans must accept 0x1DB instead of livelocking forever.
  for i in range(22, 43):
    p = _scan_with_objs(i, [])
    o.update(p)
  assert o.mask(p[-1][0]) == 3
  assert o.left_diagnostic(p[-1][0]) == 6


def test_low_speed_bsd_standby_fails_closed_and_recovers_cleanly():
  o = Ev4RearObjects()
  for i in range(21):
    p = _scan_with_objs(i, [])
    o.update(p)
  assert o.mask(p[-1][0]) == 3
  # 0x1BA byte3 lower 6 bits == 2 occurs at EV4 low speeds: stay fail-closed without livelock.
  for i in range(21, 25):
    p = _scan_with_objs(i, [], bsd_mode=2)
    o.update(p)
    assert o.mask(p[-1][0]) == 0
    assert o.far_safe_mask(p[-1][0]) == 0
    assert o.left_diagnostic(p[-1][0]) == 4
  for i in range(25, 46):
    p = _scan_with_objs(i, [], bsd_mode=3)
    o.update(p)
  assert o.mask(p[-1][0]) == 3


def test_far_range_16_slot_saturation_preserves_clearance():
  o = Ev4RearObjects()
  for i in range(21):
    p = _scan_with_objs(i, [])
    o.update(p)
  assert o.mask(p[-1][0]) == 3
  # 16 distant objects extending to 85 m do not hide a closer car inside the 50 m monitored zone.
  far_objs = [(250 + k * 40, 80 if k % 2 else -80) for k in range(16)]
  p = _scan_with_objs(21, far_objs)
  o.update(p)
  assert o.mask(p[-1][0]) == 3


@pytest.mark.parametrize("side,bit", [(1, 1), (-1, 2)])
def test_opening_ignores_distant_second_vehicle_and_carries_clean_exit(side, bit):
  o = Ev4RearObjects()
  # Receding target -28..-48 m while a second car stays outside -50 m (-60..-70 m).
  for i in range(21):
    p = _scan_with_objs(i, [(-280 - i * 10, side * 34), (-600 - i * 5, side * 25)])
    o.update(p)
    assert bool(o.mask(p[-1][0]) & bit) == (i == 20)
  # Cleanly exiting past -50 m carries clearance instead of imposing a 2.1 s blackout.
  p = _scan_with_objs(21, [(-520, side * 34)])
  o.update(p)
  assert bool(o.mask(p[-1][0]) & bit)


@pytest.mark.parametrize("side,bit", [(1, 1), (-1, 2)])
def test_far_safe_mask_for_hda_saturation(side, bit):
  # Slow closing at -32 m (+0.5 m/s, TTC ~60 s): clears after 5-scan window + 5 safe checks (9 scans).
  o = Ev4RearObjects()
  for i in range(9):
    p = _scan_with_objs(i, [(-325 + i // 2, side * 33)])
    o.update(p)
    assert bool(o.far_safe_mask(p[-1][0]) & bit) == (i == 8)
  # Approaching closer than 28 m (-26..-24 m) immediately revokes far clearance.
  p = _scan_with_objs(9, [(-260, side * 33)])
  o.update(p)
  assert not (o.far_safe_mask(p[-1][0]) & bit)

  # Fast approach at -50 m (+12 m/s, TTC ~4 s): stays blocked.
  o2 = Ev4RearObjects()
  for i in range(12):
    p = _scan_with_objs(i, [(-640 + i * 12, side * 33)])
    o2.update(p)
  assert not (o2.far_safe_mask(p[-1][0]) & bit)

  # Distant moderate approach at -55 m (+3 m/s, TTC > 15 s): clears safely.
  o3 = Ev4RearObjects()
  for i in range(9):
    p = _scan_with_objs(i, [(-570 + i * 3, side * 33)])
    o3.update(p)
  assert bool(o3.far_safe_mask(p[-1][0]) & bit)


def _scan_with_objs_vx(i, objs):
  t = (100 + i) * 100_000_000
  bsd = bytearray.fromhex("aaef3903800000880300000000000000000100000000000f")
  packets = []
  for k in (0, 1):
    bsd[2] = (250 + 2 * i + k) % 256
    c = bytes([0, 0, bsd[2], 2]) + bytes(12)
    packets.append((t - (1 - k) * 50_000_000, [frame(442, bytes(bsd), 2), frame(0x36A, c, 0)]))
  rem = list(objs)
  frames = []
  for addr in range(475, 479):
    z = ((250 + i) % 256) << 16
    for bit, vx_bit in ((31, 64), (92, 115), (145, 168), (199, 222)):
      if rem:
        x, y, vx = rem.pop(0)
        z |= (42 << (bit - 7)) | ((x & 4095) << bit) | ((y & 2047) << (bit + 12)) | ((vx & 2047) << vx_bit)
      else:
        z |= 2047 << bit
    frames.append(frame(addr, z.to_bytes(32, "little"), 0))
  packets.append((t, frames))
  return packets


@pytest.mark.parametrize("side,bit", [(1, 1), (-1, 2)])
@pytest.mark.parametrize("slot_idx", [0, 1, 2, 3])
def test_rel_vx_estimate_vetoes_fast_closing_immediately_across_all_slots(side, bit, slot_idx):
  # Establish far_safe clearance first with an empty road, then inject a fast-closing car
  # at -45 m in the chosen slot (testing slot 1's 10-bit gap at bit 64 and slots 2-4).
  o = Ev4RearObjects()
  for i in range(6):
    p = _scan_with_objs_vx(i, [])
    o.update(p)
  assert o.far_safe_mask(p[-1][0]) == 3

  filler = [(400, 80, 0)] * slot_idx
  # Fast-closing +8.0 m/s (vx_raw=80) at -45 m -> immediate frame-1 veto on affected side only.
  p = _scan_with_objs_vx(6, filler + [(-450, side * 34, 80)])
  o.update(p)
  assert not (o.far_safe_mask(p[-1][0]) & bit)
  assert bool(o.far_safe_mask(p[-1][0]) & (3 ^ bit))

  # Saturated sentinel vx_raw=1023 or -1024 must be ignored (not false-veto).
  o2 = Ev4RearObjects()
  for i in range(9):
    p2 = _scan_with_objs_vx(i, [(-450, side * 34, 1023 if i % 2 == 0 else -1024)])
    o2.update(p2)
  assert bool(o2.far_safe_mask(p2[-1][0]) & bit)


@pytest.mark.parametrize("side,bit", [(1, 1), (-1, 2)])
def test_rel_vx_estimate_blocks_spurious_opening_confirmation(side, bit):
  o = Ev4RearObjects()
  # Position drifts slightly back, but REL_VX_ESTIMATE reports +4.0 m/s closing -> never confirm opening.
  for i in range(22):
    p = _scan_with_objs_vx(i, [(-280 - 2 * i, side * 35, 40)])
    o.update(p)
    assert not (o.mask(p[-1][0]) & bit)
