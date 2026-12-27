"""Synthetic receive-only GV80 frames. No vehicle, radar simulator or CAN sender required."""
from collections import defaultdict
from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.hyundai import carstate, hyundaicanfd, interface, radar_interface
from opendbc.car.hyundai.radar_interface import CORNER_OBJECT_241_ADDRS
from opendbc.car.hyundai.values import CAR, HyundaiExtFlags


def _setup(monkeypatch, mode=1, car=CAR.GENESIS_GV80, *, bus=1, last_size=24, camera180=False):
  params = Mock()
  params.get_int.side_effect = lambda key: mode if key == "EnableCornerRadar" else 0
  params.get_bool.return_value = False
  params.get.return_value = repr({i: [] for i in range(-4, 8)})
  for module in (carstate, hyundaicanfd, interface, radar_interface):
    monkeypatch.setattr(module, "Params", lambda: params)
  fp = gen_empty_fingerprint()
  fp[bus] = dict.fromkeys(CORNER_OBJECT_241_ADDRS, 24)
  if camera180:
    fp[bus].update(dict.fromkeys(range(0x180, 0x185), 32))
  fp[0][0x1BA] = 24
  if last_size:
    fp[bus][0x287] = last_size
  else:
    del fp[bus][0x287]
  cp = interface.CarInterface.get_params(car, fp, [], False, False, False)
  cs = carstate.CarState(cp)
  cs.controls_ready_count = 122
  parsers = cs.get_can_parsers(cp)
  return cs, parsers


def _frame(x=-45, y=3.5, speed=15, obj=7, addr=0x241, bus=1):
  bits = (obj << 24 | 44 << 41 | (round(x * 10) & 2047) << 64 |
          (round(y * 20) & 4095) << 75 | (round(speed * 10) & 2047) << 87)
  return addr, bits.to_bytes(24, "little"), bus


def _read(pair, ms, *frames):
  cs, parsers = pair
  for parser in parsers.values():
    parser.update([(ms * 1_000_000, frames)])
  ret = cs.update(parsers)
  return ret.leftBlindspot, ret.rightBlindspot


@pytest.mark.parametrize("options", [dict(car=CAR.KIA_EV4), dict(car=CAR.GENESIS_GV70_1ST_GEN), dict(last_size=32),
                                     dict(last_size=0), dict(bus=0)])
def test_require_gv80_complete_24_byte_acan_fingerprint(monkeypatch, options):
  cs, parsers = _setup(monkeypatch, **options)
  assert not cs.CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_241
  assert Bus.radar not in parsers


@pytest.mark.parametrize("mode", [0, 1, 2, 3])
def test_optional_radar(monkeypatch, mode):
  cs, parsers = _setup(monkeypatch, mode)
  assert cs.CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_241
  assert not cs.CP.extFlags & (HyundaiExtFlags.CORNER_RADAR_OBJECTS_235 | HyundaiExtFlags.CANFD_ALT_BLINKER_STALKS)
  assert (Bus.radar in parsers) == (mode in (1, 2))
  if Bus.radar in parsers:
    radar = parsers[Bus.radar]
    for i in range(20):
      radar.update([(1_000_000_000 + i * 100_000_000, [])])
    assert radar.can_valid and not radar.bus_timeout


@pytest.mark.parametrize("addr,side,expected", [(0x241, 1, (True, False)), (0x287, -1, (False, True))])
def test_three_reports_then_bounded_hold(monkeypatch, addr, side, expected):
  pair = _setup(monkeypatch)
  for i in range(3):
    flags = _read(pair, 1000 + 50 * i, _frame(-45 + .75 * i, side * 3.5, addr=addr))
    assert flags == (expected if i == 2 else (False, False))
  assert _read(pair, 1699) == expected
  assert _read(pair, 1701) == (False, False)


def test_single_report_never_reconfirmed_by_polling(monkeypatch):
  pair = _setup(monkeypatch)
  for i in range(80):
    frames = [_frame()] if i == 0 else []
    assert _read(pair, 1000 + i * 10, *frames) == (False, False)


@pytest.mark.parametrize("middle", [_frame(obj=0), _frame(obj=8), _frame(y=-3.5), _frame(y=.5), _frame(speed=1),
                                    _frame(x=-55), _frame(bus=0), _frame(addr=0x242), (0x241, bytes(32), 1)])
def test_no_mixed_confirmation(monkeypatch, middle):
  pair = _setup(monkeypatch)
  for i, frame in enumerate([_frame(), middle, _frame()]):
    assert _read(pair, 1000 + i * 50, frame) == (False, False)


def test_duplicate_timestamps_and_missing_interval(monkeypatch):
  pair = _setup(monkeypatch)
  for ms in (1000, 1000, 1000, 1050, 1150, 1200):
    assert _read(pair, ms, _frame(), _frame()) == (False, False)


def test_near_objects_expire_per_slot(monkeypatch):
  pair = _setup(monkeypatch)
  assert _read(pair, 1000, _frame(x=6)) == (True, False)
  assert _read(pair, 1050, _frame(x=-6, y=-3, addr=0x279)) == (True, True)
  assert _read(pair, 1100, _frame(x=-5, y=-3, addr=0x279)) == (False, True)
  assert _read(pair, 1110, _frame(x=-5, y=-3, addr=0x279, obj=0)) == (False, False)


@pytest.mark.parametrize("field,expected", [("LF", (True, False)), ("RR", (False, True))])
def test_oem_seven_meter_guards_survive_raw_radar(monkeypatch, field, expected):
  pair = _setup(monkeypatch)
  pair[0].adrv_0x1ea = defaultdict(float, {f"{field}_DETECT_DISTANCE": 6.5})
  assert _read(pair, 1000, _frame(obj=0)) == expected
  assert _read(pair, 2000) == expected


def test_oem_bsd_is_additive_and_never_cleared(monkeypatch):
  pair = _setup(monkeypatch)
  cs, parsers = pair
  assert cs.CP.enableBsm
  cs.cp_bsm = parsers[Bus.pt]
  bsd = "BLINDSPOTS_REAR_CORNERS"
  _ = cs.cp_bsm.vl[bsd]  # register this optional OEM message
  frame = CANPacker("hyundai_canfd_generated").make_can_msg(bsd, cs.cp_bsm.bus, {"FL_INDICATOR": 1})
  assert _read(pair, 1000, frame, _frame(x=-4, y=-3)) == (True, True)
  assert _read(pair, 1100, frame) == (True, False)


def test_no_data_and_clock_reset(monkeypatch):
  pair = _setup(monkeypatch)
  cs, parsers = pair
  for ms in (1000, 1050, 1100):
    _read(pair, ms, _frame())
  for _ in range(70):
    for parser in parsers.values():
      parser.update([])
    ret = cs.update(parsers)
  assert not ret.leftBlindspot
  assert _read(pair, 1110) == (False, False)
  assert _read(pair, 200, _frame()) == (False, False)


def test_disabled_and_missing_dbc(monkeypatch, tmp_path):
  assert _read(_setup(monkeypatch, mode=0), 1000, _frame(x=-4)) == (False, False)
  monkeypatch.setattr(radar_interface, "DBC_PATH", str(tmp_path))
  pair = _setup(monkeypatch)
  assert Bus.radar not in pair[1]
  assert _read(pair, 1000, _frame(x=-4)) == (False, False)


@pytest.mark.parametrize("frame", [_frame(speed=1), _frame(speed=102.3), _frame(x=-55), _frame(y=6),
                                   _frame(x=25), _frame(obj=0), _frame(bus=0)])
def test_non_threats_stay_clear_even_with_repeated_receipts(monkeypatch, frame):
  pair = _setup(monkeypatch)
  for ms in range(1000, 1300, 50):
    assert _read(pair, ms, frame) == (False, False)


def test_two_slots_never_count_as_three_samples(monkeypatch):
  pair = _setup(monkeypatch)
  for ms in (1000, 1050):
    assert _read(pair, ms, _frame(), _frame(addr=0x242)) == (False, False)
  assert _read(pair, 1100, _frame(obj=0), _frame()) == (False, False)
  assert _read(pair, 1150, _frame()) == (False, False)
  assert _read(pair, 1200, _frame()) == (True, False)


@pytest.mark.parametrize("addr,new_addr,side", [(0x241, 0x242, 1), (0x27B, 0x279, -1)])
def test_continuous_slot_move_in_one_bank(monkeypatch, addr, new_addr, side):
  pair = _setup(monkeypatch)
  for ms, x in ((1000, -45), (1050, -44.2)):
    assert _read(pair, ms, _frame(x, side * 3.5, addr=addr)) == (False, False)
  frames = (_frame(obj=0, addr=addr), _frame(-43.5, side * 3.5, addr=new_addr))
  assert _read(pair, 1100, *frames) == (side > 0, side < 0)
  assert _read(pair, 1700) == (False, False)


@pytest.mark.parametrize("last", [
  (_frame(obj=0), _frame(addr=0x279)),  # same ID on the opposite bank
  (_frame(obj=0), _frame(addr=0x242), _frame(addr=0x243)),  # two possible destinations
  (_frame(obj=0), _frame(addr=0x242, x=-15)),
  (_frame(obj=0), _frame(addr=0x242, speed=24)),
  (_frame(obj=0), _frame(addr=0x242, y=1.6)),
  (_frame(obj=0), _frame(addr=0x242, obj=8)),
  (_frame(x=-15),),  # reused ID in the same slot
  (_frame(speed=24),),
])
def test_ambiguous_or_discontinuous_object_starts_over(monkeypatch, last):
  pair = _setup(monkeypatch)
  for ms in (1000, 1050):
    _read(pair, ms, _frame())
  assert _read(pair, 1100, *last) == (False, False)


def test_two_banks_one_object_never_share_confirmations(monkeypatch):
  pair = _setup(monkeypatch)
  for ms, addr, obj in ((1000, 0x241, 7), (1029, 0x279, 11), (1050, 0x241, 7), (1079, 0x279, 11)):
    assert _read(pair, ms, _frame(addr=addr, obj=obj)) == (False, False)
  radar = pair[0].gv80_radar
  assert len(list(radar._objects())) == 1
  assert _read(pair, 1100, _frame()) == (True, False)
  # A second view of the same vehicle cannot renew a confirmed approach.
  assert _read(pair, 1129, _frame(addr=0x279, obj=12)) == (True, False)
  assert _read(pair, 1700) == (False, False)


def test_duplicate_preserves_each_measurements_own_expiry(monkeypatch):
  pair = _setup(monkeypatch)
  assert _read(pair, 1000, _frame(-6.9, addr=0x279)) == (True, False)
  assert _read(pair, 1025, _frame(-7.1)) == (True, False)
  assert len(list(pair[0].gv80_radar._objects())) == 1
  assert _read(pair, 1081) == (False, False)


@pytest.mark.parametrize("other", [_frame(y=-3.5, addr=0x279), _frame(x=-30, addr=0x279),
                                   _frame(speed=20, addr=0x279), _frame(y=1.8, addr=0x279),
                                   _frame(addr=0x242, obj=9)])
def test_distinct_objects_not_collapsed(monkeypatch, other):
  pair = _setup(monkeypatch)
  _read(pair, 1000, _frame(), other)
  assert len(list(pair[0].gv80_radar._objects())) == 2


def test_fast_approach_uses_elapsed_time(monkeypatch):
  pair = _setup(monkeypatch)
  for ms, x in ((1000, -65), (1050, -62.5)):
    assert _read(pair, ms, _frame(x=x, speed=50)) == (False, False)
  assert _read(pair, 1100, _frame(x=-60, speed=50)) == (True, False)


def test_cross_bank_matching_is_one_to_one(monkeypatch):
  pair = _setup(monkeypatch)
  assert _read(pair, 1000, _frame(x=1), _frame(x=1, addr=0x279), _frame(x=1, addr=0x27A)) == (True, False)
  assert len(list(pair[0].gv80_radar._objects())) == 2


def test_reassignment_with_multiple_reports_does_not_pass_history(monkeypatch):
  pair = _setup(monkeypatch)
  for ms in (1000, 1050):
    _read(pair, ms, _frame())
  assert _read(pair, 1100, _frame(obj=9), _frame(obj=0), _frame(addr=0x242)) == (False, False)


def test_handoff_rejects_ambiguous_old_id(monkeypatch):
  pair = _setup(monkeypatch)
  for ms in (1000, 1050):
    _read(pair, ms, _frame(), _frame(addr=0x242, x=-20))
  assert _read(pair, 1100, _frame(obj=0), _frame(obj=0, addr=0x242), _frame(addr=0x243)) == (False, False)


def test_split_batch_does_not_prove_a_move(monkeypatch):
  pair = _setup(monkeypatch)
  for ms in (1000, 1050):
    _read(pair, ms, _frame())
  cs, parsers = pair
  for parser in parsers.values():
    parser.update([(1_100_000_000, [_frame(obj=0)]), (1_110_000_000, [_frame(addr=0x242)])])
  ret = cs.update(parsers)
  assert not ret.leftBlindspot and not ret.rightBlindspot


def test_duplicate_timestamp_cannot_restore_a_cleared_object(monkeypatch):
  pair = _setup(monkeypatch)
  assert _read(pair, 1000, _frame(x=-4)) == (True, False)
  assert _read(pair, 1050, _frame(obj=0)) == (False, False)
  assert _read(pair, 1050, _frame(x=-4)) == (False, False)


@pytest.mark.parametrize("mode", [0, 1, 2])
@pytest.mark.parametrize("last_size", [24, 0, 32])
def test_gv80_camera_180_frames_do_not_enable_corner180(monkeypatch, mode, last_size):
  pair = _setup(monkeypatch, mode, last_size=last_size, camera180=True)
  cs, parsers = pair
  assert not cs.CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_180
  assert radar_interface.RadarInterface(cs.CP).rcp_corner_objects_180 is None
  assert bool(cs.CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_241) == (last_size == 24)
  assert (Bus.radar in parsers) == (last_size == 24 and mode > 0)

  # Both the front and rear OEM indications at 6.5 m must survive even with no raw target.
  cs.adrv_0x1ea = defaultdict(float, {"LF_DETECT_DISTANCE": 6.5, "RR_DETECT_DISTANCE": 6.5})
  assert _read(pair, 1000, _frame(obj=0)) == (True, True)
  cs.adrv_0x1ea.update(LF_DETECT_DISTANCE=7.0, RR_DETECT_DISTANCE=7.0)
  assert _read(pair, 1050, _frame(obj=0)) == (False, False)
  assert _read(pair, 1100, _frame(x=-4)) == (Bus.radar in parsers, False)


@pytest.mark.parametrize("car", [CAR.HYUNDAI_IONIQ_5, CAR.KIA_EV4])
def test_other_platforms_keep_corner180(monkeypatch, car):
  cs, _ = _setup(monkeypatch, car=car, camera180=True)
  assert cs.CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_180
  assert not cs.CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_241
  assert radar_interface.RadarInterface(cs.CP).rcp_corner_objects_180 is not None


@pytest.mark.parametrize("bus", [Bus.pt, Bus.cam])
def test_ev6_rear_bsd_discovery_and_recovery(monkeypatch, bus):
  pair = _setup(monkeypatch, car=CAR.KIA_EV6)
  cs, parsers = pair
  parser = parsers[bus]
  parser.controls_ready = True
  packer = CANPacker("hyundai_canfd_generated")

  def sample(ms, **values):
    frame = packer.make_can_msg("BLINDSPOTS_REAR_CORNERS", parser.bus, values)
    return _read(pair, ms, frame)

  assert sample(1000) == (True, True)
  assert cs.cp_bsm is parser
  assert sample(1050) == (False, False)
  assert sample(1100, FL_INDICATOR=1) == (True, False)
  assert sample(1150, FR_INDICATOR=1) == (False, True)
  assert _read(pair, 1350) == (True, True)
  assert sample(1400) == (False, False)


def test_stock_camera_bsd_keeps_the_last_value_through_a_gap(monkeypatch):
  # carrot-ssikssik and the Rust card use the last 0x161 value. Only 0x1BA has its own age limit.
  pair = _setup(monkeypatch, car=CAR.KIA_EV6)
  cs, parsers = pair
  packer = CANPacker("hyundai_canfd_generated")
  rear, camera = parsers[Bus.pt], parsers[Bus.cam]
  rear.controls_ready = camera.controls_ready = True

  def sample(ms, stock=None):
    frames = [packer.make_can_msg("BLINDSPOTS_REAR_CORNERS", rear.bus, {})]
    if stock is not None:
      frames.append(packer.make_can_msg("ADRV_0x161", camera.bus, stock))
    for parser in parsers.values():
      parser.update([(ms * 1_000_000, frames)])
    ret = cs.update(parsers)
    return ret.leftBlindspot, ret.rightBlindspot, ret.tbtRightRearBlocked

  for ms in (1000, 1050, 1100):
    result = sample(ms, {})
  assert cs.adrv_0x161 is not None and result == (False, False, False)
  for ms in range(1150, 1450, 50):
    assert sample(ms) == (False, False, False), ms
  assert sample(1450, {"BCA_RIGHT": 1}) == (False, True, True)
  for ms in range(1500, 1800, 50):
    assert sample(ms) == (False, True, True), ms
  assert sample(1800, {"BCA_LEFT": 1}) == (True, False, False)
  assert sample(1850, {}) == (False, False, False)


@pytest.mark.parametrize("side,bit,addr", [(1, 1, 0x241), (-1, 2, 0x279)])
def test_signed_rear_gap_uses_live_complete_banks(monkeypatch, side, bit, addr):
  cs, parsers = _setup(monkeypatch)
  parser = parsers[Bus.radar]
  from opendbc.car import structs
  ret = structs.CarState()
  for i in range(42):
    frames = [_frame(addr=a, obj=0) if a != addr else
              _frame(addr=a, x=-28-i*.1, speed=-2 if i <= 40 else 4, y=side*3.5) for a in CORNER_OBJECT_241_ADDRS]
    now = (100 + i) * 50_000_000
    parser.update([(now, frames)])
    cs.gv80_radar.update(parser, ret, now)
    assert ret.rearGapBlocked == (0 if i == 40 else bit)
    assert cs.gv80_radar.clear_mask(ret, now) & bit == (bit if i == 40 else 0)
  parser.update([(now + 100_000_000, [])])
  cs.gv80_radar.update(parser, ret, now + 100_000_000)
  assert ret.rearGapBlocked == bit


def test_gv80_rear_display_and_hda_off_object_clear(monkeypatch):
  cs, parsers = _setup(monkeypatch)
  packer = CANPacker("hyundai_canfd_generated")
  pt, radar, cam = parsers[Bus.pt], parsers[Bus.radar], parsers[Bus.cam]
  pt.controls_ready = radar.controls_ready = cam.controls_ready = True
  for msg in ("LFAHDA_CLUSTER", "ADRV_0x1ea"):
    _ = cam.vl[msg]
  _ = pt.vl["BLINDSPOTS_REAR_CORNERS"]

  def step(ms, hda_sta=0, occupied_addr=None, bsm_vals=None):
    frames = [
      packer.make_can_msg("LFAHDA_CLUSTER", cam.bus, {"HDA_CntrlModSta": hda_sta}),
      packer.make_can_msg("ADRV_0x1ea", cam.bus, {}),
      packer.make_can_msg("BLINDSPOTS_REAR_CORNERS", pt.bus, bsm_vals or {}),
      *[_frame(addr=a, x=-15, speed=0, y=3.5) if a == occupied_addr else _frame(addr=a, obj=0)
        for a in CORNER_OBJECT_241_ADDRS],
    ]
    for parser in parsers.values():
      parser.update([(ms * 1_000_000, frames)])
    return cs.update(parsers)

  # Initial discovery frame, then HDA active -> ev4RearDisplayActive True without rearGapCheckRequired.
  step(1000, hda_sta=2)
  out = step(1050, hda_sta=2)
  assert out.ev4RearDisplayActive and not out.rearGapCheckRequired

  # Extended 0x1BA stage-2 warning bits are honored on GV80.
  out_warn = step(1100, hda_sta=2, bsm_vals={"WARNING_LEFT_STAGE2": 1, "INDICATOR_RIGHT_THREE": 1})
  assert out_warn.leftBlindspot and out_warn.rightBlindspot and out_warn.tbtRightRearBlocked

  # HDA off -> requires 21 consecutive clear scans after the mode change.
  for i in range(21):
    out = step(1150 + i * 50, hda_sta=0)
    assert out.rearGapCheckRequired and not out.ev4RearDisplayActive
    assert out.ev4RearObjectClear == (0 if i < 20 else 3)

  # An occupied left slot immediately clears bit 1 while preserving confirmed right clearance (bit 2).
  out = step(2200, hda_sta=0, occupied_addr=0x241)
  assert out.ev4RearObjectClear == 2


def test_gv80_clear_counts_complete_scans_only(monkeypatch):
  from opendbc.car import structs
  cs, parsers = _setup(monkeypatch)
  parser = parsers[Bus.radar]
  radar = cs.gv80_radar
  ret = structs.CarState()
  for i in range(42):
    now = (100 + i) * 25_000_000
    frames = [_frame(addr=a, obj=0) for a in CORNER_OBJECT_241_ADDRS if (a >= 0x279) == bool(i % 2)]
    parser.update([(now, frames)])
    radar.update(parser, ret, now)
    assert radar.clear_mask(ret, now) == (3 if i == 41 else 0), i
  ret.leftBlindspot = True
  assert radar.clear_mask(ret, now) == 2
  ret.leftBlindspot = False
  assert radar.clear_mask(ret, now) == 2
  assert radar.clear_mask(ret, now + 100_000_000) == 0
  now += 25_000_000
  parser.update([(now, [_frame(addr=0x279, x=-15, speed=0, y=-3.5)])])
  radar.update(parser, ret, now)
  assert radar.clear_mask(ret, now) == 0
