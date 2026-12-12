"""Synthetic receive-only GV80 frames. No vehicle, radar simulator or CAN sender required."""
from collections import defaultdict
from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.hyundai import carstate, hyundaicanfd, interface
from opendbc.car.hyundai.radar_interface import CORNER_OBJECT_241_ADDRS
from opendbc.car.hyundai.values import CAR, HyundaiExtFlags


def _setup(monkeypatch, mode=1, car=CAR.GENESIS_GV80, *, bus=1, last_size=24):
  params = Mock()
  params.get_int.side_effect = lambda key: mode if key == "EnableCornerRadar" else 0
  params.get_bool.return_value = False
  params.get.return_value = repr({i: [] for i in range(-4, 8)})
  for module in (carstate, hyundaicanfd, interface):
    monkeypatch.setattr(module, "Params", lambda: params)
  fp = gen_empty_fingerprint()
  fp[bus] = dict.fromkeys(CORNER_OBJECT_241_ADDRS, 24)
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
  from opendbc.car.hyundai import radar_interface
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
