"""Receive-only checks for KINGBEAKSUU/v80's GV80 corner radar (adb444eef)."""
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

from opendbc import DBC_PATH
from opendbc.can.dbc import DBC
from opendbc.car import structs
from opendbc.car.hyundai import hyundaicanfd, radar_interface
from opendbc.car.hyundai.radar_interface import CORNER_OBJECT_241_DBC, get_corner_object_241_can_parser
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.dbc.generator.generator import create_dbc


def _cp(car=CAR.GENESIS_GV80):
  cp = structs.CarParams()
  cp.carFingerprint = car
  cp.flags = int(HyundaiFlags.CANFD)
  cp.safetyConfigs = [structs.CarParams.SafetyConfig()]
  return cp


def test_regenerate(tmp_path):
  root = Path(DBC_PATH)
  stem = 'hyundai_canfd_corner_radar_241'
  source = root / 'generator' / 'hyundai'
  script = shutil.copy(source / f'{stem}.py', tmp_path)
  subprocess.run([sys.executable, script], check=True)
  assert (tmp_path / f'{stem}.dbc').read_bytes() == (source / f'{stem}.dbc').read_bytes()
  create_dbc(str(tmp_path), f'{stem}.dbc', str(tmp_path))
  generated = f'{CORNER_OBJECT_241_DBC}.dbc'
  assert (tmp_path / generated).read_bytes() == (root / generated).read_bytes()


def test_gv80_slots_and_shared_addresses():
  parser = get_corner_object_241_can_parser(_cp(), True)
  expected = {*range(0x241, 0x250), *range(0x279, 0x288)}
  assert parser.bus == 1
  assert parser.addresses == set(parser.dbc.addr_to_msg) == expected
  for addr, msg in parser.dbc.addr_to_msg.items():
    assert msg.name == f'CORNER_RADAR_241_OBJECTS_{addr:x}'
    assert msg.size == 24
    assert set(msg.sigs) == {'OBJECT_ID', 'OBJECT_LENGTH', 'LONG_DIST', 'LAT_DIST', 'REL_SPEED'}
  assert DBC('hyundai_canfd_corner_radar_235_generated').addr_to_msg[0x241].size == 32
  assert DBC('kia_ev4_rx_bus0').addr_to_msg[0x241].size == 32
  assert DBC('hyundai_canfd_generated').addr_to_msg[0x287].size == 8


@pytest.mark.parametrize('payload,expected', [
  # Synthetic vectors independent of the DBC encoder. Include empty slots and signed extrema.
  ('0000000c00580000df0882e9030000000000000000000000', (12, 4.4, 22.3, 3.25, -4.5)),
  ('00000019005800004e6f7ddd030000000000000000000000', (25, 4.4, -17.8, -4.15, -7.0)),
  ('0000000000000000ff070000000000000000000000000000', (0, 0., -.1, 0., 0.)),
  ('0000007f00fe000000fcbfff010000000000000000000000', (127, 12.7, -102.4, 102.35, 102.3)),
  ('0000000100020000ff034000020000000000000000000000', (1, .1, 102.3, -102.4, -102.4)),
])
def test_decode_both_banks(payload, expected):
  parser = get_corner_object_241_can_parser(_cp(), True)
  frames = [(addr, bytes.fromhex(payload), 1) for addr in parser.addresses]
  assert parser.update([1_000_000_000, frames]) == parser.addresses
  for addr in parser.addresses:
    row = parser.vl[addr]
    assert (row['OBJECT_ID'], row['OBJECT_LENGTH'], row['LONG_DIST'], row['LAT_DIST'], row['REL_SPEED']) == pytest.approx(expected)


def test_foreign_bus_or_length_cannot_refresh_slot():
  parser = get_corner_object_241_can_parser(_cp(), True)
  assert parser.update([10, [(0x241, bytes(24), 1)]]) == {0x241}
  invalid = [(0x241, bytes(24), 0), (0x241, bytes(32), 1), (0x287, bytes(8), 1), (0x279, bytes(16), 1)]
  assert not parser.update([20, invalid])
  assert parser.ts_nanos[0x241]['LONG_DIST'] == 10
  assert set(parser.dat) == {0x241}


def test_parser_scope():
  assert get_corner_object_241_can_parser(_cp(), False) is None
  assert get_corner_object_241_can_parser(_cp(CAR.KIA_EV4), True) is None
  cp = _cp()
  cp.flags = 0
  assert get_corner_object_241_can_parser(cp, True) is None


def test_hda2_uses_configured_acan(monkeypatch):
  class CameraSccOff:
    def get_int(self, key):
      assert key == 'HyundaiCameraSCC'
      return 0

  monkeypatch.setattr(hyundaicanfd, 'Params', CameraSccOff)
  cp = _cp()
  cp.flags |= int(HyundaiFlags.CANFD_HDA2)
  parser = get_corner_object_241_can_parser(cp, True)
  assert parser.bus == 0
  assert not parser.update([10, [(0x241, bytes(24), 1)]])
  assert parser.update([20, [(0x241, bytes(24), 0)]]) == {0x241}


def test_no_fallback_to_another_dbc_when_missing(tmp_path, monkeypatch):
  monkeypatch.setattr(radar_interface, 'DBC_PATH', str(tmp_path))
  assert get_corner_object_241_can_parser(_cp(), True) is None
