"""Passive EV4 captures. Build independent payloads without packing from the DBC under test."""
import re
import struct
from decimal import Decimal
from pathlib import Path

import pytest

from opendbc import DBC_PATH
from opendbc.can import CANDefine, CANParser
from opendbc.can.dbc import DBC
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum


def decode(bus, address, data):
  parser = CANParser(f'kia_ev4_rx_bus{bus}', [(address, 0)], bus)
  assert parser.dbc.addr_to_msg[address].size == len(data)
  assert parser.update([(1_000_000_000, [(address, bytes(data), bus)])]) == {address}
  return parser.vl[address]


@pytest.mark.parametrize('bus', [0, 2])
def test_drive_selector_and_virtual_stage_are_independent(bus):
  data = bytearray(32)
  data[4], data[5], data[24] = 5, 254, 12
  struct.pack_into('<HH', data, 12, 0x4000 | (-217 & 0x3FFF), 389)
  struct.pack_into('<hBB', data, 28, 4218, 242, 2)
  result = decode(bus, 0x035, data)
  assert result['SHIFT_POSITION'] == 5
  assert CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x035]['SHIFT_POSITION'][5] == 'D'
  assert result['VIRTUAL_GEAR'] == 2
  assert result['POWERTRAIN_RPM'] == 4218
  assert result['ACCELERATOR_PEDAL_ALT_RAW'] == 242
  assert result['MOTOR_120_TORQUE_ESTIMATE'] == pytest.approx(-21.7)
  assert result['MOTOR_10A_TORQUE_ESTIMATE'] == pytest.approx(38.9)
  assert decode(bus, 0x035, bytes(28) + struct.pack('<hBB', -143, 0, 0))['POWERTRAIN_RPM'] == -143


@pytest.mark.parametrize('address,size,byte', [(0x100, 24, 8), (0x110, 32, 20)])
@pytest.mark.parametrize('speed', [-125, 0, 2934])
def test_radar_bus_ego_speed(address, size, byte, speed):
  data = bytearray(size)
  struct.pack_into('<i', data, byte, speed)
  result = decode(1, address, data)
  assert result['EGO_SPEED_SIGNED'] == pytest.approx(speed * 0.01)
  assert result['GEAR'] == 0


@pytest.mark.parametrize('value,expected', [(0x00, 0), (0x20, 32), (0x7C, -4), (0x7F, -1)])
def test_coarse_speed_seven_bits(value, expected):
  for high_bit in (0, 128):
    data = bytearray(16)
    data[3] = value | high_bit
    assert decode(1, 0x500, data)['EGO_SPEED_COARSE'] == expected


def test_curvature_codes_and_forward_speed():
  a, b, c = bytearray(24), bytearray(32), bytearray(32)
  struct.pack_into('<H', a, 12, 0x3FF9)
  struct.pack_into('<H', b, 24, 0x3FB0)
  struct.pack_into('<HI', c, 6, 0xFC00 | 408, 0x3FF9 | (122 << 14))
  assert decode(1, 0x100, a)['TURN_RADIUS_RELATED_RAW'] == -7
  assert decode(1, 0x110, b)['TURN_RADIUS_ESTIMATE'] == -80
  values = decode(1, 0x395, c)
  assert values['FORWARD_SPEED'] == 25.5
  assert values['TURN_RADIUS_RELATED_RAW'] == -7
  assert values['YAW_RATE_LIMITED'] == pytest.approx(1.22)


@pytest.mark.parametrize('bus', [0, 2])
def test_inertial_measurements(bus):
  data = bytearray(32)
  struct.pack_into('<HH', data, 24, 32768 - 250, 32768 + 100)
  obj = decode(bus, 0x04A, data)
  assert obj['ROLL_RATE_ESTIMATE'] == pytest.approx(-1.25)
  assert obj['VERTICAL_ACCEL_ESTIMATE'] == pytest.approx(0.0127465)
  struct.pack_into('<H', data, 26, 32768)
  assert decode(bus, 0x04A, data)['VERTICAL_ACCEL_ESTIMATE'] == pytest.approx(0)
  data = bytearray(24)
  data[11:16] = bytes.fromhex('56c4ab8967')
  struct.pack_into('<HHHH', data, 16, 0xF123, 0xE789, 0xFFFF, 0xD456)
  obj = decode(bus, 0x0A5, data)
  assert [obj[n + '_ACCEL_RAW'] for n in ('LONG', 'LAT', 'VERTICAL')] == [0x456, 0xABC, 0x789]
  assert [obj[n + '_RATE_RAW'] for n in ('ROLL', 'PITCH', 'YAW')] == [0x123, 0x789, 0x456]


@pytest.mark.parametrize('bus', [0, 2])
def test_battery_temperature_precision_across_frames(bus):
  data = bytearray(32)
  struct.pack_into('<bbbb', data, 7, -2, -6, -3, -5)
  pair = decode(bus, 0x150, data)
  assert [pair[f'BATTERY_TEMP_{k}_{i}'] for i in (1, 2) for k in ('MAX', 'MIN')] == [-2, -6, -3, -5]
  struct.pack_into('<hh', data, 6, -61, -25)
  limits = decode(bus, 0x360, data)
  assert limits['BATTERY_TEMP_MIN'] == pytest.approx(-6.1)
  assert limits['BATTERY_TEMP_MAX'] == pytest.approx(-2.5)
  assert 'LEFT_LANE_OFFSET' not in limits
  data[6:12] = bytes.fromhex('b1bb0100fafe')
  data[14] = 137
  coarse = decode(bus, 0x2FA, data)
  assert (coarse['CELL_VOLTAGE_MIN_COARSE'], coarse['CELL_VOLTAGE_MAX_COARSE']) == (3540, 3740)
  assert (coarse['BATTERY_TEMP_MIN'], coarse['BATTERY_TEMP_MAX']) == (-6, -2)
  assert coarse['LOW_VOLTAGE_SUPPLY'] == pytest.approx(13.7)
  for phase, code in [(0, 0), (4, 1), (8, 2)]:
    data[12] = phase
    assert decode(bus, 0x235, data)['CHARGE_PHASE_RAW'] == code


def mux_ranges(bus, address):
  # CANParser exposes raw aliases even on inactive pages. Check the extended DBC selectors separately.
  text = (Path(DBC_PATH) / f'kia_ev4_rx_bus{bus}.dbc').read_text()
  body = text.split(f'BO_ {address} ', 1)[1].split('\n\n', 1)[0]
  markers = dict(re.findall(r'^ SG_ (\w+) (M|m\d+M?) :', body, re.M))
  expected = {'CELL_PAGE_KEY': 'M'} if address == 0x215 else {'SOC_PAGE': 'M', 'CELL_COPY_TYPE': 'M', 'CELL_COPY_PAGE': 'm1M'}
  assert {k: v for k, v in markers.items() if v.endswith('M')} == expected
  selectors = {}
  for name, selector, ranges in re.findall(rf'^SG_MUL_VAL_ {address} (\w+) (\w+) ([\d, -]+);$', text, re.M):
    assert name not in selectors
    selectors[name] = selector, {v for lo, hi in re.findall(r'(\d+)-(\d+)', ranges) for v in range(int(lo), int(hi) + 1)}
  assert set(selectors) == {k for k, v in markers.items() if v.startswith('m')}
  for signal, (key, values) in selectors.items():
    assert key in expected
    assert int(markers[signal][1:].rstrip('M')) in values
  return selectors


@pytest.mark.parametrize('bus', [0, 2])
def test_voltage_and_temperature_pages(bus):
  data = bytearray(32)
  data[2] = 255
  selectors = mux_ranges(bus, 0x215)
  temperatures = [-610, -250, -10, 0, 20, 100, 120, 350, 780, 1140, 1310, 2530, 2930]
  for key in (257, 6913, 13569, 20225, 258):
    values = temperatures if key == 258 else list(range(3700, 3713))
    struct.pack_into('<H13h', data, 3, key, *values)
    result = decode(bus, 0x215, data)
    assert result['CELL_PAGE_KEY'] == key
    assert result['RX_SEQUENCE'] == 127
    for i, expected in enumerate(values, 1):
      v, t = f'CELL_VOLTAGE_SLOT_{i:02d}_RAW', f'CELL_TEMP_SLOT_{i:02d}_RAW'
      assert selectors[v] == ('CELL_PAGE_KEY', {257, 6913, 13569, 20225})
      assert selectors[t] == ('CELL_PAGE_KEY', {258})
      if key == 258:
        assert result[t] == pytest.approx(expected * 0.01)
      else:
        assert result[v] == expected


@pytest.mark.parametrize('bus', [0, 2])
def test_current_and_soc_use_independent_selectors(bus):
  selectors = mux_ranges(bus, 0x21A)
  known = {1, 2, 3, 4, 254}
  assert selectors['PACK_CURRENT_COPY_RAW'] == selectors['DISPLAY_SOC_COPY_RAW'] == ('SOC_PAGE', known)
  assert selectors['OTHER_PAGE_BYTE_7'] == ('SOC_PAGE', set(range(256)) - known)
  assert selectors['CELL_COPY_PAGE'] == ('CELL_COPY_TYPE', {1})
  assert selectors['OTHER_TYPE_PAGE_RAW'] == selectors['OTHER_TYPE_PAYLOAD_RAW'] == ('CELL_COPY_TYPE', set(range(256)) - {1})
  assert selectors['OTHER_PAGE_BYTES_25_30'] == ('CELL_COPY_PAGE', set(range(256)) - {1})
  for page in known:
    data = bytearray(32)
    struct.pack_into('<BhB', data, 4, page, -802, 181)
    struct.pack_into('<HBBBHHH', data, 20, 0xABCD, 217, 1, 1, 3600, 3620, 3650)
    result = decode(bus, 0x21A, data)
    assert result['SOC_PAGE'] == page
    assert result['PACK_CURRENT_COPY_RAW'] == pytest.approx(-80.2)
    assert result['DISPLAY_SOC_COPY_RAW'] == 90.5
    assert result['CELL_COPY_CRC16'] == 0xABCD
    assert result['CELL_COPY_SEQUENCE'] == 108
    assert result['CELL_COPY_TYPE'] == result['CELL_COPY_PAGE'] == 1
    for i, voltage in enumerate((3600, 3620, 3650), 1):
      signal = f'CELL_VOLTAGE_COPY_{i:02d}_RAW'
      assert selectors[signal] == ('CELL_COPY_PAGE', {1})
      assert result[signal] == voltage


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('kind,page', [(1, 1), (2, 1), (1, 27), (0, 0), (255, 255)])
@pytest.mark.parametrize('soc', [0, 3, 5, 254, 255])
def test_copy_visibility_requires_voltage_type_and_page(bus, kind, page, soc):
  # Follow both declared selectors. The in-tree raw reader itself does not hide multiplexed aliases.
  data = bytearray(32)
  data[4], data[23], data[24] = soc, kind, page
  struct.pack_into('<h', data, 25, -610)
  sample = decode(bus, 0x21A, data)
  selectors = mux_ranges(bus, 0x21A)

  def active(signal):
    if signal not in selectors:
      return True
    key, valid = selectors[signal]
    return active(key) and sample[key] in valid

  known = soc in (1, 2, 3, 4, 254)
  assert active('PACK_CURRENT_COPY_RAW') == active('DISPLAY_SOC_COPY_RAW') == known
  assert active('OTHER_PAGE_BYTE_7') != known
  assert active('CELL_VOLTAGE_COPY_01_RAW') == (kind == 1 and page == 1)
  assert active('OTHER_PAGE_BYTES_25_30') == (kind == 1 and page != 1)
  assert active('OTHER_TYPE_PAYLOAD_RAW') == active('OTHER_TYPE_PAGE_RAW') == (kind != 1)
  assert sample['OTHER_TYPE_PAYLOAD_RAW'] == int.from_bytes(data[25:31], 'little')


@pytest.mark.parametrize('bus', [0, 2])
def test_untyped_payload_preserves_low_bits(bus):
  data = bytearray(32)
  data[23:31] = b'\xff' * 8
  sample = decode(bus, 0x21A, data)
  assert sample['CELL_COPY_TYPE'] == 255
  combined = int(sample['OTHER_TYPE_PAYLOAD_RAW']) << 8 | int(sample['OTHER_TYPE_PAGE_RAW'])
  assert combined == (1 << 56) - 1


@pytest.mark.parametrize('bus', [0, 2])
def test_power_and_range_indicators(bus):
  bits = (1 << 46) | (77 << 48) | (387 << 64) | (0xBD << 98) | (8 << 106)
  result = decode(bus, 0x2B5, bits.to_bytes(32, 'little'))
  assert result['ACCEL_INDICATOR_SOURCE'] == 1
  assert result['ACCEL_INDICATOR_RAW'] == 77
  assert result['DTE_RANGE_KM'] == 387
  assert result['POWER_INDICATOR_RAW'] == -67
  assert result['POWER_INDICATOR_MODE'] == 8


@pytest.mark.parametrize('address', [0x360, 0x361])
def test_camera_line_geometry(address):
  data = bytearray(32)
  struct.pack_into('<HH', data, 3, 2830, 3160)
  struct.pack_into('<IIIIII', data, 8, 2048, 4094, 127943, 255885, 1072386, 2144772)
  result = decode(1, address, data)
  assert 'BATTERY_TEMP_MIN' not in result
  kind = 'LANE' if address == 0x360 else 'BOUNDARY'
  assert result[f'LEFT_{kind}_OFFSET'] == pytest.approx(-1.7)
  assert result[f'RIGHT_{kind}_OFFSET'] == pytest.approx(1.6)
  assert result[f'LEFT_{kind}_HEADING'] == pytest.approx(0.000896)
  assert result[f'LEFT_{kind}_CURVATURE'] == pytest.approx(127943 * 0.000000977 - 0.125)
  assert result[f'RIGHT_{kind}_CURVATURE_DERIV'] == pytest.approx(2144772 * 0.00000000373 - 0.004)


@pytest.mark.parametrize('address,side,encoded', [(0x363, 1, 2430), (0x364, 2, 4293)])
def test_camera_boundary_order(address, side, encoded):
  data = bytearray(32)
  data[7] = 0x40 | side
  struct.pack_into('<IIII', data, 16, 1073742, 128000, 2048, encoded)
  result = decode(1, address, data)
  assert result['EDGE_SIDE'] == side
  assert result['EDGE_HEADING_RAW'] == 2048
  assert result['EDGE_CURVATURE_RAW'] == 128000
  assert result['EDGE_CURVATURE_DERIVATIVE_RAW'] == 1073742
  assert result['EDGE_OFFSET'] == pytest.approx(encoded * 0.01 - 30)
  # An empty boundary may retain its side.
  struct.pack_into('<IIII', data, 16, 2144772, 255885, 4094, 3000)
  empty = decode(1, address, data)
  assert (empty['EDGE_SIDE'], empty['EDGE_HEADING_RAW'], empty['EDGE_OFFSET']) == (side, 4094, 0)


@pytest.mark.parametrize('address', range(0x3A5, 0x3C5))
def test_front_radar_supplement(address):
  data = bytearray(24)
  data[3], data[6], data[16] = 0x13, 0xFA, 0x01
  struct.pack_into('<I', data, 19, 0xFFF80000 | ((-179 & 511) << 10) | 601)
  values = decode(1, address, data)
  assert values == {'VALID3_COUNT_RAW': 10, 'VALID_NONZERO': 1, 'OBJECT_FORWARD_SPEED_ESTIMATE': pytest.approx(60.1),
                    'OBJECT_DIRECTION_RELATED_RAW': -179}
  assert decode(1, address, (180 << 162).to_bytes(24, 'little'))['OBJECT_DIRECTION_RELATED_RAW'] == 180
  data[16] = 0x80
  assert decode(1, address, data)['VALID_NONZERO'] == 0
  assert decode(1, address, bytes(24)) == dict.fromkeys(values, 0)


@pytest.mark.parametrize('bus', [0, 2])
def test_cluster_and_brake_states(bus):
  packed = (2 << 32) | (183 << 48) | (137 << 79) | (195 << 87)
  cluster = decode(bus, 0x1AA, packed.to_bytes(16, 'little'))
  assert cluster['CLU_SPEED_FRACTION_RAW'] == 2
  assert cluster['CLU_SPEED_HALF_UNIT'] == 91.5
  missing = bytearray(16)
  missing[6:10] = bytes.fromhex('ff03ff81')
  assert decode(bus, 0x1AA, missing)['CLU_SPEED_HALF_UNIT'] == 255.5  # raw 511, unavailable with integer speed 255
  assert (cluster['ILLUMINATION_LEVEL_1_RAW'], cluster['ILLUMINATION_LEVEL_2_RAW']) == (137, 195)
  assert decode(bus, 0x41C, (1000 << 118).to_bytes(16, 'little'))['ILLUMINATION_LEVEL_RAW'] == 1000
  assert decode(bus, 0x1FA, (1 << 124).to_bytes(32, 'little'))['CLUSTER_OVERSPEED_ACTIVE'] == 1
  flags = {86: 'HAZARD_ACTIVE_RAW', 96: 'BRAKE_PEDAL_ACTIVE', 98: 'BRAKE_LAMP_STATE_1', 99: 'BRAKE_LAMP_STATE_2'}
  for bit, field in flags.items():
    lamps = decode(bus, 0x3E1, (1 << bit).to_bytes(24, 'little'))
    assert [key for key in flags.values() if lamps[key]] == [field]
  for active in (0, 1):
    packed = (active << 74) | ((1 - active) << 76) | (53 << 112)
    flags = decode(bus, 0x401, packed.to_bytes(32, 'little'))
    assert flags['BRAKE_PEDAL_ACTIVE'] == active
    assert flags['GEAR_IN_PARK'] == 1 - active
    assert flags['DELAYED_SPEED_RAW'] == 53


@pytest.mark.parametrize('bus', [0, 2])
def test_position_time_and_map_codes(bus):
  data = bytearray(32)
  struct.pack_into('<H5B', data, 8, 2024, 2, 29, 23, 59, 58)
  r = decode(bus, 0x417, data)
  assert [r['UTC_' + k] for k in ('YEAR', 'MONTH', 'DAY', 'HOUR', 'MINUTE', 'SECOND')] == [2024, 2, 29, 23, 59, 58]
  struct.pack_into('<II', data, 16, 1 << 29, 3 << 29)
  struct.pack_into('<HHH', data, 24, 711, 0xC000, 1543)
  r = decode(bus, 0x241, data)
  assert (r['LATITUDE'], r['LONGITUDE']) == pytest.approx((45, 135))
  assert (r['ALTITUDE_RAW'], r['HEADING'], r['SPEED']) == pytest.approx((711, 270, 15.43))
  struct.pack_into('<IIIH', data, 8, 45000000, 135000000, 71112, 357)
  r = decode(bus, 0x418, data)
  assert (r['LATITUDE'], r['LONGITUDE']) == pytest.approx((45, 135))
  assert (r['ALTITUDE_RAW'], r['HEADING']) == (71112, 357)
  assert decode(bus, 0x206, ((711 << 81) | (1 << 80)).to_bytes(32, 'little'))['ALTITUDE_RAW'] == 711
  packed = (8 << 94) | (12 << 100) | (3 << 107) | (7 << 110) | (2 << 114) | (19 << 118)
  r = decode(bus, 0x363, packed.to_bytes(16, 'little'))
  assert (r['MAP_ALTITUDE_HUNDREDS_RAW'], r['MAP_ALTITUDE_REMAINDER_RAW']) == (8, 12)
  assert (r['MAP_FUNCTIONAL_ROAD_CLASS'], r['MAP_FOW'], r['MAP_SPEED_LIMIT_CODE']) == (3, 7, 19)


def test_wrapped_records_are_independent():
  data = bytearray(24)
  data[8:16] = b'\xff' * 8
  struct.pack_into('<IHH', data, 16, 0x12345678, 0x8000 | 607, 9 | (16 << 6))
  r = decode(0, 0x093, data)
  assert (r['PROLONG_VALUE_2'], r['PROLONG_OFFSET_2'], r['PROLONG_UPDATE_2']) == (0x12345678, 607, 1)
  assert (r['PROLONG_PATH_INDEX_2'], r['PROLONG_PROFILE_TYPE_2']) == (9, 16)
  data = bytearray(32)
  for slot in (2, 3):
    record = (250 + slot) | (8 << 13) | (39 << 23) | ((900 + slot) << 33) | (253 << 43) | (4 << 53)
    struct.pack_into('<Q', data, slot * 8, record)
  for bus in (0, 2):
    r = decode(bus, 0x094, data)
    for slot in (2, 3):
      assert [r[f'PROSHORT_{k}_{slot}'] for k in ('OFFSET', 'PATH_INDEX', 'DISTANCE', 'VALUE_0', 'VALUE_1', 'PROFILE_TYPE')] == [
        250 + slot, 8, 39, 900 + slot, 253, 4,
      ]
  r = decode(0, 0x099, ((11 << 91) | (3 << 96) | (23 << 155) | (7 << 160)).to_bytes(24, 'little'))
  assert (r['SEGMENT_SPC'], r['SEGMENT_FOW'], r['SEGMENT_SPC_2'], r['SEGMENT_FOW_2']) == (11, 3, 23, 7)
  r = decode(0, 0x09A, ((0xC0 << 168) | (4 << 176)).to_bytes(24, 'little'))
  assert (r['STUB_TURN_ANGLE_2'], r['STUB_FOW_2']) == (-90, 4)


@pytest.mark.parametrize('bus', [0, 1, 2])
def test_declared_ranges_fit_the_raw_encoding(bus):
  # OpenDBC does not retain DBC bounds. Check them in the source as well as testing the decoded values.
  name = f'kia_ev4_rx_bus{bus}'
  dbc = DBC(name)
  checked = 0
  for line in (Path(DBC_PATH) / f'{name}.dbc').read_text().splitlines():
    if not line.lstrip().startswith('SG_ '):
      continue
    field = re.search(r'\|(\d+)@[01]([+-])\s+\(([^,]+),([^)]+)\)\s+\[([^|]+)\|([^\]]+)\]', line)
    assert field, line
    width, sign, *values = field.groups()
    factor, offset, low, high = map(Decimal, values)
    count = 1 << int(width)
    first = -(count // 2) if sign == '-' else 0
    # A negative scale reverses which endpoint is the physical minimum.
    limits = sorted((first * factor + offset, (first + count - 1) * factor + offset))
    assert factor and limits[0] <= low <= high <= limits[1], line
    checked += 1
  assert checked == sum(len(msg.sigs) for msg in dbc.addr_to_msg.values())


@pytest.mark.parametrize('bus', [0, 1, 2])
def test_ev4_observation_layout(bus):
  dbc = DBC(f'kia_ev4_rx_bus{bus}')
  for address, msg in dbc.addr_to_msg.items():
    assert msg.name == f'EV4_RX_{address:03X}'
    selectors = mux_ranges(bus, address) if address in (0x215, 0x21A) else {}
    occupied = {}
    for name, s in msg.sigs.items():
      assert len(name) <= 32
      # Both parsers expose binary64 values. Keep even unscaled integers exactly representable.
      assert s.is_little_endian and 0 < s.size <= 53
      if name in ('CLOCK_UPDATE_SEQUENCE', 'UPDATE_SEQUENCE'):
        assert (s.start_bit, s.size, s.is_signed, s.factor, s.offset) == (16, 8, False, 1, 0)
      assert 0 <= s.start_bit < s.start_bit + s.size <= msg.size * 8
      bits = set(range(s.start_bit, s.start_bit + s.size))
      # Overlap is legal only when at least one shared selector makes the two fields mutually exclusive.
      conditions = {}
      field = name
      while field in selectors:
        field, codes = selectors[field]
        assert field not in conditions
        conditions[field] = codes
      for other, (used, guards) in occupied.items():
        if bits & used:
          assert any(conditions[k].isdisjoint(guards[k]) for k in conditions.keys() & guards.keys()), (bus, address, name, other)
      occupied[name] = bits, conditions
    if 'CRC16' in msg.sigs:
      data = bytearray(range(msg.size))
      crc = hkg_can_fd_checksum(address, None, data)
      struct.pack_into('<H', data, 0, crc)
      assert decode(bus, address, data)['CRC16'] == crc


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('address', range(0x1DB, 0x1DF))
def test_object_list_has_independent_signed_slots(bus, address):
  payload = bytes.fromhex('000000a12d3f3f0054e05f25270d183407e8147c0357800080ff030000000000')
  fields = ('STATUS_RAW', 'REL_X', 'REL_Y', 'REL_VX_ESTIMATE', 'REL_VY_ESTIMATE')
  expected = [
    (33, -42.1, -2.5, 8.4, -0.4), (42, 62.6, 1.3, -38.1, 0.7),
    (58, -50.2, 2.7, 8.7, 1.6), (0, 204.7, 0, 0, 0),
  ]
  sample = decode(bus, address, payload)
  for slot, values in enumerate(expected, 1):
    assert [sample[f'OBJECT_{slot}_{k}'] for k in fields] == pytest.approx(values)

  fourth = (38 << 192) | (0xFE9 << 199) | (0x7DC << 211) | (0x739 << 222) | (0x3DA << 233)
  active = decode(bus, address, fourth.to_bytes(32, 'little'))
  assert [active[f'OBJECT_4_{k}'] for k in fields] == pytest.approx((38, -2.3, -3.6, -19.9, -3.8))

  # A repeated empty position code is neither a measured distance nor a clear-side decision.
  empty = decode(bus, address, bytes.fromhex('00000080ff030000000000f07f0000000000fe0f0000000080ff030000000000'))
  for slot in range(1, 5):
    assert [empty[f'OBJECT_{slot}_{k}'] for k in fields] == pytest.approx(expected[-1])


@pytest.mark.parametrize('bus', [0, 2])
def test_bsd_mode_excludes_indicator_bits(bus):
  for mode, state in [(0, 0), (2, 2), (2, 3), (3, 3)]:
    data = bytearray(24)
    data[3], data[4], data[8] = 0x80 | mode, 0x16, state
    sample = decode(bus, 0x1BA, data)
    assert (sample['BSD_MODE_RAW'], sample['BSD_STATUS_RAW']) == (mode, state)


def test_six_near_range_sectors_on_radar_bus_only():
  data = bytes.fromhex('000000944d8bc8069144be004cc09b03d645f40000830000780073fd0b000000')
  sample = decode(1, 0x3A0, data)
  fields = ('DISTANCE_ESTIMATE', 'LATERAL_ESTIMATE', 'REL_SPEED_ESTIMATE')
  # In sector 2 the raw distance 422 means unavailable.
  expected = [(20.2, 2.35, -30.03), (21.1, 0, 0), (1.7, 0.95, 1.31),
              (10.85, -0.8, 1.2), (7.25, -1.3, -6.53), (14.5, -2.1, 0.11)]
  for slot, values in enumerate(expected, 1):
    assert [sample[f'SECTOR_{slot}_{k}'] for k in fields] == pytest.approx(values)
  for bus in (0, 2):
    assert not any(k.startswith('SECTOR_') for k in decode(bus, 0x3A0, bytes(16)))


@pytest.mark.parametrize('bus', [0, 2])
def test_local_clock_and_weekday_are_distinct_from_utc(bus):
  calendar = bytearray(16)
  calendar[2] = 157
  calendar[9:] = bytes([23, 58, 57, (12 << 2) | 3, 26, 30, 0xF2])
  clock = decode(bus, 0x41B, calendar)
  assert clock['CLOCK_UPDATE_SEQUENCE'] == 157
  assert [clock[f'LOCAL_{k}'] for k in ('YEAR_RAW', 'MONTH', 'DAY', 'HOUR', 'MINUTE', 'SECOND', 'AM_PM')] == [
    26, 12, 30, 23, 58, 57, 2,
  ]
  assert 'UTC_HOUR' not in clock
  weekdays = CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x367]['LOCAL_WEEKDAY_MASK']
  for mask, label in zip((64, 32, 16, 8, 4, 2, 1), ('MONDAY', 'TUESDAY', 'WEDNESDAY', 'THURSDAY', 'FRIDAY', 'SATURDAY', 'SUNDAY'), strict=True):
    data = bytearray(32)
    data[24:28] = bytes([mask | 0x80, (23 << 3) | 7, 58, 57])
    r = decode(bus, 0x367, data)
    assert weekdays[r['LOCAL_WEEKDAY_MASK']] == label
    assert [r[f'LOCAL_{k}'] for k in ('HOUR', 'MINUTE', 'SECOND')] == [23, 58, 57]
  assert 0 not in weekdays
  for tail in (bytes(8), bytes.fromhex('800700007fffffff')):
    assert decode(bus, 0x367, bytes(24) + tail)['LOCAL_WEEKDAY_MASK'] == 0
  calendar[8:] = bytes.fromhex('c7fffffffcfffff3')
  invalid = decode(bus, 0x41B, calendar)
  assert (invalid['LOCAL_HOUR'], invalid['LOCAL_MONTH'], invalid['LOCAL_AM_PM']) == (255, 15, 3)


@pytest.mark.parametrize('bus', [0, 2])
def test_two_torque_pairs_and_motor_voltages(bus):
  packed = (0x800 << 40) | (0x7FF << 52) | (0xF25 << 64) | (0x17 << 76)
  values = decode(bus, 0x0F5, packed.to_bytes(32, 'little'))
  assert [values[f'MOTOR_{motor}_TORQUE_{group}_RAW'] for group in ('A', 'B') for motor in ('120', '10A')] == [-2048, 2047, -219, 23]
  data = bytearray(32)
  struct.pack_into('<H', data, 5, 0x3FF)
  struct.pack_into('<HH', data, 16, 708, 0xFDE1)
  a, b = [decode(bus, address, data) for address in (0x120, 0x10A)]
  assert a['MOTOR_VOLTAGE_ESTIMATE'] == b['MOTOR_VOLTAGE_ESTIMATE'] == 708
  assert a['MOTOR_TORQUE_COARSE_RAW'] == -1
  assert a['MOTOR_TORQUE_COARSE_COPY_RAW'] == 481
  assert 'MOTOR_TORQUE_COARSE_RAW' not in b


@pytest.mark.parametrize('bus', [0, 2])
def test_climate_channels_and_solar_sides(bus):
  data = bytearray(32)
  data[5], data[8], data[13], data[14], data[20], data[29] = 11, 96, 3, 108, 117, 0xFA
  a, b, c = [decode(bus, address, data) for address in (0x1B0, 0x31A, 0x3F0)]
  assert (a['SOLAR_L_RELATED_RAW'], c['SOLAR_R_RELATED_RAW']) == (3, 11)
  assert (a['CLIMATE_CHANNEL_A_RAW'], b['CLIMATE_CHANNEL_A_RAW']) == (117, 3)
  assert (b['CLIMATE_CHANNEL_B_RAW'], c['CLIMATE_CHANNEL_B_RAW']) == (108, 96)
  assert a['HVAC_MODE_RELATED_RAW'] == 2


@pytest.mark.parametrize('bus', [0, 2])
def test_body_gear_and_light_bits(bus):
  for bit in (38, 40, 104):
    raw = (1 << bit).to_bytes(32, 'little')
    assert decode(bus, 0x2F9, raw)['GEAR_NOT_IN_PARK'] == (bit == 104)
    assert decode(bus, 0x3D1, raw)['GEAR_IN_PARK'] == (bit == 40)
    assert decode(bus, 0x3D4, raw)['GEAR_IN_REVERSE'] == (bit == 38)
  lights = ('LIGHT_STATE_1_RAW', 'LIGHT_STATE_2_RAW', 'DAYLIGHT_RELATED_RAW')
  for address, side in ((0x35A, 'LEFT'), (0x35B, 'RIGHT')):
    for field, bit, other in zip(lights, (24, 28, 36), (32, 30, 36), strict=True):
      pulse = decode(bus, address, ((1 << bit) | (1 << 40)).to_bytes(16, 'little'))
      assert pulse[f'{side}_LAMP_PULSE'] == 1
      companion = decode(bus, 0x3D4, (1 << other).to_bytes(32, 'little'))
      assert [k for k in lights if pulse[k]] == [k for k in lights if companion[k]] == [field]
  # The phase indication in 0x3E3 can remain set between on-pulses.
  for bit, side in ((93, 'LEFT'), (95, 'RIGHT')):
    phases = decode(bus, 0x3E3, (1 << bit).to_bytes(16, 'little'))
    assert [s for s in ('LEFT', 'RIGHT') if phases[f'{s}_TURN_SIGNAL_ACTIVE']] == [side]
    alternate = decode(bus, 0x3E3, (1 << (bit - 4)).to_bytes(16, 'little'))
    assert not any(alternate[f'{s}_TURN_SIGNAL_ACTIVE'] for s in ('LEFT', 'RIGHT'))
  assert decode(bus, 0x35A, bytes(16))['LEFT_LAMP_PULSE'] == 0


@pytest.mark.parametrize('bus', [0, 2])
def test_drive_subcodes_are_not_the_mode_selector(bus):
  data = bytearray(24)
  indices = (4, 5, 7, 8, 9, 12, 14, 16)
  for k, idx in enumerate(indices):
    data[idx] = 0xF0 | (k + 3)
  sample = decode(bus, 0x205, data)
  assert [sample[f'DRIVE_PROFILE_B{i}_RAW'] for i in indices] == list(range(3, 11))
  assert decode(bus, 0x3D4, (0x5635 << 128).to_bytes(32, 'little'))['DRIVE_MODE_PATTERN_RAW'] == 0x5635


@pytest.mark.parametrize('address', range(0x235, 0x249))
def test_corner_slot_identity_and_relative_reference(address):
  # The two IDs differ only in the low nibble of byte 5. Bit 44 cannot distinguish them.
  for track_id in (0x91, 0x9E, 0xFF):
    data = bytearray(32)
    data[3:8] = bytes((85, 4, track_id, 0x32, 0x7C))
    packed = (1 << 124) | (1700 << 125) | (1 << 137) | (257 << 151) | (127 << 161) | (93 << 168) | (8830 << 176)
    packed |= (2019 << 138) | (1 << 150)
    data[15:] = (packed >> 120).to_bytes(17, 'little')
    sample = decode(1, address, data)
    assert (sample['TRACK_ID'], sample['REFERENCE_CODE_RAW']) == (track_id, 12)
    assert (sample['MOTION_STATE_RELATED_RAW'], sample['OBJECT_CLASS_RELATED_RAW']) == (2, 3)
    assert sample['BEARING_RATE_RELATED_RAW'] == 2019
    if address < 0x240:
      assert sample['OBJECT_DIRECTION_CODE_RAW'] == 7
    else:
      assert 'OBJECT_DIRECTION_CODE_RAW' not in sample
    assert sample['OBJECT_VELOCITY_X_ESTIMATE'] == pytest.approx(-15)
    assert sample['OBJECT_AXIS_ESTIMATE'] == pytest.approx(-0.57)
    assert sample['OBJECT_LENGTH_ESTIMATE'] == pytest.approx(4.65)
    assert sample['BEARING_ESTIMATE'] == pytest.approx(12.76)
  assert decode(1, address, bytes(32))['TRACK_ID'] == 0
  sample = decode(1, address, ((8 << 60) | (2049 << 138)).to_bytes(32, 'little'))
  assert sample['BEARING_RATE_RELATED_RAW'] == 2049
  if address < 0x240:
    assert sample['OBJECT_DIRECTION_CODE_RAW'] == 8
  else:
    assert 'OBJECT_DIRECTION_CODE_RAW' not in sample


def test_corner_count_and_battery_are_bus_specific():
  data = bytearray(16)
  data[3:5] = b'\x14\x03'
  assert decode(1, 0x230, data)['OBJECT_COUNT'] == 20
  radar = decode(1, 0x235, bytes(32))
  assert 'BMS_SOC' not in radar and 'PACK_VOLTAGE' not in radar
  for bus in (0, 2):
    energy = decode(bus, 0x235, bytes(32))
    assert 'TRACK_ID' not in energy and 'OBJECT_LENGTH_ESTIMATE' not in energy
    assert 'PACK_VOLTAGE' in energy


def test_camera_line_ranges_unsigned_and_independent():
  data = bytearray(32)
  struct.pack_into('<8H', data, 10, 2000, 1024, 35, 40, 1067, 358, 133, 55)
  camera = decode(1, 0x362, data)
  for field, left, right in [('LANE_END', 200.0, 102.4), ('LANE_START', 3.5, 4),
                             ('BOUNDARY_END', 106.7, 35.8), ('BOUNDARY_START', 13.3, 5.5)]:
    assert [camera[f'{side}_{field}_ESTIMATE'] for side in ('LEFT', 'RIGHT')] == pytest.approx((left, right))

  for address in (0x363, 0x364):
    edge = bytearray(32)
    edge[3] = 112
    struct.pack_into('<HHH', edge, 10, 2666, 21346, 21348)
    sample = decode(1, address, edge)
    assert sample['EDGE_TRACK_CODE_RAW'] == 112
    assert sample['EDGE_START_ESTIMATE'] == pytest.approx(13.33)
    assert sample['EDGE_END_ESTIMATE'] == pytest.approx(106.73)
    assert sample['EDGE_END_COPY_ESTIMATE'] == pytest.approx(106.74)


@pytest.mark.parametrize('bus', [0, 2])
def test_supply_voltage_scaling_and_adjacent_bits(bus):
  data = bytearray(32)
  struct.pack_into('<HHB', data, 16, 14518, 0x89AB, 145)
  assert decode(bus, 0x357, data)['LOW_VOLTAGE_FINE'] == pytest.approx(14.518)
  assert decode(bus, 0x357, data)['LOW_VOLTAGE_ROUNDED'] == pytest.approx(14.5)
  assert decode(bus, 0x31A, data)['LOW_VOLTAGE_ESTIMATE'] == pytest.approx(14.5)
  for code in (5800, 8191, 8192, 8700):
    raw = (3 << 80) | (code << 82) | (63 << 96)
    assert decode(bus, 0x3E5, raw.to_bytes(24, 'little'))['LOW_VOLTAGE_ESTIMATE'] == pytest.approx(6 + code / 1000)
  assert decode(bus, 0x255, (3712 << 136).to_bytes(32, 'little'))['HV_SUPPLY_ESTIMATE'] == pytest.approx(371.2)
  assert decode(bus, 0x3B5, (0x573 << 128).to_bytes(32, 'little'))['HV_SUPPLY_ESTIMATE'] == 371


@pytest.mark.parametrize('bus', [0, 2])
def test_pack_throughput_tracks_steps_across_byte_boundary(bus):
  readings = []
  for counter, low, high, neighbour in ((254, 255, 2, 1), (0, 0, 3, 99)):
    data = bytearray(32)
    data[2:6] = bytes([counter, low, high, neighbour])
    readings.append(decode(bus, 0x4FA, data)['PACK_THROUGHPUT_ESTIMATE'])
  assert readings == [7670, 7680]
  assert readings[1] - readings[0] == 10


@pytest.mark.parametrize('bus', [0, 2])
def test_energy_codes_and_ambient_temperature(bus):
  data = bytearray(32)
  data[3] = 0xFB
  struct.pack_into('<H', data, 22, 948)
  assert decode(bus, 0x150, data)['BATTERY_LEVEL_RAW'] == 948
  assert decode(bus, 0x360, data)['BATTERY_TEMP_ESTIMATE'] == -5
  for address, offset in [(0x1F5, 10), (0x325, 16)]:
    struct.pack_into('<H', data, offset, 1360)
    assert decode(bus, address, data)['CHARGE_DEFICIT_RELATED_RAW'] == 1360
  for value in (36620, 65535):
    struct.pack_into('<H', data, 12, value)
    assert decode(bus, 0x25A, data)['ENERGY_REMAINING_RELATED_RAW'] == value
  data[10:12] = bytes([60, 54])
  temp = decode(bus, 0x2B0, data)
  assert (temp['OUTDOOR_TEMP_ESTIMATE'], temp['OUTDOOR_TEMP_F_ESTIMATE']) == (-10, 14)


@pytest.mark.parametrize('bus,address,slots,positions', [
  (0, 0x18B, 1, (60, 96, 132, 168, 204)),
  (2, 0x18B, 1, (60, 96, 132, 168, 204)),
  (2, 0x18C, 6, (24, 60, 96, 132, 168, 204)),
  (2, 0x18D, 12, (24, 64, 100)),
])
def test_display_object_slots_and_distinct_last_layout(bus, address, slots, positions):
  raw = 0
  for i, x in enumerate(positions, slots):
    y = 128 if i == 14 else x + 11
    raw |= ((-145 - i) & 0x7FF) << x
    # Exercise the third byte of each unaligned 10-bit field as well as ordinary display values.
    raw |= (513 if y % 8 == 7 else 20 + i) << y | (i % 2) << (y + 10) | ((i + 1) % 2) << (y + 18)
    raw |= 1 << (y + 19) | (i % 3) << (y + 22)
  if address == 0x18B:
    raw |= (803 << 24) | (3 << 53) | (2 << 57)
  sample = decode(bus, address, raw.to_bytes(32, 'little'))
  for i in range(slots, slots + len(positions)):
    prefix = f'SLOT_{i:02}_'
    assert sample[prefix + 'PRESENT'] == 1
    assert sample[prefix + 'X_ESTIMATE'] == pytest.approx((-145 - i) * 0.1)
    assert sample[prefix + 'DISPLAY_Y_RAW'] == (513 if i in (1, 3, 5, 7, 9, 11) else 20 + i)
    assert sample[prefix + 'RIGHT_RAW'] == i % 2
    assert sample[prefix + 'STATUS_RAW'] == (i + 1) % 2
    assert sample[prefix + 'DISPLAY_STATE_RAW'] == i % 3
  if address == 0x18B and bus == 2:
    assert sample['TARGET_X_ESTIMATE'] == pytest.approx(80.3)
    assert sample['TARGET_STATUS_RAW'] == sample['TARGET_PRESENT'] == 1
    assert sample['TARGET_DISPLAY_RAW'] == 2
  else:
    assert 'TARGET_PRESENT' not in sample


@pytest.mark.parametrize('bus', [0, 2])
def test_charging_time_slots_and_other_estimates_are_independent(bus):
  # Assign distinct values even to slots that matched in the vehicle.
  frame = bytearray(32)
  frame[8:10] = bytes([73, 0xFF])
  for offset, value in ((10, 3130), (17, 1050), (19, 945), (21, 134), (24, 225), (30, 255)):
    struct.pack_into('<H', frame, offset, value)
  status = decode(bus, 0x1F5, frame)
  assert (status['CHARGE_TIME_RELATED_RAW'], status['CHARGE_TIME_REMAINING_ESTIMATE']) == (73, 134)
  assert status['CHARGE_DEFICIT_RELATED_RAW'] == 3130
  assert [status[f'CHARGE_DEFICIT_{key}_RAW'] for key in ('B', 'C', 'D', 'D_COPY')] == [1050, 945, 225, 255]
  frame = bytearray(32)
  frame[4] = 0x11
  for offset, value in ((8, 1), (10, 71), (16, 2970), (18, 180), (21, 1240), (25, 950), (27, 109), (29, 134)):
    struct.pack_into('<H', frame, offset, value)
  estimates = decode(bus, 0x325, frame)
  assert estimates['CHARGE_TIME_PRESENT'] == 1
  assert [estimates[f'CHARGE_TIME_ESTIMATE_{i}'] for i in range(1, 5)] == [1, 71, 109, 134]
  assert estimates['CHARGE_DEFICIT_RELATED_RAW'] == 2970
  assert [estimates[f'CHARGE_DEFICIT_{key}_RAW'] for key in 'BCD'] == [1240, 950, 180]
  assert decode(bus, 0x325, (1 << 36).to_bytes(32, 'little'))['CHARGE_TIME_PRESENT'] == 0


@pytest.mark.parametrize('bus', [0, 2])
def test_secondary_indication_and_delayed_reverse_codes(bus):
  states = CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x476]['TURN_INDICATOR_STATE_RAW']
  assert states == {1: 'NEUTRAL_OR_BOTH', 2: 'LEFT', 3: 'RIGHT'}
  for direction, mode in [(0, 0), (1, 54), (2, 45), (3, 42)]:
    group = 2 if mode == 42 else int(mode != 0)
    data = bytes([0xFC | direction, 0, 0xE9 | (group << 1) | ((group > 0) << 4), 0, 0, 0, 0xC0 | mode, 0])
    sample = decode(bus, 0x476, data)
    assert (sample['TURN_INDICATOR_STATE_RAW'], sample['REVERSE_RELATED_CODE_RAW']) == (direction, mode)
    assert (sample['MODE_GROUP_RAW'], sample['MODE_GROUP_NONZERO']) == (group, int(group > 0))
  assert decode(bus, 0x476, (1 << 20).to_bytes(8, 'little'))['MODE_GROUP_RAW'] == 0
  for flag in (0, 1):
    data = (0xA0 | (flag << 6)) << 48
    assert decode(bus, 0x3A8, data.to_bytes(8, 'little'))['MODE_476_RELATED_RAW'] == flag
  for state in (1, 2):
    data = (0xCF | (state << 4)) << 24
    assert decode(bus, 0x477, data.to_bytes(8, 'little'))['MODE_476_HOLD_RAW'] == state


@pytest.mark.parametrize('bus', [0, 2])
def test_range_references_and_distinct_efficiency_indicators(bus):
  # The reference copies match in recorded frames. Use different values to check their boundaries.
  data = bytearray(32)
  data[10], data[14] = 204, 213
  struct.pack_into('<I', data, 16, 521 | (417 << 11) | (3 << 22))
  struct.pack_into('<I', data, 20, (594 << 4) | (1 << 15))
  data[27:30] = bytes([39, 52, 102])
  result = decode(bus, 0x2B5, data)
  assert (result['RANGE_RELATED_B10_RAW'], result['ENERGY_RELATED_B14_RAW']) == (204, 213)
  assert (result['RANGE_REFERENCE_RAW'], result['RANGE_REFERENCE_COPY_RAW']) == (521, 417)
  assert result['ENERGY_LEVEL_RELATED_RAW'] == 594
  assert (result['CONSUMPTION_DISPLAY_ESTIMATE'], result['EFFICIENCY_DISPLAY_ESTIMATE']) == pytest.approx((19.5, 5.2))
  data[27:29] = bytes([0, 124])
  result = decode(bus, 0x2B5, data)
  assert (result['CONSUMPTION_DISPLAY_ESTIMATE'], result['EFFICIENCY_DISPLAY_ESTIMATE']) == pytest.approx((0, 12.4))


@pytest.mark.parametrize('bus', [0, 2])
def test_position_presence_and_state_copies(bus):
  # Exercise the bits separately, including combinations not observed in normal operation.
  for first, second in [(0, 0), (1, 0), (0, 1), (1, 1)]:
    bits = (0xEE << 64) | (first << 64) | (second << 68) | (0x6F << 72)
    position = decode(bus, 0x241, bits.to_bytes(32, 'little'))
    assert (position['POSITION_PRESENT_1_RAW'], position['POSITION_PRESENT_2_RAW']) == (first, second)
    assert position['POSITION_FIELD_MASK_RAW'] == 15
    motion = decode(bus, 0x2B4, ((first << 246) | (1 << 247) | (second << 248)).to_bytes(32, 'little'))
    assert (motion['MOTION_RELATED_RAW'], motion['MOTION_COPY_RAW']) == (first, second)
  for state in (0, 1, 2):
    assert decode(bus, 0x384, ((0xCF | state << 4) << 56).to_bytes(8, 'little'))['CLIMATE_STATE_COPY_RAW'] == state


@pytest.mark.parametrize('bus', [0, 2])
def test_parking_brake_and_gear_have_separate_indications(bus):
  codes = CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x1F0]['EPB_STATE_RAW']
  assert codes == {1: 'RELEASED', 2: 'APPLIED', 3: 'APPLYING', 4: 'RELEASING'}
  for state, applied, transition in [(1, 0, 0), (3, 0, 1), (2, 1, 0), (4, 0, 0), (4, 0, 1)]:
    raw = (applied << 24) | (1 << 25) | (1 << 49) | (state << 50) | (1 << 53) | (transition << 56)
    result = decode(bus, 0x1F0, raw.to_bytes(16, 'little'))
    assert result['EPB_APPLIED_ESTIMATE'] == applied
    assert result['EPB_STATE_RAW'] == state
    assert result['EPB_TRANSITION_RELATED_RAW'] == transition
  for park, other in [(1, 0), (0, 1), (0, 0)]:
    result = decode(bus, 0x3E1, ((park << 66) | (other << 67)).to_bytes(24, 'little'))
    assert (result['GEAR_PARK_INDICATION_RAW'], result['GEAR_NOT_IN_PARK']) == (park, other)


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('address,length,byte,auxiliary', [(0x32B, 32, 15, 18), (0x32D, 32, 19, 26), (0x33D, 24, 18, None), (0x33E, 24, 18, None)])
def test_delayed_body_states(bus, address, length, byte, auxiliary):
  for state in (1, 3, 2):
    payload = bytearray(length)
    payload[byte] = 0x3F | (state << 6)
    if auxiliary is not None:
      payload[auxiliary] = 0xEF
    result = decode(bus, address, payload)
    assert result['PARK_RELATED_STATE_RAW'] == state
    if auxiliary is not None:
      assert result['PARK_AUX_STATE_RAW'] == 2


@pytest.mark.parametrize('bus', [0, 2])
def test_distinct_low_voltage_readings(bus):
  data = bytearray(32)
  data[13], data[19], data[20] = 139, 142, 140
  struct.pack_into('<H', data, 16, 13998)
  result = decode(bus, 0x357, data)
  assert result['LOW_VOLTAGE_COARSE'] == pytest.approx(13.9)
  assert result['LOW_VOLTAGE_RELATED_RAW'] == 142
  assert result['LOW_VOLTAGE_ROUNDED'] == 14.0
  assert result['LOW_VOLTAGE_FINE'] == pytest.approx(13.998)
  data[15] = 133
  assert decode(bus, 0x255, data)['LOW_VOLTAGE_ESTIMATE'] == pytest.approx(13.3)
  payload = (3 << 48) | (8301 << 50) | (0xFFFF << 64) | (3 << 80) | (7654 << 82)
  result = decode(bus, 0x3E5, payload.to_bytes(24, 'little'))
  assert (result['LOW_VOLTAGE_ALT_ESTIMATE'], result['LOW_VOLTAGE_ESTIMATE']) == pytest.approx((14.301, 13.654))


@pytest.mark.parametrize('bus', [0, 2])
def test_profile_series_keep_group_boundary_and_two_padding_bits(bus):
  values = [99, 100, 101, 102, 103, 104, 105, 106, 107, 125, 143, 142, 141, 140, 139, 138, 137, 136, 135, 134]
  first, second = [1, 0, 2, 3, 4, 5, 4, 3, 2, 1], [5, 4, 3, 2, 1, 0, 5, 4, 3, 2]
  data = bytearray(32)
  data[3:23] = bytes(values)
  data[23] = first[0] | (first[1] << 3) | 0xC0
  data[24:27] = sum(code << (3 * i) for i, code in enumerate(first[2:])).to_bytes(3, 'little')
  data[27:31] = ((2 << 30) | sum(code << (3 * i) for i, code in enumerate(second))).to_bytes(4, 'little')
  data[31] = 5
  r = decode(bus, 0x190, data)
  keys = [f'{group}{i}' for group in 'AB' for i in range(1, 11)]
  assert [r[f'PROFILE_{k}_RAW'] for k in keys] == values
  assert [r[f'PROFILE_CODE_{k}_RAW'] for k in keys] == first + second
  assert r['PROFILE_PHASE_RAW'] == 2


@pytest.mark.parametrize('bus', [0, 2])
def test_charging_display_channels_keep_different_rounding_and_invalid_codes(bus):
  # 366.7 V × 109.9 A, both observed power displays in whole kW.
  payload = (3667 << 64) | (15 << 76) | (1099 << 80) | (31 << 91) | (1 << 168) | (15 << 171) | (40 << 175)
  r = decode(bus, 0x33A, payload.to_bytes(32, 'little'))
  assert r['CHARGING_VOLTAGE_ESTIMATE'] == pytest.approx(366.7)
  assert r['CHARGING_CURRENT_ESTIMATE'] == pytest.approx(109.9)
  assert (r['CHARGING_STATE_RAW'], r['CHARGING_POWER_ESTIMATE']) == (1, 40)
  payload = (3630 << 64) | (511 << 175)
  r = decode(bus, 0x33A, payload.to_bytes(32, 'little'))
  assert r['CHARGING_VOLTAGE_ESTIMATE'] == pytest.approx(363.0)
  assert r['CHARGING_CURRENT_ESTIMATE'] == 0
  enums = CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x33A]
  assert enums['CHARGING_POWER_ESTIMATE'][r['CHARGING_POWER_ESTIMATE']] == 'UNAVAILABLE'
  payload = (1 << 40) | (2000 << 144) | (31 << 155) | (3678 << 192) | (15 << 204) | (74 << 240) | (3 << 247)
  r = decode(bus, 0x30A, payload.to_bytes(32, 'little'))
  assert r['CHARGING_VOLTAGE_ESTIMATE'] == pytest.approx(367.8)
  assert r['CHARGING_CURRENT_ESTIMATE'] == pytest.approx(200)
  assert (r['CHARGING_INDICATION_RAW'], r['CHARGING_POWER_ESTIMATE']) == (1, 74)
  for power in [4, 27]:
    payload = (1 << 40) | (1074 << 144) | (3429 << 192) | (power << 240)
    r = decode(bus, 0x30A, payload.to_bytes(32, 'little'))
    assert r['CHARGING_VOLTAGE_ESTIMATE'] == pytest.approx(342.9)
    assert r['CHARGING_CURRENT_ESTIMATE'] == pytest.approx(107.4)
    assert r['CHARGING_POWER_ESTIMATE'] == power
  stale = decode(bus, 0x30A, (142 << 144).to_bytes(32, 'little'))
  assert (stale['CHARGING_INDICATION_RAW'], stale['CHARGING_POWER_ESTIMATE']) == (0, 0)
  assert stale['CHARGING_CURRENT_ESTIMATE'] == pytest.approx(14.2)


@pytest.mark.parametrize('raw,accel', [(0, -10.23), (923, -1.0), (988, -0.35), (1023, 0.0), (1173, 1.5)])
def test_cruise_display_requested_acceleration(raw, accel):
  payload = (2 << 25) | (raw << 28) | (3 << 39) | (11 << 51) | (1 << 55)
  r = decode(1, 0x2F0, payload.to_bytes(8, 'little'))
  assert r['HUD_LEAD_INFO'] == 2
  assert r['aReqValue'] == pytest.approx(accel)
  assert r['DISPLAY_STATE_RELATED_RAW'] == 11


@pytest.mark.parametrize('address', range(0x3D0, 0x3D5))
def test_zero_distance_does_not_determine_bin_presence(address):
  data = bytearray(32)
  data[5:7] = bytes([100, 1])
  data[12:16] = bytes([0xE0, 0x2E, 0, 0])
  r = decode(1, address, data)
  enums = CANDefine('kia_ev4_rx_bus1').dv[address]
  assert r['SLOT1_DISTANCE'] == r['SLOT2_DISTANCE'] == 0
  assert r['SLOT3_DISTANCE'] == 120
  for i in range(1, 5 if address == 0x3D4 else 8):
    key = f'SLOT{i}_META_BYTE_2'
    assert enums[key][r[key]] == ('REPORTED_BIN' if i == 1 else 'NO_BIN')
    assert r[f'SLOT{i}_CLASS_RAW'] == (1 if i == 1 else 0)


@pytest.mark.parametrize('bus', [0, 2])
def test_drive_effort_and_brake_shares_remain_independent(bus):
  data = bytearray(32)
  data[3] = 0x40
  struct.pack_into('<h', data, 9, -2156)
  r = decode(bus, 0x035, data)
  assert (r['DRIVE_STATE_RELATED_RAW'], r['DRIVE_EFFORT_RELATED_RAW']) == (1, -2156)
  for motor_a, motor_b, demand in [(2156, 956, 3112), (72, 31, 99), (0, 0, 9949), (0, 0, 0)]:
    payload = (motor_a << 72) | (15 << 84) | (demand << 88) | (3 << 102) | (motor_b << 128) | (63 << 138)
    r = decode(bus, 0x065, payload.to_bytes(32, 'little'))
    assert r['MOTOR_120_BRAKE_SHARE_RAW'] == motor_a
    assert r['MOTOR_10A_BRAKE_SHARE_RAW'] == motor_b
    assert r['BRAKE_DEMAND_RELATED_RAW'] == demand
  status = ((0x80 | 107) << 24) | (1 << 68)
  assert decode(bus, 0x175, status.to_bytes(24, 'little'))['ACC_DRIVE_LEVEL_RAW'] == 107


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('common,off,reduced,off_status', [(0, 0, 2, 2), (5, 0, 1, 2), (1, 1, 1, 1), (0, 0, 3, 2)])
def test_esc_off_is_separate_from_limited(bus, common, off, reduced, off_status):
  bits = (common << 42) | (off << 45) | (reduced << 64) | (63 << 66) | (off_status << 72) | (3 << 74)
  r = decode(bus, 0x060, bits.to_bytes(32, 'little'))
  assert (r['ESC_OFF_FLAG'], r['ESC_REDUCED_STATUS_RAW'], r['ESC_OFF_STATUS_RAW']) == (off, reduced, off_status)
  enums = CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x060]
  assert enums['ESC_REDUCED_STATUS_RAW'] == {1: 'LIMITED_OR_OFF', 2: 'ON'}
  assert enums['ESC_OFF_STATUS_RAW'] == {1: 'OFF', 2: 'ON_OR_LIMITED'}


@pytest.mark.parametrize('bus', [0, 2])
def test_drive_state_context_is_needed_to_read_cruise_code(bus):
  for state, park in [(1, 0), (1, 1), (2, 6)]:
    bits = (state << 136) | (3 << 138) | (park << 224) | (1 << 230) | (2 << 246)
    r = decode(bus, 0x2AA, bits.to_bytes(32, 'little'))
    assert r['DRIVE_STATE_RELATED_RAW'] == state
    assert r['PARK_STATE_RELATED_RAW'] == park
    assert r['ACC_STATE_RELATED_RAW'] == 2
  for band in [0, 2, 3, 4, 5, 6, 7]:
    bits = (7 << 208) | (band << 211) | (3 << 214)
    assert decode(bus, 0x30A, bits.to_bytes(32, 'little'))['DISPLAY_SOC_BAND_RAW'] == band


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('triple', [(250, 150, 200), (0, 0, 0), (0x6300,) * 3, (0x7FFF,) * 3, (0x8001, 0xABCD, 0xFFFF)])
def test_navigation_component_codes_are_preserved_without_assigning_units(bus, triple):
  data = bytearray(32)
  struct.pack_into('<HHH', data, 16, *triple)
  r = decode(bus, 0x417, data)
  assert (r['VECTOR_MAGNITUDE_RAW'], r['VECTOR_COMPONENT_A_RAW'], r['VECTOR_COMPONENT_B_RAW']) == triple


@pytest.mark.parametrize('angle,aux', [(1805, 1200), (-1810, -1200), (-348, -349)])
def test_secondary_angle_can_saturate_independently(angle, aux):
  bits = (2 << 38) | (1 << 40) | (3 << 72) | (7 << 74) | ((aux & 0x3FFF) << 82) | (1 << 96) | ((angle & 0xFFFF) << 144)
  r = decode(1, 0x110, bits.to_bytes(32, 'little'))
  assert (r['LANE_ICON_RAW'], r['LANE_STATUS_RELATED_RAW']) == (2, 3)
  assert r['STEERING_ANGLE_LIMITED_ESTIMATE'] == pytest.approx(-aux / 10)
  assert r['STEERING_ANGLE'] == pytest.approx(-angle / 10)


@pytest.mark.parametrize('bus', [0, 2])
def test_brake_level_need_not_follow_position_or_hold_demand(bus):
  for demand, level in [(1090, 75), (2400, 0), (0, 0)]:
    data = ((1 << 29) | (demand << 88) | (level << 112) | (1 << 119)).to_bytes(32, 'little')
    r = decode(bus, 0x065, data)
    assert r['BRAKE_DEMAND_FLAG_RAW'] == 1
    assert r['BRAKE_DEMAND_RELATED_RAW'] == demand
    assert r['BRAKE_POSITION_COARSE'] == 0
    assert r['BRAKE_LEVEL_RELATED_RAW'] == level


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('accel,brake', [(1, 0), (0, 1), (0, 0)])
def test_accelerator_override_is_not_driver_braking(bus, accel, brake):
  # Synthetic separation of bits that normally move together in captures.
  bits = (accel << 80) | ((1 - brake) << 81) | (brake << 82) | ((1 - brake) << 84)
  r = decode(bus, 0x175, bits.to_bytes(24, 'little'))
  assert r['ACC_ACCEL_OVERRIDE_RELATED'] == accel
  assert r['DRIVER_BRAKING'] == brake


@pytest.mark.parametrize('bus', [0, 2])
def test_motor_output_codes_are_signed_and_not_normalized(bus):
  for first, second in [(-5, -3), (25, 0), (64, 49)]:
    data = bytearray(32)
    struct.pack_into('<bb', data, 10, first, second)
    r = decode(bus, 0x2C0, data)
    assert (r['MOTOR_120_OUTPUT_RELATED_RAW'], r['MOTOR_10A_OUTPUT_RELATED_RAW']) == (first, second)


def test_pair_shared_brake_codes_by_counter():
  for value in [0, 1, 65]:
    status = ((value << 112) | (1 << 119) | (241 << 16)).to_bytes(32, 'little')
    brake = ((value << 176) | (1 << 183) | (37 << 184) | (241 << 16)).to_bytes(32, 'little')
    assert decode(0, 0x060, status)['ESC_BRAKE_SHARED_RAW'] == decode(0, 0x065, brake)['ESC_BRAKE_SHARED_RAW'] == value
  assert 'ESC_BRAKE_SHARED_RAW' not in decode(2, 0x060, status)


@pytest.mark.parametrize('a,b', [(0, 0), (1, 1), (0, 1), (1, 0)])
def test_braking_event_bits_preserve_independent_positions(a, b):
  r = decode(0, 0x175, ((a << 152) | (b << 171)).to_bytes(24, 'little'))
  assert (r['BRAKE_EVENT_A_RAW'], r['BRAKE_EVENT_B_RAW']) == (a, b)


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('limit,related', [(1000, 3952), (1100, 4347), (2000, 7904), (3500, 13515)])
def test_charging_current_limit_is_independent_of_display_current(bus, limit, related):
  for address, vbit, lbit, ibit in [(0x30A, 112, 128, 144), (0x33A, 24, 40, 80)]:
    bits = (5000 << vbit) | (7 << (vbit + 13)) | (limit << lbit) | (15 << (lbit + 12)) | (1999 << ibit)
    if address == 0x30A:
      bits |= (1 << 40) | (1 << 167) | (related << 168) | (7 << 182)
    r = decode(bus, address, bits.to_bytes(32, 'little'))
    assert r['CHARGING_VOLTAGE_RELATED_RAW'] == 5000
    assert r['CHARGING_CURRENT_LIMIT_ESTIMATE'] == pytest.approx(limit / 10)
    assert r['CHARGING_CURRENT_ESTIMATE'] == pytest.approx(199.9)
    if address == 0x30A:
      assert r['CHARGING_LIMIT_RELATED_RAW'] == related


@pytest.mark.parametrize('bus', [0, 2])
def test_startup_bits_exclude_the_adjacent_flags(bus):
  for code in range(4):
    for rest in (0, 0xF9):
      data = bytes([rest | (code << 1)]) + bytes([255] * 7)
      assert decode(bus, 0x40D, data) == {'STARTUP_STATE_RAW': code}


@pytest.mark.parametrize('bus', [0, 2])
def test_turn_side_and_motion_phase_are_one_code(bus):
  states = CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x400]['TURN_INDICATOR_PHASE_RAW']
  assert states == {
    0: 'NO_SINGLE_SIDE',
    1: 'LEFT_MOVING_INITIAL', 2: 'LEFT_MOVING_CONTINUED', 3: 'LEFT_NEAR_STANDSTILL',
    4: 'RIGHT_MOVING_INITIAL', 5: 'RIGHT_MOVING_CONTINUED', 6: 'RIGHT_NEAR_STANDSTILL',
  }
  # 7 is unclassified. Do not fold it into a right turn or an inactive state.
  for code in range(8):
    frame = bytes([255] * 4 + [0xF8 | code] + [255] * 3)
    assert decode(bus, 0x400, frame) == {'TURN_INDICATOR_PHASE_RAW': code}


@pytest.mark.parametrize('bus', [0, 2])
@pytest.mark.parametrize('address,length', [
  (0x37C, 8), (0x3B0, 8), (0x3F4, 8), (0x42A, 8), (0x448, 32), (0x449, 32), (0x4EA, 32),
])
def test_shared_byte_is_not_a_running_counter(bus, address, length):
  for value in (0, 45, 105, 255):
    frame = bytearray([255] * length)
    frame[2] = value
    if value:
      struct.pack_into('<H', frame, 0, hkg_can_fd_checksum(address, None, frame))
    assert decode(bus, address, frame) == {'CRC16': int.from_bytes(frame[:2], 'little'), 'GROUP_37C_CODE_RAW': value}


@pytest.mark.parametrize('address,length', [
  (0x092, 16), (0x093, 24), (0x098, 16), (0x099, 24), (0x09A, 24), (0x0BB, 32),
])
def test_short_mirror_update_sequence_has_no_second_record_aliases(address, length):
  # CRC at 0x092 and 0x0BB is already covered by the common DBC.
  for seq in (0, 1, 128, 255):
    data = bytes([0x34, 0x12, seq]) + bytes([0xFF] * (length - 3))
    result = {'UPDATE_SEQUENCE': seq}
    if address not in (0x092, 0x0BB):
      result['CRC16'] = 0x1234
    assert decode(2, address, data) == result
    assert decode(0, address, data)['UPDATE_SEQUENCE'] == seq


@pytest.mark.parametrize('bus,address,length', [(0, 0x07C, 32), (0, 0x0BD, 16), (2, 0x0BD, 16)])
def test_sparse_records_only_expose_the_stored_checksum(bus, address, length):
  assert decode(bus, address, b'\x34\x12' + bytes([0xFF] * (length - 2))) == {'CRC16': 0x1234}


@pytest.mark.parametrize('bus', [0, 2])
def test_sparse_update_low_nibble(bus):
  for seq, code in enumerate((9, 0, 11, 0, 7, 0), start=101):
    frame = bytearray([255] * 24)
    frame[2], frame[12] = seq, 0xF0 | code
    crc = hkg_can_fd_checksum(0x121, None, frame)
    struct.pack_into('<H', frame, 0, crc)
    assert decode(bus, 0x121, frame) == {'CRC16': crc, 'UPDATE_SEQUENCE': seq, 'EVENT_CODE_RAW': code}


@pytest.mark.parametrize('bus', [0, 2])
def test_charge_related_state_excludes_low_bit_and_keeps_unclassified_code(bus):
  for counter in (0, 1, 63, 126, 127):
    for low in (0, 1):
      for state in range(4):
        data = bytearray([255] * 32)
        data[2], data[22] = (counter << 1) | low, 0xFC | state
        assert decode(bus, 0x321, data) == {'RX_SEQUENCE': counter, 'CHARGE_RELATED_STATE_RAW': state}


@pytest.mark.parametrize('address,length', [
  (0x084, 24), (0x08A, 32), (0x08C, 32), (0x09D, 24), (0x0BE, 16), (0x141, 16),
  (0x282, 32), (0x287, 8), (0x2E9, 32), (0x2FB, 16), (0x32B, 32), (0x32D, 32), (0x33D, 24), (0x33E, 24),
  (0x361, 16), (0x380, 8), (0x384, 8), (0x392, 16), (0x3A6, 24), (0x3B1, 8), (0x3B2, 8), (0x3D1, 32),
  (0x3E2, 16), (0x3E4, 16), (0x402, 32), (0x427, 8), (0x429, 8), (0x465, 8),
])
def test_update_byte_repeats_and_skips_do_not_generate_a_counter_fault(address, length):
  for bus in ((0,) if address in (0x141, 0x465) else (0, 2)):
    parser = CANParser(f'kia_ev4_rx_bus{bus}', [(address, 0)], bus)
    assert parser.dbc.addr_to_msg[address].size == length
    # Exercise all eight bits synthetically even when the captures span a smaller range.
    for tick, value in enumerate((254, 254, 254, 254, 254, 254, 254, 255, 0, 2, 5, 128), start=1):
      data = bytearray(length)
      data[2] = value
      struct.pack_into('<H', data, 0, hkg_can_fd_checksum(address, None, data))
      assert parser.update([(tick * 10_000_000, [(address, bytes(data), bus)])]) == {address}
      assert parser.vl[address]['UPDATE_SEQUENCE'] == value
      assert parser.can_valid


@pytest.mark.parametrize('bus', [0, 2])
def test_park_bits_describe_indications_not_a_gear_selection(bus):
  enums = CANDefine(f'kia_ev4_rx_bus{bus}').dv[0x3E1]
  flags = ('GEAR_PARK_INDICATION_RAW', 'GEAR_NOT_IN_PARK')
  for name in flags:
    assert enums[name] == {0: 'INACTIVE', 1: 'ACTIVE'}
  for pair in range(4):
    result = decode(bus, 0x3E1, (pair << 66).to_bytes(24, 'little'))
    assert [result[name] for name in flags] == [pair & 1, pair >> 1]


@pytest.mark.parametrize('bus', [0, 2])
def test_charge_time_energy_and_speed_unavailable_codes(bus):
  enums = CANDefine(f'kia_ev4_rx_bus{bus}').dv
  for address, name, code, meaning in (
    (0x1AA, 'CLU_SPEED_HALF_UNIT', 511, 'NO_SPEED_VALUE'),
    (0x401, 'DELAYED_SPEED_RAW', 255, 'NO_SPEED_VALUE'),
    (0x25A, 'ENERGY_REMAINING_RELATED_RAW', 65535, 'UNAVAILABLE'),
    (0x1F5, 'CHARGE_TIME_REMAINING_ESTIMATE', 0, 'NO_ESTIMATE'),
    *((0x325, f'CHARGE_TIME_ESTIMATE_{slot}', 0, 'NO_ESTIMATE') for slot in range(1, 5)),
  ):
    assert enums[address][name] == {code: meaning}
  # Raw numeric extraction stays separate from display choices.
  for code in (510, 511):
    data = ((255 << 64) | (code << 48)).to_bytes(16, 'little')
    assert decode(bus, 0x1AA, data)['CLU_SPEED_HALF_UNIT'] == code * 0.5


@pytest.mark.parametrize('bus', [0, 2])
def test_empty_object_choice_is_on_status_not_position(bus):
  enums = CANDefine(f'kia_ev4_rx_bus{bus}').dv
  for address in range(0x1DB, 0x1DF):
    for slot in range(1, 5):
      assert enums[address][f'OBJECT_{slot}_STATUS_RAW'] == {0: 'NO_REPORT'}
      assert f'OBJECT_{slot}_REL_X' not in enums[address]
    empty = decode(bus, address, (2047 << 31).to_bytes(32, 'little'))
    assert empty['OBJECT_1_STATUS_RAW'] == 0
    assert empty['OBJECT_1_REL_X'] == pytest.approx(204.7)


def test_corner_empty_track_and_unknown_length_are_different():
  enums = CANDefine('kia_ev4_rx_bus1').dv
  for address in range(0x235, 0x249):
    assert enums[address]['TRACK_ID'] == {0: 'EMPTY_SLOT'}
    assert enums[address]['OBJECT_LENGTH_ESTIMATE'] == {255: 'UNAVAILABLE'}
    radar = decode(1, address, ((255 << 40) | (255 << 168)).to_bytes(32, 'little'))
    assert radar['TRACK_ID'] == 255
    assert radar['OBJECT_LENGTH_ESTIMATE'] == pytest.approx(12.75)


def test_lane_and_sector_missing_codes_are_local_to_each_field():
  enums = CANDefine('kia_ev4_rx_bus1').dv
  for address, name in ((0x360, 'LANE'), (0x361, 'BOUNDARY')):
    for side in ('LEFT', 'RIGHT'):
      assert enums[address][f'{side}_{name}_HEADING'] == {4094: 'UNAVAILABLE'}
      assert f'{side}_{name}_OFFSET' not in enums[address]
  for address in (0x363, 0x364):
    assert enums[address]['EDGE_HEADING_RAW'] == {4094: 'UNAVAILABLE'}
  for slot in range(1, 7):
    assert enums[0x3A0][f'SECTOR_{slot}_DISTANCE_ESTIMATE'] == {0: 'UNAVAILABLE', 422: 'EMPTY_SLOT'}
  assert 'SLOT1_DISTANCE' not in enums[0x3D0]  # 0 m can be occupied.


def test_request_and_saturated_radius_choices_do_not_mark_zero_speed_invalid():
  enums = CANDefine('kia_ev4_rx_bus1').dv
  assert enums[0x2F0]['aReqValue'] == {0: 'UNAVAILABLE'}
  assert enums[0x2F0]['VSetDis'] == {255: 'NO_SPEED_VALUE'}
  assert enums[0x110]['TURN_RADIUS_ESTIMATE'] == {-8192: 'LOWER_LIMIT', 8191: 'UPPER_LIMIT'}
  assert 'EGO_SPEED_SIGNED' not in enums[0x110]
