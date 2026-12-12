"""EV4 bus 0 navigation records. Keep shared parser aliases and EV4 RX decoding in sync."""
import pytest

from opendbc.can import CANParser


@pytest.mark.parametrize('address,offset,raw,expected', [
  (0x241, 16, (1 << 29, 3 << 29), (45, 135)),
  (0x418, 8, (35123456, 127654321), (35.123456, 127.654321)),
  (0x241, 16, (0, 0), (0, 0)),
])
def test_position_copies(address, offset, raw, expected):
  parser = CANParser('kia_ev4_rx_bus0', [(address, 0)], 0)
  data = bytearray(32)
  data[offset:offset + 8] = b''.join(v.to_bytes(4, 'little') for v in raw)
  parser.update([(1_000_000_000, [(address, bytes(data), 0)])])
  values = parser.vl[address]
  assert (values['LATITUDE'], values['LONGITUDE']) == pytest.approx(expected, abs=1e-7)


@pytest.mark.parametrize('address,kind,length,byte,shift', [
  (0x093, 'PROLONG', 24, 15, 3),
  (0x094, 'PROSHORT', 32, 15, 2),
  (0x098, 'PROSHORT', 16, 15, 2),
  (0x099, 'SEGMENT', 24, 13, 5),
  (0x09A, 'STUB', 24, 15, 0),
  (0x363, 'POS', 16, 10, 2),
])
def test_record_counter_wrap(address, kind, length, byte, shift):
  rx = CANParser('kia_ev4_rx_bus0', [(address, 0)], 0)
  shared = CANParser('hyundai_canfd_generated', [(address, 0)], 0)
  field = f'{kind}_CYCLIC_COUNTER'
  for tick, value in enumerate((2, 3, 0, 1), start=1):
    data = bytearray(length)
    data[10] = 1  # Path 8 for POSITION. Bit 82 belongs to its record counter.
    if address == 0x363:
      data[14] = 3 << 2
    data[byte] |= value << shift
    frame = [(tick * 100_000_000, [(address, bytes(data), 0)])]
    rx.update(frame)
    shared.update(frame)
    assert rx.vl[address][field] == value
    assert shared.vl[address][field if address == 0x099 else 'EV4_' + field] == value
    if address == 0x363:
      assert shared.vl[address]['EV4_MAP_LANE_COUNT'] == shared.vl[address]['MAP_LANE_COUNT'] == 3
      assert shared.vl[address]['POS_PATH_INDEX_RAW'] == rx.vl[address]['POS_PATH_INDEX_RAW'] == 8


@pytest.mark.parametrize('dbc', ['kia_ev4_rx_bus0', 'hyundai_canfd_generated'])
def test_logged_second_road_records(dbc):
  parser = CANParser(dbc, [(0x099, 0), (0x09A, 0)], 0)
  # Independent frames with an all-FF first slot.
  parser.update([(1_000_000_000, [
    (0x099, bytes.fromhex('8f3ea6ffffffffffffffffffffffffffc62739391710fcff'), 0),
    (0x09A, bytes.fromhex('3ef85effffffffffffffffffffffffffc52739a9a10625e2'), 0),
  ])])
  seg, stub = parser.vl[0x099], parser.vl[0x09A]
  assert seg['SEGMENT_OFFSET'] == stub['STUB_OFFSET'] == 8191
  assert seg['SEGMENT_PATH_INDEX_2'] == stub['STUB_PATH_INDEX_2'] == 9
  assert seg['SEGMENT_OFFSET_2'] == 1990
  assert stub['STUB_OFFSET_2'] == 1989
  assert seg['SEGMENT_FUNCTIONAL_ROAD_CLASS_2'] == stub['STUB_ROAD_CLASS_RAW_2'] == 1
  assert seg['SEGMENT_CALCULATED_ROUTE_2'] == stub['STUB_ROUTE_FLAG_2'] == 0
  assert (seg['SEGMENT_FOW_2'], seg['SEGMENT_LANE_COUNT_2'], seg['SEGMENT_CYCLIC_COUNTER_2']) == (7, 1, 0)
  assert (stub['STUB_FOW_2'], stub['STUB_LANE_COUNT_RAW_2'], stub['STUB_CYCLIC_COUNTER_2']) == (5, 2, 2)


def test_logged_tbt_copy_is_distinct_from_next_distance():
  parser = CANParser('hyundai_canfd_generated', [(0x2A3, 0)], 0, dbc_overlay='hyundai_canfd_navi_tbt_24')
  data = bytes.fromhex('7d39620000000000b20000003800f1303116380003000000')
  assert parser.update([(1_000_000_000, [(0x2A3, data, 0)])]) == {0x2A3}
  tbt = parser.vl[0x2A3]
  assert tbt['TBT_DISTANCE_TURN_POINT_COPY'] == tbt['TBT_DISTANCE_TURN_POINT'] == 56
  assert (tbt['TBT_SCALE_COPY'], tbt['TBT_DIST_DECIMAL_COPY']) == (1, 3)
  assert (tbt['TBT_NEXT_DISTANCE'], tbt['TBT_NEXT_SCALE'], tbt['TBT_NEXT_DIST_DECIMAL']) == (3, 1, 6)
