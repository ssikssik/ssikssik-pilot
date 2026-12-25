from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.can.parser import MessageState
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.interfaces import get_torque_params
from opendbc.car.selected_car import get_selected_car_platform

PE = CAR.KIA_K8_HEV_PE
ORIGINAL = CAR.KIA_K8_HEV_1ST_GEN
T = 1_000_000_000


def test_manual_selection():
  assert get_selected_car_platform("Kia K8 Hybrid PE (with HDA II) 2026") == PE
  assert get_selected_car_platform("Kia K8 Hybrid (with HDA II) 2023") == ORIGINAL
  assert PE not in FW_VERSIONS and ORIGINAL in FW_VERSIONS
  assert PE.config.specs == ORIGINAL.config.specs
  assert PE.config.dbc_dict == ORIGINAL.config.dbc_dict
  assert get_torque_params()[PE] == get_torque_params()[ORIGINAL]


@pytest.fixture
def vehicle(monkeypatch):
  params = Mock()
  params.get_int.side_effect = lambda key: 1 if key == "ClusterHud" else 0
  params.get_bool.return_value = False
  params.get.return_value = str({bus: {} for bus in range(8)})
  monkeypatch.setattr(carstate, "Params", lambda: params)
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: params)

  def make(car=PE, hda2=False, pandas=1):
    flags = HyundaiFlags.CANFD | HyundaiFlags.HYBRID
    if hda2:
      flags |= HyundaiFlags.CANFD_HDA2
    cp = structs.CarParams(carFingerprint=car, flags=int(flags), safetyConfigs=[{} for _ in range(pandas)])
    cs = carstate.CarState(cp)
    return cs, cs.get_can_parsers(cp), CANPacker("hyundai_canfd_generated")
  return make


def tick(cs, parsers, *packets):
  for parser in parsers.values():
    parser.update(packets)
  return cs.update(parsers)


def curve(address, path, offset=100, code=611, bus=0):
  word = offset | (path << 13) | (10 << 23) | (code << 33) | (1 << 53)
  return address, word.to_bytes(8, "little"), bus


def test_only_pe_observes_and_no_extra_required_messages(vehicle):
  original, baseline, _ = vehicle(ORIGINAL)
  cs, parsers, packer = vehicle()
  assert original.stock_can is None
  assert not any(p.frame_observers for p in baseline.values())
  assert {bus: p.addresses for bus, p in parsers.items()} == {bus: p.addresses for bus, p in baseline.items()}
  msg = packer.make_can_msg("LIGHT_SENSOR", 0, {"LIGHT_LEVEL": 512, "IS_DARK": 1})
  old = tick(original, baseline, (T, [msg]))
  new = tick(cs, parsers, (T, [msg]))
  assert old.stockAmbientLevel == 0
  assert new.stockAmbientLevel == 512 and new.stockAmbientDark
  for bus, parser in parsers.items():
    assert parser.addresses == baseline[bus].addresses
    assert parser.can_valid == baseline[bus].can_valid
    assert parser.bus_timeout == baseline[bus].bus_timeout


@pytest.mark.parametrize("hda2,pandas", [(False, 1), (True, 1), (False, 2), (True, 2)])
def test_bus_mapping_and_expiry(vehicle, hda2, pandas):
  cs, parsers, packer = vehicle(hda2=hda2, pandas=pandas)
  base = (pandas - 1) * 4
  pt = base + int(hda2)
  msgs = [
    packer.make_can_msg("CCNC_0x162", base + 2, {"FF_DETECT": 5, "FF_DISTANCE": 41.2, "FF_DETECT_ALT": 3,
                                                  "RR_DETECT": 12, "RR_DETECT_LATERAL": 3.1}),
    packer.make_can_msg("ADRV_0x161", base + 2, {"LANELINE_LEFT": 2, "LANELINE_RIGHT": 3}),
    packer.make_can_msg("LIGHT_SENSOR", base, {"LIGHT_LEVEL": 256, "IS_DARK": 1}),
    packer.make_can_msg("BLINKERS", base, {"LEFT_LAMP_ALT": 1, "RIGHT_LAMP": 1}),
    packer.make_can_msg("BRAKE_LIGHT_412", base, {"DISPLAY_STOP_LAMP": 1, "DISPLAY_STOP_LAMP_CONFIRM": 1}),
    curve(0x4DC, 9, bus=pt),
  ]
  wrong = tick(cs, parsers, (T - 1, [(a, d, b + 1) for a, d, b in msgs]))
  assert not wrong.stockDisplayIconMonoTime and not wrong.stockAmbientLevel and not wrong.rearLamps.available
  assert not wrong.stockHudLanes.receivedMonoTime and not wrong.stockNaviSamples
  state = tick(cs, parsers, (T, msgs))
  assert state.stockHudLanes.leftCode == 2 and state.stockHudLanes.rightCode == 3
  assert [(icon.zone, str(icon.kind)) for icon in state.stockDisplayIcons] == [(0, "truck"), (1, "cone"), (5, "motorcycle")]
  assert state.stockDisplayIcons[0].forwardDm == 412 and state.stockDisplayIcons[2].lateralDm == 31
  assert state.rearLamps.available and state.rearLamps.brake and state.rearLamps.leftTurn and state.rearLamps.rightTurn
  assert state.stockAmbientDark and state.stockAmbientLevel == 256
  assert state.stockNaviSamples[0].address == 0x4DC
  held = tick(cs, parsers, (T + 100_000_000, []))
  assert held.stockDisplayIconAgeMs == 100 and not held.stockNaviSamples
  no_icons = tick(cs, parsers, (T + 100_000_001, []))
  assert not no_icons.stockDisplayIconMonoTime and no_icons.stockHudLanes.receivedMonoTime == T
  gone = tick(cs, parsers, (T + 500_000_001, []))
  assert not gone.stockHudLanes.receivedMonoTime and not gone.stockAmbientLevel and not gone.rearLamps.available


def test_startup_handover_shares_one_decode_and_rejects_bad_crc(vehicle, monkeypatch):
  cs, parsers, packer = vehicle()
  cam = parsers[Bus.cam]
  addr = 0x161
  calls = []
  parse = MessageState.parse

  def count(self, ts, data):
    if self.address == addr:
      calls.append(self)
    return parse(self, ts, data)

  monkeypatch.setattr(MessageState, "parse", count)
  first = packer.make_can_msg(addr, 2, {"COUNTER": 1, "LANELINE_LEFT": 2})
  assert tick(cs, parsers, (T, [first])).stockHudLanes.leftCode == 2
  assert addr not in cam.message_states and calls == [cs.stock_can.fallback[addr]]
  cam._add_message(addr)
  second = packer.make_can_msg(addr, 2, {"COUNTER": 2, "LANELINE_LEFT": 3})
  assert tick(cs, parsers, (T + 1, [second])).stockHudLanes.leftCode == 3
  assert addr not in cs.stock_can.fallback
  bad = (addr, bytes([second[1][0] ^ 1]) + second[1][1:], 2)
  state = tick(cs, parsers, (T + 2, [bad]))
  assert state.stockHudLanes.receivedMonoTime == T + 1
  assert calls[1:] == [cam.message_states[addr]] * 2
  assert addr not in cs.stock_can.fallback


def test_lane_quality_saturation_and_stuck_counter(vehicle):
  cs, parsers, packer = vehicle()
  fields = {"LEFT_QUAL": 3, "LEFT_POSITION": -1.7, "RIGHT_QUAL": 1, "RIGHT_POSITION": 1.8,
            "LEFT_HEADING": 511 * 0.000976563, "COUNTER": 1}
  msg = packer.make_can_msg(0x1B5, 0, fields)
  geo = tick(cs, parsers, (T, [msg])).stockLaneGeometry
  assert geo.leftValid and not geo.leftShapeValid and not geo.rightValid
  assert geo.leftPositionM == pytest.approx(-1.7, abs=0.002)
  assert tick(cs, parsers, (T + 150_000_000, [msg])).stockLaneGeometry.receivedMonoTime == T
  assert not tick(cs, parsers, (T + 150_000_001, [msg])).stockLaneGeometry.receivedMonoTime
  fields.update(COUNTER=2, LEFT_HEADING=0, RIGHT_QUAL=2)
  good = packer.make_can_msg(0x1B5, 0, fields)
  geo = tick(cs, parsers, (T + 160_000_000, [good])).stockLaneGeometry
  assert geo.leftShapeValid and geo.rightShapeValid


def test_unconfirmed_brake_and_invalid_light(vehicle):
  cs, parsers, packer = vehicle()
  for level in (255, 1023):
    msgs = [packer.make_can_msg(0x412, 0, {"DISPLAY_STOP_LAMP": 1, "DISPLAY_STOP_LAMP_CONFIRM": 0}),
            packer.make_can_msg(0x41C, 0, {"LIGHT_LEVEL": level, "IS_DARK": 1})]
    state = tick(cs, parsers, (T + level, msgs))
    assert not state.rearLamps.available and not state.rearLamps.brake
    assert not state.stockAmbientLevel and not state.stockAmbientDark


def test_nav_samples_preserve_order_timestamps_and_units(vehicle):
  cs, parsers, packer = vehicle()
  segment = (0x4B9, (99 | (8 << 13) | (2 << 22) | (0x34 << 32)).to_bytes(8, "little"), 0)
  branch = packer.make_can_msg(0x4BF, 0, {"STUB_OFFSET": 55, "STUB_PATH_INDEX": 8, "STUB_TURN_ANGLE": -45,
                                         "STUB_BRANCH_TYPE": 169, "STUB_LANE_FOW": 0x41})
  bump = packer.make_can_msg(0x4BE, 0, {"PROLONG_VALUE": 6, "PROLONG_OFFSET": 25, "PROLONG_PROFILE_TYPE": 16})
  state = tick(cs, parsers, (T, [segment, branch, curve(0x4BA, 8)]),
               (T + 10, [curve(0x4DC, 9), curve(0x4BA, 8, 90, 411), bump]))
  rows = state.stockNaviSamples
  assert [s.address for s in rows] == [0x4B9, 0x4BF, 0x4BA, 0x4DC, 0x4BA, 0x4BE]
  assert [s.receivedMonoTime for s in rows] == [T] * 3 + [T + 10] * 3
  assert (rows[0].routeState, rows[0].roadForm, rows[0].laneCountRaw) == (2, 4, 3)
  assert (rows[1].branchType, rows[1].turnAngleDeg, rows[1].laneCountRaw) == (169, -45, 4)
  assert [(s.offsetM, s.spanM, s.signedRadiusM) for s in rows if s.spanM] == [(100, 20, 380), (100, 20, 380), (90, 20, -380)]
  assert rows[5].speedBump and rows[5].offsetM == 25
  assert not tick(cs, parsers, (T + 20, [])).stockNaviSamples


def test_nav_rejects_invalid_frames_and_bounds_bursts(vehicle):
  cs, parsers, _ = vehicle()
  invalid = [(0x4B9, bytes(8), 0), (0x4B9, b"\xff" * 8, 0), (0x4BF, bytes(7), 0), (0x4BE, bytes(9), 0),
             curve(0x4BA, 9), curve(0x4DC, 8), curve(0x4BA, 8, 2501), curve(0x4BA, 8, code=511)]
  state = tick(cs, parsers, (0, [curve(0x4BA, 8)]), (T - 500_000_001, [curve(0x4DC, 9)]),
               (T + 1, [curve(0x4BA, 8)]), (T, invalid))
  assert not state.stockNaviSamples
  rows = tick(cs, parsers, (T + 1, [curve(0x4BA, 8, i) for i in range(70)])).stockNaviSamples
  assert [s.offsetM for s in rows] == list(range(64))


@pytest.mark.parametrize("power,mode,active", [(0, 8, False), (2, 8, False), (1, 7, False), (1, 8, True), (1, 9, True)])
def test_monitor_switch_keeps_alternate_segment_optional(vehicle, power, mode, active):
  cs, parsers, _ = vehicle()
  pt = parsers[Bus.pt]
  before = set(pt.addresses)
  cs.op_params.get_int.side_effect = lambda k: {"ClusterHud": power, "ClusterHudScreenMode": mode}.get(k, 0)
  cs._refresh_stock_display()
  assert (cs.stock_can.display is not None) == active
  assert (0x4C1 in pt.frame_observers) == active
  assert set(pt.addresses) == before
  assert not tick(cs, parsers, (T, [(0x4C1, bytes.fromhex("1480010015000000"), pt.bus)])).stockNaviSamples
  cs.op_params.get_int.side_effect = lambda k: 0
  cs._refresh_stock_display()
  assert cs.stock_can.display is None and 0x4C1 not in pt.frame_observers


def _monitor(vehicle, hda2=False):
  cs, parsers, packer = vehicle(hda2=hda2)
  cs.op_params.get_int.side_effect = lambda k: {"ClusterHud": 1, "ClusterHudScreenMode": 8}.get(k, 0)
  cs._refresh_stock_display()
  ci = CarInterface.__new__(CarInterface)
  ci.CS, ci.can_parsers, ci.v_ego_cluster_seen = cs, parsers, False
  return ci, packer


def test_monitor_lane_number_separate_from_atc_and_map_only(vehicle):
  ci, packer = _monitor(vehicle)
  cam = ci.can_parsers[Bus.cam]
  cam._add_message("ADRV_0x1ea")

  def read(ts, packed, count=3, speed=12., blink=False):
    frames = [packer.make_can_msg("ADRV_0x1ea", 2, {"SET_ME_FF": packed}),
              packer.make_can_msg("NEW_MSG_4B4", 0, {"MAP_LANE_COUNT": count})]
    for parser in ci.can_parsers.values():
      parser.update([(ts, frames)])
    ret = structs.CarState(canValid=True, vEgo=speed, rightBlinker=blink)
    ci.CS.stock_can.display.publish(ret, ci.can_parsers[Bus.pt], cam, 0., ci.CS.navi_turn, True)
    assert not ret.vehicleNaviLaneCount and not ret.vehicleNaviCurrentLane and not ret.vehicleNaviMappedLaneCount
    return ret.stockDisplayCurrentLane, ret.stockDisplayLaneCount, ret.stockMapLaneCount

  assert read(T, 0xff) == (0, 0, 3)
  for i in range(21):
    pair = read(T + (i + 1) * 50_000_000, 0x23)
  assert pair == (2, 3, 3)
  for i in range(15):
    pair = read(T + (i + 22) * 50_000_000, 0x33, blink=True)
  assert pair == (3, 3, 3)
  assert read(3 * T, 0x23, speed=0.) == (3, 3, 3)
  assert read(3 * T + 1, 0x24, count=4) == (0, 0, 4)


def _fork_frames(bus, *, straight=False, opposite=False):
  def frame(addr, value):
    return addr, value.to_bytes(8, "little"), bus

  selected = 80 | (8 << 13)
  other_road, other_angle = (0x22, 0) if straight else (0x15, -2)
  a, b = (-7, 2) if opposite else (7, other_angle)
  return [
    frame(0x4B9, selected | (1 << 22) | (0x25 << 32)),
    frame(0x4C1, 80 | (9 << 13) | (other_road << 32)),
    frame(0x4BF, selected | (169 << 24) | (1 << 35) | ((a & 255) << 40) | (0x25 << 48)),
    frame(0x4BF, selected | (1 << 21) | (73 << 24) | (1 << 35) | ((b & 255) << 40) | (other_road << 48)),
    curve(0x4BA, 8, 82, 411, bus), curve(0x4BA, 8, 115, 411, bus),
    curve(0x4DC, 9, 82, 611, bus), curve(0x4DC, 9, 115, 611, bus),
  ]


@pytest.mark.parametrize("straight", [False, True])
@pytest.mark.parametrize("hda2", [False, True])
def test_monitor_draws_confirmed_pair_without_turn_command(vehicle, straight, hda2):
  ci, _ = _monitor(vehicle, hda2)
  pt = ci.can_parsers[Bus.pt]
  bus = pt.bus
  live = [(0x4A3, bytes([1]) + bytes(7), bus), (0x4B4, bytes([12]) + bytes(7), bus)]

  def read(time, frames, active=True):
    pt.update([(time, live + frames)])
    ret = structs.CarState(canValid=True, gearShifter="drive", vEgo=22., vehicleNaviTurnSource=2, vehicleNaviTurnInfo=-1,
                           vehicleNaviCurveRouteActive=active, vehicleNaviCurveRouteState=1 if active else 3,
                           vehicleNaviControlledAccessRoad=True)
    ci.CS.stock_can.publish(time, ret)
    ci.CS.stock_can.display.publish(ret, pt, ci.can_parsers[Bus.cam], (time - T) * 20 / T, ci.CS.navi_turn, True)
    assert (ret.vehicleNaviTurnSource, ret.vehicleNaviTurnInfo, ret.vehicleNaviTurnDistance) == (2, -1, 0.)
    assert all(s.address != 0x4C1 for s in ret.stockNaviSamples)
    return ret.stockDisplayFork

  assert not read(T, _fork_frames(bus, straight=straight)).distanceM
  # As in a repeated ADASIS burst, keep the alternate road in the bounded
  # history even when more than 192 selected-road samples are received.
  burst = [curve(0x4BA, 8, 82, 411, bus)] * 50
  for dt in (10, 20, 30, 40):
    assert not read(T + dt * 1_000_000, burst).distanceM
  assert len(ci.CS.stock_can.display.curves) == 4
  assert not read(T + 200_000_000, burst[:1]).distanceM
  assert len(ci.CS.stock_can.display.curves) == 5
  assert not read(T + 500_000_000, []).distanceM
  pair = read(2 * T, [(0x4B9, b"\xff" * 8, bus)])
  assert pair.distanceM == 60 and pair.selectedDeg > pair.otherDeg
  assert list(pair.selectedCurve) == [263] * 10 and list(pair.otherCurve) == [-263] * 10
  assert bool(read(2 * T + 1, [], active=False).distanceM) != straight
  assert not read(2 * T + 2, [(0x4B9, (8 << 13 | 2 << 22).to_bytes(8, "little"), bus)]).distanceM


def test_monitor_existing_turn_only_and_no_explicit_fallback(vehicle):
  ci, packer = _monitor(vehicle)
  pt, cam = ci.can_parsers[Bus.pt], ci.can_parsers[Bus.cam]
  turn = ci.CS.navi_turn
  live = [packer.make_can_msg(0x4A3, pt.bus, {"LinkClass": 5}), packer.make_can_msg(0x4B4, pt.bus, {"POS_OFFSET": 9})]
  for t, frames in [(T, [_fork_frames(pt.bus)[0]]), (T + 1, [packer.make_can_msg(0x4BF, pt.bus, {
      "STUB_PATH_INDEX": 8, "STUB_BRANCH_TYPE": 169, "STUB_TURN_ANGLE": -90, "STUB_ROAD_ATTR": 8, "STUB_OFFSET": 120})]), (2 * T + 1, [])]:
    pt.update([(t, live + frames)])
    command = turn.update(pt, 0., hda_fresh=True, link_class=5)
    state = structs.CarState(canValid=True, gearShifter="drive", vEgo=15., vehicleNaviTurnSource=2, vehicleNaviTurnInfo=-1)
    ci.CS.stock_can.publish(t, state)
    if command is not None:
      state.vehicleNaviTurnInfo, state.vehicleNaviTurnDistance = command
    ci.CS.stock_can.display.publish(state, pt, cam, 0., turn, True)
  assert command == (1, 120.)
  assert state.vehicleNaviTurnAngle == -90
  turn.explicit_tbt_seen = True
  state.vehicleNaviTurnAngle = 0.
  ci.CS.stock_can.display.publish(state, pt, cam, 0., turn, True)
  assert not state.vehicleNaviTurnAngle and (state.vehicleNaviTurnInfo, state.vehicleNaviTurnDistance) == command


@pytest.mark.parametrize("fault", ["reverse_time", "missing_position", "invalid_position", "missing_signal", "stale_hda",
                                   "wrong_dlc", "timeout", "explicit", "reverse", "overflow", "conflict"])
def test_monitor_discards_bad_inputs_without_retaining_a_fork(vehicle, fault):
  ci, _ = _monitor(vehicle)
  pt, cam = ci.can_parsers[Bus.pt], ci.can_parsers[Bus.cam]
  live = [(0x4A3, bytes([1]) + bytes(7), pt.bus), (0x4B4, bytes([12]) + bytes(7), pt.bus)]
  observer = ci.CS.stock_can.display

  def read(ts, frames, bad=False):
    pt.update([(ts, frames)])
    if bad and fault == "missing_signal":
      pt.vl["NEW_MSG_4B4"].pop("POS_OFFSET")
    state = structs.CarState(canValid=True, canTimeout=bad and fault == "timeout", vEgo=20., vehicleNaviTurnInfo=-1,
                             gearShifter="reverse" if bad and fault == "reverse" else "drive",
                             vehicleNaviTurnSource=1 if bad and fault == "explicit" else 2,
                             vehicleNaviCurveRouteState=1, vehicleNaviCurveRouteActive=True)
    ci.CS.stock_can.publish(ts, state)
    observer.publish(state, pt, cam, 0., ci.CS.navi_turn, True)
    return state.stockDisplayFork.distanceM

  assert not read(T, live + _fork_frames(pt.bus))
  assert read(2 * T, live) == 80.
  stamp, frames = 2 * T + T // 10, live
  if fault == "reverse_time":
    stamp = T
  elif fault == "missing_position":
    read(3 * T, live[:1])
    stamp, frames = 3 * T + 1, live[:1]
  elif fault == "invalid_position":
    frames = live[:1] + [(0x4B4, b"\xff" * 8, pt.bus)]
  elif fault == "stale_hda":
    read(3 * T, live[1:])
    read(4 * T, live[1:])
    stamp, frames = 4 * T + 1, live[1:]
  elif fault == "wrong_dlc":
    frames = live + [(0x4C1, bytes(7), pt.bus)]
  elif fault == "overflow":
    frames = live + [_fork_frames(pt.bus)[1]] * 65
  elif fault == "conflict":
    frames = live + _fork_frames(pt.bus, opposite=True)
  assert not read(stamp, frames, bad=True)
  assert not read(stamp + 1, live)

def test_hud_master_gate_detaches_and_forgets_samples(vehicle):
  cs, parsers, packer = vehicle()
  cs.op_params.get_int.side_effect = lambda k: {"ClusterHud": 1, "ClusterHudScreenMode": 8}.get(k, 0)
  cs._refresh_stock_display()
  light = packer.make_can_msg("LIGHT_SENSOR", 0, {"LIGHT_LEVEL": 500})
  assert tick(cs, parsers, (T, [light])).stockAmbientLevel == 500
  required = {bus: set(p.addresses) for bus, p in parsers.items()}
  cs.op_params.get.return_value = b"0"
  cs._refresh_stock_display()
  assert not any(p.frame_observers or p.frame_rejections for p in parsers.values())
  assert not tick(cs, parsers, (T + 1, [light])).stockAmbientLevel
  cs.op_params.get.return_value = b"1"
  cs._refresh_stock_display()
  assert not tick(cs, parsers, (T + 2, [])).stockAmbientLevel
  assert tick(cs, parsers, (T + 3, [light])).stockAmbientLevel == 500
  assert required == {bus: set(p.addresses) for bus, p in parsers.items()}
