"""Unit tests for EV4 passive CRC16-validated driving signals and CarState integration."""
import struct
from unittest.mock import Mock

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai import carcontroller, carstate, hyundaicanfd, interface, radar_interface
from opendbc.car.hyundai.ev4_driving_signals import (
  Ev4DrivingSignals,
  FAST_MAX_AGE_NS,
  LANE_HEADING_UNAVAILABLE,
  MED_MAX_AGE_NS,
  SLOW_MAX_AGE_NS,
  ev4_corner_track_id,
  ev4_virtual_gear_override,
)
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import CAR, DBC


def signed_frame(addr: int, data: bytearray | bytes, bus: int = 0) -> tuple[int, bytes, int]:
  buf = bytearray(data)
  crc = hkg_can_fd_checksum(addr, None, buf)
  buf[0:2] = crc.to_bytes(2, "little")
  return addr, bytes(buf), bus


def _ev4_interface(monkeypatch):
  params = Mock()
  params.get_int.side_effect = lambda k: int(k in ("HyundaiCameraSCC", "CanfdHDA2"))
  params.get_bool.side_effect = lambda k: k == "ControlsReady"
  fp = gen_empty_fingerprint()
  fp[0] = {0x035: 32, 0x060: 32, 0x0A0: 24, 0x0EA: 24, 0x10B: 16, 0x125: 16, 0x175: 24, 0x1AA: 16, 0x363: 16, 0x364: 16}
  fp[1] = {0x360: 32, 0x380: 24}
  fp[2] = {0x1A0: 32, 0x1BA: 24, 0x1E0: 16, 0x1EA: 32}
  params.get.side_effect = lambda k: repr(fp) if k == "FingerPrints" else None
  for module in (carcontroller, carstate, hyundaicanfd, interface, radar_interface):
    monkeypatch.setattr(module, "Params", lambda: params)
  cp = interface.CarInterface.get_params(CAR.KIA_EV4, fp, [], False, False, False)
  return interface.CarInterface(cp)


def test_ev4_corner_track_id_decoding():
  assert ev4_corner_track_id(b"") is None
  assert ev4_corner_track_id(bytes(24)) is None
  empty = bytearray(32)
  assert ev4_corner_track_id(bytes(empty)) is None
  for tid in (1, 0x91, 0x9E, 255):
    buf = bytearray(32)
    buf[5] = tid
    buf[6] = 0x0F  # motion state bits must never affect track_id
    assert ev4_corner_track_id(bytes(buf)) == tid


def test_ev4_virtual_gear_override_vgs_and_park_init():
  # Normal D with no VGS
  normal = bytearray(32)
  normal[4], normal[24], normal[31] = 5, 5, 0
  assert ev4_virtual_gear_override(bytes(normal), 5) == (5, 0)

  # VGS stages 1..6: byte 24 becomes 12 (raw_gear 4), SHIFT_POSITION stays 5
  for step in range(1, 7):
    vgs = bytearray(32)
    vgs[4], vgs[24], vgs[31] = 5, 12, step
    assert ev4_virtual_gear_override(bytes(vgs), 4) == (5, step)

  # Malformed/non-D VGS must NOT override gear to D
  bad_shift = bytearray(32)
  bad_shift[4], bad_shift[24], bad_shift[31] = 7, 12, 3  # Reverse shift
  assert ev4_virtual_gear_override(bytes(bad_shift), 4) == (4, 0)

  bad_step = bytearray(32)
  bad_step[4], bad_step[24], bad_step[31] = 5, 12, 7  # Invalid vgear 7
  assert ev4_virtual_gear_override(bytes(bad_step), 4) == (4, 0)

  zero_step = bytearray(32)
  zero_step[4], zero_step[24], zero_step[31] = 5, 12, 0
  assert ev4_virtual_gear_override(bytes(zero_step), 4) == (4, 0)

  # Park init (byte 24 == 9, shift == 0, vgear == 0)
  pinit = bytearray(32)
  pinit[4], pinit[24], pinit[31] = 0, 9, 0
  assert ev4_virtual_gear_override(bytes(pinit), 1) == (0, 0)

  # Short buffer leaves gear untouched
  assert ev4_virtual_gear_override(bytes(16), 4) == (4, 0)


def test_crc_bus_dlc_and_freshness_gating():
  rx = Ev4DrivingSignals()
  t0 = 10_000_000_000

  # Bad CRC rejected
  bad = bytearray(32)
  bad[10] = 160
  rx.update([(t0, [(0x235, bytes(bad), 0)])])
  ret = structs.CarState()
  rx.publish(t0, ret, 0.0)
  assert not ret.ev4Telemetry.bmsSocValid

  # Wrong bus (bus 2 instead of bus 0) and wrong DLC (24 instead of 32) rejected
  good_235 = bytearray(32)
  good_235[10] = 160  # 80.0%
  rx.update([(t0, [
    signed_frame(0x235, good_235, bus=2),
    (0x235, signed_frame(0x235, good_235, bus=0)[1][:24], 0),
  ])])
  ret = structs.CarState()
  rx.publish(t0, ret, 0.0)
  assert not ret.ev4Telemetry.bmsSocValid

  # Valid frame accepted and expires after MED_MAX_AGE_NS
  rx.update([(t0, [signed_frame(0x235, good_235, bus=0)])])
  ret = structs.CarState()
  rx.publish(t0 + MED_MAX_AGE_NS, ret, 0.0)
  assert ret.ev4Telemetry.bmsSocValid and ret.ev4Telemetry.bmsSocPct == pytest.approx(80.0)

  ret_stale = structs.CarState()
  rx.publish(t0 + MED_MAX_AGE_NS + 1, ret_stale, 0.0)
  assert not ret_stale.ev4Telemetry.bmsSocValid


def test_esc_off_requires_all_three_indicators_and_excludes_limited():
  rx = Ev4DrivingSignals()
  t0 = 5_000_000_000

  def send_060(t, tsc, off_flag, off_status):
    d = bytearray(32)
    d[5] = ((tsc & 7) << 2) | ((off_flag & 1) << 5)
    d[9] = off_status & 3
    rx.update([(t, [signed_frame(0x060, d, 0)])])

  # Normal ESC On (0, 0, 0)
  send_060(t0, 0, 0, 0)
  assert not rx.esp_disabled(t0)

  # ESC Limited / Traction Off (tsc=5, off_flag=0, off_status=0) -> NOT disabled
  send_060(t0 + 20_000_000, 5, 0, 0)
  assert not rx.esp_disabled(t0 + 20_000_000)

  # Partial mismatch -> NOT disabled
  send_060(t0 + 40_000_000, 1, 1, 0)
  assert not rx.esp_disabled(t0 + 40_000_000)

  # Full ESC Off (tsc=1, off_flag=1, off_status=1) -> disabled until stale
  send_060(t0 + 60_000_000, 1, 1, 1)
  assert rx.esp_disabled(t0 + 60_000_000)
  assert rx.esp_disabled(t0 + 60_000_000 + FAST_MAX_AGE_NS)
  assert not rx.esp_disabled(t0 + 60_000_000 + FAST_MAX_AGE_NS + 1)


def test_epb_states_and_conservative_engagement():
  rx = Ev4DrivingSignals()
  t0 = 5_000_000_000

  def send_1f0(t, state, applied):
    d = bytearray(16)
    d[3] = applied & 1
    d[6] = (state & 7) << 2
    rx.update([(t, [signed_frame(0x1F0, d, 0)])])

  send_1f0(t0, 1, 0)  # Released
  assert not rx.epb_engaged(t0)
  assert rx.epb_state(t0) == (1, 0)

  send_1f0(t0 + 20_000_000, 2, 0)  # Applied without confirm bit -> not engaged
  assert not rx.epb_engaged(t0 + 20_000_000)

  send_1f0(t0 + 40_000_000, 2, 1)  # Applied + confirm bit -> engaged
  assert rx.epb_engaged(t0 + 40_000_000)

  send_1f0(t0 + 60_000_000, 3, 0)  # Applying -> engaged
  assert rx.epb_engaged(t0 + 60_000_000)

  send_1f0(t0 + 80_000_000, 4, 0)  # Releasing -> not engaged
  assert not rx.epb_engaged(t0 + 80_000_000)

  send_1f0(t0 + 100_000_000, 0, 1)  # Invalid state 0 -> rejected
  assert rx.epb_state(t0 + 100_000_000) is None
  assert not rx.epb_engaged(t0 + 100_000_000)


def test_map_road_state_boot_rejection_and_speed_codes():
  rx = Ev4DrivingSignals()
  t0 = 10_000_000_000

  def send_363(t, pos_off, pos_path, pos_avg, frc, fow, spc):
    u = ((pos_off & 0x1FFF) << 64) | ((pos_path & 0x1F) << 77) | ((pos_avg & 0x1FF) << 85)
    u |= ((frc & 7) << 107) | ((fow & 0xF) << 110) | ((spc & 0x1F) << 118)
    rx.update([(t, [signed_frame(0x363, bytearray(u.to_bytes(16, "little")), 0)])])

  # Boot/inactive frames must return None even if frc==1
  send_363(t0, 100, 0, 0, 1, 2, 21)
  assert rx.map_road_state(t0) is None
  send_363(t0 + 10_000_000, 8191, 8, 0, 1, 2, 21)
  assert rx.map_road_state(t0 + 10_000_000) is None
  send_363(t0 + 20_000_000, 100, 8, 510, 1, 2, 21)
  assert rx.map_road_state(t0 + 20_000_000) is None

  # Valid active frame: spc=21 -> (21-1)*5 = 100 km/h
  send_363(t0 + 30_000_000, 500, 8, 0, 1, 2, 21)
  assert rx.map_road_state(t0 + 30_000_000) == (1, 2, 100)

  # Unmapped/invalid speed code (e.g. 0 or 25) -> speed_kph=0, frc/fow still valid
  send_363(t0 + 40_000_000, 500, 8, 0, 2, 3, 25)
  assert rx.map_road_state(t0 + 40_000_000) == (2, 3, 0)


def test_full_telemetry_publish_and_sentinels():
  rx = Ev4DrivingSignals()
  t0 = 20_000_000_000
  frames = []

  # 0x235: BMS SoC 72.5%, phase=2 (charging), pack V=350.0V
  d235 = bytearray(32)
  d235[10] = 145
  d235[12] = 2 << 2
  d235[13:15] = (3500).to_bytes(2, "little")
  frames.append(signed_frame(0x235, d235, 0))

  # 0x2FA: Display SoC 75.0%, Pack Current -100.0A (charging -> -35.0 kW), Cell 3.60..3.64V, Temp 18..20C, LV 13.8V
  d2fa = bytearray(32)
  d2fa[6], d2fa[7] = 180, 182
  struct.pack_into("<h", d2fa, 8, -1000)
  struct.pack_into("<bb", d2fa, 10, 18, 20)
  d2fa[14] = 138
  d2fa[15] = 150
  frames.append(signed_frame(0x2FA, d2fa, 0))

  # 0x360 bus 0: Fine battery temp 18.5..20.2C (overrides coarse 0x2FA)
  d360 = bytearray(32)
  struct.pack_into("<hh", d360, 6, 185, 202)
  frames.append(signed_frame(0x360, d360, 0))

  # 0x4FA: Throughput 420 kWh
  d4fa = bytearray(32)
  d4fa[3:5] = (42).to_bytes(2, "little")
  frames.append(signed_frame(0x4FA, d4fa, 0))

  # 0x2B5: DTE 320km, mode 3, consumption 16.5 kWh/100km, efficiency 12.4 (clipped)
  d2b5 = bytearray(32)
  d2b5[8:10] = (320).to_bytes(2, "little")
  d2b5[13:15] = (3 << 2).to_bytes(2, "little")
  d2b5[27] = 33
  d2b5[28] = 124
  frames.append(signed_frame(0x2B5, d2b5, 0))

  # 0x1FA: overspeed active
  d1fa = bytearray(32)
  d1fa[15] = 1 << 4
  frames.append(signed_frame(0x1FA, d1fa, 0))

  # 0x41C: illumination 420
  d41c = bytearray(16)
  d41c[14:16] = (420 << 6).to_bytes(2, "little")
  frames.append(signed_frame(0x41C, d41c, 0))

  # 0x2B0: outdoor temp 12.5C -> raw (12.5+40)*2 = 105
  d2b0 = bytearray(32)
  d2b0[10] = 105
  frames.append(signed_frame(0x2B0, d2b0, 0))

  # 0x357: fine LV 14.321V (overrides coarse 0x2FA)
  d357 = bytearray(32)
  d357[16:18] = (14321).to_bytes(2, "little")
  frames.append(signed_frame(0x357, d357, 0))

  # 0x33A: charging state 1, 350.0V, 100.0A, 35 kW, limit 150.0A
  d33a = bytearray(32)
  d33a[5:7] = (1500).to_bytes(2, "little")
  d33a[8:10] = (3500).to_bytes(2, "little")
  d33a[10:12] = (1000).to_bytes(2, "little")
  d33a[21:24] = (1 | (35 << 7)).to_bytes(3, "little")
  frames.append(signed_frame(0x33A, d33a, 0))

  # 0x1F5: charge time remaining 45 min
  d1f5 = bytearray(32)
  d1f5[21:23] = (45).to_bytes(2, "little")
  frames.append(signed_frame(0x1F5, d1f5, 0))

  # 0x035: shift D(5), vgear 3, front -12.5 Nm, rear +45.0 Nm, rpm 2400
  d035 = bytearray(32)
  d035[4] = 5
  d035[12:14] = (-125 & 0x3FFF).to_bytes(2, "little")
  d035[14:16] = (450 & 0x3FFF).to_bytes(2, "little")
  struct.pack_into("<h", d035, 28, 2400)
  d035[31] = 3
  frames.append(signed_frame(0x035, d035, 0))

  # 0x04A: roll rate 0.0 deg/s (32768), vert accel ~1.0g (40613)
  d04a = bytearray(32)
  d04a[24:26] = (32768).to_bytes(2, "little")
  d04a[26:28] = (40613).to_bytes(2, "little")
  frames.append(signed_frame(0x04A, d04a, 0))

  # Bus 1 0x360: left=-1.75m (2825), right=+1.75m (3175), valid headings (2047)
  b1_360 = bytearray(32)
  b1_360[3:5] = (2825).to_bytes(2, "little")
  b1_360[5:7] = (3175).to_bytes(2, "little")
  b1_360[8:10] = (2047).to_bytes(2, "little")
  b1_360[12:14] = (2047).to_bytes(2, "little")
  b1_360[16:20] = (127943).to_bytes(4, "little")
  b1_360[20:24] = (127943).to_bytes(4, "little")
  frames.append(signed_frame(0x360, b1_360, 1))

  # Bus 1 0x361: left outer -5.2m (2480), right outer unavailable (hdg=4094)
  b1_361 = bytearray(32)
  b1_361[3:5] = (2480).to_bytes(2, "little")
  b1_361[8:10] = (2047).to_bytes(2, "little")
  b1_361[12:14] = (LANE_HEADING_UNAVAILABLE).to_bytes(2, "little")
  frames.append(signed_frame(0x361, b1_361, 1))

  # Bus 1 0x362: left range 2.0..65.0m, right range invalid (end <= start)
  b1_362 = bytearray(32)
  b1_362[10:12] = (650).to_bytes(2, "little")
  b1_362[14:16] = (200).to_bytes(2, "little")
  b1_362[12:14] = (100).to_bytes(2, "little")
  b1_362[16:18] = (200).to_bytes(2, "little")
  frames.append(signed_frame(0x362, b1_362, 1))

  # Bus 1 0x363 (left edge -3.5m, 0..45m) and 0x364 (right edge +4.0m, 0..50m)
  b1_363 = bytearray(32)
  b1_363[7] = 1
  b1_363[10:12] = (0).to_bytes(2, "little")
  b1_363[12:14] = (9000).to_bytes(2, "little")
  b1_363[24:26] = (2047).to_bytes(2, "little")
  b1_363[28:30] = (2650).to_bytes(2, "little")
  frames.append(signed_frame(0x363, b1_363, 1))

  b1_364 = bytearray(32)
  b1_364[7] = 2
  b1_364[10:12] = (0).to_bytes(2, "little")
  b1_364[12:14] = (10000).to_bytes(2, "little")
  b1_364[24:26] = (2047).to_bytes(2, "little")
  b1_364[28:30] = (3400).to_bytes(2, "little")
  frames.append(signed_frame(0x364, b1_364, 1))

  rx.update([(t0, frames)])
  ret = structs.CarState()
  rx.publish(t0, ret, v_ego_raw=0.0)

  assert ret.fuelGauge == pytest.approx(0.75)
  assert ret.charging is True
  assert ret.stockLaneGeometry.receivedMonoTime == t0
  assert ret.stockLaneGeometry.leftValid and ret.stockLaneGeometry.rightValid
  assert ret.stockLaneGeometry.leftPositionM == pytest.approx(-1.75, abs=1e-3)
  assert ret.stockLaneGeometry.rightPositionM == pytest.approx(1.75, abs=1e-3)

  t = ret.ev4Telemetry
  assert t.displaySocValid and t.displaySocPct == pytest.approx(75.0)
  assert t.bmsSocValid and t.bmsSocPct == pytest.approx(72.5)
  assert t.packVoltageValid and t.packVoltageV == pytest.approx(350.0)
  assert t.packCurrentValid and t.packCurrentA == pytest.approx(-100.0)
  assert t.packPowerValid and t.packPowerKw == pytest.approx(-35.0)
  assert t.cellVoltageValid and t.cellVoltageMinV == pytest.approx(3.60) and t.cellVoltageMaxV == pytest.approx(3.64)
  assert t.batteryTempValid and t.batteryTempMinC == pytest.approx(18.5) and t.batteryTempMaxC == pytest.approx(20.2)
  assert t.packThroughputValid and t.packThroughputKwh == pytest.approx(420.0)
  assert t.dteRangeValid and t.dteRangeKm == 320
  assert t.consumptionValid and t.consumptionKwhPer100km == pytest.approx(16.5) and not t.consumptionClipped
  assert t.efficiencyValid and t.efficiencyKmPerKwh == pytest.approx(12.4) and t.efficiencyClipped
  assert t.powerIndicatorMode == 3
  assert t.clusterOverspeedActive is True
  assert t.illuminationValid and t.illuminationLevelRaw == 420
  assert t.outdoorTempValid and t.outdoorTempC == pytest.approx(12.5)
  assert t.lowVoltageValid and t.lowVoltageV == pytest.approx(14.321)
  assert t.chargePhase == 2
  assert t.chargingState == 1 and t.chargingMetricsValid
  assert t.chargingVoltageV == pytest.approx(350.0) and t.chargingCurrentA == pytest.approx(100.0)
  assert t.chargingPowerKw == pytest.approx(35.0) and t.chargingCurrentLimitA == pytest.approx(150.0)
  assert t.chargeTimeRemainingValid and t.chargeTimeRemainingMin == 45
  assert t.shiftPositionValid and t.shiftPosition == 5 and t.virtualGear == 3
  assert t.motorTorqueValid and t.motorFrontTorqueEstNm == pytest.approx(-12.5) and t.motorRearTorqueEstNm == pytest.approx(45.0)
  assert t.powertrainRpm == 2400
  assert t.imuAuxValid and t.rollRateDegS == pytest.approx(0.0, abs=1e-3) and t.verticalAccelG == pytest.approx(1.0, abs=1e-3)
  assert t.leftBoundaryValid and t.leftBoundaryOffsetM == pytest.approx(-5.2, abs=1e-3) and not t.rightBoundaryValid
  assert t.leftLaneRangeValid and t.leftLaneStartM == pytest.approx(20.0) and t.leftLaneEndM == pytest.approx(65.0)
  assert not t.rightLaneRangeValid
  assert t.leftRoadEdgeValid and t.leftRoadEdgeOffsetM == pytest.approx(-3.5, abs=1e-3) and t.leftRoadEdgeEndM == pytest.approx(45.0)
  assert t.rightRoadEdgeValid and t.rightRoadEdgeOffsetM == pytest.approx(4.0, abs=1e-3) and t.rightRoadEdgeEndM == pytest.approx(50.0)

  # While moving (v_ego_raw >= 0.5), charging flag must NOT assert even if chargePhase == 2
  ret_moving = structs.CarState()
  rx.publish(t0, ret_moving, v_ego_raw=2.0)
  assert ret_moving.charging is False

  # 0x4FA stays valid up to SLOW_MAX_AGE_NS
  ret_slow = structs.CarState()
  rx.publish(t0 + SLOW_MAX_AGE_NS, ret_slow, v_ego_raw=0.0)
  assert ret_slow.ev4Telemetry.packThroughputValid
  assert not ret_slow.ev4Telemetry.displaySocValid


def test_sentinels_rejected_cleanly():
  rx = Ev4DrivingSignals()
  t0 = 30_000_000_000

  # 0x33A upper bits set on voltage word, power=511, limit=3500
  d33a = bytearray(32)
  d33a[5:7] = (3500).to_bytes(2, "little")
  d33a[8:10] = (0x1000 | 3500).to_bytes(2, "little")
  d33a[10:12] = (1000).to_bytes(2, "little")
  d33a[21:24] = (1 | (511 << 7)).to_bytes(3, "little")

  # 0x2B0 raw 0 and 255 rejected; 0x2B5 DTE=1023, cons=255 rejected; 0x1F5 65535 rejected
  d2b0 = bytearray(32)
  d2b0[10] = 255
  d2b5 = bytearray(32)
  d2b5[8:10] = (1023).to_bytes(2, "little")
  d2b5[27] = 255
  d2b5[28] = 255
  d1f5 = bytearray(32)
  d1f5[21:23] = (65535).to_bytes(2, "little")
  d4fa = bytearray(32)
  d4fa[3:5] = (65535).to_bytes(2, "little")
  d04a = bytearray(32)  # zeros -> roll=0, vert=0 rejected
  d2fa = bytearray(32)
  d2fa[6], d2fa[7] = 255, 255
  struct.pack_into("<h", d2fa, 8, -32768)

  rx.update([(t0, [
    signed_frame(0x33A, d33a, 0),
    signed_frame(0x2B0, d2b0, 0),
    signed_frame(0x2B5, d2b5, 0),
    signed_frame(0x1F5, d1f5, 0),
    signed_frame(0x4FA, d4fa, 0),
    signed_frame(0x04A, d04a, 0),
    signed_frame(0x2FA, d2fa, 0),
  ])])
  ret = structs.CarState()
  rx.publish(t0, ret, 0.0)
  t = ret.ev4Telemetry
  assert not t.chargingMetricsValid
  assert not t.outdoorTempValid
  assert not t.dteRangeValid and not t.consumptionValid and not t.efficiencyValid
  assert not t.chargeTimeRemainingValid
  assert not t.packThroughputValid
  assert not t.imuAuxValid
  assert not t.cellVoltageValid and not t.packCurrentValid


def test_carstate_end_to_end_vgs_esc_epb_map_and_telemetry(monkeypatch):
  ci = _ev4_interface(monkeypatch)
  packer = CANPacker(DBC[CAR.KIA_EV4][Bus.pt])
  t0 = 1_000_000_000

  def build_frames(cnt):
    vgs_035 = bytearray(32)
    vgs_035[2] = cnt & 0xFF
    vgs_035[4] = 5   # SHIFT_POSITION = D
    vgs_035[24] = 12  # VGS gear code (12 & 7 == 4, unmapped without EV4 override)
    vgs_035[31] = 4   # VIRTUAL_GEAR = 4

    esc_060 = bytearray(32)
    esc_060[2] = cnt & 0xFF
    esc_060[5] = (1 << 2) | (1 << 5)
    esc_060[9] = 1

    epb_1f0 = bytearray(16)
    epb_1f0[6] = 3 << 2  # Applying

    soc_2fa = bytearray(32)
    soc_2fa[15] = 164  # 82.0%

    u363 = (120 << 64) | (8 << 77) | (0 << 85) | (1 << 107) | (2 << 110) | (21 << 118)
    pos_363 = bytearray(u363.to_bytes(16, "little"))

    return [
      signed_frame(0x035, vgs_035, 0),
      signed_frame(0x060, esc_060, 0),
      signed_frame(0x1F0, epb_1f0, 0),
      signed_frame(0x2FA, soc_2fa, 0),
      signed_frame(0x363, pos_363, 0),
      packer.make_can_msg("CANFD_HDA_INFO_364", 0, {"LinkClass": 5, "SPEED_LIMIT": 0}),
      packer.make_can_msg("WHEEL_SPEEDS", 0, {"WHEEL_SPEED_1": 60, "WHEEL_SPEED_2": 60, "WHEEL_SPEED_3": 60, "WHEEL_SPEED_4": 60}),
      packer.make_can_msg("CRUISE_BUTTONS_ALT", 0, {"DISTANCE_UNIT": 0, "CLU_SPEED": 60}),
      packer.make_can_msg("TCS", 0, {"ESC_PrkBrkActvSta": 0}),
      packer.make_can_msg("MDPS", 0, {"STEERING_ANGLE_2": 0}),
      packer.make_can_msg("STEERING_SENSORS", 0, {"STEERING_ANGLE": 0}),
    ]

  # Run past CarState's 125-frame dynamic registration window (1.25 s at 100 Hz)
  # so ACCELERATOR, CANFD_HDA_INFO_364, and CANFD_NAVI_POSITION_363 register live.
  ret = None
  for k in range(130):
    ret = ci.update([(t0 + k * 10_000_000, build_frames(k + 1))])
  assert ret.gearShifter == structs.CarState.GearShifter.drive
  assert ret.gearStep == 4
  assert ret.espDisabled is True
  assert ret.parkingBrake is True
  assert ret.fuelGauge == pytest.approx(0.82)
  assert ret.vehicleNaviRoadLimit == pytest.approx(100.0)
  assert ret.vehicleNaviControlledAccessRoad is True
  assert ret.vehicleNaviExpresswayMainline is True
  assert ret.ev4Telemetry.virtualGear == 4
  assert ret.ev4Telemetry.mapRoadValid and ret.ev4Telemetry.mapSpeedLimitKph == 100
