"""Passive CRC16-validated EV4 driving signals and telemetry receiver.

Observes raw CAN packets directly (bus 0 ECAN and bus 1 ACAN) without touching
CANParser's required messages, bus timeouts, or CAN validity. Every frame is
gated by exact physical bus, exact DLC, Hyundai CAN-FD CRC16 checksum,
freshness timeout, and documented EV4 sentinel/invalid-code checks.
"""
import struct
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

FAST_MAX_AGE_NS = 150_000_000
MED_MAX_AGE_NS = 600_000_000
SLOW_MAX_AGE_NS = 2_500_000_000
PACK_POWER_SKEW_NS = 300_000_000

VALID_SHIFT_POSITIONS = (0, 5, 6, 7)
VALID_MAP_SPEED_CODES = (7, 9, 11, 13, 15, 17, 19, 21, 23)
LANE_HEADING_UNAVAILABLE = 4094

_BUS0_LENGTHS = {
  0x035: 32,
  0x04A: 32,
  0x060: 32,
  0x1F0: 16,
  0x1F5: 32,
  0x1FA: 32,
  0x235: 32,
  0x2B0: 32,
  0x2B5: 32,
  0x2FA: 32,
  0x33A: 32,
  0x357: 32,
  0x360: 32,
  0x363: 16,
  0x41C: 16,
  0x4FA: 32,
}

_BUS1_LENGTHS = {
  0x360: 32,
  0x361: 32,
  0x362: 32,
  0x363: 32,
  0x364: 32,
}


def _signed(raw: int, bits: int) -> int:
  sign = 1 << (bits - 1)
  return (raw ^ sign) - sign


def _fresh(stamp: int, now: int, max_age_ns: int) -> bool:
  return stamp > 0 and 0 <= now - stamp <= max_age_ns


def ev4_corner_track_id(data: bytes) -> int | None:
  """Return EV4 bus-1 0x235..0x248 8-bit TRACK_ID (byte 5), or None if empty/malformed."""
  if len(data) != 32:
    return None
  track_id = data[5]
  return track_id if track_id != 0 else None


def ev4_virtual_gear_override(data: bytes, raw_gear: int) -> tuple[int, int]:
  """Resolve EV4 0x035 gear during GT Virtual Gear Shift (VGS) and park init.

  Returns (resolved_gear, gear_step):
  - During VGS (stages 1..6), byte 24 becomes 12 (bits 0..2 == 4, unmapped) while
    SHIFT_POSITION (byte 4 bits 0..2) remains 5 (D).
  - During park init (byte 24 == 9), SHIFT_POSITION remains 0 (P).
  """
  if len(data) != 32:
    return raw_gear, 0
  b24 = data[24]
  shift = data[4] & 7
  vgear = data[31] & 7
  gear = raw_gear
  if b24 == 12 and shift == 5 and 1 <= vgear <= 6:
    gear = 5
  elif b24 == 9 and shift == 0 and vgear == 0:
    gear = 0
  step = vgear if (gear == 5 and 1 <= vgear <= 6) else 0
  return gear, step


class Ev4DrivingSignals:
  def __init__(self):
    self._bus0: dict[int, tuple[int, bytes]] = {}
    self._bus1: dict[int, tuple[int, bytes]] = {}

  def update(self, packets) -> None:
    if not packets:
      return
    if not isinstance(packets[0], (list, tuple)):
      packets = (packets,)
    for now, frames in packets:
      if now <= 0:
        continue
      for addr, data, bus in frames:
        if bus == 0:
          expected = _BUS0_LENGTHS.get(addr)
          if expected is None or len(data) != expected:
            continue
          if hkg_can_fd_checksum(addr, None, data) != int.from_bytes(data[:2], "little"):
            continue
          self._bus0[addr] = (now, bytes(data))
        elif bus == 1:
          expected = _BUS1_LENGTHS.get(addr)
          if expected is None or len(data) != expected:
            continue
          if hkg_can_fd_checksum(addr, None, data) != int.from_bytes(data[:2], "little"):
            continue
          self._bus1[addr] = (now, bytes(data))

  def _get0(self, addr: int, now: int, max_age_ns: int) -> tuple[int, bytes] | None:
    item = self._bus0.get(addr)
    if item is not None and _fresh(item[0], now, max_age_ns):
      return item
    return None

  def _get1(self, addr: int, now: int, max_age_ns: int) -> tuple[int, bytes] | None:
    item = self._bus1.get(addr)
    if item is not None and _fresh(item[0], now, max_age_ns):
      return item
    return None

  def esp_disabled(self, now: int) -> bool:
    """True only when all three 0x060 ESC-off indicators agree (excludes Limited/On)."""
    item = self._get0(0x060, now, FAST_MAX_AGE_NS)
    if item is None:
      return False
    d = item[1]
    tsc = (int.from_bytes(d[5:7], "little") >> 2) & 7
    off_flag = (d[5] >> 5) & 1
    off_status = d[9] & 3
    return tsc == 1 and off_flag == 1 and off_status == 1

  def epb_state(self, now: int) -> tuple[int, int] | None:
    """Return (epb_state_raw, epb_applied_bit) from fresh 0x1F0, or None."""
    item = self._get0(0x1F0, now, FAST_MAX_AGE_NS)
    if item is None:
      return None
    d = item[1]
    state = (d[6] >> 2) & 7
    if not 1 <= state <= 4:
      return None
    return state, d[3] & 1

  def epb_engaged(self, now: int) -> bool:
    """Conservative EPB interlock supplement: Applied (with confirm bit) or Applying."""
    parsed = self.epb_state(now)
    if parsed is None:
      return False
    state, applied = parsed
    return state == 3 or (state == 2 and applied == 1)

  def map_road_state(self, now: int) -> tuple[int, int, int] | None:
    """Return (frc, fow, speed_limit_kph) from active, non-boot 0x363 bus 0."""
    item = self._get0(0x363, now, MED_MAX_AGE_NS)
    if item is None:
      return None
    u = int.from_bytes(item[1], "little")
    pos_off = (u >> 64) & 0x1FFF
    pos_path = (u >> 77) & 0x1F
    pos_avg = (u >> 85) & 0x1FF
    if pos_path != 8 or pos_off >= 8191 or pos_avg == 510:
      return None
    frc = (u >> 107) & 7
    fow = (u >> 110) & 0xF
    spc = (u >> 118) & 0x1F
    speed_kph = (spc - 1) * 5 if spc in VALID_MAP_SPEED_CODES else 0
    return frc, fow, speed_kph

  def publish(self, now: int, ret, v_ego_raw: float) -> None:
    """Populate existing CarState fields (fuelGauge, charging, stockLaneGeometry) and ev4Telemetry."""
    t = ret.init("ev4Telemetry")

    # --- 0x235: BMS SoC, Pack Voltage, Charge Phase ---
    pack_v = None
    pack_v_ts = 0
    item_235 = self._get0(0x235, now, MED_MAX_AGE_NS)
    if item_235 is not None:
      ts_235, d = item_235
      bms_soc_raw = d[10]
      if 0 < bms_soc_raw <= 200:
        t.bmsSocValid = True
        t.bmsSocPct = bms_soc_raw * 0.5
      phase = (d[12] >> 2) & 3
      t.chargePhase = phase
      if phase in (1, 2) and abs(v_ego_raw) < 0.5:
        ret.charging = True
      pv_raw = int.from_bytes(d[13:15], "little")
      if 500 < pv_raw < 0xFFFF:
        pv = pv_raw * 0.1
        t.packVoltageValid = True
        t.packVoltageV = pv
        pack_v = pv
        pack_v_ts = ts_235

    # --- 0x2FA: Display SoC, Pack Current, Coarse Cell V, Temp, LV ---
    lv_fallback = None
    temp_fallback = None
    item_2fa = self._get0(0x2FA, now, MED_MAX_AGE_NS)
    if item_2fa is not None:
      ts_2fa, d = item_2fa
      soc_raw = d[15]
      if 0 < soc_raw <= 200:
        soc_pct = soc_raw * 0.5
        t.displaySocValid = True
        t.displaySocPct = soc_pct
        ret.fuelGauge = soc_pct / 100.0
      cur_raw = struct.unpack_from("<h", d, 8)[0]
      if cur_raw not in (-32768, 32767):
        cur = cur_raw * 0.1
        t.packCurrentValid = True
        t.packCurrentA = cur
        if pack_v is not None and abs(ts_2fa - pack_v_ts) <= PACK_POWER_SKEW_NS:
          t.packPowerValid = True
          t.packPowerKw = pack_v * cur / 1000.0
      cmin_raw, cmax_raw = d[6], d[7]
      if 0 < cmin_raw <= cmax_raw < 255:
        t.cellVoltageValid = True
        t.cellVoltageMinV = cmin_raw * 0.02
        t.cellVoltageMaxV = cmax_raw * 0.02
      tmin_c, tmax_c = struct.unpack_from("<bb", d, 10)
      if -50 <= tmin_c <= tmax_c <= 100:
        temp_fallback = (float(tmin_c), float(tmax_c))
      lv_2fa = d[14] * 0.1
      if 6.0 <= lv_2fa <= 18.0:
        lv_fallback = lv_2fa

    # --- 0x360 bus 0: Fine Battery Temp (0.1 degC), fallback 0x2FA ---
    item_360 = self._get0(0x360, now, MED_MAX_AGE_NS)
    if item_360 is not None:
      d = item_360[1]
      tmin = struct.unpack_from("<h", d, 6)[0] * 0.1
      tmax = struct.unpack_from("<h", d, 8)[0] * 0.1
      if -50.0 <= tmin <= tmax <= 100.0:
        t.batteryTempValid = True
        t.batteryTempMinC = tmin
        t.batteryTempMaxC = tmax
    if not t.batteryTempValid and temp_fallback is not None:
      t.batteryTempValid = True
      t.batteryTempMinC, t.batteryTempMaxC = temp_fallback

    # --- 0x4FA: Cumulative Pack Throughput (10 kWh steps) ---
    item_4fa = self._get0(0x4FA, now, SLOW_MAX_AGE_NS)
    if item_4fa is not None:
      raw_tp = int.from_bytes(item_4fa[1][3:5], "little")
      if 0 < raw_tp < 0xFFFF:
        t.packThroughputValid = True
        t.packThroughputKwh = raw_tp * 10.0

    # --- 0x2B5: DTE, Consumption, Efficiency, Power Indicator Mode ---
    item_2b5 = self._get0(0x2B5, now, MED_MAX_AGE_NS)
    if item_2b5 is not None:
      d = item_2b5[1]
      dte = int.from_bytes(d[8:10], "little") & 0x3FF
      if 1 <= dte <= 1022:
        t.dteRangeValid = True
        t.dteRangeKm = dte
      t.powerIndicatorMode = (int.from_bytes(d[13:15], "little") >> 2) & 0xF
      cons = d[27]
      if cons <= 124:
        t.consumptionValid = True
        t.consumptionKwhPer100km = cons * 0.5
        t.consumptionClipped = cons == 124
      eff = d[28]
      if eff <= 124:
        t.efficiencyValid = True
        t.efficiencyKmPerKwh = eff * 0.1
        t.efficiencyClipped = eff == 124

    # --- 0x1FA: Cluster Overspeed Flag ---
    item_1fa = self._get0(0x1FA, now, MED_MAX_AGE_NS)
    if item_1fa is not None:
      t.clusterOverspeedActive = bool((item_1fa[1][15] >> 4) & 1)

    # --- 0x41C: Illumination Level (50..1000) ---
    item_41c = self._get0(0x41C, now, MED_MAX_AGE_NS)
    if item_41c is not None:
      illum = (int.from_bytes(item_41c[1][14:16], "little") >> 6) & 0x3FF
      if 50 <= illum <= 1000:
        t.illuminationValid = True
        t.illuminationLevelRaw = illum

    # --- 0x2B0: Outdoor Temperature (0.5 degC - 40) ---
    item_2b0 = self._get0(0x2B0, now, MED_MAX_AGE_NS)
    if item_2b0 is not None:
      oat_raw = item_2b0[1][10]
      if 1 <= oat_raw <= 254:
        t.outdoorTempValid = True
        t.outdoorTempC = oat_raw * 0.5 - 40.0

    # --- 0x357: Fine 12V Supply Voltage (fallback 0x2FA) ---
    item_357 = self._get0(0x357, now, MED_MAX_AGE_NS)
    if item_357 is not None:
      lv = int.from_bytes(item_357[1][16:18], "little") * 0.001
      if 6.0 <= lv <= 18.0:
        t.lowVoltageValid = True
        t.lowVoltageV = lv
    if not t.lowVoltageValid and lv_fallback is not None:
      t.lowVoltageValid = True
      t.lowVoltageV = lv_fallback

    # --- 0x33A: Charging Voltage, Current, Power, Current Limit ---
    item_33a = self._get0(0x33A, now, MED_MAX_AGE_NS)
    if item_33a is not None:
      d = item_33a[1]
      state = d[21] & 7
      t.chargingState = state
      v_word = int.from_bytes(d[8:10], "little")
      i_word = int.from_bytes(d[10:12], "little")
      p_raw = (int.from_bytes(d[21:24], "little") >> 7) & 0x1FF
      lim_raw = int.from_bytes(d[5:7], "little") & 0xFFF
      v_ok = (v_word & 0xF000) == 0
      i_ok = (i_word & 0xF800) == 0
      if state == 1 and v_ok and i_ok and (i_word & 0x7FF) > 0 and p_raw < 511:
        t.chargingMetricsValid = True
        t.chargingVoltageV = (v_word & 0xFFF) * 0.1
        t.chargingCurrentA = (i_word & 0x7FF) * 0.1
        t.chargingPowerKw = float(p_raw)
        if lim_raw != 3500:
          t.chargingCurrentLimitA = lim_raw * 0.1

    # --- 0x1F5: Charge Time Remaining (min) ---
    item_1f5 = self._get0(0x1F5, now, MED_MAX_AGE_NS)
    if item_1f5 is not None:
      mins = int.from_bytes(item_1f5[1][21:23], "little")
      if 0 < mins < 0xFFFF:
        t.chargeTimeRemainingValid = True
        t.chargeTimeRemainingMin = mins

    # --- 0x035: Shift Position, Virtual Gear, Motor Torque Estimates, RPM ---
    item_035 = self._get0(0x035, now, FAST_MAX_AGE_NS)
    if item_035 is not None:
      d = item_035[1]
      shift = d[4] & 7
      if shift in VALID_SHIFT_POSITIONS:
        t.shiftPositionValid = True
        t.shiftPosition = shift
      vgear = d[31] & 7
      if vgear <= 6:
        t.virtualGear = vgear
      front_raw = _signed(int.from_bytes(d[12:14], "little") & 0x3FFF, 14)
      rear_raw = _signed(int.from_bytes(d[14:16], "little") & 0x3FFF, 14)
      rpm = struct.unpack_from("<h", d, 28)[0]
      if front_raw not in (-8192, 8191) and rear_raw not in (-8192, 8191) and rpm not in (-32768, 32767):
        t.motorTorqueValid = True
        t.motorFrontTorqueEstNm = front_raw * 0.1
        t.motorRearTorqueEstNm = rear_raw * 0.1
        t.powertrainRpm = rpm

    # --- 0x04A: IMU Roll Rate & Vertical Acceleration ---
    item_04a = self._get0(0x04A, now, FAST_MAX_AGE_NS)
    if item_04a is not None:
      d = item_04a[1]
      roll_raw = int.from_bytes(d[24:26], "little")
      vert_raw = int.from_bytes(d[26:28], "little")
      if 0 < roll_raw < 0xFFFF and 0 < vert_raw < 0xFFFF:
        t.imuAuxValid = True
        t.rollRateDegS = roll_raw * 0.005 - 163.84
        t.verticalAccelG = vert_raw * 0.000127465 - 4.17677312

    # --- 0x1F0: EPB State ---
    epb = self.epb_state(now)
    if epb is not None:
      t.epbStateValid = True
      t.epbState = epb[0]

    # --- 0x363 bus 0: Current Map Road Attributes ---
    road = self.map_road_state(now)
    if road is not None:
      t.mapRoadValid = True
      t.mapFunctionalRoadClass, t.mapFormOfWay, t.mapSpeedLimitKph = road

    # --- Bus 1 0x360: Ego Lane Geometry -> StockLaneGeometry ---
    item_b1_360 = self._get1(0x360, now, FAST_MAX_AGE_NS)
    if item_b1_360 is not None:
      ts_360, d = item_b1_360
      left_off = int.from_bytes(d[3:5], "little") & 0x1FFF
      right_off = int.from_bytes(d[5:7], "little") & 0x1FFF
      left_hdg = int.from_bytes(d[8:10], "little") & 0xFFF
      right_hdg = int.from_bytes(d[12:14], "little") & 0xFFF
      left_curv = int.from_bytes(d[16:20], "little") & 0x3FFFF
      right_curv = int.from_bytes(d[20:24], "little") & 0x3FFFF
      left_ok = left_hdg != LANE_HEADING_UNAVAILABLE
      right_ok = right_hdg != LANE_HEADING_UNAVAILABLE
      if left_ok or right_ok:
        g = ret.init("stockLaneGeometry")
        g.receivedMonoTime = ts_360
        if left_ok:
          g.leftValid = True
          g.leftQuality = 3
          g.leftPositionM = left_off * 0.01 - 30.0
          g.leftShapeValid = True
          g.leftHeadingRad = left_hdg * 0.000977 - 2.0
          g.leftCurvatureInvM = left_curv * 0.000000977 - 0.125
        if right_ok:
          g.rightValid = True
          g.rightQuality = 3
          g.rightPositionM = right_off * 0.01 - 30.0
          g.rightShapeValid = True
          g.rightHeadingRad = right_hdg * 0.000977 - 2.0
          g.rightCurvatureInvM = right_curv * 0.000000977 - 0.125

    # --- Bus 1 0x361: Outer Boundaries ---
    item_b1_361 = self._get1(0x361, now, FAST_MAX_AGE_NS)
    if item_b1_361 is not None:
      d = item_b1_361[1]
      l_hdg = int.from_bytes(d[8:10], "little") & 0xFFF
      r_hdg = int.from_bytes(d[12:14], "little") & 0xFFF
      if l_hdg != LANE_HEADING_UNAVAILABLE:
        t.leftBoundaryValid = True
        t.leftBoundaryOffsetM = (int.from_bytes(d[3:5], "little") & 0x1FFF) * 0.01 - 30.0
      if r_hdg != LANE_HEADING_UNAVAILABLE:
        t.rightBoundaryValid = True
        t.rightBoundaryOffsetM = (int.from_bytes(d[5:7], "little") & 0x1FFF) * 0.01 - 30.0

    # --- Bus 1 0x362: Lane Start/End Ranges ---
    item_b1_362 = self._get1(0x362, now, FAST_MAX_AGE_NS)
    if item_b1_362 is not None:
      d = item_b1_362[1]
      l_end = (int.from_bytes(d[10:12], "little") & 0x7FF) * 0.1
      r_end = (int.from_bytes(d[12:14], "little") & 0x7FF) * 0.1
      l_start = (int.from_bytes(d[14:16], "little") & 0x7FF) * 0.1
      r_start = (int.from_bytes(d[16:18], "little") & 0x7FF) * 0.1
      if l_end > l_start:
        t.leftLaneRangeValid = True
        t.leftLaneStartM = l_start
        t.leftLaneEndM = l_end
      if r_end > r_start:
        t.rightLaneRangeValid = True
        t.rightLaneStartM = r_start
        t.rightLaneEndM = r_end

    # --- Bus 1 0x363 & 0x364: Road Edges ---
    for addr in (0x363, 0x364):
      item_edge = self._get1(addr, now, FAST_MAX_AGE_NS)
      if item_edge is None:
        continue
      d = item_edge[1]
      side = d[7] & 0xF
      hdg = int.from_bytes(d[24:26], "little") & 0xFFF
      start_m = int.from_bytes(d[10:12], "little") * 0.005
      end_m = int.from_bytes(d[12:14], "little") * 0.005
      if hdg == LANE_HEADING_UNAVAILABLE or end_m <= start_m:
        continue
      off_m = (int.from_bytes(d[28:30], "little") & 0x1FFF) * 0.01 - 30.0
      if side == 1:
        t.leftRoadEdgeValid = True
        t.leftRoadEdgeOffsetM = off_m
        t.leftRoadEdgeEndM = end_m
      elif side == 2:
        t.rightRoadEdgeValid = True
        t.rightRoadEdgeOffsetM = off_m
        t.rightRoadEdgeEndM = end_m
