"""Optional Hyundai CAN-FD observations, with explicit length and freshness."""

import math
from typing import NamedTuple


def fresh_values(parser, name, address, size, now, max_age_ns=150_000_000):
  if parser is None or parser.bus_timeout or len(parser.dat.get(address, b"")) != size:
    return None
  stamp = max(parser.ts_nanos.get(name, {}).values(), default=0)
  if stamp <= 0 or not 0 <= now - stamp <= max_age_ns:
    return None
  return parser.vl.get(name)


EV4_STOP_MAX_AGE_NS = 60_000_000


class Ev4StopMotion(NamedTuple):
  wheel_stamp: int
  reversing: bool
  stationary: bool
  forward: bool = False


def ev4_stop_motion(parser, now):
  # Use accepted ECAN frames only. EV4 wheel speed is unsigned, including in D.
  wheels = fresh_values(parser, "WHEEL_SPEEDS", 0xA0, 24, now, EV4_STOP_MAX_AGE_NS)
  tcs = fresh_values(parser, "TCS", 0x175, 24, now, EV4_STOP_MAX_AGE_NS)
  esp = fresh_values(parser, "ESP_STATUS", 0x60, 32, now, EV4_STOP_MAX_AGE_NS)
  if wheels is None or tcs is None or esp is None or tcs.get("ESC_StdStillVal") not in (0, 1) or esp.get("AVH_Sta") not in (0, 1):
    return None
  # kia_ev4_rx_bus0: WHEEL_DIRECTION_3 and _4 occupy bits 60..61 and 62..63.
  directions = parser.dat[0xA0][7] >> 4
  return Ev4StopMotion(max(parser.ts_nanos["WHEEL_SPEEDS"].values()), directions == 0xA,
                       directions == 0 and tcs["ESC_StdStillVal"] == 1, directions == 0x5)


def ev4_park_clock(batch, previous, apply_ns, can_now_ns):
  # pandad stamps in BOOTTIME, card receives/applies in MONOTONIC. Check
  # elapsed time within each clock only. Never use the last packet as "now".
  if (batch.canPacketCount != 1 or batch.firstCanMonoTime != batch.lastCanMonoTime or
      previous.lastCanMonoTime <= 0 or previous.receiveMonoTime <= 0 or
      not 0 < batch.lastCanMonoTime - previous.lastCanMonoTime <= 40_000_000 or
      not 0 < batch.receiveMonoTime - previous.receiveMonoTime <= 40_000_000 or
      not 0 <= apply_ns - batch.receiveMonoTime <= 40_000_000 or
      not 0 <= can_now_ns - batch.lastCanMonoTime <= 40_000_000):
    return 0
  return can_now_ns


def ev4_park_sample(parser, accelerator, now):
  # Before ControlsReady has captured the EV4 accelerator, gear defaults to
  # zero. Require a received ECAN 0x35 and its decoded P within two periods.
  if parser is None or parser.bus != 0 or accelerator is None or accelerator.get("GEAR") != 0:
    return None
  values = fresh_values(parser, "ACCELERATOR", 0x35, 32, now, 40_000_000)
  if values is None or values.get("GEAR") != 0:
    return None
  data = parser.dat[0x35]
  stamp = parser.ts_nanos["ACCELERATOR"].get("GEAR", 0)
  if data[24] & 7 or not 0 < stamp <= now <= stamp + 40_000_000:
    return None
  # This EV4 message uses a 7-bit counter, unlike the generic 8-bit DBC.
  return stamp, data[2] >> 1


def ev4_lane_position(camera, now):
  values = fresh_values(camera, "ADRV_0x1ea", 0x1EA, 32, now)
  if values is not None:
    # The shared DBC calls byte 15 SET_ME_FF. On EV4 its nibbles vary independently.
    packed = int(values["SET_ME_FF"])
    lane, count = packed >> 4, packed & 0xF
    if 1 <= lane <= count < 15:
      return lane, count
  return 0, 0


def ev4_mainline_lane_count(parser, now):
  # The position message describes the current road. A 0x099 SEGMENT can describe a future link.
  link = fresh_values(parser, "CANFD_HDA_INFO_364", 0x364, 16, now, max_age_ns=450_000_000)
  if link is None or link.get("LinkClass") != 1:
    return 0
  position = fresh_values(parser, "CANFD_NAVI_POSITION_363", 0x363, 16, now, max_age_ns=450_000_000)
  count = int(position.get("MAP_LANE_COUNT", 0)) if position is not None else 0
  # These counts recur on multiple current-link snapshots. Ignore other encodings for control.
  return count if 1 <= count <= 5 else 0


def ev4_drive_power_estimate(parser, now):
  # This EV4 display power candidate arrives every 200 ms.
  display = fresh_values(parser, "EV4_DISPLAY_POWER_ESTIMATE", 0x2D5, 32, now, max_age_ns=450_000_000)
  if display is not None:
    return display["DISPLAY_POWER_ESTIMATE"]
  front = fresh_values(parser, "EV4_DRIVE_MOTOR_ESTIMATE", 0x120, 32, now)
  if front is None:
    return None
  rear = fresh_values(parser, "EV4_REAR_DRIVE_MOTOR_ESTIMATE", 0x10A, 32, now)
  # Hide the total if a previously observed rear motor stops reporting.
  if rear is None and 0x10A in parser.dat:
    return None
  torque_rpm = front["MOTOR_TORQUE_ESTIMATE"] * front["MOTOR_SPEED"]
  if rear is not None:
    torque_rpm += rear["MOTOR_TORQUE_ESTIMATE"] * rear["MOTOR_SPEED"]
  return torque_rpm * (2.0 * math.pi / 60_000.0)


def front_bsd(parser, now):
  name = "BLINDSPOTS_FRONT_CORNER_1"
  if parser is None or name not in parser.vl:
    return None  # This optional channel has not been admitted.
  values = fresh_values(parser, name, 0x1E5, 16, now)
  if values is None:
    return True, True  # Loss of an admitted channel is not evidence of clearance.
  return tuple(values.get(field) != 0 for field in ("INDICATOR_LEFT", "INDICATOR_RIGHT"))


class SteeringRateSign:
  def __init__(self):
    self.angle = None
    self.stamp = 0
    self.sign = 0

  def update(self, parser, now):
    values = fresh_values(parser, "STEERING_SENSORS", 0x125, 16, now)
    if values is None:
      self.angle, self.stamp, self.sign = None, 0, 0
      return 0.0
    stamp = max(parser.ts_nanos["STEERING_SENSORS"].values())
    angle = -values["STEERING_ANGLE"]
    if stamp > self.stamp:
      if self.angle is not None and stamp - self.stamp <= 150_000_000:
        delta = angle - self.angle
        if abs(delta) > 1e-3:
          self.sign = math.copysign(1.0, delta)
      else:
        self.sign = 0
      self.angle, self.stamp = angle, stamp
    return values["STEERING_RATE"] * self.sign
