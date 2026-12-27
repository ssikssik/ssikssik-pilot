"""Relative longitudinal and lateral profile multipliers driven by vehicle drive mode.

Discovered on KIA_EV4 (route 000004d3--26485d02fc, 2026-12-28 01:49:41-01:51:52 KST):
  Bus 0, CAN ID 0x205 (517, EV4_RX_205, 24 bytes), byte[3] (24|8@1+):
    0x00 -> My Drive
    0x01 -> Snow
    0x02 -> Normal
    0x04 -> Eco
    0x05 -> Sport
    0x0A -> GT

All multipliers are relative to the user's current longitudinal/lateral settings (1.0x).
Traffic-light auto-stop behavior and MyDrivingMode are intentionally left unchanged.
"""
from dataclasses import dataclass
from enum import IntEnum


class VehicleDriveMode(IntEnum):
  unknown = 0
  eco = 1
  normal = 2
  sport = 3
  snow = 4
  gt = 5
  myDrive = 6


@dataclass(frozen=True)
class DriveModeProfile:
  accel: float = 1.0
  comfort_brake: float = 1.0
  t_follow: float = 1.0
  lat_smooth: float = 1.0
  curve_lat_accel: float = 1.0


NEUTRAL_PROFILE = DriveModeProfile()

EV4_DRIVE_MODE_MSG = "EV4_RX_205"

EV4_DRIVE_MODE_RAW_MAP: dict[int, VehicleDriveMode] = {
  0x00: VehicleDriveMode.myDrive,
  0x01: VehicleDriveMode.snow,
  0x02: VehicleDriveMode.normal,
  0x04: VehicleDriveMode.eco,
  0x05: VehicleDriveMode.sport,
  0x0A: VehicleDriveMode.gt,
}

DRIVE_MODE_PROFILES: dict[VehicleDriveMode, DriveModeProfile] = {
  VehicleDriveMode.unknown: NEUTRAL_PROFILE,
  VehicleDriveMode.eco: DriveModeProfile(
    accel=0.85,
    comfort_brake=0.90,
    t_follow=1.10,
    lat_smooth=1.15,
    curve_lat_accel=0.90,
  ),
  VehicleDriveMode.snow: DriveModeProfile(
    accel=0.80,
    comfort_brake=0.80,
    t_follow=1.25,
    lat_smooth=1.20,
    curve_lat_accel=0.80,
  ),
  VehicleDriveMode.normal: NEUTRAL_PROFILE,
  VehicleDriveMode.myDrive: NEUTRAL_PROFILE,
  VehicleDriveMode.sport: DriveModeProfile(
    accel=1.15,
    comfort_brake=1.10,
    t_follow=0.90,
    lat_smooth=0.85,
    curve_lat_accel=1.05,
  ),
  VehicleDriveMode.gt: DriveModeProfile(
    accel=1.25,
    comfort_brake=1.20,
    t_follow=0.85,
    lat_smooth=0.75,
    curve_lat_accel=1.10,
  ),
}

_MODE_NAME_MAP: dict[str, VehicleDriveMode] = {m.name: m for m in VehicleDriveMode}


def decode_ev4_drive_mode(raw: int) -> VehicleDriveMode:
  try:
    return EV4_DRIVE_MODE_RAW_MAP.get(int(raw), VehicleDriveMode.unknown)
  except (TypeError, ValueError):
    return VehicleDriveMode.unknown


def normalize_drive_mode(mode) -> VehicleDriveMode:
  if isinstance(mode, VehicleDriveMode):
    return mode
  if isinstance(mode, int):
    try:
      return VehicleDriveMode(mode)
    except ValueError:
      return VehicleDriveMode.unknown
  if hasattr(mode, "raw"):
    try:
      return VehicleDriveMode(int(mode.raw))
    except (TypeError, ValueError):
      return VehicleDriveMode.unknown
  return _MODE_NAME_MAP.get(str(mode), VehicleDriveMode.unknown)


def get_drive_mode_profile(mode, enabled: bool = True) -> DriveModeProfile:
  if not enabled:
    return NEUTRAL_PROFILE
  return DRIVE_MODE_PROFILES.get(normalize_drive_mode(mode), NEUTRAL_PROFILE)
