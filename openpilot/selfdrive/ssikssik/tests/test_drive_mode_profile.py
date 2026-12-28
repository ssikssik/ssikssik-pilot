import pytest

from openpilot.selfdrive.ssikssik.drive_mode_profile import (
  NEUTRAL_PROFILE,
  VehicleDriveMode,
  decode_ev4_drive_mode,
  get_drive_mode_profile,
)


@pytest.mark.parametrize("raw,expected", [
  (0x00, VehicleDriveMode.myDrive),
  (0x01, VehicleDriveMode.snow),
  (0x02, VehicleDriveMode.normal),
  (0x04, VehicleDriveMode.eco),
  (0x05, VehicleDriveMode.sport),
  (0x0A, VehicleDriveMode.gt),
  (0x03, VehicleDriveMode.unknown),
  (0xFF, VehicleDriveMode.unknown),
])
def test_decode_ev4_drive_mode_matches_observed_0x205_byte3(raw, expected):
  assert decode_ev4_drive_mode(raw) == expected


def test_drive_mode_profiles_match_approved_relative_multipliers():
  assert get_drive_mode_profile(VehicleDriveMode.eco) == pytest.approx(
    get_drive_mode_profile("eco")
  )
  eco = get_drive_mode_profile(VehicleDriveMode.eco)
  assert (eco.accel, eco.comfort_brake, eco.t_follow, eco.lat_smooth, eco.curve_lat_accel) == (
    0.85, 0.90, 1.10, 1.15, 0.90
  )

  snow = get_drive_mode_profile(VehicleDriveMode.snow)
  assert (snow.accel, snow.comfort_brake, snow.t_follow, snow.lat_smooth, snow.curve_lat_accel) == (
    0.80, 0.80, 1.25, 1.20, 0.80
  )

  assert get_drive_mode_profile(VehicleDriveMode.normal) == NEUTRAL_PROFILE
  assert get_drive_mode_profile(VehicleDriveMode.myDrive) == NEUTRAL_PROFILE
  assert get_drive_mode_profile(VehicleDriveMode.unknown) == NEUTRAL_PROFILE

  sport = get_drive_mode_profile(VehicleDriveMode.sport)
  assert (sport.accel, sport.comfort_brake, sport.t_follow, sport.lat_smooth, sport.curve_lat_accel) == (
    1.15, 1.10, 0.90, 0.85, 1.05
  )

  gt = get_drive_mode_profile(VehicleDriveMode.gt)
  assert (gt.accel, gt.comfort_brake, gt.t_follow, gt.lat_smooth, gt.curve_lat_accel) == (
    1.25, 1.20, 0.85, 0.75, 1.10
  )


def test_disabled_profile_always_returns_neutral():
  for mode in VehicleDriveMode:
    assert get_drive_mode_profile(mode, enabled=False) == NEUTRAL_PROFILE


def test_ev4_drive_mode_dbc_signal_roundtrip():
  from opendbc.can import CANPacker, CANParser
  from opendbc.car.hyundai.values import DBC, CAR

  dbc_name = DBC[CAR.KIA_EV4]["pt"]
  packer = CANPacker(dbc_name)
  parser = CANParser(dbc_name, [("EV4_RX_205", 0.0)], bus=0)
  for raw, expected in [
    (0x04, VehicleDriveMode.eco),
    (0x02, VehicleDriveMode.normal),
    (0x05, VehicleDriveMode.sport),
    (0x01, VehicleDriveMode.snow),
    (0x0A, VehicleDriveMode.gt),
    (0x00, VehicleDriveMode.myDrive),
  ]:
    msg = packer.make_can_msg("EV4_RX_205", 0, {"DRIVE_MODE": raw})
    parser.update([(0, [msg])])
    assert decode_ev4_drive_mode(parser.vl["EV4_RX_205"]["DRIVE_MODE"]) == expected


def test_wayon_mode_requires_recent_full_frame_and_keeps_profile_value():
  from opendbc.can import CANParser
  from opendbc.car import structs
  from opendbc.car.hyundai.carstate import CarState
  from opendbc.car.hyundai.values import DBC, CAR

  parser = CANParser(DBC[CAR.KIA_EV4]["pt"], [("EV4_RX_205", float("nan"))], bus=0)

  def sample(now):
    ret = structs.CarState()
    CarState._update_ev4_drive_mode(parser, ret, now)
    return ret

  t = 1_000_000_000
  parser.update([(t, [(0x205, bytes(24), 1)])])
  assert not sample(t).vehicleDriveModeFresh
  parser.update([(t, [(0x205, bytes(24), 0)])])
  assert sample(t).vehicleDriveMode == "myDrive"
  assert sample(t + 600_000_000).vehicleDriveModeFresh
  assert not sample(t - 1).vehicleDriveModeFresh
  expired = sample(t + 600_000_001)
  assert not expired.vehicleDriveModeFresh and expired.vehicleDriveMode == "myDrive"
  for data in (bytes(8), bytes([255]) * 24):
    t += 200_000_000
    parser.update([(t, [(0x205, data, 0)])])
    assert not sample(t).vehicleDriveModeFresh
