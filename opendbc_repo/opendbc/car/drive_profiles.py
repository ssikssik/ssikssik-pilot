"""Vehicle capabilities, independent of user preferences and live signal validity."""
from dataclasses import dataclass, fields
import json
import math
from pathlib import Path


@dataclass(frozen=True, slots=True)
class DriveProfile:
  require_drive_gear: bool = False
  turn_brake_guard: bool = False
  accel_transitions: bool = False
  poll_live_tracks: bool = False
  early_route_turn: bool = False
  narrow_curve: bool = False
  lead_margin: bool = False
  propulsion_guard: bool = False
  lane_change_rise_mps3: float = 0.
  ignored_lead_cap_mps2: float = 0.
  closing_merge_coast: bool = False
  # Fused lane, passing and return checks share one state machine and rear-track contract.
  lane_clear_s: float = 0.
  prefer_second_lane: bool = False
  route_notice: bool = False
  turn_apex: bool = False
  jetlink_handback: bool = False
  # These options require the corresponding Hyundai signal adapters.
  hyundai_city_signal: bool = False
  hyundai_angle_damping: bool = False
  hyundai_pass_recovery: bool = False
  hyundai_steering_release_only: bool = False
  hyundai_stop_motion: bool = False
  hyundai_lead_restart: bool = False
  hyundai_wrapped_nav: bool = False


_DISABLED = DriveProfile()


def _decode(values) -> DriveProfile:
  if not isinstance(values, dict):
    return _DISABLED
  try:
    profile = DriveProfile(**values)
    for field in fields(profile):
      value = getattr(profile, field.name)
      if field.type is bool:
        if type(value) is not bool:
          return _DISABLED
      elif type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        return _DISABLED
    if (profile.lane_change_rise_mps3 > 0) != (profile.ignored_lead_cap_mps2 > 0):
      return _DISABLED
    if (profile.prefer_second_lane or profile.hyundai_city_signal) and not profile.lane_clear_s:
      return _DISABLED
    return profile
  except (TypeError, OverflowError):
    return _DISABLED


def _load_profiles() -> dict[str, DriveProfile]:
  try:
    data = json.loads(Path(__file__).with_suffix(".json").read_bytes())
  except (OSError, ValueError):
    return {}
  return {key: _decode(value) for key, value in data.items() if key} if isinstance(data, dict) else {}


_PROFILES = _load_profiles()


def drive_profile(fingerprint: str) -> DriveProfile:
  """Exact CarParams fingerprint only. Do not infer support from a brand or DBC."""
  return _PROFILES.get(fingerprint, _DISABLED)
