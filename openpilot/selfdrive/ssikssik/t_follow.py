# Normal ego and lead braking distances must cancel at equal speed. Driving
# modes and red-light stopping can still reduce the ego assumption separately.
FOLLOW_BRAKE = 2.5  # m/s²
T_FOLLOW_RISE_RATE = 0.30  # seconds of time gap per second
T_FOLLOW_DECEL_RISE_RATE = 0.60
T_FOLLOW_DECEL_EXTRA_THRESHOLD = 0.02

# Step zero selects the original common table for every vehicle.
MAX_GAP_STEP = 50
BASE_GAPS_CS = (110, 120, 140, 160)
GAP_PRESETS_CS = {
  key: tuple(base * percent // 100 for base in BASE_GAPS_CS)
  for key, percent in ((-2, 50), (-1, 70), (0, 100), (1, 120))
}


def read_gap_times_cs(params):
  try:
    preset = params.get("TFollowPreset", return_default=True)
  except Exception:  # Older Params builds do not register the preset.
    return BASE_GAPS_CS
  if type(preset) is not int or preset not in GAP_PRESETS_CS:
    return BASE_GAPS_CS
  try:
    step = params.get("TFollowStep", return_default=True)
  except Exception:  # Older registries only have the preset.
    step = None
  if type(step) is not int or not 1 <= step <= MAX_GAP_STEP:
    return GAP_PRESETS_CS[preset]
  # Round each level once, directly from the effective first gap.
  first = GAP_PRESETS_CS[preset][0]
  return tuple((first * (100 + i * step) + 50) // 100 for i in range(4))


def get_t_follow_mode_factor(accel_comfort_factor: float) -> float:
  """Invert a comfort-mode reduction into the intended following-time increase."""
  return float(2.0 - accel_comfort_factor)


def get_speed_t_follow_factor(setting: int, speed_kph: float) -> float:
  """10 means unchanged; 20 means twice the selected TF at 100 km/h."""
  factor_at_100 = min(30, max(10, setting)) * 0.1
  return 1.0 + (factor_at_100 - 1.0) * max(0.0, speed_kph) / 100.0


def get_t_follow_mode_max(configured_max: float, mode_factor: float, decel_extra: float) -> float:
  """The caller supplies the speed-scaled maximum, including any held baseline."""
  return float(configured_max * max(1.0, mode_factor) + max(0.0, decel_extra))


def ramp_t_follow(target: float, current: float, decel_extra: float, dt: float) -> float:
  """Apply increases progressively while keeping gap reductions immediate."""
  if target <= current:
    return float(target)

  rise_rate = T_FOLLOW_DECEL_RISE_RATE if decel_extra > T_FOLLOW_DECEL_EXTRA_THRESHOLD else T_FOLLOW_RISE_RATE
  return float(min(target, current + rise_rate * dt))


MODE_T_FOLLOW_RELEASE_RATE = 0.05  # mode multiplier per second (Safe -> Normal in 4 s)


def ramp_mode_t_follow_factor(target: float, current: float, dt: float) -> float:
  """Release only the mode margin slowly; explicit driver gap changes still apply."""
  return float(max(target, current - MODE_T_FOLLOW_RELEASE_RATE * dt))
