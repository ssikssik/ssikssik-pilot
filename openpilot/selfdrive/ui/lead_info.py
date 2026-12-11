"""NewUiLeadInfo: the lead's relative speed label shared by the C4 (mici) and C3 (v10-nui) new ui. Display only."""
from dataclasses import dataclass
import math

INFO_FULL_KPH = 20.0  # relative speed at which the label reaches full green / red
INFO_NEUTRAL_KPH = 1.0
INFO_NEUTRAL = (235, 238, 240)
INFO_GREEN_SOFT, INFO_GREEN = (190, 240, 205), (40, 255, 110)
INFO_AMBER, INFO_RED = (255, 175, 60), (255, 55, 55)
SPEED_TAU = 0.30  # the radar's relative speed jitters; the label must stay readable


@dataclass(frozen=True)
class LeadInfo:
  """The lead's relative speed (lead minus ego, m/s) and distance (m)."""
  d_rel: float
  v_rel: float
  metric: bool = True


def _blend(a, b, t):
  return tuple(round(x + (y - x) * t) for x, y in zip(a, b, strict=True))


def lead_info_color(v_rel_kph: float) -> tuple[int, int, int]:
  """White near 0; pulling away turns a brighter green, closing in turns amber then red (full at 20 km/h)."""
  if not math.isfinite(v_rel_kph) or abs(v_rel_kph) <= INFO_NEUTRAL_KPH:
    return INFO_NEUTRAL
  t = min(1.0, (abs(v_rel_kph) - INFO_NEUTRAL_KPH) / (INFO_FULL_KPH - INFO_NEUTRAL_KPH))
  if v_rel_kph > 0:
    return _blend(INFO_GREEN_SOFT, INFO_GREEN, t)
  return _blend(INFO_NEUTRAL, INFO_AMBER, t * 2) if t < 0.5 else _blend(INFO_AMBER, INFO_RED, t * 2 - 1)


def lead_speed_text(v_rel: float, metric: bool) -> str:
  value = round(v_rel * (3.6 if metric else 2.2369363))
  return f"{'+' if value > 0 else ''}{value}{' km/h' if metric else ' mph'}"


def lead_info_text(info: LeadInfo, v_rel_shown: float) -> tuple[str, str]:
  distance = info.d_rel if info.metric else info.d_rel * 3.28084
  distance_text = f"{distance:.1f} m" if info.metric and distance < 10 else f"{round(distance)}{' m' if info.metric else ' ft'}"
  return lead_speed_text(v_rel_shown, info.metric), distance_text


class RelSpeedFilter:
  """Time-based smoothing of the shown relative speed; restarts for a different radar car or after a gap."""
  GAP_S = 0.5

  def __init__(self):
    self.reset()

  def reset(self):
    self.value = None
    self._track = None
    self._time = None

  def update(self, v_rel: float, track_id: int, now: float) -> float | None:
    if not math.isfinite(v_rel) or not math.isfinite(now):
      self.reset()
      return None
    dt = None if self._time is None else now - self._time
    new_car = self._track is not None and track_id >= 0 and self._track >= 0 and track_id != self._track
    if self.value is None or new_car or dt is None or dt < 0 or dt > self.GAP_S:
      self.value = v_rel
    else:
      self.value += (1.0 - math.exp(-dt / SPEED_TAU)) * (v_rel - self.value)
    self._track, self._time = track_id, now
    return self.value
