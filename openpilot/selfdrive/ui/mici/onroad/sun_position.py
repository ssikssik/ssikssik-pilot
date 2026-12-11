"""Solar elevation for the day and night clock faces."""
import math
from datetime import UTC, datetime

SUN_DOWN_DEG = -4.0       # switch off only once the sun is this far below the horizon
SUN_UP_DEG = -3.0         # an off light comes back on once the sun is above this (dawn)
SEOUL_LAT_LON = (37.5, 127.0)
MIN_VALID_WALL = 1_700_000_000.0  # 2023-11-14: an earlier wall clock is not set; the sun check is skipped


def sun_elevation_deg(wall: float, lat: float = SEOUL_LAT_LON[0], lon: float = SEOUL_LAT_LON[1]) -> float:
  """Sun height above the horizon in degrees at Unix time wall (NOAA approximation, within about 0.5 deg)."""
  t = datetime.fromtimestamp(wall, UTC)
  hours = t.hour + t.minute / 60.0 + t.second / 3600.0
  days = 366.0 if t.year % 4 == 0 and (t.year % 100 != 0 or t.year % 400 == 0) else 365.0   # NOAA: 366 in leap years
  g = 2.0 * math.pi / days * (t.timetuple().tm_yday - 1 + (hours - 12.0) / 24.0)
  declination = (0.006918 - 0.399912 * math.cos(g) + 0.070257 * math.sin(g) - 0.006758 * math.cos(2 * g)
                 + 0.000907 * math.sin(2 * g) - 0.002697 * math.cos(3 * g) + 0.00148 * math.sin(3 * g))
  equation_min = 229.18 * (0.000075 + 0.001868 * math.cos(g) - 0.032077 * math.sin(g) - 0.014615 * math.cos(2 * g)
                           - 0.040849 * math.sin(2 * g))
  hour_angle = math.radians((hours * 60.0 + equation_min + 4.0 * lon) / 4.0 - 180.0)
  latitude = math.radians(lat)
  return math.degrees(math.asin(math.sin(latitude) * math.sin(declination)
                                + math.cos(latitude) * math.cos(declination) * math.cos(hour_angle)))
