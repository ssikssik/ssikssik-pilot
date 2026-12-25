import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

from cluster_config import DARK_CLUSTER_THEME, LIGHT_CLUSTER_THEME, current_cluster_theme
from cluster_live import HudAmbientLight, OpenpilotLiveSource
from main import ClusterHudBrightnessParamReader, ClusterThemeParamReader, INITIAL_LIVE_USB_BRIGHTNESS, resolved_usb_brightness


class Services(dict):
  def __init__(self):
    super().__init__(deviceState=SimpleNamespace(started=True, screenBrightnessPercent=37),
                     wideRoadCameraState=SimpleNamespace(exposureValPercent=0))
    self.alive = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)


@pytest.fixture
def hud():
  source = object.__new__(OpenpilotLiveSource)
  source.sm = Services()
  source._ambient = HudAmbientLight()
  params = {"ClusterHudBrightness": 0}
  reader = object.__new__(ClusterHudBrightnessParamReader)
  reader._params = SimpleNamespace(get_int=params.__getitem__, get=lambda key, **kw: params.get(key))
  return source, params, reader


def test_auto_brightness_follows_device_and_reloads_limits(hud):
  source, params, reader = hud

  def resolve():
    return resolved_usb_brightness(reader.read(), source, reader=reader, fallback=65)

  assert resolve() == 37
  source.sm["wideRoadCameraState"].exposureValPercent = 100
  assert resolve() == 37
  params.update(ClusterHudAutoBrightnessMin=40, ClusterHudAutoBrightnessMax=70)
  assert resolve() == 40
  source.sm["deviceState"].screenBrightnessPercent = 86
  assert resolve() == 70
  params["ClusterHudAutoBrightnessMin"] = 80
  assert resolve() == 70
  params["ClusterHudBrightness"] = 95
  assert resolve() == 95
  assert resolved_usb_brightness(0, source, reader=None, fallback=65) == 0


def test_brightness_startup_missing_data_and_shutdown(hud):
  source, params, reader = hud
  params.update(ClusterHudAutoBrightnessMin=40, ClusterHudAutoBrightnessMax=60)
  assert resolved_usb_brightness(0, None, reader=reader, fallback=INITIAL_LIVE_USB_BRIGHTNESS) == 40
  source.sm.alive["deviceState"] = False
  assert resolved_usb_brightness(0, source, reader=reader, fallback=55) == 55
  source.sm.alive["deviceState"] = True
  source.sm.valid["deviceState"] = False
  assert resolved_usb_brightness(0, source, reader=reader, fallback=75) == 60
  source.sm.valid["deviceState"] = True
  for invalid in (-1, 101, None, float("nan")):
    source.sm["deviceState"].screenBrightnessPercent = invalid
    assert resolved_usb_brightness(0, source, reader=reader, fallback=55) == 55
  source.sm["deviceState"].screenBrightnessPercent = 0
  assert resolved_usb_brightness(0, source, reader=reader, fallback=55) == 40
  source.sm["deviceState"].started = False
  assert resolved_usb_brightness(0, source, reader=reader, fallback=55) == 0


@pytest.mark.parametrize("hour,minute,day", [(7, 29, False), (7, 30, True), (16, 49, True), (16, 50, False)])
def test_hud_theme_follows_local_clock_only_in_auto(hour, minute, day):
  now = time.mktime((2026, 12, 15, hour, minute, 0, 0, 0, -1))
  assert current_cluster_theme(0, now) is (LIGHT_CLUSTER_THEME if day else DARK_CLUSTER_THEME)
  assert current_cluster_theme(1, now) is DARK_CLUSTER_THEME
  assert current_cluster_theme(2, now) is LIGHT_CLUSTER_THEME


def test_live_schedule_wrap_midnight_and_fallback(hud):
  source, params, reader = hud
  theme = object.__new__(ClusterThemeParamReader)
  theme._params = reader._params
  noon = time.mktime((2026, 12, 15, 12, 0, 0, 0, 0, -1))
  midnight = noon - 12 * 3600
  assert theme.read(source, noon) == "light"
  params.update(ClusterHudTheme=0, ClusterHudDayStart=0, ClusterHudNightStart=720)
  assert theme.read(source, midnight) == "light"
  assert theme.read(source, noon) == "dark"
  params.update(ClusterHudDayStart=1170, ClusterHudNightStart=425)
  assert theme.read(source, midnight) == "light"
  assert theme.read(source, midnight + 425 * 60) == "dark"
  params.update(ClusterHudNightStart=1170)
  assert theme.read(source, midnight) == "dark"
  assert theme.read(source, noon) == "light"


def test_vehicle_light_switches_independently_and_reverts_when_stale(hud):
  source, params, reader = hud
  theme = object.__new__(ClusterThemeParamReader)
  theme._params = reader._params
  noon = time.mktime((2026, 12, 15, 12, 0, 0, 0, 0, -1))
  source.sm["carState"] = SimpleNamespace(stockAmbientLevel=256, stockAmbientDark=True)
  source.sm.valid["carState"] = source.sm.alive["carState"] = True
  params.update(ClusterHudTheme=3)

  def resolve():
    return resolved_usb_brightness(reader.read(), source, reader=reader, fallback=65)

  assert theme.read(source, noon) == "dark"
  assert resolve() == 37
  params.update(ClusterHudTheme=2, ClusterHudBrightnessSource=1)
  assert theme.read(source, noon) == "light"
  assert resolve() == 30
  params.update(ClusterHudAutoBrightnessMin=33, ClusterHudAutoBrightnessMax=45)
  assert resolve() == 33
  params.update(ClusterHudTheme=3)
  source.sm["carState"].stockAmbientLevel = 0
  assert resolve() == 37
  assert theme.read(source, noon) == "light"
  source.sm["carState"].stockAmbientLevel = 500
  assert resolve() == 45
  source.sm.valid["carState"] = False
  assert resolve() == 37
  assert theme.read(source, noon) == "light"


def test_vehicle_brightness_scale_reloads_before_limits(hud):
  source, params, reader = hud
  source.sm["carState"] = SimpleNamespace(stockAmbientLevel=256, stockAmbientDark=True)
  source.sm.valid["carState"] = source.sm.alive["carState"] = True
  params["ClusterHudBrightnessSource"] = 1

  def resolve():
    return resolved_usb_brightness(reader.read(), source, reader=reader, fallback=65)

  assert resolve() == 30  # Existing devices have no scale stored.
  for scale, expected in ((10, 3), (70, 21), (100, 30), (125, 38), (150, 45), (200, 60), (0, 30), (201, 30)):
    params["ClusterHudVehicleBrightnessScale"] = scale
    assert resolve() == expected
  params.update(ClusterHudAutoBrightnessMin=25, ClusterHudAutoBrightnessMax=42, ClusterHudVehicleBrightnessScale=70)
  assert resolve() == 25
  params["ClusterHudVehicleBrightnessScale"] = 150
  assert resolve() == 42
  assert source.ambient_light() == (30, True)


def test_vehicle_brightness_scale_never_multiplies_other_sources(hud):
  source, params, reader = hud
  source.sm["carState"] = SimpleNamespace(stockAmbientLevel=500, stockAmbientDark=False)
  source.sm.valid["carState"] = source.sm.alive["carState"] = True
  params["ClusterHudVehicleBrightnessScale"] = 150

  def resolve(fallback=65):
    return resolved_usb_brightness(reader.read(), source, reader=reader, fallback=fallback)

  assert resolve() == 37
  params.update(ClusterHudBrightnessSource=1, ClusterHudBrightness=55)
  assert resolve() == 55
  params["ClusterHudBrightness"] = 0
  assert resolve() == 100
  source.sm["deviceState"].started = False
  assert resolve() == 0
  source.sm["deviceState"].started = True
  source.sm.valid["carState"] = False
  assert resolve() == 37
  source.sm.valid["deviceState"] = False
  assert resolve(resolve()) == 65


def test_ambient_sensor_holds_short_changes_and_resets_on_loss():
  sensor = HudAmbientLight()
  assert sensor.sample(256, True, 0) == (30, True)
  level, dark = sensor.sample(520, False, 0.1)
  assert 30 < level < 100 and dark
  assert sensor.sample(256, True, 0.5)[1] is True
  for now in (1, 2, 2.99):
    assert sensor.sample(510, False, now)[1] is True
  assert sensor.sample(510, False, 3)[1] is False
  assert sensor.sample(1023, False, 3.1) is None
  assert sensor.sample(256, True, 3.2) == (30, True)
