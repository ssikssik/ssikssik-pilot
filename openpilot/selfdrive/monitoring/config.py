"""Live DM mode and boot migration; the retired DisableDM never disables monitoring."""
import os


AUTO_DISABLE_DM_DONGLE_IDS = frozenset({
  "c12f3d0cc306ec8d",
  "e0c2c7a8e704c70d",
})


def configure_dongle_monitoring_session(params):
  if params.get("DongleId") in AUTO_DISABLE_DM_DONGLE_IDS:
    params.put_bool("DriverMonitoringSessionDisabled", True)


def experimental_mode(params):
  return params.get_int("DriverMonitoringMode") == 1


def configure_monitoring(params, environ=None):
  env = os.environ if environ is None else environ
  # Old mode 2 also enabled road streaming. Preserve only that independent feature.
  if params.get("DriverMonitoringMode") is None:
    if params.get("SsikssikVisionEnabled") is None:
      params.put_bool("SsikssikVisionEnabled", params.get_int("DisableDM") == 2)
    params.put_int("DriverMonitoringMode", 0)
  env.pop("CARROT_DM_MODE", None)  # Retired startup latch must not override live Params.
