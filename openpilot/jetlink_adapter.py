"""USB Jetlink bridge. The process manager and USB owner must not import modeld."""
from functools import cache
from pathlib import Path

USB_KEY = "SsikJetlinkUSB"
MODEL_KEY = "SsikJetlinkModel"
NEXT_MODEL_KEY = "SsikssikJetlinkNextModel"
WIFI_KEY = "SsikssikJetlinkWifi"
WIFI_STATUS = "SsikssikJetlinkWifiStatus"
OWNER = "jetlinkd"


class DriveModelSelection:
  """Only the manager publishes a requested model to the live Jetlink slot."""
  def __init__(self):
    self.started = None

  def update(self, params, started):
    previous, self.started = self.started, started
    if (started and previous is True) or not params.get_bool(USB_KEY):
      return
    request = params.get(NEXT_MODEL_KEY)
    if not isinstance(request, dict):
      return
    if started and previous is None:
      # A manager restart during the same drive is not a new drive.
      from openpilot.common.big_model_catalog import boot_id
      origin = request.get("boot")
      boot = boot_id()
      if not origin or origin == boot or "desktop" in (origin, boot):
        return
    from openpilot.jetlink_models import MODELS, selected_sha
    sha = request.get("sha256")
    if isinstance(sha, str) and sha in MODELS and sha != selected_sha(params):
      params.put(MODEL_KEY, {"sha256": sha, "displayName": MODELS[sha][0]})
    # Writers only update NEXT_MODEL_KEY. Do not remove a newer concurrent request.


@cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.stock import Stock

  # Keep Jetlink's public Keys dataclass and protocol compatible with upstream.
  class SsikssikKeys(Keys):
    wifi_sync = WIFI_KEY

  class Adapter(Stock):
    # This fork exposes USB only. Params BOOL uses the same 0/1 bytes as the link mode.
    ADAPTER_MODULE = "openpilot.jetlink_adapter"
    KEYS = SsikssikKeys(link=USB_KEY, offroad="IsOffroad", progress="SsikJetlinkProgress",
                        spec="SsikJetlinkSpec", big_model=MODEL_KEY)

    def sync_wifi(self, client, hello, stopped):
      if self.get(WIFI_KEY):
        from openpilot.jetlink_wifi import sync
        sync(self, client, hello, stopped)

    def model_picker(self):
      from openpilot.jetlink_models import DrivingModels
      return DrivingModels(self)

    def camera(self) -> tuple[int, int, int, int]:
      # modeld takes the size from camerad's buffer; comma four's os04c10 is 1344x760
      from openpilot.common.transformations.camera import _os_fisheye
      from openpilot.common.transformations.model import MEDMODEL_INPUT_SIZE
      return _os_fisheye.width, _os_fisheye.height, *MEDMODEL_INPUT_SIZE

    def small_reset(self, small):
      return small.reset

    def put(self, key, value, *, block=False):
      params = self._params()
      (params.put if block else params.put_nonblocking)(key, value)

    def model_root(self):
      from jetlink.comma import root
      from openpilot.system.hardware.hw import Paths
      return Path('/data/media/0/models') if root.AGNOS else Path(Paths.comma_home()) / 'media' / '0' / 'models'

    def model_warp(self, small, cam_w, cam_h, model_w, model_h):
      from openpilot.selfdrive.modeld.jetlink_warp import CameraWarp
      return CameraWarp(self.warp_path(cam_w, cam_h, model_w, model_h), cam_w, cam_h, model_w, model_h)

    WARP_NAME = 'jetlink_warp_{cam_w}x{cam_h}_{model_w}x{model_h}.pkl'

  return Adapter


@cache
def adapter():
  # Also the entry point used by the short-lived parked provisioning subprocess.
  return _adapter_class()()


def owner_config():
  return _adapter_class().owner_config()


def main():
  from jetlink.comma import gadget
  # Never replay a power-off queued by a previous build, even on a late USB enable.
  gadget.finish_shutdown()
  _adapter_class().main()


@cache
def hooks():
  from openpilot.common.swaglog import cloudlog
  try:
    from jetlink.openpilot.hooks import Hooks
    return Hooks(4, adapter, log=cloudlog)
  except Exception:
    cloudlog.exception("Jetlink unavailable, retaining stock inference")
    return None


def status_label(offroad: bool) -> str:
  api = hooks()
  status = api.status() if api else None
  if status is None:
    return "unavailable"
  if offroad and status.enabled and status.progress:
    progress = status.progress
    if progress.get("code") == "n16_upgrade":
      return "N16 server needed"
    if progress.get("stage") in ("download", "upload", "build", "load"):
      return f"{progress['stage']} {int(100 * progress.get('frac', 0))}%"
  if offroad and status.enabled and not status.reason and not status.active and status.phase != "failed":
    # Read the owner's cached record only. Probing USB here would wake the Jetson.
    from jetlink.openpilot.status import owner_record
    _, live = owner_record()
    if live and not live.get("stopping") and live.get("mode") == "usb" and live.get("present"):
      if live.get("dormant"):
        return "USB idle"  # The host's actual sleep state is not observable over a released link.
      server = live.get("server")
      if isinstance(server, dict) and server.get("sleep_after") == 0 and status.phase == "prepared":
        return "Sleep off"
  return status.phase


def n16_map_active(params):
  if not params.get_bool(USB_KEY):
    return False
  from jetlink.openpilot.status import runtime
  from jetlink.spec import N16_SHAS
  running = runtime()
  return running.active and running.sha256 in N16_SHAS


def diagnostics():
  op = adapter()
  if not op.get(USB_KEY):
    return None
  api = hooks()
  status = api.status() if api else None
  if status is None:
    return None
  return {"label": "jetSON", "state": "ready" if status.active or status.ready else status.phase,
          "active": status.active, "severity": "error" if status.reason else "ok" if status.active else "unknown",
          "reason": status.reason or "", "sha256": status.running_sha256, "fresh": status.active,
          "addresses": [], "temp_c": None}


def hud_badge():
  api = hooks()
  status = api.status() if api else None
  if status is None:
    return None
  state = {
    "connecting": "joining", "preparing": "joining", "reconnecting": "retrying",
    "prepared": "ready", "waiting": "ready", "active": "running",
    "failed": "unavailable", "unavailable": "unavailable",
  }.get(status.phase)
  return ("jetSON", state) if state is not None else None


def badge():
  health = diagnostics()
  if not health:
    return None
  if health["active"]:
    return "jetSON 사용 중", "active"
  if health["severity"] == "error":
    return "jetSON 연결 오류", "error"
  if health["state"] == "ready":
    return "jetSON 준비됨", "ready"
  return None


def should_run(started, params, CP):
  if not params.get_bool(USB_KEY):
    return False
  api = hooks()
  return api is not None and api.should_run(started, params, CP)


if __name__ == "__main__":
  main()
