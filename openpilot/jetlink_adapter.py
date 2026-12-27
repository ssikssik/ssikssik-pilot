"""USB Jetlink bridge. The process manager and USB owner must not import modeld."""
from functools import cache
from pathlib import Path

from openpilot import jetlink_park as park

USB_KEY = "SsikssikJetlinkUSB"
LEGACY_USB_KEY = "SsikJetlinkUSB"
MODEL_KEY = "SsikssikJetlinkModel"
NEXT_MODEL_KEY = "SsikssikJetlinkNextModel"
WIFI_KEY = "SsikssikJetlinkWifi"
WIFI_STATUS = "SsikssikJetlinkWifiStatus"
PROGRESS_KEY = "SsikssikJetlinkProgress"
SPEC_KEY = "SsikssikJetlinkSpec"
OWNER = "jetlinkd"


def migrate_jetlink_params(params):
  # clear_all removes unregistered files. Publish persistent values before it
  # runs, without ever replacing a newer selection. Progress is boot-local.
  root = Path(params.get_param_path())
  for legacy, key in ((LEGACY_USB_KEY, USB_KEY), ("SsikJetlinkModel", MODEL_KEY), ("SsikJetlinkSpec", SPEC_KEY)):
    old = root / legacy
    if old.is_file() and not old.is_symlink():
      try:
        (root / key).hardlink_to(old)
      except FileExistsError:
        pass


class DriveModelSelection:
  """Only the manager publishes a requested model to the live Jetlink slot."""
  def __init__(self):
    self.started = None

  def update(self, params, started):
    from openpilot.common import model_policy
    previous, self.started = self.started, started
    parked = started and park.in_park()
    step = model_policy.drive_step(previous, started, parked)
    if not step or not params.get_bool(USB_KEY):
      return
    from openpilot.jetlink_models import effective_sha, lookup, selected_sha
    request = params.get(NEXT_MODEL_KEY)
    published = False
    if isinstance(request, dict):
      allow_request = True
      if step == 2:
        # A manager restart during the same drive is not a new drive.
        from openpilot.common.big_model_catalog import boot_id
        origin = request.get("boot")
        boot = boot_id()
        if not model_policy.new_boot(origin, boot):
          allow_request = False
      if allow_request:
        sha = request.get("sha256")
        if lookup(sha):
          target = effective_sha(params, sha)
          if (row := lookup(target)) and target != selected_sha(params) and (not parked or park.in_park()):
            params.put(MODEL_KEY, {"sha256": target, "displayName": row[0]})
            if parked:
              park.request()
            published = True
    if not published and step != 2:
      current = selected_sha(params)
      target = effective_sha(params, current)
      if target != current and (row := lookup(target)) and (not parked or park.in_park()):
        params.put(MODEL_KEY, {"sha256": target, "displayName": row[0]})
        if parked:
          park.request()
    # Writers only update NEXT_MODEL_KEY. Do not remove a newer concurrent request.


@cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.stock import Stock

  # Keep Jetlink's public Keys dataclass and protocol compatible with upstream.
  class SsikssikKeys(Keys):
    wifi_sync = WIFI_KEY
    usb_updates = True
    noo_option = "JetlinkOrinNooV8"

    @staticmethod
    def usb_park():
      from jetlink.comma import root
      if root.AGNOS:
        from openpilot import jetlink_sc7
        if jetlink_sc7.OPT_IN.is_file():
          return jetlink_sc7
      return None

    @staticmethod
    def usb_recovery(params):
      # Settings.offroad() treats missing params at boot as parked. Recovery
      # needs a positive signal, or a fresh stationary, disengaged P sample.
      return ((params.raw("IsOffroad") == b"1" and params.raw("IsOnroad") == b"0") or park.in_park())

    @staticmethod
    def park_update():
      if park.in_park():
        from openpilot.jetlink_update import request_in_park
        request_in_park(adapter())

    park_service = staticmethod(park.servicing)
    park_request = staticmethod(park.pending)
    park_done = staticmethod(park.complete)

  class Adapter(Stock):
    # This fork exposes USB only. Params BOOL uses the same 0/1 bytes as the link mode.
    ADAPTER_MODULE = "openpilot.jetlink_adapter"
    KEYS = SsikssikKeys(link=USB_KEY, offroad="IsOffroad", progress=PROGRESS_KEY,
                        spec=SPEC_KEY, big_model=MODEL_KEY)

    def parked_ip_allowed(self):
      return (self.get(USB_KEY) is True and self.get("IsOffroad") is True
              and self.get("IsOnroad") is False and self.get("IsEngaged") is False)

    def observe_server(self, hello):
      from openpilot.jetlink_update import observe_version, trt11_peer
      observe_version(self, hello.get("ssikssik_update_v1"), trt11_peer(hello))

    def update_server(self, client, hello, stopped, progress):
      from openpilot.jetlink_update import update
      return update(self, client, hello, stopped, progress)

    def provision_noo(self, client, hello, stopped, progress, reconnect):
      from openpilot.jetlink_update import provision_noo
      return provision_noo(self, client, hello, stopped, progress, reconnect)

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
  from jetlink.spec import NAV_SHAS
  running = runtime()
  from jetlink.spec import PARALLAX_SHA
  return running.active and (running.sha256 in NAV_SHAS or
                             (running.sha256 == PARALLAX_SHA and params.get_bool("JetlinkOrinNooV8")))


def diagnostics():
  op = adapter()
  if not op.get(USB_KEY):
    return None
  api = hooks()
  status = api.status() if api else None
  if status is None:
    return None
  health = status.health if status.active and status.health else {}
  parked_ip = False
  if not status.active and not status.reason and getattr(type(op), "parked_ip_allowed", None) and op.parked_ip_allowed():
    import time
    from jetlink.comma.owner import DORMANT_HOLD
    from jetlink.openpilot.health import host_addresses
    from jetlink.openpilot.status import owner_record
    _, live = owner_record()
    note = live and live.get("parked_ip")
    if (isinstance(note, dict) and live.get("udc") == "configured" and live.get("link") == "usb"
        and not live.get("dormant") and not live.get("stopping") and not live.get("worker")
        and type(note.get("at")) in (int, float) and 0 <= time.monotonic() - note["at"] < DORMANT_HOLD):
      parked_ip = True
      if (addresses := host_addresses(note.get("addresses"))) is not None:
        health = {"addresses": addresses}
  return {"label": "jetSON", "state": "ready" if status.active or status.ready else status.phase,
          "active": status.active, "severity": "error" if status.reason else "ok" if status.active else "unknown",
          "reason": status.reason or "", "sha256": status.running_sha256,
          "noo_v8": getattr(status, "running_noo_v8", False), "fresh": bool(health) and not parked_ip, "parked_ip": parked_ip,
          "addresses": health.get("addresses", []), "reports_ip": "addresses" in health,
          "temp_c": health.get("temp_c"), "gpu_load_pct": health.get("gpu_load_pct"),
          "gpu_clock_mhz": health.get("gpu_clock_mhz"),
          "power_w": health.get("power_w"), "fan_rpm": health.get("fan_rpm")}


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
    return "jetSON", "active"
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
