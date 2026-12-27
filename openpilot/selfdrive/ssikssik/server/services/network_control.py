"""Network settings the web can change, matching the on-device network page.

Secrets only travel over D-Bus: a command line would end up in procLog.
"""
from __future__ import annotations

import re
import subprocess
import threading
import time
import uuid
from contextlib import contextmanager
from typing import Any, Callable, Dict

from .lte_usage import MAX_LIMIT_MB
from .params import HAS_PARAMS, Params, get_param_value

NM = "org.freedesktop.NetworkManager"
NM_PATH = "/org/freedesktop/NetworkManager"
SETTINGS = NM + ".Settings"
CONNECTION = SETTINGS + ".Connection"
ACTIVE = NM + ".Connection.Active"
DEVICE = NM + ".Device"
WIRELESS = "802-11-wireless"
SECURITY = WIRELESS + "-security"

REPLY_TIMEOUT = 10
ACTIVATION_TIMEOUT = 45
ACTIVATED, DEACTIVATED = 2, 4

TETHERING_IP_ADDRESS = "192.168.43.1"
DEFAULT_TETHERING_PASSWORD = "swagswagcomma"

_job_lock = threading.Lock()
_job: Dict[str, Any] | None = None


class ChangeError(ValueError):
  """The message is a code the web translates."""


def _passphrase(value: str) -> bool:
  return re.fullmatch(r"[\x20-\x7e]{8,63}", value) is not None


def parse_change(body: Any) -> Dict[str, Any]:
  def text(key: str) -> str:
    value = body.get(key)
    if not isinstance(value, str):
      raise ChangeError("bad_request")
    return value

  if not isinstance(body, dict):
    raise ChangeError("bad_request")
  action = text("action")
  if action == "apn":
    apn = text("apn").strip()
    # The modem puts this inside a quoted AT command.
    if not re.fullmatch(r"[A-Za-z0-9._-]{0,100}", apn):
      raise ChangeError("invalid_apn")
    return {"action": action, "apn": apn}
  if action == "data_limit":
    limit = body.get("mb")
    if type(limit) is not int or not 0 <= limit <= MAX_LIMIT_MB:
      raise ChangeError("invalid_data_limit")
    return {"action": action, "mb": limit}
  if action == "tethering":
    if not isinstance(body.get("enabled"), bool):
      raise ChangeError("bad_request")
    return {"action": action, "enabled": body["enabled"]}
  if action == "tethering_password":
    password = text("password")
    if not _passphrase(password):
      raise ChangeError("invalid_password")
    return {"action": action, "password": password}
  if action == "hidden":
    ssid, password = text("ssid"), text("password")
    if not 1 <= len(ssid.encode("utf-8", "replace")) <= 32 or "\0" in ssid:
      raise ChangeError("invalid_ssid")
    if password and not _passphrase(password):
      raise ChangeError("invalid_password")
    return {"action": action, "ssid": ssid, "password": password}
  raise ChangeError("bad_request")


def tethering_ssid() -> str:
  dongle = str(get_param_value("DongleId", "") or "")
  return f"weedle-{dongle[:4]}" if dongle else "weedle"


def tethering_active() -> bool:
  """Whether the device's own hotspot profile is up on the Wi-Fi interface."""
  try:
    proc = subprocess.run(["nmcli", "-t", "-f", "NAME,DEVICE", "con", "show", "--active"],
                          check=False, capture_output=True, encoding="utf-8", errors="replace", timeout=2)
  except Exception:
    return False
  return proc.returncode == 0 and "Hotspot:wlan0" in proc.stdout.splitlines()


def current_job() -> Dict[str, Any] | None:
  """The last change. The browser usually loses its connection while one runs
  and reads the outcome after it is back."""
  with _job_lock:
    return dict(_job) if _job else None


def start_change(change: Dict[str, Any], finished: Callable[[], Any]) -> bool:
  """Save the APN or data limit now, or start a Wi-Fi change in the background.

  False means another change is still running."""
  global _job
  if change["action"] == "apn":
    if not HAS_PARAMS:
      raise RuntimeError("params unavailable")
    if change["apn"]:
      Params().put("GsmApn", change["apn"])
    else:
      Params().remove("GsmApn")
    return True

  if change["action"] == "data_limit":
    if not HAS_PARAMS:
      raise RuntimeError("params unavailable")
    Params().put_int("GsmDataLimit", change["mb"])
    return True

  ssid = tethering_ssid()
  share = _shares_cellular()
  with _job_lock:
    if _job and _job["state"] == "running":
      return False
    _job = {"id": _job["id"] + 1 if _job else 1, "action": change["action"], "state": "running"}

  def worker() -> None:
    state = "failed"
    try:
      # Let the reply reach the browser before its network goes away.
      time.sleep(1)
      _apply(change, ssid, share)
      state = "done"
    except Exception as exc:
      print(f"[device_network] {change['action']} failed: {exc}")
    try:
      finished()
    except Exception as exc:
      print(f"[device_network] refresh failed: {exc}")
    with _job_lock:
      if _job:
        _job["state"] = state

  threading.Thread(target=worker, name="device-network-change", daemon=True).start()
  return True


def _shares_cellular() -> bool:
  """As on the device: tethered clients may only use the owner's own SIM.

  get_param_value would read an unset number as 0, which means own SIM.
  """
  return HAS_PARAMS and Params().get("PrimeType") in (0, 2)


def _apply(change: Dict[str, Any], hotspot: str, share: bool) -> None:
  with open_control() as control:
    try:
      if change["action"] == "tethering":
        control.set_tethering(hotspot, change["enabled"])
      elif change["action"] == "tethering_password":
        control.set_tethering_password(hotspot, change["password"])
      else:
        control.connect_hidden(change["ssid"], change["password"])
    finally:
      # NetworkManager turns forwarding on with every hotspot start, including
      # one that only brings the hotspot back after a failed change.
      if not share and control.tethering_active():
        try:
          _block_forwarding()
        except Exception:
          control.set_tethering(hotspot, False)
          raise


def _block_forwarding() -> None:
  subprocess.run(["sudo", "sysctl", "net.ipv4.ip_forward=0"], check=True, stdout=subprocess.DEVNULL, timeout=10)


@contextmanager
def open_control():
  from jeepney.io.blocking import open_dbus_connection
  with open_dbus_connection(bus="SYSTEM") as bus:
    yield Control(bus)


class Control:
  """One-shot NetworkManager changes; every call waits for the real outcome."""

  def __init__(self, bus):
    self._bus = bus

  def _call(self, path: str, interface: str, method: str, signature: str | None = None, args: tuple = ()) -> tuple:
    from jeepney import DBusAddress, new_method_call
    from jeepney.low_level import MessageType
    address = DBusAddress(path, bus_name=NM, interface=interface)
    reply = self._bus.send_and_get_reply(new_method_call(address, method, signature, args), timeout=REPLY_TIMEOUT)
    if reply.header.message_type != MessageType.method_return:
      raise RuntimeError(f"NetworkManager {method} failed: {reply.body}")
    return reply.body

  def _property(self, path: str, interface: str, name: str) -> Any:
    return self._call(path, "org.freedesktop.DBus.Properties", "Get", "ss", (interface, name))[0][1]

  def _device(self) -> str:
    return self._call(NM_PATH, NM, "GetDeviceByIpIface", "s", ("wlan0",))[0]

  def _profiles(self, ssid: str, access_point: bool) -> list[str]:
    """Saved Wi-Fi profiles for `ssid`, either access points or stations."""
    found = []
    for path in self._call(NM_PATH + "/Settings", SETTINGS, "ListConnections")[0]:
      try:
        wifi = self._call(path, CONNECTION, "GetSettings")[0].get(WIRELESS)
      except RuntimeError:
        continue  # deleted between the two calls
      if wifi and bytes(wifi.get("ssid", ("ay", b""))[1]) == ssid.encode("utf-8") \
         and (wifi.get("mode", ("s", ""))[1] == "ap") == access_point:
        found.append(path)
    return found

  def _hotspot(self, ssid: str) -> str:
    profiles = self._profiles(ssid, True)
    if profiles:
      return profiles[0]
    return self._call(NM_PATH + "/Settings", SETTINGS, "AddConnection", "a{sa{sv}}", (hotspot_settings(ssid),))[0]

  def _active(self, device: str) -> tuple[str, str] | None:
    """The active connection on the Wi-Fi interface and its saved profile."""
    active = self._property(device, DEVICE, "ActiveConnection")
    return None if active == "/" else (active, self._property(active, ACTIVE, "Connection"))

  def _activate(self, profile: str, device: str) -> str:
    return self._call(NM_PATH, NM, "ActivateConnection", "ooo", (profile, device, "/"))[0]

  def _wait(self, active: str) -> None:
    deadline = time.monotonic() + ACTIVATION_TIMEOUT
    while time.monotonic() < deadline:
      try:
        state = self._property(active, ACTIVE, "State")
      except RuntimeError:
        break  # the object vanishes once NetworkManager gives up on it
      if state == ACTIVATED:
        return
      if state == DEACTIVATED:
        break
      time.sleep(0.25)
    raise RuntimeError("Wi-Fi connection was not established")

  def _restore(self, previous: str | None, device: str) -> None:
    """Bring the previous network back so a failed change cannot leave the device unreachable."""
    if previous:
      try:
        self._wait(self._activate(previous, device))
      except Exception as exc:
        print(f"[device_network] restore failed: {exc}")

  def tethering_active(self) -> bool:
    """Whether wlan0 is an access point; an unreadable state counts as one."""
    try:
      current = self._active(self._device())
      if current is None:
        return False
      return self._call(current[1], CONNECTION, "GetSettings")[0][WIRELESS]["mode"][1] == "ap"
    except Exception:
      return True

  def set_tethering(self, ssid: str, enabled: bool) -> None:
    device = self._device()
    hotspot = self._hotspot(ssid)
    current = self._active(device)
    active, previous = current or (None, None)
    if not enabled:
      if previous == hotspot:
        self._call(NM_PATH, NM, "DeactivateConnection", "o", (active,))
      return
    if previous == hotspot:
      return
    try:
      self._wait(self._activate(hotspot, device))
    except Exception:
      self._restore(previous, device)
      raise

  def set_tethering_password(self, ssid: str, password: str) -> None:
    hotspot = self._hotspot(ssid)
    settings = self._call(hotspot, CONNECTION, "GetSettings")[0]
    old = self._call(hotspot, CONNECTION, "GetSecrets", "s", (SECURITY,))[0].get(SECURITY, {}).get("psk")
    device = self._device()
    current = self._active(device)
    settings[SECURITY]["psk"] = ("s", password)
    self._call(hotspot, CONNECTION, "Update", "a{sa{sv}}", (settings,))
    if current and current[1] == hotspot:
      try:
        self._wait(self._activate(hotspot, device))
      except Exception:
        if old:
          settings[SECURITY]["psk"] = old
          self._call(hotspot, CONNECTION, "Update", "a{sa{sv}}", (settings,))
        self._restore(hotspot, device)
        raise

  def connect_hidden(self, ssid: str, password: str) -> None:
    device = self._device()
    replaced = self._profiles(ssid, False)
    current = self._active(device)
    # Volatile until it works: a wrong password must not be saved.
    profile, active, _ = self._call(NM_PATH, NM, "AddAndActivateConnection2", "a{sa{sv}}ooa{sv}",
                                    (hidden_settings(ssid, password), device, "/", {"persist": ("s", "volatile")}))
    try:
      self._wait(active)
      self._call(profile, CONNECTION, "Save")
    except Exception:
      try:
        self._call(profile, CONNECTION, "Delete")
      except Exception:
        pass  # already gone with the failed activation
      self._restore(current[1] if current else None, device)
      raise
    for old in replaced:
      try:
        self._call(old, CONNECTION, "Delete")
      except RuntimeError as exc:
        print(f"[device_network] old profile: {exc}")


def hidden_settings(ssid: str, password: str) -> Dict[str, Any]:
  """The same profile the on-device page saves for a hidden network."""
  settings = {
    "connection": {
      "type": ("s", WIRELESS),
      "uuid": ("s", str(uuid.uuid4())),
      "id": ("s", f"openpilot connection {ssid}"),
      "autoconnect-retries": ("i", 0),
    },
    WIRELESS: {"ssid": ("ay", ssid.encode("utf-8")), "hidden": ("b", True), "mode": ("s", "infrastructure")},
    "ipv4": {"method": ("s", "auto"), "dns-priority": ("i", 600)},
    "ipv6": {"method": ("s", "auto"), "dns-priority": ("i", 600)},
  }
  if password:
    settings[SECURITY] = {"key-mgmt": ("s", "wpa-psk"), "auth-alg": ("s", "open"), "psk": ("s", password)}
  return settings


def hotspot_settings(ssid: str) -> Dict[str, Any]:
  """The hotspot profile the on-device page creates at startup."""
  return {
    "connection": {
      "type": ("s", WIRELESS),
      "uuid": ("s", str(uuid.uuid4())),
      "id": ("s", "Hotspot"),
      "autoconnect-retries": ("i", 0),
      "interface-name": ("s", "wlan0"),
      "autoconnect": ("b", False),
    },
    WIRELESS: {"band": ("s", "bg"), "mode": ("s", "ap"), "ssid": ("ay", ssid.encode("utf-8"))},
    SECURITY: {
      "group": ("as", ["ccmp"]),
      "key-mgmt": ("s", "wpa-psk"),
      "pairwise": ("as", ["ccmp"]),
      "proto": ("as", ["rsn"]),
      "psk": ("s", DEFAULT_TETHERING_PASSWORD),
    },
    "ipv4": {
      "method": ("s", "shared"),
      "address-data": ("aa{sv}", [{"address": ("s", TETHERING_IP_ADDRESS), "prefix": ("u", 24)}]),
      "gateway": ("s", TETHERING_IP_ADDRESS),
      "never-default": ("b", True),
    },
    "ipv6": {"method": ("s", "ignore")},
  }
