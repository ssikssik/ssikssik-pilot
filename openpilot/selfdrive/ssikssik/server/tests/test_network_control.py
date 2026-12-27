import threading
from contextlib import nullcontext

import pytest

from openpilot.selfdrive.ssikssik.server.services import device_info, network_control as nc


@pytest.fixture(autouse=True)
def fresh_job(monkeypatch):
  monkeypatch.setattr(nc, "_job", None)
  monkeypatch.setattr(nc.time, "sleep", lambda _seconds: None)


def test_accepts_what_the_device_page_accepts():
  assert nc.parse_change({"action": "apn", "apn": " lte.sktelecom.com "})["apn"] == "lte.sktelecom.com"
  assert nc.parse_change({"action": "apn", "apn": ""})["apn"] == ""
  assert nc.parse_change({"action": "data_limit", "mb": 1500})["mb"] == 1500
  assert nc.parse_change({"action": "tethering", "enabled": True})["enabled"] is True
  assert nc.parse_change({"action": "hidden", "ssid": "우리집 5G", "password": ""})["ssid"] == "우리집 5G"


@pytest.mark.parametrize("body, code", [
  ({"action": "apn", "apn": 'a","b'}, "invalid_apn"),
  ({"action": "apn", "apn": "a\rAT+CFUN=0"}, "invalid_apn"),
  ({"action": "data_limit", "mb": -1}, "invalid_data_limit"),
  ({"action": "data_limit", "mb": 1_000_001}, "invalid_data_limit"),
  ({"action": "data_limit", "mb": 1.5}, "invalid_data_limit"),
  ({"action": "data_limit", "mb": True}, "invalid_data_limit"),
  ({"action": "tethering", "enabled": 1}, "bad_request"),
  ({"action": "tethering_password", "password": "short"}, "invalid_password"),
  ({"action": "tethering_password", "password": "비밀번호비밀번호"}, "invalid_password"),
  ({"action": "tethering_password", "password": "swagswag\n"}, "invalid_password"),
  ({"action": "hidden", "ssid": "", "password": ""}, "invalid_ssid"),
  ({"action": "hidden", "ssid": "가" * 11, "password": ""}, "invalid_ssid"),
  ({"action": "hidden", "ssid": "home", "password": "1234"}, "invalid_password"),
  ({"action": "forget"}, "bad_request"),
  ([], "bad_request"),
])
def test_rejects_values_the_modem_or_wifi_cannot_take(body, code):
  with pytest.raises(nc.ChangeError, match=f"^{code}$"):
    nc.parse_change(body)


def test_one_change_runs_at_a_time_and_its_outcome_stays_readable(monkeypatch):
  release, refreshed = threading.Event(), threading.Event()

  def apply(change, _ssid, _share):
    release.wait(5)
    if change["action"] == "hidden":
      raise RuntimeError("wrong password")

  monkeypatch.setattr(nc, "_apply", apply)
  hidden = {"action": "hidden", "ssid": "home", "password": "12345678"}
  assert nc.start_change(hidden, refreshed.set)
  assert nc.current_job() == {"id": 1, "action": "hidden", "state": "running"}
  assert not nc.start_change({"action": "tethering", "enabled": True}, refreshed.set)
  worker = next(t for t in threading.enumerate() if t.name == "device-network-change")
  release.set()
  worker.join(5)
  assert refreshed.is_set()
  assert device_info.get_device_network_snapshot()["job"] == {"id": 1, "action": "hidden", "state": "failed"}


@pytest.mark.parametrize("prime_type, shared", [(None, False), (-1, False), (0, True), (1, False), (2, True)])
def test_an_unknown_sim_is_never_shared(monkeypatch, prime_type, shared):
  class FakeParams:
    def get(self, key):
      assert key == "PrimeType"
      return prime_type

  monkeypatch.setattr(nc, "HAS_PARAMS", True)
  monkeypatch.setattr(nc, "Params", FakeParams)
  assert nc._shares_cellular() is shared


class Bus:
  """NetworkManager double keyed by (method, path)."""

  def __init__(self, state, connected="/home", failing=()):
    self.state, self.connected, self.failing, self.calls = state, connected, failing, []

  def __call__(self, path, interface, method, signature=None, args=()):
    self.calls.append((method, path, args))
    if method in self.failing:
      raise RuntimeError(method)
    if method == "GetDeviceByIpIface":
      return ("/dev",)
    if method == "ListConnections":
      return (["/hotspot", "/home", "/old"],)
    if method == "GetSettings":
      ssid, mode = {"/hotspot": (b"weedle", "ap"), "/home": (b"home", "infrastructure"), "/old": (b"secret", "infrastructure")}[path]
      return ({nc.WIRELESS: {"ssid": ("ay", ssid), "mode": ("s", mode)}, nc.SECURITY: {}},)
    if method == "Get":
      return (("v", {"ActiveConnection": "/active", "Connection": self.connected, "State": self.state}[args[1]]),)
    if method == "GetSecrets":
      return ({nc.SECURITY: {"psk": ("s", "old password")}},)
    if method == "ActivateConnection":
      return ("/new-active",)
    if method == "AddAndActivateConnection2":
      return ("/new", "/new-active", {})
    return ()


def control(state, **kwargs):
  result = nc.Control(None)
  result._call = Bus(state, **kwargs)
  return result


def activated(target):
  return [args[0] for method, _, args in target._call.calls if method == "ActivateConnection"]


def test_a_hidden_network_that_cannot_be_saved_is_dropped_too():
  target = control(nc.ACTIVATED, failing=("Save", "Delete"))
  with pytest.raises(RuntimeError):
    target.connect_hidden("secret", "12345678")
  assert ("Delete", "/new", ()) in target._call.calls
  assert activated(target) == ["/home"]
  assert ("Delete", "/old", ()) not in target._call.calls


def test_a_hotspot_that_rejects_its_new_password_gets_the_old_one_back():
  target = control(nc.DEACTIVATED, connected="/hotspot")
  with pytest.raises(RuntimeError):
    target.set_tethering_password("weedle", "new password")
  assert [method for method, _, _ in target._call.calls].count("Update") == 2
  # The double keeps the caller's dict, so this is what the last Update carried.
  assert [args for method, _, args in target._call.calls if method == "Update"][-1][0][nc.SECURITY]["psk"] == ("s", "old password")
  assert activated(target) == ["/hotspot", "/hotspot"]


@pytest.mark.parametrize("share, connected, blocked", [(False, "/hotspot", 1), (True, "/hotspot", 0), (False, "/home", 0)])
def test_forwarding_is_blocked_whenever_the_hotspot_is_left_running(monkeypatch, share, connected, blocked):
  target, calls = control(nc.DEACTIVATED, connected=connected), []
  monkeypatch.setattr(nc, "open_control", lambda: nullcontext(target))
  monkeypatch.setattr(nc, "_block_forwarding", lambda: calls.append(1))
  with pytest.raises(RuntimeError):
    nc._apply({"action": "hidden", "ssid": "secret", "password": "12345678"}, "weedle", share)
  assert len(calls) == blocked


def test_an_unreadable_wifi_state_counts_as_a_running_hotspot():
  assert control(nc.ACTIVATED, connected="/hotspot").tethering_active()
  assert not control(nc.ACTIVATED).tethering_active()
  assert control(nc.ACTIVATED, failing=("GetSettings",)).tethering_active()


def test_a_hotspot_that_cannot_be_blocked_is_turned_off(monkeypatch):
  def fail():
    raise OSError("sysctl")

  target = control(nc.ACTIVATED, connected="/hotspot")
  monkeypatch.setattr(nc, "open_control", lambda: nullcontext(target))
  monkeypatch.setattr(nc, "_block_forwarding", fail)
  with pytest.raises(OSError):
    nc._apply({"action": "tethering", "enabled": True}, "weedle", False)
  assert ("DeactivateConnection", nc.NM_PATH, ("/active",)) in target._call.calls


def test_a_failed_hidden_network_is_dropped_and_the_old_one_comes_back():
  target = control(nc.DEACTIVATED)
  with pytest.raises(RuntimeError):
    target.connect_hidden("secret", "12345678")
  assert ("Delete", "/new", ()) in target._call.calls
  assert activated(target)[-1] == "/home"
  assert not any(method == "Save" or path == "/old" and method == "Delete" for method, path, _ in target._call.calls)


def test_a_working_hidden_network_is_saved_and_replaces_its_old_profile():
  target = control(nc.ACTIVATED)
  target.connect_hidden("secret", "12345678")
  assert [(method, path) for method, path, _ in target._call.calls[-2:]] == [("Save", "/new"), ("Delete", "/old")]


def test_a_failed_hotspot_restores_wifi_and_turning_it_off_ignores_other_networks():
  target = control(nc.DEACTIVATED)
  with pytest.raises(RuntimeError):
    target.set_tethering("weedle", True)
  assert activated(target)[-1] == "/home"
  target = control(nc.ACTIVATED)
  target.set_tethering("weedle", False)
  assert not any(method == "DeactivateConnection" for method, _, _ in target._call.calls)
