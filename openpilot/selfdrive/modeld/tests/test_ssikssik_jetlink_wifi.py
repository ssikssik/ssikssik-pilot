import base64
import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from cryptography.exceptions import InvalidTag
from jeepney.low_level import HeaderFields, MessageType

from jetlink.client import JetlinkClient
from jetlink.openpilot.provision import ProvisioningRun
from openpilot import jetlink_wifi as wifi
from openpilot.jetlink_adapter import USB_KEY, WIFI_KEY, WIFI_STATUS
from tools.jetlink import ssikssik_wifi as receiver

TEST_PROFILE = {"ssid": b"test-only".hex(), "security": "wpa-psk", "psk": "dummy:test123", "hidden": True}


class Params(dict):
  def put(self, key, value, block=False):
    self[key] = value

  def remove(self, key):
    self.pop(key, None)


class TestWifi(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.enterContext(patch.object(receiver, "STATE", Path(tmp.name)))
    self.key = receiver.identity()
    self.public = receiver.raw_public(self.key)
    self.peer = hashlib.sha256(self.public).hexdigest()
    self.challenge = bytes(range(16))
    self.offer = {"key": base64.b64encode(self.public).decode(), "challenge": self.challenge.hex()}
    self.params = Params({USB_KEY: True, "IsOffroad": True})
    self.profile = self.enterContext(patch.object(wifi, "active_profile", return_value=TEST_PROFILE))
    self.client = Mock()
    self.client.wifi_exchange.side_effect = lambda p: self.offer if p == "offer" else {"queued": True}

  def run_sync(self, enabled=1, stopped=False):
    wifi.sync(self.params, self.client, {"ssikssik_wifi": enabled}, lambda: stopped)

  def pair(self):
    self.assertTrue(wifi.select(self.params))
    self.run_sync()
    self.assertEqual(self.params[WIFI_STATUS], {"state": "confirm", "peer": self.peer})
    self.assertFalse(wifi.select(self.params, "d" * 64))
    self.assertTrue(wifi.select(self.params, self.peer))
    self.profile.assert_not_called()

  def test_roundtrip_and_stop(self):
    self.pair()
    self.run_sync()
    self.assertEqual(self.params[WIFI_STATUS], {"state": "sent"})
    packet = self.client.wifi_exchange.call_args.args[0]
    self.assertNotIn(TEST_PROFILE["psk"], str(self.params) + str(self.client.mock_calls))
    self.assertNotIn(TEST_PROFILE["ssid"], str(self.params) + str(self.client.mock_calls))
    data = (self.challenge.hex() + packet).encode()
    self.assertEqual(receiver.unseal(receiver.identity(), data), (b"test-only", "wpa-psk", TEST_PROFILE["psk"], True))
    with self.assertRaises(InvalidTag):
      receiver.unseal(self.key, b"1" * 32 + data[32:])
    with self.assertRaises(InvalidTag):
      receiver.unseal(self.key, data[:-4] + b"AAAA")
    self.assertTrue(wifi.select(self.params, ""))
    self.run_sync()
    self.profile.assert_called_once()
    self.assertNotIn(WIFI_KEY, self.params)

  def test_reject_before_secret_access(self):
    self.run_sync()
    self.params[WIFI_KEY] = {"peer": self.peer}
    self.run_sync(stopped=True)
    self.run_sync(enabled=0)
    self.assertEqual(self.params[WIFI_STATUS]["state"], "upgrade")
    for key in ("IsOffroad", USB_KEY):
      self.params[key] = False
      self.run_sync()
      self.assertFalse(wifi.select(self.params))
      self.params[key] = True
    self.client.wifi_exchange.assert_not_called()
    self.params[WIFI_KEY] = {"peer": "b" * 64}
    self.run_sync()
    self.assertEqual(self.params[WIFI_STATUS]["state"], "different")
    self.profile.assert_not_called()

  def test_ignition_changes_mid_read(self):
    self.pair()
    def start():
      self.params["IsOffroad"] = False
      return TEST_PROFILE
    self.profile.side_effect = start
    self.run_sync()
    self.assertEqual([c.args[0] for c in self.client.wifi_exchange.call_args_list], ["offer", "offer"])

  def test_missing_unsupported_and_errors(self):
    self.pair()
    for outcome in ("missing", "unsupported", RuntimeError(TEST_PROFILE["psk"])):
      self.profile.side_effect = [outcome]
      self.run_sync()
      self.assertEqual(self.params[WIFI_STATUS]["state"], outcome if isinstance(outcome, str) else "failed")
    self.assertNotIn(TEST_PROFILE["psk"], str(self.params))
    self.assertTrue(all(c.args == ("offer",) for c in self.client.wifi_exchange.call_args_list))

  def test_validation(self):
    for fields in ({"ssid": ""}, {"ssid": "aa" * 33}, {"psk": "short"}, {"hidden": 1}, {"security": "wep"}):
      packet = wifi.seal(self.public, self.challenge, TEST_PROFILE | fields)
      with self.assertRaises(ValueError):
        receiver.unseal(self.key, (self.challenge.hex() + packet).encode())
    packet = wifi.seal(self.public, self.challenge, TEST_PROFILE | {"security": "sae", "psk": "테스트"})
    self.assertEqual(receiver.unseal(self.key, (self.challenge.hex() + packet).encode())[1], "sae")

  def test_connection_lifecycle(self):
    net = Mock()
    net.current.return_value = "/old"
    net.saved_path.return_value = "/previous"
    net.connected.return_value = True
    profile = (b"test", "sae", "dummy123", False)
    self.assertTrue(receiver.apply(net, profile))
    net.begin.assert_not_called()
    net.connected.return_value = False
    net.begin.return_value = ("/new", "/candidate")
    net.wait.return_value = False
    self.assertFalse(receiver.apply(net, profile))
    net.rollback.assert_called_once_with("/new", "/candidate", "/previous")
    net.save.assert_not_called()
    net.wait.return_value = True
    net.save.side_effect = [RuntimeError(), "ours", "replacement"]
    with self.assertRaises(RuntimeError):
      receiver.apply(net, profile)
    self.assertEqual(net.rollback.call_count, 2)
    self.assertTrue(receiver.apply(net, profile))
    net.retire.assert_not_called()
    self.assertTrue(receiver.apply(net, profile))
    net.retire.assert_called_once_with("ours")

  def test_parked_hello_only(self):
    transport = Mock()
    with self.assertRaises(ValueError):
      JetlinkClient(transport, name="modeld").wifi_exchange("offer")
    client = JetlinkClient(transport, name="provision")
    response = {"ssikssik_wifi_result": self.offer, "cached_models": []}
    with patch.object(client, "_expect", return_value=SimpleNamespace(payload=json.dumps(response).encode())):
      self.assertEqual(client.wifi_exchange("offer"), self.offer)
    self.assertEqual(transport.send_json.call_args.args[2]["client"]["ssikssik_wifi"], "offer")

  def test_adapter_preserves_upstream_keys(self):
    from dataclasses import fields
    from jetlink.openpilot.interface import Keys
    from openpilot.jetlink_adapter import adapter, owner_config
    for keys in (adapter().keys, owner_config().keys):
      self.assertEqual(keys.wifi_sync, WIFI_KEY)
      self.assertEqual(fields(keys), fields(Keys))
    self.assertFalse(hasattr(Keys, "wifi_sync"))

  def test_manual_request_with_cached_engine(self):
    parts = Mock()
    parts.settings.mode.return_value = "usb"
    parts.settings.keys.wifi_sync = WIFI_KEY
    parts.op.get.return_value = {"pair": True}
    job = ProvisioningRun(parts)
    with patch("jetlink.openpilot.provision.gadget.pending_shutdown", return_value=None), \
         patch("jetlink.openpilot.provision.gadget.host_attached", return_value=False), \
         patch.object(job, "has_work", return_value=False), patch.object(job, "open_link", return_value=False) as open_link:
      self.assertFalse(job.run())
      open_link.assert_called_once()
      parts.op.get.return_value = None
      self.assertTrue(job.run())
      open_link.assert_called_once()


class TestActiveNetwork(unittest.TestCase):
  def test_dbus_active_only(self):
    security = "802-11-wireless-security"
    calls = []
    def answer(msg, timeout):
      method = msg.header.fields[HeaderFields.member]
      calls.append(method)
      if method == "Get":
        fields = {"ActiveConnections": ("ao", ["/active"]), "State": ("u", 2),
                  "Type": ("s", "802-11-wireless"), "Connection": ("o", "/profile")}
        value = fields[msg.body[1]]
      elif method == "GetSettings":
        value = {"802-11-wireless": {"ssid": ("ay", b"test-only"), "hidden": ("b", True)},
                 security: {"key-mgmt": ("s", "wpa-psk")}}
      else:
        self.assertEqual((method, msg.body), ("GetSecrets", (security,)))
        value = {security: {"psk": ("s", TEST_PROFILE["psk"])}}
      return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.method_return), body=(value,))
    with patch("jeepney.io.blocking.open_dbus_connection") as dbus:
      dbus.return_value.__enter__.return_value.send_and_get_reply.side_effect = answer
      self.assertEqual(wifi.active_profile(), TEST_PROFILE)
    self.assertNotIn("ListConnections", calls)
    self.assertEqual(calls.count("GetSecrets"), 1)
