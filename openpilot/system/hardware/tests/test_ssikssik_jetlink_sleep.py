"""The fork's real params and Jetlink USB owner, with a simulated clock and port."""
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from jetlink.comma import gadget, owner
from jetlink.openpilot.settings import FileParams, Settings
from openpilot import jetlink_adapter as bridge
from openpilot.common.params import Params


class TestJetlinkSleep(unittest.TestCase):
  def setUp(self):
    root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(patch.dict(os.environ, {"PARAMS_ROOT": str(root), "OPENPILOT_PREFIX": "d"}))
    for name in ("SHUTDOWN_REQUEST", "DORMANT", "STATUS", "LINK", "SERVER"):
      self.enterContext(patch.object(gadget, name, root / name))
    self.clock = self.enterContext(patch("time.monotonic", return_value=1000.))
    self.attached = self.enterContext(patch.object(gadget, "host_attached", return_value=True))
    self.enterContext(patch.object(owner.root, "run", side_effect=AssertionError("unexpected hardware access")))
    self.params = Params()
    self.params.put_bool(bridge.USB_KEY, True)
    self.params.put_bool("IsOffroad", True)
    config = bridge.owner_config()
    settings = Settings(FileParams(config.params_dir), config.keys)
    usb = self.usb = owner.Owner([], settings=settings, chestnut_ids=config.chestnut_ids)
    self.addCleanup(usb.cable.close)
    usb.port = Mock()
    usb.lender = Mock(lent=False, listening=True)
    usb.transport = self.transport = Mock(lendable=True)
    usb.configured, usb.built_ios = True, False
    usb.tuned = "usb"  # The device has already been set up for a drive.
    usb.steer_draw = Mock()
    usb.ensure_gadget = Mock(return_value=True)
    usb.open_link = Mock(return_value=True)
    usb.spawn_worker = Mock()
    usb.note_marks()
    self.attached.reset_mock()
    usb.note_server("modeld", {"device": "orin", "sleep_after": 120})

  def test_release_after_idle_and_wake_on_next_drive(self):
    usb = self.usb
    self.clock.return_value += 59.5
    usb.step()
    self.transport.close.assert_not_called()
    self.clock.return_value += .5
    usb.step()
    self.transport.close.assert_called_once_with()
    self.assertTrue(gadget.dormant())
    self.attached.return_value = False
    self.clock.return_value += 31 * 3600
    usb.step()
    usb.open_link.assert_not_called()
    self.assertIsNone(gadget.pending_shutdown())
    self.params.put_bool("IsOffroad", False)
    usb.step()
    self.assertFalse(gadget.dormant())
    usb.open_link.assert_called_once_with()
    usb.spawn_worker.assert_not_called()

  def test_model_or_provisioning_keeps_usb_alive(self):
    usb = self.usb
    self.clock.return_value += 120
    usb.lender.lent = True
    usb.step()
    usb.lender.lent = False
    usb.worker = Mock()
    usb.worker.poll.return_value = None
    self.clock.return_value += 120
    usb.step()
    self.transport.close.assert_not_called()
    usb.worker.poll.return_value = usb.worker.returncode = 0
    usb.step()
    self.assertFalse(usb.dormant)
    self.clock.return_value += 60
    usb.step()
    self.assertTrue(usb.dormant)

  def test_server_without_sleep_keeps_usb(self):
    self.usb.note_server("modeld", {"device": "orin", "sleep_after": 0})
    self.clock.return_value += 3600
    self.usb.step()
    self.transport.close.assert_not_called()
    self.assertFalse(gadget.dormant())

  def test_settings_only_show_live_offroad_status(self):
    record = {"mode": "usb", "at": self.clock(), "present": True, "dormant": True, "server": {"sleep_after": 120}}
    with patch.object(bridge, "hooks") as hooks:
      status = hooks.return_value.status.return_value
      status.phase, status.enabled, status.active, status.reason = "prepared", True, False, None
      gadget.write_record(gadget.STATUS, record)
      self.assertEqual(bridge.status_label(True), "USB idle")
      self.assertEqual(bridge.status_label(False), "prepared")
      self.clock.return_value += gadget.HEARTBEAT_TIMEOUT + 1
      self.assertEqual(bridge.status_label(True), "prepared")
      record.update(at=self.clock(), dormant=False, server={"sleep_after": 0})
      gadget.write_record(gadget.STATUS, record)
      self.assertEqual(bridge.status_label(True), "Sleep off")
      status.phase, status.reason = "unavailable", "no warp"
      self.assertEqual(bridge.status_label(True), "unavailable")
      self.attached.assert_not_called()
