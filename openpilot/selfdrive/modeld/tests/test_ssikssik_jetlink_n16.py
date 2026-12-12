"""No hardware: the parked selector, N16 inputs and both USB frame layouts."""
import json
import os
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from jetlink import protocol as P
from jetlink.client import JetlinkClient
from jetlink.comma.owner import Owner
from jetlink.openpilot.link import ModelMissing, open_link
from jetlink.openpilot.model_state import JetlinkModelState
from jetlink.openpilot.parts import Parts
from jetlink.openpilot.provision import ProvisioningRun
from jetlink.registry.index import RegistryError, VerifyError
from jetlink.registry.lfs import Pointer
from jetlink.spec import N16_KR5_SHA, N16_KR8_SHA, N16_SHAS, ModelSpec
from jetlink.transport.base import LinkError, LinkTimeout
from openpilot import jetlink_adapter as bridge
from openpilot.common.params import Params
from openpilot.jetlink_models import (BEHAVIOR, BEHAVIOR_SOURCE, FAIRY, MODELS, MODEL_GROUPS, N16_SHA,
                                      _bind_behavior, choose_model, n16_selected, requested_sha, selected_sha)


class TestPicker(unittest.TestCase):
  def setUp(self):
    root = self.enterContext(tempfile.TemporaryDirectory())
    self.enterContext(patch.dict(os.environ, {"PARAMS_ROOT": root, "OPENPILOT_PREFIX": "d"}))
    self.params = Params()
    self.parts = Parts(bridge.adapter())

  def test_local_choices(self):
    p = self.params
    self.assertEqual(selected_sha(p), FAIRY)
    self.assertFalse(choose_model(p, N16_SHA))
    p.put_bool(bridge.USB_KEY, True)
    self.assertFalse(choose_model(p, N16_SHA))
    p.put_bool("IsOffroad", True)
    session = bridge.DriveModelSelection()
    for sha, (name, size, _) in MODELS.items():
      self.assertTrue(choose_model(p, sha))
      session.update(p, False)
      self.assertEqual(n16_selected(p), name.startswith("N16 "))
      row = self.parts.models.selected_model()
      self.assertEqual((row['oid'], row['size'], row['name']), (sha, size, name))
      self.assertIn(bridge.MODEL_KEY, self.parts.settings.marks())
      self.assertIsNone(self.parts.models.hello_pick())
    self.assertFalse(choose_model(p, "b" * 64))
    p.put(bridge.MODEL_KEY, {"sha256": ["bad"]})
    self.assertEqual(selected_sha(p), FAIRY)

  def test_next_drive_keeps_the_live_slot_and_owner_marks_stable(self):
    p = self.params
    p.put_bool(bridge.USB_KEY, True)
    p.put_bool("IsOnroad", True)
    p.put(bridge.MODEL_KEY, {"sha256": FAIRY})
    marks = self.parts.settings.marks()
    session = bridge.DriveModelSelection()
    session.update(p, True)
    for sha in (N16_SHA, N16_KR8_SHA, FAIRY, N16_KR5_SHA):
      self.assertTrue(choose_model(p, sha))
      session.update(p, True)
      self.assertEqual(requested_sha(p), sha)
      self.assertEqual(self.parts.models.selected_model()['oid'], FAIRY)
      self.assertEqual(marks, self.parts.settings.marks())
    # Restarting the manager or reconnecting the Jetson during this drive must not consume it.
    session = bridge.DriveModelSelection()
    session.update(p, True)
    self.assertEqual(selected_sha(p), FAIRY)
    p.put_bool("IsOnroad", False)
    p.put_bool("IsOffroad", True)
    session.update(p, False)
    self.assertEqual(selected_sha(p), N16_KR5_SHA)
    parked_marks = self.parts.settings.marks()
    session.update(p, False)
    self.assertEqual(self.parts.settings.marks(), parked_marks)
    session.update(p, True)
    self.assertEqual(self.parts.models.selected_model()['oid'], N16_KR5_SHA)

  def test_request_at_start_boundary_and_cold_boot(self):
    p = self.params
    p.put_bool(bridge.USB_KEY, True)
    p.put_bool("IsOffroad", True)
    session = bridge.DriveModelSelection()
    session.update(p, False)
    self.assertTrue(choose_model(p, N16_SHA))
    session.update(p, True)
    self.assertEqual(selected_sha(p), N16_SHA)
    with patch("openpilot.common.big_model_catalog.boot_id", return_value="first"):
      self.assertTrue(choose_model(p, N16_KR8_SHA))
      bridge.DriveModelSelection().update(p, True)
      self.assertEqual(selected_sha(p), N16_SHA)
    with patch("openpilot.common.big_model_catalog.boot_id", return_value="second"):
      bridge.DriveModelSelection().update(p, True)
      self.assertEqual(selected_sha(p), N16_KR8_SHA)
    p.put(bridge.NEXT_MODEL_KEY, {"sha256": ["broken"], "boot": "first"})
    session.update(p, False)
    self.assertIsNone(requested_sha(p))
    self.assertEqual(selected_sha(p), N16_KR8_SHA)

  def test_catalog_has_distinct_choices_and_cache_files(self):
    keys = [sha for group in MODEL_GROUPS.values() for sha in group]
    self.assertEqual(len(keys), 39)
    self.assertEqual(list(MODELS), keys)
    self.assertEqual(len({sha[:16] for sha in keys}), len(keys))
    self.assertEqual(len({name for name, _, _ in MODELS.values()}), len(keys))
    self.assertEqual(set(MODEL_GROUPS["N16"]), N16_SHAS)
    self.assertNotIn(BEHAVIOR_SOURCE, MODELS)
    exports = [url for _, _, url in MODELS.values() if url]
    self.assertEqual(len(exports), len(set(exports)))
    for sha in keys:
      self.assertRegex(sha, r"^[0-9a-f]{64}$")
      self.assertGreater(MODELS[sha][1], 0)

  def test_lfs_only_and_replaced_exports_keep_the_requested_hash(self):
    models = self.parts.models
    for sha, (_, size, export) in MODELS.items():
      if export is not None and sha != FAIRY:
        continue
      pointer = Pointer(sha, size)
      with patch("openpilot.jetlink_models.lfs_download", side_effect=VerifyError("moved")) as direct, \
           patch("jetlink.openpilot.models.Models._fetch_once", return_value="cached") as lfs:
        self.assertEqual(models._fetch_once(pointer, "cached", None, None), "cached")
        lfs.assert_called_once_with(pointer, "cached", None, None)
        self.assertEqual(direct.call_count, int(export is not None))

  def test_behavior_preparation_checks_source_and_never_publishes_a_bad_file(self):
    self.params.put(bridge.MODEL_KEY, {"sha256": BEHAVIOR})
    models = self.parts.models
    self.assertFalse(models.selected_model()["server_fetch"])
    dest = Path(self.enterContext(tempfile.TemporaryDirectory())) / "conditioned.onnx"
    size = MODELS[BEHAVIOR][1]
    def bad_source(url, pointer, source, **kwargs):
      self.assertEqual(pointer, Pointer(BEHAVIOR_SOURCE, size))
      source.write_bytes(b"invalid")
    with patch("openpilot.jetlink_models.lfs_download", side_effect=bad_source), self.assertRaises(VerifyError):
      models._fetch_once(Pointer(BEHAVIOR, size), dest, None, None)
    self.assertFalse(dest.exists())
    self.assertFalse(dest.with_suffix(".source").exists())

  def test_behavior_initializer_and_cancellation(self):
    source = Path(self.enterContext(tempfile.TemporaryDirectory())) / "sample"
    dest = source.with_suffix(".onnx")
    # A single 219-byte graph input record. Pin the equivalent TensorProto independently.
    record = b'Z\xd8\x01\n\rbehavior_cond'.ljust(219)
    with patch("openpilot.jetlink_models._BEHAVIOR_OFFSET", 0):
      for cancel, error in ((True, RegistryError), (False, VerifyError)):
        source.write_bytes(record)
        with self.assertRaises(error):
          _bind_behavior(source, dest, lambda: cancel)
        self.assertFalse(dest.exists())
      source.write_bytes(record)
      with patch("openpilot.jetlink_models.BEHAVIOR", "3e242b2823252b56b41e352880d663602d635b3675c28a0258784f0299d90b8f"):
        self.assertEqual(_bind_behavior(source, dest, None), dest)
      self.assertEqual(dest.stat().st_size, len(record))
      self.assertFalse(source.exists())

  def test_carrot_exports_are_distinct_and_pinned(self):
    self.assertEqual({MODELS[sha][0] for sha in N16_SHAS}, {"N16 Nav", "N16 KR v5", "N16 KR v8"})
    paths, urls = set(), set()
    for sha in (N16_SHA, N16_KR5_SHA, N16_KR8_SHA):
      self.params.put(bridge.MODEL_KEY, {"sha256": sha})
      models = self.parts.models
      model = models.selected_model()
      path = models.model_path(model)
      paths.add(path)
      with patch("openpilot.jetlink_models.lfs_download", return_value=path) as fetch:
        self.assertEqual(models._fetch_once(Pointer(sha, model["size"]), path, None, None), path)
        url, pointer, dest = fetch.call_args.args
        self.assertTrue(url.startswith("https://"))
        self.assertEqual((pointer.oid, pointer.size, dest), (sha, 814591107, path))
        urls.add(url)
    self.assertEqual((len(paths), len(urls)), (3, 3))

  def test_server_only_fetches_public_engine_hashes(self):
    for sha in (BEHAVIOR, FAIRY):
      with self.subTest(sha=sha):
        self.params.put(bridge.MODEL_KEY, {"sha256": sha})
        run = ProvisioningRun(self.parts)
        run.client = Mock()
        run.hello = Mock(return_value={"protocol": 3})
        self.parts.progress = Mock()
        with patch.object(self.parts.models, "shipped_model_path", return_value=None), patch("jetlink.openpilot.link.ensure") as ensure:
          ensure.return_value.sha256 = sha
          self.assertTrue(run.provision())
          self.assertEqual(ensure.call_args.kwargs["fetch"], sha != BEHAVIOR)

  def test_older_server_never_builds_n16(self):
    for sha in N16_SHAS:
      with self.subTest(sha=sha):
        self.params.put(bridge.MODEL_KEY, {"sha256": sha})
        run = ProvisioningRun(self.parts)
        run.client = Mock()
        run.hello = Mock(return_value={"protocol": 3})
        self.parts.progress = Mock()
        self.assertTrue(run.provision())
        self.assertEqual(self.parts.progress.report.call_args.kwargs["code"], "n16_upgrade")
        run.client.ensure_engine.assert_not_called()

  def test_no_prefetch_without_compatible_host(self):
    for sha in N16_SHAS:
      with self.subTest(sha=sha):
        self.params.put(bridge.MODEL_KEY, {"sha256": sha})
        run = ProvisioningRun(self.parts)
        run.fetch_model = Mock()
        self.parts.progress = Mock()
        with patch('jetlink.openpilot.provision.gadget.read_record', return_value={"protocol": 3}):
          run.without_jetson()
        run.fetch_model.assert_not_called()
        self.assertEqual(self.parts.progress.report.call_args.kwargs["code"], "waiting_for_host")

  def test_no_other_cached_pick_onroad(self):
    for sha in MODELS.keys() - {FAIRY}:
      with self.subTest(sha=sha):
        self.params.put(bridge.MODEL_KEY, {"sha256": sha})
        client = Mock()
        client.hello.return_value = {"cached_models": [FAIRY], "loaded": FAIRY}
        with patch("jetlink.openpilot.link.connect_patiently", return_value=client), self.assertRaises(ModelMissing):
          open_link(self.parts, Mock())
        client.ensure_engine.assert_not_called()

  def test_new_selection_during_build(self):
    owner = Mock(settings=self.parts.settings, seen=self.parts.settings.marks())
    owner.note_marks.side_effect = lambda: setattr(owner, "seen", self.parts.settings.marks())
    owner.worker.poll.return_value = owner.worker.returncode = 0
    self.params.put(bridge.MODEL_KEY, {"sha256": N16_SHA})
    self.assertFalse(Owner.worker_running(owner))
    self.assertIn(bridge.MODEL_KEY, Owner.wanted(owner))


class TestFrames(unittest.TestCase):
  def setUp(self):
    self.tx = Mock(datagrams=False)
    self.c = JetlinkClient(self.tx, want_hidden=False)
    self.spec = ModelSpec(N16_SHA, 814591107, 4, {"new_img": (2, 6, 2, 2), "desire": (8,), "traffic_convention": (1, 2),
                          "action_t": (1, 2), "navigation": (1, 47), "nav_map": (1, 1, 256, 256)}, {"outputs": (1, 18580)}, {}, None)
    self.image = bytes(48)
    self.map = bytes([9]) * 65536
    self.floats = np.zeros(59, np.float32)

  def test_modeld_packs_and_clears_navigation(self):
    self.tx.recv.side_effect = LinkTimeout("no pending replies")
    self.c.n16, self.c.spec = True, self.spec
    state = JetlinkModelState(self.c, self.spec, Mock(output=self.image), face=Mock(desire_len=8), log=Mock(), event=Mock())
    frames = dict.fromkeys(("img", "big_img"), SimpleNamespace(data=self.image))
    transforms = dict.fromkeys(frames)
    inputs = {"desire_pulse": np.zeros(8), "action_t": [0., 1.], "traffic_convention": [1., 0.]}
    turn = np.zeros(47, dtype=np.float32)
    turn[10], turn[-1] = 1., 1.25
    blank = np.zeros((256, 256), dtype=np.uint8)
    for extra, expected in [({"navigation": turn, "nav_map": self.map}, 16),
                            ({"navigation": turn, "nav_map": blank}, 16),
                            ({"nav_map": blank}, 32), ({}, 0)]:
      state.prepare(frames, transforms, {**inputs, **extra})
      state.send()
      parts = self.tx.send.call_args.args[2]
      np.testing.assert_array_equal(np.frombuffer(parts[2], dtype=np.float32)[12:], extra.get("navigation", np.zeros(47)))
      if extra.get("nav_map") is blank and expected == 16:
        self.assertEqual(bytes(parts[-1]), bytes(65536))
      self.assertEqual(P.unpack_infer_req(parts[0])[1] & 48, expected)

  def test_capability_required(self):
    for sha in N16_SHAS:
      with self.subTest(sha=sha), self.assertRaises(LinkError):
        self.c.ensure_engine(sha, self.spec.nbytes)
    self.tx.send_json.assert_not_called()

  def test_each_engine_gets_its_own_first_map(self):
    self.c.n16 = True
    for sha in (N16_SHA, N16_KR5_SHA, N16_KR8_SHA, N16_SHA):
      with self.subTest(sha=sha):
        spec = replace(self.spec, sha256=sha)
        reply = json.dumps({"state": "ready", "spec": spec.to_dict()}).encode()
        with patch.object(self.c, "_expect", return_value=SimpleNamespace(payload=reply)):
          self.assertEqual(self.c.ensure_engine(sha, spec.nbytes).packed_nelem, 59)
        self.c.infer_begin(self.image, self.floats, nav_map=self.map)
        parts = self.tx.send.call_args.args[2]
        self.assertEqual(P.unpack_infer_req(parts[0])[1] & 48, 16)
        self.assertEqual(bytes(parts[3]), self.map)

  def test_malformed_korean_export_is_refused(self):
    self.c.n16 = True
    bad = replace(self.spec, sha256=N16_KR8_SHA, input_shapes={**self.spec.input_shapes, "navigation": (1, 46)})
    reply = json.dumps({"state": "ready", "spec": bad.to_dict()}).encode()
    with patch.object(self.c, "_expect", return_value=SimpleNamespace(payload=reply)), self.assertRaisesRegex(LinkError, "wrong N16 layout"):
      self.c.ensure_engine(N16_KR8_SHA, bad.nbytes)

  def test_route_reuse_and_clearing(self):
    self.c.n16, self.c.spec = True, self.spec
    self.assertEqual(self.spec.packed_nelem, 59)
    for pixels, expected, reset in [(self.map, 16, True), (self.map, 32, False), (None, 0, False), (self.map, 16, False)]:
      self.c.infer_begin(self.image, self.floats, reset=reset, nav_map=pixels)
      parts = self.tx.send.call_args.args[2]
      self.assertEqual(P.unpack_infer_req(parts[0])[1] & 48, expected)
      self.assertEqual(len(parts), 4 if expected == 16 else 3)
    with self.assertRaises(LinkError):
      self.c.infer_begin(self.image, self.floats, nav_map=b'0')

  def test_busy_skip_and_preloaded(self):
    self.c.n16, self.c.spec = True, self.spec
    self.tx.try_send.return_value = False
    self.assertIsNone(self.c.infer_begin(self.image, self.floats, nav_map=self.map, skip_if_busy=True))
    self.c.infer_begin(None, self.floats, preloaded=True, nav_map=self.map)
    parts = self.tx.send.call_args.args[2]
    self.assertEqual(P.unpack_infer_req(parts[0])[1], 8 | 16)
    self.assertEqual([len(p) for p in parts], [8, 236, 65536])


def test_maps_follow_the_live_jetlink_model():
  params = Mock()
  with patch("jetlink.openpilot.status.runtime") as runtime:
    params.get_bool.return_value = False
    assert not bridge.n16_map_active(params)
    runtime.assert_not_called()
    params.get_bool.return_value = True
    for sha in N16_SHAS:
      runtime.return_value = SimpleNamespace(active=True, sha256=sha)
      assert bridge.n16_map_active(params)
      runtime.return_value.active = False
      assert not bridge.n16_map_active(params)
    runtime.return_value = SimpleNamespace(active=True, sha256=FAIRY)
    assert not bridge.n16_map_active(params)
