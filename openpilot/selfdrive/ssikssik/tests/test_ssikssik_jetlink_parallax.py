"""Tests for Jetson Parallax V4.3.1 on ssikssik JetLink V3."""
from __future__ import annotations

from dataclasses import replace
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
import pytest

from jetlink import protocol as P
from jetlink.client import JetlinkClient
from jetlink.openpilot.joining import JoiningModelState
from jetlink.openpilot.model_state import JetlinkModelState
from jetlink.registry.lfs import Pointer
from jetlink.spec import (ModelSpec, N16_BYTES, N16_SHA, PARALLAX_BYTES, PARALLAX_OUTPUTS, PARALLAX_SHA)
from jetlink.transport.base import LinkError, LinkTimeout, Message
from openpilot import jetlink_adapter as bridge, jetlink_catalog as catalog, jetlink_models as models
from openpilot.cereal import car, log
from openpilot.selfdrive.modeld.parallax import policy
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads import v4
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
from openpilot.selfdrive.modeld.parallax.vision import sidenet
from openpilot.selfdrive.modeld.parse_model_outputs import Parser


@pytest.fixture(autouse=True)
def side_net_in_this_thread(monkeypatch):
  """These tests run frames faster than a camera, so the side net answers at once instead of from its own process."""
  made = []

  def make():
    made.append(sidenet.SideNet(sidenet.side_weights(v4.weights())))
    made[-1].close = Mock()
    return made[-1]
  monkeypatch.setattr(sidenet, "SideProcess", make)
  return made


REPO = Path(__file__).resolve().parents[4]
PARALLAX_SPEC_DICT = json.loads((REPO / "openpilot/selfdrive/modeld/model_catalog/parallax.json").read_text(encoding="utf-8"))


class FakeParams:
  def __init__(self):
    self.values: dict[str, object] = {}

  def get(self, key, block=False, return_default=False):
    return self.values.get(key)

  def put(self, key, value):
    self.values[key] = value

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value):
    self.values[key] = bool(value)

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def put_int(self, key, value):
    self.values[key] = int(value)

  def remove(self, key):
    self.values.pop(key, None)


class FakeSM(dict):
  def tick(self, now):
    self.logMonoTime = {k: int(now * 1e9) for k in self}
    self.recv_time = dict.fromkeys(self, now)
    self.valid = self.alive = dict.fromkeys(self, True)


def make_sm():
  cs = NS(gearShifter="drive", carrotCruise=1, vEgo=13., leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
          brakePressed=False, gasPressed=False, softHoldActive=0)
  sm = FakeSM(carState=cs, controlsState=NS(curvature=0.), liveCalibration=None)
  sm.tick(20.)
  return sm


def make_parallax_spec() -> ModelSpec:
  return ModelSpec.from_dict(PARALLAX_SPEC_DICT)


def make_springbok_spec() -> ModelSpec:
  return replace(make_parallax_spec(), sha256=models.SPRINGBOCK, nbytes=766137036,
                 output_shapes={"outputs": (1, 18452)})


def test_drive_model_selection_parallax_lifecycle(monkeypatch):
  p = FakeParams()
  p.put_bool(bridge.USB_KEY, True)
  p.put_bool("IsOffroad", True)
  p.put_int("SsikssikCruiseMode", 0)
  park_state = {"parked": False, "requests": 0}
  monkeypatch.setattr(bridge.park, "in_park", lambda: park_state["parked"])
  monkeypatch.setattr(bridge.park, "request", lambda: park_state.__setitem__("requests", park_state["requests"] + 1))

  session = bridge.DriveModelSelection()

  # Offroad: selecting Springbok with mode 0 stays on Springbok.
  with patch("openpilot.common.big_model_catalog.boot_id", return_value="boot-1"):
    assert models.choose_model(p, models.SPRINGBOCK)
  session.update(p, False)
  assert models.selected_sha(p) == models.SPRINGBOCK

  # Offroad: toggling SsikssikCruiseMode to 1 promotes to Parallax even without re-choosing model.
  p.put_int("SsikssikCruiseMode", 1)
  session.update(p, False)
  assert models.selected_sha(p) == PARALLAX_SHA

  # Re-selecting Springbok while already on Parallax with mode 1 wakes park.request().
  before = park_state["requests"]
  with patch("openpilot.common.big_model_catalog.boot_id", return_value="boot-1"):
    assert models.choose_model(p, models.SPRINGBOCK)
  assert park_state["requests"] == before + 1

  # Offroad without NEXT_MODEL_KEY: toggling mode 1 -> 0 -> 3 demotes and promotes cleanly.
  p.remove(bridge.NEXT_MODEL_KEY)
  p.put_int("SsikssikCruiseMode", 0)
  session.update(p, False)
  assert models.selected_sha(p) == models.SPRINGBOCK
  p.put_int("SsikssikCruiseMode", 3)
  session.update(p, False)
  assert models.selected_sha(p) == PARALLAX_SHA

  # Mid-drive (started=True, previous=True, not parked): NEVER swaps on mode toggle or choose_model.
  p.put_bool("IsOffroad", False)
  p.put_bool("IsOnroad", True)
  session.update(p, True)  # transition False -> True
  assert models.selected_sha(p) == PARALLAX_SHA
  p.put_int("SsikssikCruiseMode", 0)
  with patch("openpilot.common.big_model_catalog.boot_id", return_value="boot-1"):
    assert models.choose_model(p, models.SPRINGBOCK)
  session.update(p, True)
  assert models.selected_sha(p) == PARALLAX_SHA

  # Mid-drive manager restart (same boot, not parked): NEVER swaps.
  with patch("openpilot.common.big_model_catalog.boot_id", return_value="boot-1"):
    bridge.DriveModelSelection().update(p, True)
  assert models.selected_sha(p) == PARALLAX_SHA

  # Cold boot into onroad with previous-boot NEXT_MODEL_KEY: applies effective model.
  with patch("openpilot.common.big_model_catalog.boot_id", return_value="boot-2"):
    bridge.DriveModelSelection().update(p, True)
  assert models.selected_sha(p) == models.SPRINGBOCK

  # P-gear park window (started=True, parked=True): promotes/demotes and wakes park.request().
  p.remove(bridge.NEXT_MODEL_KEY)
  park_state["parked"] = True
  park_state["requests"] = 0
  p.put_int("SsikssikCruiseMode", 2)
  session.update(p, True)
  assert models.selected_sha(p) == PARALLAX_SHA
  assert park_state["requests"] == 1
  p.put_int("SsikssikCruiseMode", 0)
  session.update(p, True)
  assert models.selected_sha(p) == models.SPRINGBOCK
  assert park_state["requests"] == 2

  # Non-Springbok models are completely unaffected by SsikssikCruiseMode.
  park_state["parked"] = False
  p.put_bool("IsOnroad", False)
  p.put_bool("IsOffroad", True)
  p.put_int("SsikssikCruiseMode", 2)
  for sha in (models.FAIRY, N16_SHA):
    with patch("openpilot.common.big_model_catalog.boot_id", return_value="boot-2"):
      assert models.choose_model(p, sha)
    session.update(p, False)
    assert models.selected_sha(p) == sha


def test_driving_models_fetches_parallax_by_usb():
  p = FakeParams()
  p.put(bridge.MODEL_KEY, {"sha256": PARALLAX_SHA})
  op = NS(get=p.get, get_bool=p.get_bool, get_int=p.get_int, model_root=lambda: Path("/tmp"))
  dm = models.DrivingModels(op)
  selected = dm.selected_model()
  assert selected == {
    "oid": PARALLAX_SHA,
    "name": "Springbok + Parallax V4.3.1",
    "size": PARALLAX_BYTES,
    "ref": None,
    "server_fetch": False,
  }
  assert dm.name_for(PARALLAX_SHA) == "Springbok + Parallax V4.3.1"
  release = json.loads((REPO / "openpilot/selfdrive/modeld/model_catalog/parallax-release.json").read_text())
  assert release["model"] == {"sha256": PARALLAX_SHA, "size": PARALLAX_BYTES, "url": models.PARALLAX_URL}
  assert models.PARALLAX_URL.endswith("/carrot-parallax-v35-74830595ed4276e9/big_driving_supercombo.onnx")
  pointer = Pointer(PARALLAX_SHA, PARALLAX_BYTES)
  with patch("openpilot.jetlink_models.lfs_download", return_value="cached") as dl:
    assert dm._fetch_once(pointer, "cached", None, None) == "cached"
    dl.assert_called_once_with(models.PARALLAX_URL, pointer, "cached", progress=None, should_stop=None)


def test_client_ensure_engine_and_want_hidden_for_parallax_only():
  tx = Mock(datagrams=False)
  tx.link_info.return_value = {}
  client = JetlinkClient(tx, want_hidden=False)
  px_spec = make_parallax_spec()
  sb_spec = make_springbok_spec()
  fairy_spec = replace(sb_spec, sha256=models.FAIRY)
  n16_spec = ModelSpec(N16_SHA, N16_BYTES, 4,
                       {"new_img": (2, 6, 2, 2), "desire": (8,), "traffic_convention": (1, 2),
                        "action_t": (1, 2), "navigation": (1, 47), "nav_map": (1, 1, 256, 256)},
                       {"outputs": (1, 18580)}, {"hidden_state": slice(2066, 18450)}, None)

  def ensure(spec: ModelSpec):
    reply = json.dumps({"state": "ready", "spec": spec.to_dict()}).encode()
    with patch.object(client, "_expect", return_value=SimpleNamespace(payload=reply)):
      return client.ensure_engine(spec.sha256, spec.nbytes)

  # Invalid Parallax layouts must be rejected and leave _force_hidden False.
  bad_specs = [
    replace(px_spec, nbytes=PARALLAX_BYTES - 1),
    replace(px_spec, output_shapes={"outputs": (1, 18452)}),
    replace(px_spec, output_slices={**px_spec.output_slices, "hidden_state": slice(0, 10)}),
    replace(px_spec, input_shapes={k: v for k, v in px_spec.input_shapes.items() if k != "new_img"}),
    replace(px_spec, input_shapes={**px_spec.input_shapes, "nav_map": (1, 1, 256, 256)}),
  ]
  for bad in bad_specs:
    with pytest.raises(LinkError, match="wrong Parallax layout"):
      ensure(bad)
    assert not client._force_hidden

  # Valid Parallax engine forces Flag.WANT_HIDDEN and returns all 22,040 floats.
  assert ensure(px_spec).output_nelem == PARALLAX_OUTPUTS
  assert client._force_hidden
  warped = bytes(px_spec.warped_nbytes)
  packed = np.zeros(px_spec.packed_nelem, dtype=np.float32)
  seq = client.infer_begin(warped, packed, frame_id=7)
  sent_parts = tx.send.call_args.args[2]
  fid, flags = P.unpack_infer_req(sent_parts[0])
  assert fid == 7 and bool(flags & P.Flag.WANT_HIDDEN)

  raw_out = np.arange(PARALLAX_OUTPUTS, dtype=np.float32) * 0.001
  resp_payload = memoryview(P.pack_infer_resp(7, P.Status.OK, 1000, 100, 1100) + raw_out.tobytes())
  out = client._take_reply(Message(P.Msg.INFER_RESP, seq, 0, resp_payload))
  np.testing.assert_array_equal(out, raw_out)

  # Non-Parallax models MUST NOT set Flag.WANT_HIDDEN.
  client.n16 = True
  for other in (sb_spec, fairy_spec, n16_spec):
    ensure(other)
    assert not client._force_hidden
    other_warped = bytes(other.warped_nbytes)
    other_packed = np.zeros(other.packed_nelem, dtype=np.float32)
    client.infer_begin(other_warped, other_packed, frame_id=8)
    _, other_flags = P.unpack_infer_req(tx.send.call_args.args[2][0])
    assert not (other_flags & P.Flag.WANT_HIDDEN)

  # hello() also clears _force_hidden.
  ensure(px_spec)
  assert client._force_hidden
  with patch.object(client, "_expect", return_value=SimpleNamespace(payload=b"{}")):
    client.hello()
  assert not client._force_hidden


def SimpleNamespace(**kw):
  return NS(**kw)


def _make_model_state(px_spec: ModelSpec):
  tx = Mock(datagrams=False, last_receive={}, net_drops=lambda: None)
  tx.recv.side_effect = LinkTimeout("no pending replies")
  client = JetlinkClient(tx, want_hidden=False)
  reply = json.dumps({"state": "ready", "spec": px_spec.to_dict()}).encode()
  with patch.object(client, "_expect", return_value=NS(payload=reply)):
    client.ensure_engine(px_spec.sha256, px_spec.nbytes)
  warp_out = bytes(px_spec.warped_nbytes)
  warp = Mock(output=warp_out)
  face = NS(constants=None, lat_smooth_seconds=0.0, long_smooth_seconds=0.3,
            get_action_from_model=None, desire_len=8, parser=Parser)
  logger = Mock()
  state = JetlinkModelState(client, px_spec, warp, face=face, log=logger, event=Mock())
  return state, client, tx, logger


@pytest.mark.parametrize("mode,rhd", [(0, False), (1, False), (2, False), (2, True), (3, False)])
def test_model_state_parallax_v3_end_to_end(monkeypatch, mode, rhd):
  px_spec = make_parallax_spec()
  state, client, tx, _ = _make_model_state(px_spec)
  sm = make_sm()
  reference = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
  sm["carState"].parallaxAutoState = 1
  reference.context.rhd = rhd
  rng = np.random.default_rng(19)
  traffic = np.array([0., 1.], dtype=np.float32) if rhd else np.array([1., 0.], dtype=np.float32)
  frames = {"img": NS(data=bytes(64)), "big_img": NS(data=bytes(64))}
  transforms = {"img": np.eye(3, dtype=np.float32), "big_img": np.eye(3, dtype=np.float32)}

  # Malformed traffic_convention fails closed.
  bad_meta = NS(frame_id=0, timestamp_eof=20_000_000_000, timestamp_sof=20_000_000_000)
  assert policy.sample(2, sm, bad_meta, bad_meta, True, 20.06, np.array([1., 1.])) is None

  now = 20.06
  monkeypatch.setattr(policy, "time", NS(monotonic=lambda: now))

  for i in range(33):
    now = 20.06 + i * 0.05
    sm.tick(now)
    ts = 20_000_000_000 + i * 50_000_000
    meta = NS(frame_id=i, timestamp_eof=ts, timestamp_sof=ts)
    row = rng.normal(0., 0.1, PARALLAX_OUTPUTS).astype(np.float32)
    pred = reference.step_output(i, ts, 13., 0., False, False, row.copy())

    req = policy.sample(mode, sm, meta, meta, True, now, traffic)
    inputs = {
      "desire_pulse": np.zeros(8, dtype=np.float32),
      "traffic_convention": traffic,
      "action_t": np.array([0.2, 0.3], dtype=np.float32),
      "_parallax_req": req,
    }
    state.prepare(frames, transforms, inputs)
    assert "_parallax_req" not in inputs
    state.send()
    seq = state._frame.seq
    fid = state._frame_id
    resp = Message(P.Msg.INFER_RESP, seq, 0, memoryview(P.pack_infer_resp(fid, P.Status.OK, 5000, 100, 5100) + row.tobytes()))
    with patch.object(client, "_expect", return_value=resp):
      outputs = state.end()

    action = log.ModelDataV2.Action(desiredCurvature=0.001, desiredAcceleration=0.5)
    policy.publish(outputs, action, mode, sm, meta, meta, True, now - 0.035)
    assert action.desiredAcceleration == 0.5 and action.desiredCurvature == pytest.approx(0.001)
    if mode in (1, 2, 3) and i >= 30:
      assert action.parallaxMode == mode
      assert action.parallaxAcceleration == pytest.approx(pred.acceleration)
      assert action.parallaxCurvature == pytest.approx(pred.curvature if mode in (2, 3) else 0.0)
      assert action.parallaxShouldStop == pred.should_stop
      if mode == 2:
        assert action.parallaxCurvature != 0.0
        assert state._parallax_runner.context.rhd is rhd
    else:
      assert action.parallaxMode == 0


def test_side_net_process_ends_with_its_model(side_net_in_this_thread):
  state, _, _, _ = _make_model_state(make_parallax_spec())
  row = np.zeros(PARALLAX_OUTPUTS, np.float32)
  for i in range(2):
    state._step_parallax(row, (0, 13., 0., False, False, i, 10**10 + i * 50_000_000, False))
  assert len(side_net_in_this_thread) == 1
  state.close()
  side_net_in_this_thread[0].close.assert_called_once_with()
  assert state._parallax_runner is None


def test_parallax_v3_side_and_masked_audio_match_v4_local_runner():
  state, _, _, _ = _make_model_state(make_parallax_spec())
  reference = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
  from openpilot.selfdrive.modeld.parallax.sensors import Sensors
  sensors = Sensors.__new__(Sensors)
  rng = np.random.default_rng(404)
  sm = make_sm()
  for i in range(33):
    ts = 20_000_000_000 + i * 50_000_000
    now = ts * 1e-9 + .06
    sm.tick(now)
    meta = NS(frame_id=i, timestamp_eof=ts, timestamp_sof=ts)
    sm["carState"].parallaxAutoState = int(i >= 31)
    sm["carState"].leftBlindspot, sm["carState"].rightBlindspot = i % 3 == 0, i % 4 == 0
    reference.set_blindspot(i % 3 == 0, i % 4 == 0)
    req = policy.sample(3, sm, meta, meta, True, now, [1., 0.])
    assert req[0] == (2 if i >= 31 else 0)
    row = rng.normal(0., .1, PARALLAX_OUTPUTS).astype(np.float32)
    strips = rng.integers(0, 256, size=(2, 80, 80), dtype=np.uint8)
    mask = np.arange(16) % 2 == 0
    mel = rng.normal(size=(16, 128)).astype(np.float32)
    audio = (mel * mask[:, None], mask)
    strips = strips, rng.integers(0, 256, size=(80, 304), dtype=np.uint8)
    sensors.strips = Mock(return_value=strips)
    local = sensors.local(req, None, None, None, (mel, mask))
    sensors.strips.assert_called_once_with(None, None, None, wide=True)
    np.testing.assert_array_equal(local[-1][0], audio[0])
    reference.prepare_side(i, strips)
    pred = reference.step_output(i, ts, 13., 0., False, False, row.copy(), audio=audio, history_only=i < 31)
    outputs = {}
    result = state._step_parallax(row, local, outputs)
    if i >= 31:
      assert state._parallax_runner.heads.side_used
    assert state._parallax_runner.context.blindspot == (i % 3 == 0, i % 4 == 0)
    if getattr(pred, "horn", None) is not None and i >= 31:
      from openpilot.selfdrive.modeld.parallax.scene import publish_horn
      model = log.ModelDataV2.new_message()
      publish_horn(model, outputs["_parallax_horn"])
      np.testing.assert_array_equal(list(model.modelRequests.hornProbs), pred.horn)
    else:
      assert "_parallax_horn" not in outputs
    if i < 31:
      assert result is None
    else:
      np.testing.assert_allclose(result, [2., pred.acceleration, pred.curvature, pred.should_stop], atol=1e-6)


@pytest.mark.parametrize("blocked", ["gasPressed", "brakePressed", "softHoldActive", "carrotCruise"])
def test_parallax_passive_context_updates_without_action_and_resumes_immediately(blocked):
  state, _, _, _ = _make_model_state(make_parallax_spec())
  sm = make_sm()
  cs = sm["carState"]
  cs.vEgo, cs.standstill, cs.vEgoRaw = -.0011, True, 0.
  reference = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
  rng = np.random.default_rng(39)
  for i in range(36):
    passive = i < 32 or i == 34
    setattr(cs, blocked, int(not passive) if blocked == "carrotCruise" else passive)
    ts = 20_000_000_000 + i * 50_000_000
    now = ts * 1e-9 + .06
    sm.tick(now)
    meta = NS(frame_id=i, timestamp_eof=ts, timestamp_sof=ts)
    req = policy.sample(2, sm, meta, meta, True, now, [1., 0.])
    assert req[:2] == (0 if passive else 2, 0.)
    row = rng.normal(0., .1, PARALLAX_OUTPUTS).astype(np.float32)
    pred = reference.step_output(i, ts, 0., 0., False, False, row.copy())
    state._parallax_req = req
    out = state._outputs(row)
    assert state._parallax_runner.context.last_frame_id == i
    if passive:
      assert "_parallax" not in out
    else:
      np.testing.assert_allclose(out["_parallax"], [2., pred.acceleration, np.deg2rad(pred.prediction[2] / 2.), pred.should_stop])
  # Disabled mode and lost inputs are resets, distinct from valid passive history.
  assert policy.sample(0, sm, meta, meta, True, now, [1., 0.]) is None
  assert policy.sample(2, sm, meta, meta, True, now + .5, [1., 0.]) is None
  assert "_parallax" not in state._outputs(row.copy())
  assert state._parallax_runner.context.last_frame_id is None


@pytest.mark.parametrize("gear,speed,stopped,raw", [
  ("reverse", 1., False, 1.), ("park", 0., True, 0.), ("drive", -.0021, True, 0.),
  ("drive", -.001, False, 0.), ("drive", -.001, True, .04),
])
def test_parallax_rejects_invalid_motion_even_for_passive_history(gear, speed, stopped, raw):
  sm = make_sm()
  cs = sm["carState"]
  cs.gearShifter, cs.vEgo, cs.standstill, cs.vEgoRaw = gear, speed, stopped, raw
  cs.gasPressed = True
  meta = NS(frame_id=0, timestamp_eof=20_000_000_000, timestamp_sof=20_000_000_000)
  assert policy.sample(2, sm, meta, meta, True, 20.06, [1., 0.]) is None


def test_parallax_residue_boundary_uses_serialized_car_speed_precision():
  sm = make_sm()
  meta = NS(frame_id=1, timestamp_eof=20_000_000_000, timestamp_sof=20_000_000_000)
  boundary = np.float32(-.002)
  for speed, accepted in ((boundary, True), (np.nextafter(boundary, np.float32(-1.)), False)):
    cs = car.CarState(gearShifter="drive", standstill=True, vEgo=float(speed), vEgoRaw=0., carrotCruise=1)
    with car.CarState.from_bytes(cs.to_bytes()) as reader:
      sm["carState"] = reader
      req = policy.sample(2, sm, meta, meta, True, 20.06, [1., 0.])
      if accepted:
        assert req[:2] == (2, 0.)
      else:
        assert req is None


@pytest.mark.parametrize("speed,weight", [(0., 1.), (3., 1.), (4., .5), (5., 0.), (13., 0.)])
def test_v407_low_speed_curvature_transition(speed, weight):
  runner = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
  row = np.zeros(PARALLAX_OUTPUTS, np.float32)
  for i in range(31):
    pred = runner.step_output(i, 20_000_000_000 + i * 50_000_000, speed, 0., False, False, row)
  k2 = np.deg2rad(pred.prediction[2] / 2.)
  yaw = np.deg2rad(pred.prediction[1]) / max(speed, 1.)
  assert pred.curvature == pytest.approx(weight * k2 + (1. - weight) * yaw)
  assert pred.plan is not None and np.isfinite(pred.plan).all()


def test_model_state_parallax_reset_held_and_fault_isolation(monkeypatch):
  px_spec = make_parallax_spec()
  state, client, _, logger = _make_model_state(px_spec)
  rng = np.random.default_rng(7)
  frames = {"img": NS(data=bytes(64)), "big_img": NS(data=bytes(64))}
  transforms = {"img": np.eye(3, dtype=np.float32), "big_img": np.eye(3, dtype=np.float32)}
  traffic = np.array([1., 0.], dtype=np.float32)

  def run_frame(i, req, *, hold=False):
    row = rng.normal(0., 0.1, PARALLAX_OUTPUTS).astype(np.float32)
    inputs = {
      "desire_pulse": np.zeros(8, dtype=np.float32),
      "traffic_convention": traffic,
      "action_t": np.array([0.2, 0.3], dtype=np.float32),
      "_parallax_req": req,
    }
    state.prepare(frames, transforms, inputs)
    state.send()
    if hold:
      with patch.object(client, "infer_end", return_value=None):
        return state.end()
    seq, fid = state._frame.seq, state._frame_id
    resp = Message(P.Msg.INFER_RESP, seq, 0, memoryview(P.pack_infer_resp(fid, P.Status.OK, 5000, 100, 5100) + row.tobytes()))
    with patch.object(client, "_expect", return_value=resp):
      return state.end()

  def mk_req(i, mode=2):
    return (mode, 13.0, 0.0, 0, 0, i, 20_000_000_000 + i * 50_000_000, False)

  # Warm up 31 frames so frame 30 yields a valid Parallax prediction.
  for i in range(31):
    out = run_frame(i, mk_req(i))
  assert "_parallax" in out and out["_parallax"][0] == 2.0

  assert out["_parallax_scene"].shape == (144,)
  assert np.isfinite(out["_parallax_scene"]).all()
  assert out["_parallax_row"].shape == (22040,)   # the Reality View's features are in it

  # Held frame MUST NOT reuse stale '_parallax' (even without caller popping previous frame's key).
  held_out = run_frame(31, mk_req(31), hold=True)
  assert state.held
  assert "_parallax" not in held_out and "_parallax_scene" not in held_out and "_parallax_horn" not in held_out
  assert "_parallax_row" not in held_out
  assert state._parallax_req is None

  # Single held frame bridges smoothly via max_bridge=1 on frame 32.
  bridged = run_frame(32, mk_req(32))
  assert "_parallax" in bridged and bridged["_parallax"][0] == 2.0

  # Exception inside ParallaxRunner must reset runner, rate-limit warnings, and NOT fail driving frame.
  clock = [100.0]
  monkeypatch.setattr("jetlink.openpilot.model_state.time.monotonic", lambda: clock[0])
  with patch.object(state._parallax_runner, "step_output", side_effect=RuntimeError("boom")):
    out_err1 = run_frame(33, mk_req(33))
    clock[0] = 105.0
    out_err2 = run_frame(34, mk_req(34))
  assert "plan" in out_err1 and "_parallax" not in out_err1
  assert "plan" in out_err2 and "_parallax" not in out_err2
  assert state._parallax_runner.context.last_frame_id is None
  parallax_warns = [c for c in logger.warning.call_args_list if "Parallax" in str(c.args[0])]
  assert len(parallax_warns) == 1

  # req=None resets runner history cleanly.
  for i in range(35, 66):
    out = run_frame(i, mk_req(i))
  assert "_parallax" in out and state._parallax_runner.context.last_frame_id == 65
  out_none = run_frame(66, None)
  assert "_parallax" not in out_none
  assert state._parallax_runner.context.last_frame_id is None


def test_joining_strips_parallax_req_for_small_model():
  seen = []
  small = NS(run=lambda bufs, tfms, inputs, after=None: (seen.append(dict(inputs)), {"ok": True})[1], reset=lambda: None)
  state = JoiningModelState.__new__(JoiningModelState)
  state._small = small
  state._active = small
  state._big = None
  state._ask_in_control = None
  state._lagging = False
  state._frame_drop_ratio = 0.0
  state._small_frames = 0
  state._maybe_swap = lambda: None
  state._log = Mock()
  state._demote = lambda why, failure=None: None

  payload = {"desire_pulse": np.zeros(8), "_parallax_req": (2, 10., 0., 0, 0, 1, 1, False)}
  state.run({}, {}, payload)
  assert "_parallax_req" not in seen[-1]

  # Fallback path from failing big model to small model also strips '_parallax_req'.
  state._big = NS(run=Mock(side_effect=RuntimeError("link lost")))
  state._active = state._big
  state._run_big({}, {}, payload, None)
  assert "_parallax_req" not in seen[-1]


def test_egpu_model_jetson_library_and_catalog_parallax_compat(monkeypatch, tmp_path):
  spec = importlib.util.spec_from_file_location(
    "openpilot.selfdrive.ssikssik.server.features.egpu_model_parallax_test",
    REPO / "openpilot/selfdrive/ssikssik/server/features/egpu_model.py",
  )
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)

  p = FakeParams()
  p.put_bool(bridge.USB_KEY, True)
  p.put_bool("IsOffroad", True)
  monkeypatch.setenv("CARROT_BIG_MODEL_DIR", str(tmp_path / "models"))
  monkeypatch.setattr(feature, "HAS_PARAMS", True)
  monkeypatch.setattr(feature, "Params", lambda: p)
  monkeypatch.setattr(feature, "adapter", lambda: NS(model_root=lambda: tmp_path))
  monkeypatch.setattr(feature.jetlink_park, "in_park", lambda: False)

  # 1. Mode 0 on Fairy: Parallax absent from orin_models.
  p.put_int("SsikssikCruiseMode", 0)
  p.put(bridge.MODEL_KEY, {"sha256": models.FAIRY})
  lib = feature.jetson_library()
  shas = [row[0] for row in lib["orin_models"]]
  assert PARALLAX_SHA not in shas
  assert lib["orin_model"] == models.FAIRY and lib["orin_next_model"] is None

  # 2. Active == PARALLAX_SHA, requested == SPRINGBOCK, Mode 2 -> Parallax listed right after Springbok, next suppressed.
  p.put_int("SsikssikCruiseMode", 2)
  p.put(bridge.MODEL_KEY, {"sha256": PARALLAX_SHA})
  p.put(bridge.NEXT_MODEL_KEY, {"sha256": models.SPRINGBOCK})
  lib = feature.jetson_library()
  shas = [row[0] for row in lib["orin_models"]]
  assert shas[shas.index(models.SPRINGBOCK) + 1] == PARALLAX_SHA
  assert [PARALLAX_SHA, "Springbok + Parallax V4.3.1", PARALLAX_SHA] in lib["orin_models"]
  assert lib["orin_model"] == PARALLAX_SHA and lib["orin_next_model"] is None

  # 3. Active == SPRINGBOCK, requested is None, Mode 1 (toggled mid-drive) -> next_model is PARALLAX_SHA.
  p.put_int("SsikssikCruiseMode", 1)
  p.put(bridge.MODEL_KEY, {"sha256": models.SPRINGBOCK})
  p.remove(bridge.NEXT_MODEL_KEY)
  lib = feature.jetson_library()
  shas = [row[0] for row in lib["orin_models"]]
  assert shas[shas.index(models.SPRINGBOCK) + 1] == PARALLAX_SHA
  assert lib["orin_model"] == models.SPRINGBOCK and lib["orin_next_model"] == PARALLAX_SHA

  # 4. Active == PARALLAX_SHA, Mode 0 (turned off mid-drive) -> next_model is SPRINGBOCK.
  p.put_int("SsikssikCruiseMode", 0)
  p.put(bridge.MODEL_KEY, {"sha256": PARALLAX_SHA})
  lib = feature.jetson_library()
  assert lib["orin_model"] == PARALLAX_SHA and lib["orin_next_model"] == models.SPRINGBOCK

  # 5. Remote catalog compatibility: baseline without Parallax passes; matching Parallax row is ignored without duplication.
  base = [{"sha": sha, "size": row[1]} for sha, row in models.MODELS.items()]
  assert catalog.parse(json.dumps(base).encode()) == {}
  with_px = base + [{"sha": PARALLAX_SHA, "size": PARALLAX_BYTES, "name": "Springbok + Parallax V4.3.1", "jetlink": "standard-v1"}]
  assert catalog.parse(json.dumps(with_px).encode()) == {}
  for bad_row in (
    {"sha": PARALLAX_SHA, "size": PARALLAX_BYTES - 1},
    {"sha": PARALLAX_SHA[:16] + "0" * 48, "size": 123, "name": "Collide", "jetlink": "standard-v1"},
    {"sha": "f" * 64, "size": 123, "name": "Springbok + Parallax V4.3.1", "jetlink": "standard-v1"},
  ):
    with pytest.raises(ValueError):
      catalog.parse(json.dumps(base + [bad_row]).encode())

@pytest.mark.parametrize("section", [4, 5])
def test_v3_decel_only_section(monkeypatch, section):
  sm = make_sm()
  sm["carState"].parallaxAutoState = section
  now = 20.06
  sm.tick(now)
  meta = NS(frame_id=42, timestamp_eof=20_000_000_000, timestamp_sof=20_000_000_000)
  assert policy.sample(3, sm, meta, meta, True, now, [1., 0.])[0] == 1
  monkeypatch.setattr(policy, "time", NS(monotonic=lambda: now))
  action = NS(parallaxCurvature=0.)
  policy.publish({"_parallax": (1, -.2, 0., 1)}, action, 3, sm, meta, meta, True, now)
  assert action.parallaxSection == section and action.parallaxMode == 3
  assert not action.parallaxShouldStop and action.parallaxCurvature == 0.
