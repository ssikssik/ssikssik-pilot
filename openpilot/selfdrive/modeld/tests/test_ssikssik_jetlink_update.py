import base64
import hashlib
import io
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot import jetlink_update as u
from jetlink.openpilot.provision import ProvisioningRun

OLD = "0.10.4-ssikssik-n16.4"
PATCH_BRIDGE = "0.10.4-ssikssik-0.9"
NEW = "0.11.2-ssikssik-0.9.8a"
R1 = "8481d32731445ff8e06e2190c3ceab00dae52e4d57557ca78e0c3c950a768e97"
INTEGRATED = "0e42a00ec008efcce119cbafecf3f4924102316671b2625ca919a4bf8f5ba030"


@pytest.fixture
def setup(tmp_path, monkeypatch):
  state = {u.USB_KEY: True, "IsOffroad": True, "IsOnroad": False}
  op = SimpleNamespace(get=state.get, model_root=lambda: tmp_path)
  client = Mock()
  client.name = "provision"
  monkeypatch.setattr(u, "ATTEMPT", tmp_path / "attempt")
  monkeypatch.setattr(u.gadget, "pending_shutdown", lambda: None)
  monkeypatch.setattr(u, "download", lambda f, check, version, digest, trt11: f.write(b"x" * 70000))
  return state, op, client


@pytest.mark.parametrize("version", [None, OLD[:-1]+"2beta", NEW, OLD[:-1]+"10", "0.10.5-ssikssik-n16.1"])
def test_ignore_legacy_current_and_newer(setup, version):
  _, op, client = setup
  assert not u.update(op, client, {"ssikssik_update_v1": version}, lambda: False, Mock())
  assert not u.ATTEMPT.exists()


@pytest.mark.parametrize("key,value", [("IsOnroad", True), ("IsOnroad", None), ("IsOffroad", False), (u.USB_KEY, False)])
def test_offroad_only(setup, key, value):
  state, op, client = setup
  state[key] = value
  assert not u.update(op, client, {"ssikssik_update_v1": OLD}, lambda: False, Mock())
  assert not u.ATTEMPT.exists()


def test_digest_fails_closed(monkeypatch):
  response = io.BytesIO(b"corrupt")
  response.geturl = lambda: "https://github.com/"
  monkeypatch.setattr(u.urllib.request, "urlopen", lambda *a, **kw: response)
  monkeypatch.setattr(u, "SHA256", hashlib.sha256(b"valid").hexdigest())
  with pytest.raises(ValueError):
    u.download(io.BytesIO(), lambda: None, NEW, u.SHA256)


@pytest.mark.parametrize("cancel", [True, False])
def test_check_again_before_activation(setup, monkeypatch, cancel):
  state, op, client = setup
  commands = []
  def send(msg, seq, data, timeout):
    assert msg == u.P.Msg.HELLO_REQ
    assert set(data["client"]) == {"name", "nonce", "ssikssik_update"}
    assert data["client"]["name"] == "provision"
    commands.append(data["client"]["ssikssik_update"])
  def receive(*args):
    if cancel and commands[-1] == "data ":
      state["IsOnroad"] = True
    value = ["tls YQ==", "next", "next", "next", "verified", "queued"][len(commands)-1]
    return SimpleNamespace(payload=json.dumps({"ssikssik_update": value}).encode())
  client.t.send_json.side_effect = send
  client._expect.side_effect = receive
  relay = io.BytesIO()
  relay.sendall = Mock()
  relay.recv = Mock(return_value=b"reply")
  monkeypatch.setattr(u.socket, "create_connection", lambda *a, **kw: relay)
  args = (op, client, {"ssikssik_update_v1": OLD}, lambda: False, Mock())
  if cancel:
    with pytest.raises(InterruptedError):
      u.update(*args)
    assert commands[-1] == "data "
  else:
    assert u.update(*args)
    assert commands[-1] == "apply " + u.BRIDGE
    assert not u.update(*args)
  assert b"".join(base64.b64decode(s[5:]) for s in commands[2:4]) == b"x" * 70000


def test_four_automatic_hops_with_separate_hashes(setup, monkeypatch):
  _, op, client = setup
  download, transfer = Mock(), Mock()
  monkeypatch.setattr(u, "download", download)
  monkeypatch.setattr(u, "transfer", transfer)
  for current, wanted, sha in [
    (OLD, u.BRIDGE, u.BRIDGE_SHA256), (u.BRIDGE, PATCH_BRIDGE, u.PATCH_BRIDGE_SHA256),
    (PATCH_BRIDGE, u.PREFIX_BRIDGE, u.PREFIX_BRIDGE_SHA256),
    (u.PREFIX_BRIDGE, NEW, u.SHA256),
  ]:
    assert u.update(op, client, {"ssikssik_update_v1": current}, lambda: False, Mock())
    assert download.call_args.args[2:] == (wanted, sha, False)
    assert transfer.call_args.args[-1] == wanted
    assert not u.update(op, client, {"ssikssik_update_v1": current}, lambda: False, Mock())
  assert u.TARGET == NEW
  assert u.SHA256 == "6c8cc4ba9ab6e377828f1027d421979367c82a1921bc352eb25f0c204ae15f85"
  assert u.TRT11_SHA256 == "77a00b65246c7f79ca53995e05aca5ee0a1bed9c0a0eb8ee70ade3fdf932cdb4"
  assert u.PREFIX_BRIDGE_SHA256 == "544b879555f88d969b09a0dcce3c7e2980bc0edd0b4f30825fea1948c827f45c"
  assert u.LETTER_BRIDGE_SHA256 == "4fdd7f0e44fcc4a669f74bfd8c52d3b34ae7442107533ef87a04d4099ad14e0c"
  assert u.PATCH_BRIDGE_SHA256 == "6a8f56b22bdef3682cf75e66575dc4968816d9bbc8ceedf3723dc43db595ad28"
  for minor in ("5", "6", "7", "8"):
    assert u.next_release(u.PREFIX + minor) == (PATCH_BRIDGE, u.PATCH_BRIDGE_SHA256)
  assert u.next_release(NEW) is None
  assert u.next_release(u.PREFIX + "10") is None
  monkeypatch.setattr(u, "TARGET", u.PREFIX + "9.10")
  monkeypatch.setattr(u, "SHA256", "f" * 64)
  assert u.next_release(u.PREFIX + "8") == (PATCH_BRIDGE, u.PATCH_BRIDGE_SHA256)
  assert u.next_release(u.BRIDGE) == (PATCH_BRIDGE, u.PATCH_BRIDGE_SHA256)
  assert u.next_release(u.PREFIX + "9.2") == (u.TARGET, u.SHA256)
  assert u.next_release(u.PREFIX + "9.11") is None
  monkeypatch.setattr(u, "TARGET", u.PREFIX + "10")
  assert u.next_release(u.PREFIX + "9") == (u.TARGET, u.SHA256)
  assert u.next_release(OLD) == (u.BRIDGE, u.BRIDGE_SHA256)


@pytest.mark.parametrize("queued", [True, False])
def test_parked_update_can_reach_a_host_without_noo_support(queued):
  from jetlink.client import JetlinkClient
  from jetlink.transport.base import LinkError

  steps = []
  class Adapter:
    def update_server(self, client, hello, stopped, progress):
      steps.append("update")
      assert hello["ssikssik_update_v1"] == u.PREFIX + "6"
      return queued

    def sync_wifi(self, *args):
      steps.append("wifi")

  parts = Mock(op=Adapter())
  parts.settings.mode.return_value = "usb"
  parts.settings.offroad.return_value = True
  parts.models.orin_noo_v8.return_value = True
  parts.models.hello_pick.return_value = None
  parts.models.heard.side_effect = lambda reply, pick: reply
  worker = ProvisioningRun(parts)
  worker.loan = Mock(cable=False)
  transport = Mock(datagrams=False)
  transport.link_info.return_value = {}
  transport.send_json.side_effect = lambda msg, seq, data: steps.append("noo" if "ssikssik_noo_v8" in data["client"] else "version")
  worker.client = JetlinkClient(transport, name="provision")
  old = {"ssikssik_update_v1": u.PREFIX + "6"}
  worker.client._expect = Mock(return_value=SimpleNamespace(payload=json.dumps(old).encode()))
  if queued:
    assert not worker.provision()
    assert worker.restarting
    assert steps == ["version", "update"]
  else:
    # A deferred upgrade must never silently allow a plain camera session.
    with pytest.raises(LinkError, match="NOO v8"):
      worker.provision()
    assert steps == ["version", "update", "wifi", "noo"]
  parts.models.adopt.assert_not_called()


def test_restart_skips_engine_request():
  class Adapter:
    def update_server(self, *args):
      return True
  parts = Mock()
  parts.op = Adapter()
  parts.settings.mode.return_value = "usb"
  parts.settings.offroad.return_value = True
  worker = ProvisioningRun(parts)
  worker.loan = SimpleNamespace(cable=False)
  worker.hello = Mock(return_value={})
  assert not worker.provision()
  assert worker.restarting
  parts.models.adopt.assert_not_called()


@pytest.mark.parametrize("in_park", [True, False])
@pytest.mark.parametrize("noo", [True, False])
def test_ignition_on_update_needs_park(in_park, noo):
  class Adapter:
    update_server = Mock(return_value=False)
    provision_noo = Mock()
  parts = Mock(op=Adapter())
  parts.settings.mode.return_value = "usb"
  parts.settings.offroad.return_value = False
  parts.settings.keys.park_service.return_value = in_park
  parts.models.orin_noo_v8.return_value = noo
  parts.models.selected_model.return_value = None
  worker = ProvisioningRun(parts)
  worker.loan = SimpleNamespace(cable=False)
  worker.hello = Mock(return_value={})
  assert not worker.provision()
  assert Adapter.update_server.called == in_park
  Adapter.provision_noo.assert_not_called()
  # The last hello must carry the selected NOO state again.
  assert worker.hello.call_args.kwargs.get("update_probe", False) is (in_park and not noo)


@pytest.fixture
def parked(setup, tmp_path, monkeypatch):
  _, op, _ = setup
  clock = Mock(return_value=1000.)
  monkeypatch.setattr(u, "_park_check", 0.)
  monkeypatch.setattr(u.time, "monotonic", clock)
  monkeypatch.setattr(u.gadget, "host_attached", lambda: True)
  service = SimpleNamespace(in_park=Mock(return_value=True), pending=Mock(return_value=0), request=Mock())
  monkeypatch.setattr(u, "park", service)
  return op, clock, service


def test_due_update_requests_the_link_in_park(parked):
  op, clock, service = parked
  u.observe_version(op, "0.11.2-ssikssik-0.9.4a")
  service.in_park.return_value = False
  u.request_in_park(op)
  service.request.assert_not_called()
  service.in_park.return_value = True
  u.request_in_park(op)
  service.request.assert_called_once()
  # A failed update must not keep dropping the model while parked.
  clock.return_value += u.PARK_RETRY - 1
  u.request_in_park(op)
  service.request.assert_called_once()
  clock.return_value += 2
  u.request_in_park(op)
  assert service.request.call_count == 2


@pytest.mark.parametrize("case", ["current", "newer", "cooldown", "pending", "detached", "usb_off", "unsupported"])
def test_no_link_request_without_a_due_update(parked, monkeypatch, case):
  op, _, service = parked
  u.observe_version(op, {"current": NEW, "newer": PATCH_BRIDGE + ".8b", "unsupported": None}.get(case, "0.11.2-ssikssik-0.9.4a"))
  if case == "cooldown":
    u._mark_attempt(NEW)
  elif case == "pending":
    service.pending.return_value = 1
  elif case == "detached":
    monkeypatch.setattr(u.gadget, "host_attached", lambda: False)
  elif case == "usb_off":
    monkeypatch.setattr(op, "get", lambda key: False)
  u.request_in_park(op)
  service.request.assert_not_called()


def test_unasked_server_is_checked_once_in_park(parked):
  op, _, service = parked
  u.request_in_park(op)
  u.request_in_park(op)
  service.request.assert_called_once()


@pytest.mark.parametrize("previous", [u.PREFIX + "5", u.PREFIX + "6", u.PREFIX + "7", u.PREFIX + "8", u.PREFIX + "8.1", PATCH_BRIDGE])
def test_only_a_new_usb_hello_confirms_installation(setup, monkeypatch, previous):
  _, op, client = setup
  monkeypatch.setattr(u, "transfer", Mock())
  assert u.server_status(op) == {"state": "unknown", "target": NEW}
  u.observe_version(op, previous)
  assert u.server_status(op)["state"] == "pending"
  assert u.update(op, client, {"ssikssik_update_v1": previous}, lambda: False, Mock())
  pending = u.server_status(op)
  assert pending["version"] == previous and pending["state"] == "confirming"
  # A new provisioning process after the host restart reads the same record.
  fresh = SimpleNamespace(model_root=op.model_root)
  u.observe_version(fresh, previous)
  assert u.server_status(fresh)["state"] == "confirming"
  if previous != PATCH_BRIDGE:
    u.observe_version(fresh, PATCH_BRIDGE)
    assert u.server_status(fresh)["state"] == "pending"
    assert u.update(op, client, {"ssikssik_update_v1": PATCH_BRIDGE}, lambda: False, Mock())
    assert u.server_status(fresh)["state"] == "confirming"
  u.observe_version(fresh, u.PREFIX_BRIDGE)
  assert u.server_status(fresh)["state"] == "pending"
  assert u.update(op, client, {"ssikssik_update_v1": u.PREFIX_BRIDGE}, lambda: False, Mock())
  assert u.server_status(fresh)["state"] == "confirming"
  for _ in range(2):
    u.observe_version(fresh, NEW)
    result = u.server_status(fresh)
    assert result["version"] == NEW and result["state"] == "updated" and result["checked"] > 0
  u.observe_version(fresh, previous)
  assert u.server_status(fresh)["state"] == "pending"


@pytest.mark.parametrize("version, state", [(None, "unknown"), ([], "unknown"), ("10.6", "unknown"), (NEW, "installed"),
                                           (OLD, "pending"), (u.BRIDGE, "pending"), (u.PREFIX + "10", "newer"),
                                           (PATCH_BRIDGE + ".8b", "newer"), (PATCH_BRIDGE + ".01", "unknown"), (PATCH_BRIDGE + ".0", "unknown"),
                                           (NEW + ".2", "unknown"), (OLD + ".1", "unknown"),
                                           ("0.10.4-ssikssik-n16.3", "unsupported")])
def test_version_from_usb_provisioning_only(setup, version, state):
  from openpilot.jetlink_adapter import _adapter_class

  _, op, client = setup
  adapter = _adapter_class()()
  adapter.model_root = op.model_root
  worker = ProvisioningRun(Mock(op=adapter))
  worker.client = client
  worker.loan = Mock(cable=True)
  worker.parts.models.heard.side_effect = lambda hello, sent: hello
  client.hello.return_value = {"runtime_version": NEW, "ssikssik_update_v1": version}
  worker.hello()
  assert u.server_status(op)["state"] == "unknown"
  worker.loan.cable = False
  worker.hello()
  assert u.server_status(op)["state"] == state
  assert worker.loan.note_server.call_count == 2


def test_transfer_failure_is_not_installation(setup, monkeypatch):
  _, op, client = setup
  previous = u.PREFIX + "5"
  u.observe_version(op, previous)
  monkeypatch.setattr(u, "transfer", Mock(side_effect=ValueError("host refused")))
  with pytest.raises(ValueError, match="host refused"):
    u.update(op, client, {"ssikssik_update_v1": previous}, lambda: False, Mock())
  assert u.server_status(op)["state"] == "pending"
  u.observe_version(op, NEW)
  assert u.server_status(op)["state"] == "installed"
  u._version_path(op).write_bytes(b"\xff")
  assert u.server_status(op)["state"] == "unknown"


@pytest.mark.parametrize("partial,delay", [(False, 60), (True, 1800)])
def test_retry_before_and_after_first_download_bytes(setup, monkeypatch, partial, delay):
  _, op, client = setup
  def fail(source, *_):
    if partial:
      source.write(b"partial")
    raise OSError("disconnected")

  monkeypatch.setattr(u, "download", fail)
  args = (op, client, {"ssikssik_update_v1": u.PREFIX+"6"}, lambda: False, Mock())
  with pytest.raises(OSError):
    u.update(*args)
  started = u.ATTEMPT.stat().st_mtime
  monkeypatch.setattr(u.time, "time", lambda: started + delay - 1)
  assert not u.update(*args)
  monkeypatch.setattr(u.time, "time", lambda: started + delay + 1)
  with pytest.raises(OSError):
    u.update(*args)


@pytest.fixture
def helper(setup, monkeypatch):
  from jetlink.client import JetlinkClient
  from jetlink.spec import PARALLAX_SHA
  from openpilot.jetlink_adapter import MODEL_KEY, _adapter_class

  state, storage, _ = setup
  state.update(JetlinkOrinNooV8=True, **{MODEL_KEY: {"sha256": PARALLAX_SHA}})
  op = _adapter_class()()
  op.get, op.model_root = state.get, storage.model_root
  op.put = Mock(side_effect=lambda k, v, *, block: state.update({k: v}))
  parts = Mock(op=op, models=op.model_picker())
  parts.settings.mode.return_value = "usb"
  parts.settings.offroad.return_value = True
  worker = ProvisioningRun(parts)
  worker.loan = Mock(cable=False, closed=False)
  transport = Mock(datagrams=False)
  transport.link_info.return_value = {}
  worker.client = JetlinkClient(transport, name="provision")
  worker.update_only = True  # No warp or inference is needed for a parked USB helper check.
  session = SimpleNamespace(worker=worker, state=state, commands=[], replies=["pending", "ready"], op=op, elapsed=0.,
                            hello={"protocol": 3, "device": "Orin-sm87", "backend": "trt", "ssikssik_update_v1": NEW},
                            accepted=PARALLAX_SHA, integrated=INTEGRATED, attached=True, shutdown=None)
  def send(msg, seq, data, **kwargs):
    assert msg == u.P.Msg.HELLO_REQ and data["client"]["name"] == "provision"
    assert data["client"]["nonce"] == worker.client.nonce
    session.commands.append(data["client"].get("ssikssik_update") or ("noo" if "ssikssik_noo_v8" in data["client"] else "version"))

  def recv(msg, seq, timeout):
    assert msg == u.P.Msg.HELLO_RESP
    command = session.commands[-1]
    if command == "version":
      reply = session.hello
    elif command == "noo":
      reply = {**session.hello, "ssikssik_noo_v8": session.accepted}
      if session.integrated is not None:
        reply["ssikssik_noo_v8_graph"] = session.integrated
    else:
      reply = {"ssikssik_update": session.replies.pop(0)}
    return SimpleNamespace(payload=json.dumps(reply).encode())

  def sleep(seconds):
    session.elapsed += seconds
    if hasattr(session, "interrupt"):
      session.interrupt()

  transport.send_json.side_effect = send
  worker.client._expect = Mock(side_effect=recv)
  monkeypatch.setattr(u, "time", SimpleNamespace(monotonic=lambda: session.elapsed, sleep=sleep, time=u.time.time))
  monkeypatch.setattr(u.gadget, "host_attached", lambda: session.attached)
  monkeypatch.setattr(u.gadget, "pending_shutdown", lambda: session.shutdown)
  return session


@pytest.mark.parametrize("version,graph,ok", [
  (None, None, True), (None, R1, True), (None, INTEGRATED, True),
  (u.PREFIX + "7", None, True), (u.PREFIX + "8", R1, False),
  (PATCH_BRIDGE, R1, True), (PATCH_BRIDGE, None, False),
  (NEW, R1, False), (NEW, None, False), (NEW, INTEGRATED, True),
  (u.LETTER_BRIDGE, R1, False), (u.LETTER_BRIDGE, INTEGRATED, True),
])
def test_noo_session_graph_depends_on_server_version(helper, version, graph, ok):
  from jetlink.client import NooUnavailable

  if version is None:
    del helper.hello["ssikssik_update_v1"]
  else:
    helper.hello["ssikssik_update_v1"] = version
  helper.integrated = graph
  if ok:
    helper.worker.hello()
  else:
    with pytest.raises(NooUnavailable):
      helper.worker.hello()
  assert helper.worker.client.orin_noo_v8 is ok
  helper.op.put.assert_not_called()


@pytest.mark.parametrize("deferred", ["building", "throttled", "offline"])
def test_bridge_keeps_verified_graph_without_requesting_r2(helper, deferred, monkeypatch):
  helper.hello["ssikssik_update_v1"] = PATCH_BRIDGE
  helper.integrated = R1
  if deferred == "building":
    helper.hello["engine_state"] = "building"
  elif deferred == "throttled":
    u._mark_attempt(u.PREFIX_BRIDGE)
  else:
    monkeypatch.setattr(u, "download", Mock(side_effect=OSError("offline")))
  assert helper.worker.provision()
  assert helper.commands == (["version", "version", "noo"] if deferred == "offline" else ["version", "noo"])
  assert helper.worker.client.orin_noo_v8
  helper.op.put.assert_not_called()


@pytest.mark.parametrize("version,poll", [
  (u.LETTER_BRIDGE, "poll noo-v8-3"), ("0.11.2-ssikssik-0.9.4a", "poll noo-v8-3"),
  (NEW, "poll noo-v8-3 progress"), ("0.11.2-ssikssik-0.9.4b", "poll noo-v8-3 progress"),
])
def test_helper_provisioning_rechecks_version_and_noo_capability(helper, version, poll, monkeypatch):
  monkeypatch.setattr(u, "next_release", lambda *_: None)  # The server update was deferred.
  helper.hello["ssikssik_update_v1"] = version
  helper.replies = ["busy", "pending", "pending", "ready"]
  assert helper.worker.provision()
  assert helper.commands == ["version", "start noo-v8-3", "start noo-v8-3", poll, poll, "noo"]
  assert helper.elapsed == pytest.approx(3.)
  assert helper.worker.client.orin_noo_v8
  helper.op.put.assert_not_called()


def test_helper_reports_step_progress(helper):
  helper.replies = ["pending", "pending download 423", "pending build 0", "pending check 1000", "ready"]
  assert helper.worker.provision()
  calls = [call.args for call in helper.worker.parts.progress.report.call_args_list]
  assert [c for c in calls if "%" in c[2]] == [
    ("waiting", .423, "NOO v8 모델 다운로드 42%"), ("waiting", 0., "NOO v8 엔진 생성 0%"), ("waiting", 1., "NOO v8 추론 검사 100%")]


@pytest.mark.parametrize("version,reply", [("0.11.2-ssikssik-0.9.4a", "pending build 5"), (NEW, "pending build 1001"), (NEW, "pending other 5")])
def test_helper_rejects_unrequested_or_invalid_progress(helper, version, reply, monkeypatch):
  monkeypatch.setattr(u, "next_release", lambda _: None)
  helper.hello["ssikssik_update_v1"] = version
  helper.replies = ["pending", reply]
  with pytest.raises(ValueError):
    helper.worker.provision()
  helper.op.put.assert_not_called()


@pytest.mark.parametrize("result", ["deferred", "fallback", "busy", "failed", "wrong_graph", "bad_integrated", "missing_integrated", "r1", "timeout"])
def test_helper_fallback_disables_noo_before_standard_reconnect(helper, result, monkeypatch):
  if result == "timeout":
    monkeypatch.setattr(u, "NOO_TIMEOUT", .5)
  elif result == "r1":
    helper.integrated = R1
  elif result == "wrong_graph":
    helper.accepted = "invalid"
  elif result in ("bad_integrated", "missing_integrated"):
    helper.integrated = "invalid" if result == "bad_integrated" else None
  else:
    helper.replies = ["pending", result]
  assert not helper.worker.provision()
  assert helper.worker.restarting
  helper.op.put.assert_called_once_with("JetlinkOrinNooV8", False, block=True)
  assert not helper.worker.client.orin_noo_v8
  assert helper.worker.parts.progress.report.call_args.args[0] == "failed"
  helper.commands.clear()
  assert helper.worker.provision()
  assert helper.commands == ["version"]


@pytest.mark.parametrize("change", ["ignition", "usb", "shutdown", "model", "disabled", "detach", "owner", "stop"])
def test_helper_cancellation_never_churns_settings(helper, change):
  from openpilot.jetlink_adapter import MODEL_KEY

  def interrupt():
    if change == "shutdown":
      helper.shutdown = "poweroff"
    elif change == "detach":
      helper.attached = False
    elif change == "owner":
      helper.worker.loan.closed = True
    elif change == "stop":
      helper.worker.request_stop()
    else:
      helper.state.update({"ignition": {"IsOnroad": True}, "usb": {u.USB_KEY: False},
                           "model": {MODEL_KEY: {}}, "disabled": {"JetlinkOrinNooV8": False}}[change])
  helper.interrupt = interrupt
  with pytest.raises(InterruptedError):
    helper.worker.provision()
  assert helper.commands == ["version", "start noo-v8-3"]
  assert helper.elapsed == pytest.approx(.1)
  helper.op.put.assert_not_called()


@pytest.mark.parametrize("key,value", [("protocol", 2), ("device", "Mac"), ("backend", "ort"), ("ssikssik_update_v1", u.PREFIX + "10")])
def test_helper_refuses_other_hosts(helper, key, value):
  helper.hello[key] = value
  assert helper.worker.provision()
  assert helper.commands == ["version", "noo"]
  helper.op.put.assert_not_called()


@pytest.mark.parametrize("condition", ["cable", "disabled", "model", "onroad", "manual", "legacy"])
def test_helper_only_runs_when_opted_in_and_offroad(helper, condition, monkeypatch):
  from openpilot.jetlink_adapter import MODEL_KEY

  if condition == "cable":
    helper.worker.loan.cable = True
  elif condition == "disabled":
    helper.state.pop("JetlinkOrinNooV8")
  elif condition == "model":
    helper.state[MODEL_KEY] = {}
  elif condition in ("manual", "legacy"):
    helper.integrated = None
    helper.hello["ssikssik_update_v1"] = u.PREFIX + ("7" if condition == "manual" else "8")
    monkeypatch.setattr(u, "update", lambda *args: False)
  else:
    helper.worker.parts.settings.offroad.return_value = False
  assert helper.worker.provision()
  assert all(cmd in ("noo", "version") for cmd in helper.commands)
  helper.op.put.assert_not_called()


def test_noo_toggle_wakes_owner_even_if_camera_model_does_not_change(tmp_path):
  from jetlink.openpilot.settings import FileParams, Settings
  from openpilot.jetlink_adapter import _adapter_class

  settings = Settings(FileParams(tmp_path), _adapter_class().KEYS)
  before = settings.marks()
  (tmp_path / "JetlinkOrinNooV8").write_bytes(b"1")
  assert before["JetlinkOrinNooV8"] != settings.marks()["JetlinkOrinNooV8"]

@pytest.mark.parametrize("target", [NEW, "0.11.2-ssikssik-0.9.8b"])
def test_old_receivers_only_hop_to_the_published_bridge(monkeypatch, target):
  monkeypatch.setattr(u, "TARGET", target)
  for current in (PATCH_BRIDGE, PATCH_BRIDGE + ".1", u.LETTER_BRIDGE, PATCH_BRIDGE + ".2a", PATCH_BRIDGE + ".2b", PATCH_BRIDGE + ".3"):
    assert u.next_release(current) == (u.PREFIX_BRIDGE, u.PREFIX_BRIDGE_SHA256)
  assert u.next_release(u.PREFIX_BRIDGE) == (target, u.SHA256)
  assert u.next_release("0.11.2-ssikssik-0.9.4a") == (target, u.SHA256)
  assert u.next_release("0.11.2-ssikssik-0.9.4b") == (target, u.SHA256)
  assert u.next_release("0.11.2-ssikssik-0.9.8") == (target, u.SHA256)
  for v in ("9.8c", "9.9", "10", "9a", "9.2aa", "9.2A", "9.02a"):
    assert u.next_release(u.PREFIX + v) is None
  assert u._revision(u.LETTER_BRIDGE) < u._revision(PATCH_BRIDGE + ".2a") < u._revision(u.PREFIX_BRIDGE) < u._revision(NEW) < u._revision(PATCH_BRIDGE + ".8c")


def test_jetpack_722_selects_only_the_trt11_bundle(tmp_path, monkeypatch):
  state = {u.USB_KEY: True, "IsOffroad": True, "IsOnroad": False}
  op = SimpleNamespace(get=state.get, model_root=lambda: tmp_path)
  client = Mock(name="Jetson")
  client.name = "provision"
  monkeypatch.setattr(u, "ATTEMPT", tmp_path / "attempt")
  monkeypatch.setattr(u.gadget, "pending_shutdown", lambda: None)
  transfer = Mock()
  monkeypatch.setattr(u, "transfer", transfer)
  payload = b"TRT 11 server"
  monkeypatch.setattr(u, "TRT11_SHA256", hashlib.sha256(payload).hexdigest())
  response = io.BytesIO(payload)
  response.geturl = lambda: "https://github.com/"
  fetch = Mock(return_value=response)
  monkeypatch.setattr(u.urllib.request, "urlopen", fetch)
  old = "0.11.2-ssikssik-0.9.8"
  hello = {"ssikssik_update_v1": old, "device": "Orin-sm87", "trt_version": "11.4.1.31"}
  assert not u.update(op, client, {**hello, "ssikssik_update_v1": NEW, "trt_version": "10.16.2.10"}, lambda: False, Mock())
  assert not u.update(op, client, {**hello, "ssikssik_update_v1": NEW, "device": "NVIDIA PC"}, lambda: False, Mock())
  u.observe_version(op, old, u.trt11_peer(hello))
  assert u.server_status(op)["target"] == u.TRT11_TARGET
  assert u.update(op, client, hello, lambda: False, Mock())
  assert fetch.call_args.args[0].endswith(f"jetlink-server-{u.TRT11_TARGET}-linux-aarch64-trt11.tar.gz")
  assert transfer.call_args.args[-1] == u.TRT11_TARGET
  u.observe_version(op, u.TRT11_TARGET, True)
  assert u.server_status(op)["state"] == "updated"
  assert not u.update(op, client, {**hello, "ssikssik_update_v1": u.TRT11_TARGET}, lambda: False, Mock())


def test_s2b_reply_requires_local_opt_in_and_preserves_r2():
  from jetlink.client import NOO_INTEGRATED_SHA, NOO_S2B_SHA, _noo_graph_matches

  s2b = {"ssikssik_noo_v8_graph": NOO_S2B_SHA}
  r2 = {"ssikssik_noo_v8_graph": NOO_INTEGRATED_SHA}
  assert not _noo_graph_matches(s2b)
  assert _noo_graph_matches(s2b, s2b_requested=True)
  assert _noo_graph_matches(r2, s2b_requested=True)
  assert not _noo_graph_matches({"ssikssik_noo_v8_graph": "unknown"}, s2b_requested=True)


def test_verified_s2b_skips_legacy_model_preparation(helper):
  from jetlink.client import NOO_S2B_SHA

  helper.state["JetlinkOrinNooS2b"] = True
  reconnect = Mock(return_value={"ssikssik_noo_v8_graph": NOO_S2B_SHA})
  assert u.provision_noo(helper.op, helper.worker.client, {"ssikssik_noo_v8_s2b_ready": NOO_S2B_SHA},
                         lambda: False, Mock(), reconnect) == reconnect.return_value
  reconnect.assert_called_once_with()
  assert not helper.commands
