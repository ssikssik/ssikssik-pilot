"""Replay a synthetic USB response through the runtime record and web adapter."""
import json
import os
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from jetlink import protocol as P
from jetlink.client import JetlinkClient, Sent
from jetlink.comma import gadget
from jetlink.openpilot import status
from jetlink.openpilot.health import host_health
from jetlink.openpilot.joining import JoiningModelState
from openpilot import jetlink_adapter


def test_usb_health(tmp_path, monkeypatch):
  monkeypatch.setattr(gadget, "MODELD", tmp_path / "modeld.json")
  monkeypatch.setattr(gadget, "link_kind", lambda: "usb")
  client = JetlinkClient(Mock(), name="modeld")
  client.t.link_info.return_value = {}
  monkeypatch.setattr(client, "_expect", lambda *args: NS(payload=b"{}"))
  client.hello()
  assert client.t.send_json.call_args.args[2]["client"]["ssikssik_host_ip"] == 1
  client.spec = NS(sha256="a" * 64, hidden_range=None, reply_nelem=1)
  client._in_flight.append(Sent(1, 7, P.Flag.WANT_STATE, 0))
  data = {"temp_c": 55.5, "gpu_load_pct": 0, "gpu_clock_mhz": 1173, "power_w": 15.4, "fan_rpm": 2200, "addresses": ["192.168.1.3"], "extra": 123}
  payload = P.pack_infer_resp(7, P.Status.OK, 100, 100, 200) + bytes(4) + json.dumps(data).encode()
  assert client._take_reply(NS(seq=1, payload=memoryview(payload))).tolist() == [0.]
  assert "addresses" not in client.last_state
  assert client.last_state["temp_c"] == 55.5

  state = JoiningModelState.__new__(JoiningModelState)
  state._small = object()
  state._stop = NS(is_set=lambda: False)
  state._big = state._active = NS(spec=client.spec, client=client)
  state._drops = state._lags = state._handovers = 0
  state._joined_at, state._output_at = 1., time.monotonic()
  state._name = None
  record = state._runtime(os.getpid(), {}, {}, False)
  assert "extra" not in record["health"]
  gadget.write_record(gadget.MODELD, record)

  def snapshot():
    live = status.runtime()
    return NS(active=live.active, ready=True, reason=None, health=live.health, running_sha256=live.sha256, running_noo_v8=live.noo_v8)

  monkeypatch.setattr(jetlink_adapter, "adapter", lambda: NS(get=lambda key: True))
  monkeypatch.setattr(jetlink_adapter, "hooks", lambda: NS(status=snapshot))
  result = jetlink_adapter.diagnostics()
  assert result["fresh"] and result["reports_ip"]
  assert result["noo_v8"] is False
  client.orin_noo_v8 = True
  live = state._runtime(os.getpid(), {}, {}, False)
  gadget.write_record(gadget.MODELD, live)
  assert jetlink_adapter.diagnostics()["noo_v8"] is True
  gadget.write_record(gadget.MODELD, {**live, "active": False})
  assert jetlink_adapter.diagnostics()["noo_v8"] is False
  for key in data.keys() - {"extra"}:
    assert result[key] == data[key]

  for offset in (-4, 4):
    record["health"]["received"] = time.monotonic() + offset
    gadget.write_record(gadget.MODELD, record)
    stale = jetlink_adapter.diagnostics()
    assert stale["active"] and not stale["fresh"] and stale["temp_c"] is None and not stale["addresses"]
  record["health"]["received"] = time.monotonic()
  for change in ({"stopping": True}, {"active": False}, {"last_output_at": 0}):
    gadget.write_record(gadget.MODELD, {**record, **change})
    assert not jetlink_adapter.diagnostics()["fresh"]
  client.hello()
  assert host_health(client) is None


@pytest.mark.parametrize("data, expected", [
  ({"temp_c": 61.5}, {"temp_c": 61.5}),
  ({"gpu_clock_mhz": 1173}, {"gpu_clock_mhz": 1173}),
  ({"temp_c": 0, "power_w": 0, "gpu_load_pct": 0, "gpu_clock_mhz": 0, "fan_rpm": 0}, {"gpu_load_pct": 0, "fan_rpm": 0}),
  ({"temp_c": float("nan"), "gpu_load_pct": 101, "gpu_clock_mhz": 10001, "fan_rpm": -1, "power_w": True}, {}),
  ({"gpu_clock_mhz": -1}, {}),
  ({"addresses": ["127.0.0.1", "169.254.1.2", "0.0.0.0", "<invalid>"]}, {"addresses": []}),
  ({"addresses": ["10.0.0.5", "10.0.0.5", None, "192.168.1.9"]}, {"addresses": ["10.0.0.5", "192.168.1.9"]}),
])
def test_host_readings(data, expected):
  health = host_health(NS(host_sample=(100., data)))
  assert health == ({"received": 100., **expected} if expected else None)


@pytest.mark.parametrize("health, expected", [
  ({"active": True}, ("jetSON", "active")),
  ({"active": False, "severity": "ok", "state": "ready"}, ("jetSON 준비됨", "ready")),
  ({"active": False, "severity": "error"}, ("jetSON 연결 오류", "error")),
  (None, None),
])
def test_jetlink_badge(monkeypatch, health, expected):
  monkeypatch.setattr(jetlink_adapter, "diagnostics", lambda: health)
  assert jetlink_adapter.badge() == expected


@pytest.fixture
def parked_usb(monkeypatch, tmp_path):
  import socket
  from jetlink.comma import lending
  from jetlink.comma.owner import Owner
  from jetlink.openpilot.provision import ProvisioningRun

  flags = {jetlink_adapter.USB_KEY: True, "IsOffroad": True, "IsOnroad": False, "IsEngaged": False}
  op = jetlink_adapter._adapter_class()()
  op.get = flags.get
  op.model_root = lambda: tmp_path
  monkeypatch.setattr(jetlink_adapter, "adapter", lambda: op)
  snapshot = NS(active=False, ready=True, reason=None, running_sha256=None)
  monkeypatch.setattr(jetlink_adapter, "hooks", lambda: NS(status=lambda: snapshot))
  monkeypatch.setattr(gadget, "host_attached", lambda: True)
  monkeypatch.setattr(gadget, "pending_shutdown", lambda: None)
  monkeypatch.setattr(gadget, "udc_state", lambda: "configured")
  monkeypatch.setattr(gadget, "STATUS", tmp_path / "status")
  monkeypatch.setattr(gadget, "SERVER", tmp_path / "server")
  owner = Owner([], settings=NS(keys=op.keys), chestnut_ids=frozenset())
  owner.mode, owner.built_ios = "usb", False
  owner.lender.borrower = "provision"
  parts = Mock(op=op)
  parts.models.hello_pick.return_value = None
  parts.models.heard.side_effect = lambda reply, pick: reply
  worker = ProvisioningRun(parts)
  wire = Mock()
  wire.link_info.return_value = {"kind": "usb"}
  worker.client = JetlinkClient(wire, name="provision")
  server = {"device": "Orin-sm87", "backend": "trt", "protocol": 3}
  worker.client._expect = Mock(return_value=NS(payload=json.dumps(server).encode()))
  tx, rx = socket.socketpair()
  with tx, rx:
    rx.settimeout(.5)
    worker.loan = lending.Loan(tx, bytearray(), "", "", "provision")
    # Forward the ordinary server note directly. The parked note below uses
    # the actual lease socket and the same one-way framing as the worker.
    worker.loan.note_server = lambda hello: owner.note_server("provision", hello)
    yield owner, worker, flags, wire, rx


@pytest.mark.parametrize("data, expected", [
  ({"addresses": ["127.0.0.1", "192.168.1.7", "192.168.1.7"]}, ["192.168.1.7"]),
  ({"addresses": []}, []),
  ({}, None),
])
def test_parked_state_to_web_without_live_sensor_claim(parked_usb, data, expected):
  owner, worker, flags, wire, rx = parked_usb
  worker.hello(update_probe=True)
  assert wire.send_json.call_args.args[2]["client"]["ssikssik_host_ip"] == 1
  worker.client._expect.side_effect = [NS(payload=b'{"engine_state":"ready"}'), NS(payload=json.dumps({"temp_c": 45, **data}).encode())]
  worker.note_parked_ip()
  assert wire.try_send.call_count == 2 and wire.try_send.call_args.args[0] == P.Msg.STATE_REQ
  owner.lender._answer(rx, json.loads(rx.recv(1024)))
  owner.publish_status()
  assert "addresses" not in gadget.SERVER.read_text()
  result = jetlink_adapter.diagnostics()
  assert result["parked_ip"] and not result["active"] and not result["fresh"] and result["temp_c"] is None
  assert result["addresses"] == (expected or []) and result["reports_ip"] == (expected is not None)
  assert wire.try_send.call_count == 2  # a web read never queries USB
  flags["IsOnroad"] = True
  assert not jetlink_adapter.diagnostics()["parked_ip"]


@pytest.mark.parametrize("condition", ["cable", "stopped", "engaged", "onroad", "unknown", "detached", "shutdown", "busy", "transition"])
def test_parked_state_only_over_current_parked_loan(parked_usb, monkeypatch, condition):
  owner, worker, flags, wire, rx = parked_usb
  if condition == "cable":
    worker.loan.cable = True
  elif condition == "stopped":
    worker.request_stop()
  elif condition == "engaged":
    flags["IsEngaged"] = True
  elif condition == "onroad":
    flags["IsOnroad"] = True
  elif condition == "unknown":
    del flags["IsOffroad"]
  elif condition == "detached":
    monkeypatch.setattr(gadget, "host_attached", lambda: False)
  elif condition == "shutdown":
    monkeypatch.setattr(gadget, "pending_shutdown", lambda: "power")
  worker.hello()
  if condition == "busy":
    wire.try_send.return_value = False
  elif condition == "transition":
    def transition(*args):
      flags["IsOffroad"] = False
      return NS(payload=b'{"addresses":["10.0.0.4"]}')
    worker.client._expect.side_effect = transition
  else:
    assert "ssikssik_host_ip" not in wire.send_json.call_args.args[2]["client"]
  worker.note_parked_ip()
  assert wire.try_send.call_count == (1 if condition in ("busy", "transition") else 0)
  rx.setblocking(False)
  with pytest.raises(BlockingIOError):
    rx.recv(1)


@pytest.mark.parametrize("condition", ["expired", "dormant", "onroad", "unplugged", "new_loan", "stopped"])
def test_parked_ip_does_not_outlive_connection(parked_usb, condition, monkeypatch):
  owner, worker, flags, wire, rx = parked_usb
  owner.lender.parked_ip = {"at": time.monotonic(), "addresses": ["10.0.0.2"]}
  if condition == "expired":
    owner.lender.parked_ip["at"] -= 301.
  elif condition == "dormant":
    owner.dormant = True
  elif condition == "onroad":
    owner.was_offroad = False
  elif condition == "unplugged":
    monkeypatch.setattr(gadget, "udc_state", lambda: "not attached")
  elif condition == "new_loan":
    owner.lender._answer(rx, {"op": "borrow", "name": "modeld"})
  elif condition == "stopped":
    owner.stop = True
  assert owner.status_record()["parked_ip"] is None
  assert owner.lender.parked_ip is None
