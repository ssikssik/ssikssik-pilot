import asyncio
import importlib.util
import os
from pathlib import Path
import tty
from unittest.mock import patch

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

spec = importlib.util.spec_from_file_location("sms", Path(__file__).parents[1] / "features/sms.py")
sms = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sms)


@pytest.fixture(autouse=True)
def fake_usage_paths(monkeypatch, tmp_path):
  monkeypatch.setattr(sms.lte_usage, "STATE", tmp_path / "lte_usage.json")
  monkeypatch.setattr(sms.lte_usage, "NETWORK", tmp_path / "net")
  monkeypatch.setattr(sms.lte_usage, "BOOT_ID", tmp_path / "boot")


def test_snapshot_restores_storage_on_failure(monkeypatch):
  monkeypatch.setattr(sms, "parked", lambda: True)
  commands = []

  def at(cmd):
    commands.append(cmd)
    if cmd == "AT+CMGF?":
      return ["+CMGF: 0"]
    if cmd == "AT+CPMS?":
      return ['+CPMS: "ME",1,255,"ME",1,255,"ME",1,255' if commands[-2] == 'AT+CPMS="ME"' else '+CPMS: "SM",0,20,"ME",1,255,"ME",1,255']
    if cmd == "AT+CMGL=4":
      raise OSError
    return []

  with pytest.raises(OSError):
    sms.snapshot(at)
  assert commands[-2:] == ['AT+CPMS="SM"', "AT+CPMS?"]
  assert list(sms.received(["+CMGL: 2,0,,4", "00001234", "+CMGL: 3,2,,4", "0000ABCD", "+CMGL: 4,1,,4", "0001ABCD"])) == ["00001234"]


def test_pdu_bounds():
  assert sms.encode("01012345678", "가") == "0001000B811010325476F8000802AC00"
  assert sms.encode("+8210", "A") == "000100049128010008020041"
  assert sms.encode("123", "가"*70).endswith("8C" + "AC00"*70)
  for number, text in [("123\rAT", "abc"), ("010", ""), ("123", "   "), ("123", "가"*71), ("123", "😀"*36), ("*123#", "abc")]:
    with pytest.raises(ValueError):
      sms.encode(number, text)


def test_command_tty():
  master, slave = os.openpty()
  try:
    tty.setraw(slave)
    os.write(master, b"\r\n+CMGF: 0\r\n\r\nOK\r\n")
    assert "+CMGF: 0" in sms.command(slave, "AT+CMGF?")
    assert os.read(master, 32) == b"AT+CMGF?\r"
    os.write(master, b"\r\n> ")
    assert sms.exchange(slave, b"AT+CMGS=12\r", 1, prompt=True) == []
    assert os.read(master, 32) == b"AT+CMGS=12\r"
    os.write(master, b"\r\n+CMS ERROR: 500\r\n")
    with pytest.raises(sms.Rejected):
      sms.exchange(slave, b"00\x1a", 1)
  finally:
    os.close(master)
    os.close(slave)


def test_submit_once(monkeypatch):
  monkeypatch.setattr(sms, "_recent", {})
  pdu = sms.encode("01012345678", "가")
  with patch.object(sms, "parked", return_value=True), patch.object(sms, "exchange") as exchange:
    exchange.side_effect = [["+CMGF: 0"], [], ["+CMGS: 7"], ["+CMGF: 0"]]
    assert sms.submit(-1, pdu) == {}
    with pytest.raises(sms.Duplicate):
      sms.submit(-1, pdu)
    assert [c.args[1] for c in exchange.call_args_list] == [b"AT+CMGF?\r", b"AT+CMGS=15\r", pdu.encode()+b"\x1a", b"AT+CMGF?\r"]


def test_abort_if_ignition_or_missing_ack(monkeypatch):
  monkeypatch.setattr(sms, "_recent", {})
  with patch.object(sms, "parked", side_effect=[False, True]), patch.object(sms, "exchange") as exchange, patch.object(os, "write") as write:
    exchange.side_effect = [["+CMGF: 0"], [], ["+CMGF: 0"], [], TimeoutError()]
    with pytest.raises(PermissionError):
      sms.submit(-1, "00")
    write.assert_called_once_with(-1, b"\x1b")
    with pytest.raises(sms.Unconfirmed):
      sms.submit(-1, "00")
    assert sum(c.args[1].endswith(b"\x1a") for c in exchange.call_args_list) == 1


def test_http(monkeypatch, tmp_path):
  monkeypatch.setattr(sms, "PARAMS", tmp_path)
  calls = []
  monkeypatch.setattr(sms, "operate", lambda pdu, **kwargs: calls.append(pdu) or {"pdus": []})

  async def run():
    app = web.Application()
    sms.register(app)
    async with TestClient(TestServer(app)) as client:
      url = "/api/sms/send"
      headers = {"Origin": str(client.make_url("/").origin()), "X-Ssikssik-SMS": "1"}
      payload = {"number": "01012345678", "text": "가"}
      assert (await client.get(url)).status == 405
      assert (await client.post(url, json=payload)).status == 403
      assert (await client.post(url, headers=headers, json=payload)).status == 409
      (tmp_path / "IsOffroad").write_bytes(b"1")
      (tmp_path / "IsOnroad").write_bytes(b"0")
      assert (await client.post(url, headers={**headers,"Origin":"http://other"}, json=payload)).status == 403
      assert (await client.post(url, headers=headers, json={**payload,"at":"AT"})).status == 400
      assert not calls
      response = await client.post("/api/sms/inbox", headers=headers)
      assert response.status == 200 and response.headers["Cache-Control"] == "no-store"
      assert (await client.post(url, headers=headers, json=payload)).status == 200
      assert calls == [None, sms.encode("01012345678", "가")]
      (tmp_path / "IsOnroad").write_bytes(b"1")
      assert (await client.post("/api/sms/status", headers=headers)).status == 409

  asyncio.run(run())


def notice(text, part=0, seq="10"):
  data = (bytes([5, 0, 3, 7, 2, part]) if part else b"") + text.encode("utf-16-be")
  return f"00{'40' if part else '00'}038111F400086221623020{seq}63{len(data):02X}{data.hex().upper()}"


def test_forward_filter():
  forward = sms.sms_forward
  text = "데이터 1.5GB 사용, 잔여 80%"
  assert forward.alert(text)
  assert forward.alert("기본제공 데이터를 모두 사용하셨습니다.")
  pair = [notice("데이터 90%", 1), notice(" 사용", 2)]
  assert len(list(forward.messages(pair + [p.replace("622162", "622172") for p in pair], "114"))) == 2
  assert forward.alert("기본 제공 데이터를 모두 소진하였습니다.")
  for word in ["인 증 번 호", "본인확인", "OTP", "결-제", "납부", "승인", "청구", "비밀번호", "광고"]:
    assert not forward.alert(text + word)
  assert not forward.alert("데이터 요금제 1GB")
  assert not forward.alert("이번 달 사용량 2GB")
  assert not list(forward.messages([notice(text)], "112"))
  assert not list(forward.messages([notice(text, 1)], "114"))
  assert not list(forward.messages([notice(text+"인", 1), notice("증번호", 2)], "114"))
  assert not list(forward.messages(["", "00", "XX", notice(text).replace("0008", "0004")], "114"))


def test_forward_new_only_restore_and_ambiguity(tmp_path, monkeypatch):
  forward = sms.sms_forward
  monkeypatch.setattr(forward, "STATE", tmp_path / "sms_forward.json")
  old = notice("데이터 50% 사용")
  inbox = [old]
  sent = []

  def operate(pdu, reserve=None):
    if pdu is None:
      return {"pdus": inbox}
    reserve()
    assert forward.read()["result"] == "unknown"
    sent.append(pdu)

  def parked():
    return True

  assert not forward.poll(operate, parked)
  forward.configure("114", "01012345678", operate, parked)
  assert forward.STATE.stat().st_mode & 0o777 == 0o600
  assert not forward.poll(operate, parked)
  one, two = notice("데이터 90%", 1), notice(" 사용", 2)
  inbox.extend([two, two])
  assert not forward.poll(operate, parked)
  inbox.append(one)
  assert not forward.poll(operate, lambda: False)
  assert forward.poll(operate, parked)
  assert forward.read()["index"] == 1
  assert forward.poll(operate, parked)
  assert sent == ["0041000B811010325476F80008" + v[30:] for v in (one, two)]
  assert not forward.poll(operate, parked)
  assert forward.info() == {"ending": "5678", "sender": "114", "result": "sent"}
  assert one not in forward.STATE.read_text()
  inbox.append(notice("데이터 전부 소진"))

  def uncertain(pdu, reserve=None):
    result = operate(pdu, reserve)
    if pdu is not None:
      raise sms.Unconfirmed
    return result

  with pytest.raises(sms.Unconfirmed):
    forward.poll(uncertain, parked)
  assert not forward.poll(operate, parked)
  assert sent[-1] == sms.encode("01012345678", "데이터 전부 소진")
  forward.configure("", "", operate, parked)
  assert not forward.STATE.exists()


def test_forward_api(monkeypatch, tmp_path):
  monkeypatch.setattr(sms.sms_forward, "STATE", tmp_path / "sms_forward.json")
  monkeypatch.setattr(sms, "PARAMS", tmp_path)
  (tmp_path / "IsOffroad").write_text("1")
  (tmp_path / "IsOnroad").write_text("0")
  monkeypatch.setattr(sms, "operate", lambda pdu: {"pdus": []})

  async def run():
    app = web.Application()
    sms.register(app)
    async with TestClient(TestServer(app)) as client:
      url = "/api/sms/forward"
      headers = {"Origin": str(client.make_url("/").origin()), "X-Ssikssik-SMS": "1"}
      data = {"sender": "114", "number": "01012345678"}
      assert (await client.post(url, json=data)).status == 403
      for bad in [{"number": "114"}, {"sender": "01012345678"}, {"number": ""}, {"text": "unwanted"}]:
        assert (await client.post(url, json={**data, **bad}, headers=headers)).status == 400
      response = await client.post(url, json=data, headers=headers)
      assert response.status == 200
      info = await response.json()
      assert info["forward"]["ending"] == "5678" and "number" not in info["forward"]
      assert (await (await client.post("/api/sms/status", headers=headers)).json()) == {"readOnly": False, "lteUsage": None, **info}
      assert (await client.post(url, json={"number": "", "sender": ""}, headers=headers)).status == 200
      assert sms.sms_forward.info() == {}
  asyncio.run(run())


def test_sim_number_only_reads_cnum():
  assert sms.subscriber(['+CNUM: "Line,1","+821012345678",145,,4']) == "+821012345678"
  assert sms.subscriber(['+CNUM: ,"821012345678",145']) == "+821012345678"
  assert sms.subscriber(['+CNUM: "","01012345678",129']) == "01012345678"
  assert sms.subscriber(["OK", '+CNUM: "","",129', '+CNUM: "","0000000",129', '+CNUM: "","123X",145', '+CMTI: "SM",1']) == ""


def test_onroad_inbox_and_parked_controls(tmp_path, monkeypatch):
  monkeypatch.setattr(sms, "PARAMS", tmp_path)
  monkeypatch.setattr(sms.sms_forward, "STATE", tmp_path / "sms_forward.json")
  assert not sms.state_known()
  (tmp_path / "IsOffroad").write_text("0")
  (tmp_path / "IsOnroad").write_text("1")
  assert sms.state_known() and not sms.parked()
  monkeypatch.setattr(sms, "sim_number", lambda: {"number": "+821012345678"})
  pdu = notice("테스트")
  calls = []

  def inbox(pdu_to_send, *, allowed):
    assert pdu_to_send is None and allowed()
    calls.append(pdu_to_send)
    return {"pdus": [pdu]}

  monkeypatch.setattr(sms, "operate", inbox)

  async def run():
    app = web.Application()
    sms.register(app)
    async with TestClient(TestServer(app)) as client:
      headers = {"Origin": str(client.make_url("/").origin()), "X-Ssikssik-SMS": "1"}
      for action in ("send", "forward", "number"):
        assert (await client.post("/api/sms/" + action, headers=headers)).status == 409
      for action, expected in (("status", {"readOnly": True, "lteUsage": None}), ("inbox", {"pdus": [pdu]})):
        url = "/api/sms/" + action
        assert (await client.post(url)).status == 403
        assert (await client.post(url, headers={**headers, "Sec-Fetch-Site": "cross-site"})).status == 403
        res = await client.post(url, headers=headers)
        assert res.status == 200 and res.headers["Cache-Control"] == "no-store"
        assert await res.json() == expected
      assert calls == [None]
      (tmp_path / "IsOffroad").write_text("1")
      assert not sms.state_known()
      for action in ("status", "inbox"):
        assert (await client.post("/api/sms/" + action, headers=headers)).status == 409
      assert calls == [None]
      (tmp_path / "IsOnroad").write_text("0")
      assert sms.state_known() and sms.parked()
      assert (await client.post("/api/sms/number")).status == 403
      res = await client.post("/api/sms/number", headers=headers)
      assert res.headers["Cache-Control"] == "no-store"
      assert await res.json() == {"number": "+821012345678"}
  asyncio.run(run())


def test_inbox_rechecks_state_before_returning_messages(tmp_path, monkeypatch):
  monkeypatch.setattr(sms, "PARAMS", tmp_path)
  monkeypatch.setattr(sms.sms_forward, "STATE", tmp_path / "sms_forward.json")
  (tmp_path / "IsOffroad").write_text("1")
  (tmp_path / "IsOnroad").write_text("0")

  def read_inbox(pdu, *, allowed):
    assert pdu is None and allowed()
    (tmp_path / "IsOffroad").write_text("0")
    (tmp_path / "IsOnroad").write_text("1")
    assert allowed()
    (tmp_path / "IsOnroad").unlink()
    assert not allowed()
    return {"pdus": [notice("테스트")]}

  monkeypatch.setattr(sms, "operate", read_inbox)

  async def run():
    app = web.Application()
    sms.register(app)
    async with TestClient(TestServer(app)) as client:
      headers = {"Origin": str(client.make_url("/").origin()), "X-Ssikssik-SMS": "1"}
      res = await client.post("/api/sms/inbox", headers=headers)
      assert res.status == 409 and await res.json() == {}
      (tmp_path / "IsOnroad").write_text("1")
      for error, status in [(BlockingIOError, 423), (OSError, 503)]:
        with patch.object(sms, "operate", side_effect=error):
          assert (await client.post("/api/sms/inbox", headers=headers)).status == status

  asyncio.run(run())


def test_watcher_detects_receive_store_and_busy_retry(tmp_path, monkeypatch):
  monkeypatch.setattr(sms, "PARAMS", tmp_path)
  (tmp_path / "IsOffroad").write_text("0")
  (tmp_path / "IsOnroad").write_text("1")
  forward = sms.sms_forward
  monkeypatch.setattr(forward, "STATE", tmp_path / "sms_forward.json")
  watcher = sms.RelayWatcher()
  assert watcher.tick() == 1  # no port access without a rule
  forward.configure("114", "01012345678", lambda _: {"pdus": []}, lambda: True)
  inbox, sent = [], []

  def operate(pdu, reserve=None, *, allowed):
    assert allowed()
    if pdu is None:
      return {"pdus": inbox}
    reserve()
    sent.append(pdu)

  monkeypatch.setattr(sms, "operate", operate)
  monkeypatch.setattr(sms, "indicator", lambda: ('+CPMS: "SM",0,20,"ME",0,255,"ME",0,255', False))
  assert watcher.tick() == 1
  with patch.object(sms, "operate", side_effect=AssertionError):
    assert watcher.tick() == 1
  inbox.append(notice("데이터 90% 사용"))
  monkeypatch.setattr(sms, "indicator", lambda: ('+CPMS: "SM",0,20,"ME",0,255,"ME",1,255', False))
  with patch.object(sms, "operate", side_effect=BlockingIOError), pytest.raises(BlockingIOError):
    watcher.tick()
  assert watcher.tick() == 5
  assert sent == [sms.encode("01012345678", "데이터 90% 사용")]
  assert watcher.tick() == 1
  assert watcher.tick() == 1
  with patch.object(sms, "indicator", return_value=(watcher.previous, True)), patch.object(sms, "operate", wraps=operate) as calls:
    assert watcher.tick() == 1 and calls.call_count == 1
  watcher.rescan = 0
  with patch.object(sms, "operate", wraps=operate) as calls:
    assert watcher.tick() == 1 and calls.call_count == 1
  assert len(sent) == 1


def test_queued_arrival_and_shared_lock(tmp_path, monkeypatch):
  import fcntl
  master, slave = os.openpty()
  try:
    tty.setraw(slave)
    lock = tmp_path / "modem.lock"
    lock.touch()
    monkeypatch.setattr(sms, "LOCK", lock)
    monkeypatch.setattr(sms, "PORT", os.ttyname(slave))
    monkeypatch.setattr(sms, "state_known", lambda: True)
    count = '+CPMS: "SM",0,20,"ME",1,255,"ME",1,255'
    os.write(master, b'\r\n+CMTI: "ME",1\r\n')
    with lock.open("rb") as owner:
      fcntl.flock(owner, fcntl.LOCK_EX)
      with pytest.raises(BlockingIOError):
        sms.indicator()
    with patch.object(sms, "command", return_value=[count]):
      assert sms.indicator() == (count, True)
  finally:
    os.close(master)
    os.close(slave)


def test_usage_without_browser_and_with_ignition_on(tmp_path, monkeypatch):
  monkeypatch.setattr(sms, "PARAMS", tmp_path)
  monkeypatch.setattr(sms.sms_forward, "STATE", tmp_path / "sms_forward.json")
  monkeypatch.setattr(sms.lte_usage, "SAMPLE_SECONDS", 0.02)
  (tmp_path / "IsOnroad").write_text("1")
  (tmp_path / "IsOffroad").write_text("0")
  sms.lte_usage.BOOT_ID.write_text("not-public")
  link = sms.lte_usage.NETWORK / "ppp0"
  (link / "statistics").mkdir(parents=True)
  (link / "ifindex").write_text("6")
  (link / "statistics/rx_bytes").write_text("10")
  (link / "statistics/tx_bytes").write_text("20")

  async def run():
    app = web.Application()
    sms.register(app)
    async with TestClient(TestServer(app)) as client:
      # No SMS request or automatic forwarding is needed to collect traffic.
      async with asyncio.timeout(3):
        while app[sms.USAGE].summary is None:
          await asyncio.sleep(0.01)
        (link / "statistics/rx_bytes").write_text("123")
        while app[sms.USAGE].summary["rxBytes"] != 113:
          await asyncio.sleep(0.01)
      headers = {"Origin": str(client.make_url("/").origin()), "X-Ssikssik-SMS": "1"}
      response = await client.post("/api/sms/status", headers=headers)
      result = await response.json()
      assert response.headers["Cache-Control"] == "no-store"
      assert result["readOnly"] and "forward" not in result
      assert set(result["lteUsage"]) == {"since", "rxBytes", "txBytes", "active", "saveFailed"}
      assert result["lteUsage"]["rxBytes"] == 113 and result["lteUsage"]["txBytes"] == 0
      assert "not-public" not in str(result)
      (tmp_path / "IsOnroad").write_text("0")
      (tmp_path / "IsOffroad").write_text("1")
      parked = await (await client.post("/api/sms/status", headers=headers)).json()
      assert not parked["readOnly"] and parked["lteUsage"] == result["lteUsage"]
    assert sms.lte_usage._read(sms.lte_usage.STATE)["rx"] == 113

  asyncio.run(run())
