"""Opt-in relay of newly received Korean carrier data alerts. Never persist SMS text."""
from contextlib import contextmanager
from datetime import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile

from openpilot.selfdrive.ssikssik.server.config import SSIKSSIK_STATE_DIR

STATE = Path(SSIKSSIK_STATE_DIR) / "sms_forward.json"
BLOCK = ("인증", "비밀번호", "비번", "본인확인", "로그인", "보안", "코드", "otp", "password", "verification",
         "일회용", "확인번호", "패스워드", "passcode", "결제", "결재", "납부", "승인", "청구", "이체", "입금", "출금", "계좌", "송금", "카드", "구매", "광고", "payment")


def valid(sender, number):
  return (isinstance(sender, str) and isinstance(number, str) and not sender.startswith("01")
          and re.fullmatch(r"[0-9]{3,12}", sender) and re.fullmatch(r"010[0-9]{8}", number))


def alert(text):
  compact = "".join(c for c in text.lower() if c.isalnum())
  if "데이터" not in compact or any(word in compact for word in BLOCK):
    return False
  if any(word in compact for word in ("소진", "초과", "모두사용", "모두이용", "전부사용", "다사용")):
    return True
  return (any(word in compact for word in ("사용", "잔여", "잔량", "남은", "남았", "남아", "차감", "이용량"))
          and re.search(r"[0-9]\s*(?:[kmgt]b|%|기가|메가)", text.lower()) is not None)


def parse(pdu, sender):
  raw = bytes.fromhex(pdu)
  tp = raw[1 + raw[0]:]
  if tp[0] & 3 or tp[2] not in (0x81, 0x91, 0xa1) or not 3 <= tp[1] <= 15:
    return None
  end = 3 + (tp[1] + 1) // 2
  address = "".join(f"{b & 15:x}{b >> 4:x}" for b in tp[3:end])[:tp[1]]
  if tp[2] == 0x91:
    if not address.startswith("82"):
      return None
    address = address[2:]
    if len(address) >= 9 and not address.startswith("0"):
      address = "0" + address
  if address != sender or tp[end + 1] not in (8, 0x18, 0x19, 0x1a, 0x1b):
    return None
  stamp = datetime(2000 + (tp[end + 2] & 15) * 10 + (tp[end + 2] >> 4),
                   *((b & 15) * 10 + (b >> 4) for b in tp[end + 3:end + 8]))
  data = tp[end + 10:]
  if len(data) != tp[end + 9] or not 0 < len(data) <= 140:
    return None
  key = hashlib.sha256(tp).hexdigest()
  group, index, total, offset = key, 1, 1, 0
  if tp[0] & 64:
    if not data.startswith((b"\x05\x00\x03", b"\x06\x08\x04")):
      return None
    offset = data[0] + 1
    total, index = data[offset - 2:offset]
    if not 2 <= total <= 10 or not 1 <= index <= total:
      return None
    group = data[:offset - 1].hex()
  return group, index, total, stamp, key, data[offset:].decode("utf-16-be"), data


def messages(pdus, sender):
  groups = {}
  for pdu in pdus:
    try:
      part = parse(pdu, sender)
    except (IndexError, ValueError):
      continue
    if part:
      groups.setdefault(part[0], {})[part[4]] = part
  # The short concatenation reference can be reused in later alerts.
  batches = []
  for parts in groups.values():
    batch = []
    for part in sorted(parts.values(), key=lambda p: p[3]):
      if not batch or (part[3] - batch[0][3]).total_seconds() > 3600:
        batch = []
        batches.append(batch)
      batch.append(part)
  for batch in sorted(batches, key=lambda items: items[0][3]):
    items = sorted(batch, key=lambda p: p[1])
    if [p[1] for p in items] != list(range(1, items[0][2] + 1)):
      continue
    if alert("".join(p[5] for p in items)):
      yield [p[4] for p in items], [p[6] for p in items]


def save(state):
  with tempfile.NamedTemporaryFile(dir=STATE.parent, delete=False) as out:
    try:
      out.write(json.dumps(state).encode())
      out.flush()
      os.fsync(out.fileno())
      os.replace(out.name, STATE)
      fd = os.open(STATE.parent, os.O_RDONLY)
      try:
        os.fsync(fd)
      finally:
        os.close(fd)
    finally:
      Path(out.name).unlink(missing_ok=True)


@contextmanager
def locked():
  STATE.parent.mkdir(parents=True, exist_ok=True)
  with STATE.with_suffix(".lock").open("a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    yield


def read():
  state = json.loads(STATE.read_bytes())
  if (not isinstance(state, dict) or not valid(state.get("sender"), state.get("number"))
      or not isinstance(state.get("seen"), list) or not isinstance(state.get("pending"), list)
      or not isinstance(state.get("index"), int) or not 0 <= state["index"] < 10):
    raise ValueError
  return state


def info():
  try:
    state = read()
    return {"sender": state["sender"], "ending": state["number"][-4:], "result": state["result"]}
  except FileNotFoundError:
    return {}
  except (OSError, ValueError, KeyError):
    return {"result": "error"}


def configure(sender, number, operate, parked):
  with locked():
    if not parked():
      raise PermissionError
    if sender == number == "":
      STATE.unlink(missing_ok=True)
    else:
      if not valid(sender, number):
        raise ValueError
      pdus = operate(None)["pdus"]
      # Include incomplete messages in the baseline. Never forward old inbox items.
      seen = []
      for pdu in pdus:
        raw = bytes.fromhex(pdu)
        seen.append(hashlib.sha256(raw[1 + raw[0]:]).hexdigest())
      if not parked():
        raise PermissionError
      save(dict(sender=sender, number=number, seen=seen, pending=[], index=0, result="ready"))
    return {"forward": info()}


def poll(operate, allowed):
  if not STATE.exists() or not allowed():
    return False
  with locked():
    state = read()
    seen = set(state["seen"])
    for keys, parts in messages(operate(None)["pdus"], state["sender"]):
      if state["pending"]:
        if keys != state["pending"]:
          continue
      elif seen.intersection(keys):
        continue
      index = state["index"]
      data = parts[index]
      number = state["number"] + "F"
      digits = "".join(b + a for a, b in zip(number[::2], number[1::2], strict=True))
      # Preserve only validated UCS-2 user data and optional concatenation header.
      pdu = f"00{'41' if len(parts) > 1 else '01'}000B81{digits}0008{len(data):02X}{data.hex().upper()}"

      def reserve(keys=keys):
        # Commit before Ctrl-Z. After a timeout or process restart, never guess and resend.
        state.update(seen=sorted(seen.union(keys)), pending=[], index=0, result="unknown")
        save(state)

      operate(pdu, reserve)
      if index + 1 < len(parts):
        state.update(pending=keys, index=index + 1, result="sending")
      else:
        state["result"] = "sent"
      save(state)
      return True
    if state["pending"]:
      state.update(pending=[], index=0, result="unknown")
      save(state)
    return False
