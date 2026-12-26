"""Offroad SMS. Only fixed AT commands and server-encoded SMS-SUBMIT data reach the modem."""
import asyncio
import fcntl
import json
import os
from pathlib import Path
import re
import select
import time

from aiohttp import web

PARAMS = Path("/data/params/d")
LOCK = Path("/dev/shm/modem.lock")
PORT = Path("/dev/modem_at0")
HEADERS = {"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"}


def parked():
  try:
    return (PARAMS / "IsOffroad").read_bytes() == b"1" and (PARAMS / "IsOnroad").read_bytes() == b"0"
  except OSError:
    return False


class Rejected(OSError):
  pass


class Unconfirmed(OSError):
  pass


class Duplicate(OSError):
  pass


def exchange(fd, data, timeout, *, prompt=False):
  if os.write(fd, data) != len(data):
    raise OSError
  end = time.monotonic() + timeout
  buf = bytearray()
  while len(buf) < 256 * 1024:
    left = end - time.monotonic()
    if left <= 0 or not select.select([fd], [], [], left)[0]:
      break
    part = os.read(fd, 4096)
    if not part:
      break
    buf.extend(part)
    if prompt and buf.rstrip().endswith(b">"):
      return []
    if buf.endswith(b"\n"):
      last = buf.rstrip().rsplit(b"\n", 1)[-1].strip()
      if last == b"OK" and not prompt:
        return buf.decode("ascii", "replace").splitlines()
      if last.startswith((b"ERROR", b"+CMS ERROR", b"+CME ERROR")):
        raise Rejected
  raise OSError


def command(fd, cmd):
  return exchange(fd, cmd.encode("ascii") + b"\r", 12 if cmd == "AT+CMGL=4" else 2)


def storage(at):
  for line in at("AT+CPMS?"):
    if match := re.match(r'^\+CPMS: "(SM|ME)",(\d+),', line):
      return match[1], int(match[2])
  raise OSError


def received(lines):
  # Only SMS-DELIVER records. Never return raw AT replies, unsolicited notifications or sent items.
  for header, body in zip(lines, lines[1:], strict=False):
    if re.match(r"^\+CMGL: \d+,[01],", header) and re.fullmatch(r"(?:[0-9a-fA-F]{2}){2,256}", body):
      offset = 2 + 2 * int(body[:2], 16)
      if offset < len(body) and int(body[offset:offset + 2], 16) & 3 == 0:
        yield body


def snapshot(at):
  if "+CMGF: 0" not in at("AT+CMGF?"):
    raise OSError
  original, count = storage(at)
  messages = []
  changed = False
  try:
    for name in (original, "SM" if original == "ME" else "ME"):
      if not parked():
        raise PermissionError
      if name != original:
        changed = True
        at(f'AT+CPMS="{name}"')
        current, count = storage(at)
        if current != name:
          raise OSError
      if count:
        messages.extend(received(at("AT+CMGL=4")))
  finally:
    if changed:
      for _ in range(3):
        try:
          at(f'AT+CPMS="{original}"')
          if storage(at)[0] == original:
            break
        except OSError:
          continue
      else:
        raise OSError
  return messages


def encode(number, text):
  if not isinstance(number, str) or not re.fullmatch(r"\+?[0-9]{3,15}", number):
    raise ValueError
  if not isinstance(text, str) or not text.strip() or len(text) > 70:
    raise ValueError
  body = text.encode("utf-16-be")
  if len(body) > 140:
    raise ValueError
  digits = number.removeprefix("+")
  address = "".join(b + a for a, b in zip(digits[::2], (digits + "F")[1::2], strict=True))
  # Default SMSC, SMS-SUBMIT, MR=0, address, PID=0, DCS=UCS2, UDL in octets.
  return f"000100{len(digits):02X}{'91' if number.startswith('+') else '81'}{address}0008{len(body):02X}{body.hex().upper()}"


_recent = {}


def submit(fd, pdu):
  if "+CMGF: 0" not in command(fd, "AT+CMGF?"):
    raise OSError
  # Protected by the modem lock, including the interval after an ambiguous network timeout.
  now = time.monotonic()
  key = hash(pdu)
  for old, when in list(_recent.items()):
    if now - when >= 60:
      del _recent[old]
  if key in _recent or any(now - when < 5 for when in _recent.values()):
    raise Duplicate
  try:
    exchange(fd, f"AT+CMGS={len(pdu) // 2 - 1}\r".encode(), 5, prompt=True)
    if not parked():
      raise PermissionError
    _recent[key] = time.monotonic()
    try:
      lines = exchange(fd, pdu.encode() + b"\x1a", 120)
    finally:
      _recent[key] = time.monotonic()
  except Rejected:
    raise
  except OSError as e:
    try:
      os.write(fd, b"\x1b")
    except OSError:
      pass
    if key in _recent:
      raise Unconfirmed from e
    raise
  if not any(re.match(r"^\+CMGS: \d+", line) for line in lines):
    raise Unconfirmed
  return {}


def operate(pdu):
  with LOCK.open("rb") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if not parked():
      raise PermissionError
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
      if select.select([fd], [], [], 0)[0]:
        raise BlockingIOError
      if pdu is not None:
        return submit(fd, pdu)
      return {"pdus": snapshot(lambda cmd: command(fd, cmd))}
    finally:
      os.close(fd)


async def handle(request):
  def reply(status, **data):
    return web.json_response(data, status=status, headers=HEADERS)

  hosts = request.headers.getall("Host", [])
  origins = request.headers.getall("Origin", [])
  if (len(hosts) != 1 or len(origins) != 1 or origins[0] not in (f"http://{hosts[0]}", f"https://{hosts[0]}")
      or request.headers.get("X-Ssikssik-SMS") != "1" or request.headers.get("Sec-Fetch-Site") == "cross-site"):
    return reply(403)
  if not parked():
    return reply(409)
  if request.path == "/api/sms/status":
    return reply(200)
  pdu = None
  if request.path == "/api/sms/send":
    if request.content_type != "application/json" or not 0 < (request.content_length or 0) <= 1024 or "Content-Encoding" in request.headers:
      return reply(400)
    try:
      data = json.loads((await request.read()).decode())
      if not isinstance(data, dict) or data.keys() != {"number", "text"}:
        return reply(400)
      pdu = encode(data["number"], data["text"])
    except (ValueError, RecursionError):
      return reply(400)
  try:
    result = await asyncio.to_thread(operate, pdu)
  except Duplicate:
    return reply(429)
  except Unconfirmed:
    return reply(504)
  except Rejected:
    return reply(502)
  except BlockingIOError:
    return reply(423)
  except OSError:
    return reply(503 if parked() else 409)
  return reply(200, **result) if pdu is not None or parked() else reply(409)


def register(app):
  app.router.add_post("/api/sms/status", handle)
  app.router.add_post("/api/sms/inbox", handle)
  app.router.add_post("/api/sms/send", handle)
