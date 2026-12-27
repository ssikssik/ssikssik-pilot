"""SMS inbox, offroad controls and independent automatic delivery. Only fixed AT commands and server-encoded SMS-SUBMIT data reach the modem."""
import asyncio
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import re
import select
import time

from aiohttp import web

from openpilot.selfdrive.ssikssik.server.services import lte_usage, sms_forward
from openpilot.selfdrive.ssikssik.server.services.params import HAS_PARAMS, Params

USAGE = web.AppKey("lte_usage", lte_usage.Meter)
PARAMS = Path("/data/params/d")
LOCK = Path("/dev/shm/modem.lock")
PORT = Path("/dev/modem_at0")
HEADERS = {"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"}


def drive_state():
  try:
    flags = (PARAMS / "IsOffroad").read_bytes(), (PARAMS / "IsOnroad").read_bytes()
  except OSError:
    return None
  return {(b"1", b"0"): "offroad", (b"0", b"1"): "onroad"}.get(flags)


def parked():
  return drive_state() == "offroad"


def state_known():
  # Only inbox reads and the previously saved automatic rule may run onroad.
  return drive_state() is not None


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


def snapshot(at, allowed=None):
  allowed = allowed or parked
  if "+CMGF: 0" not in at("AT+CMGF?"):
    raise OSError
  original, count = storage(at)
  messages = []
  changed = False
  try:
    for name in (original, "SM" if original == "ME" else "ME"):
      if not allowed():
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


def submit(fd, pdu, reserve=None, allowed=None):
  allowed = allowed or parked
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
    if not allowed():
      raise PermissionError
    if reserve is not None:
      reserve()
      if not allowed():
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


@contextmanager
def modem(allowed, notifications=None):
  with LOCK.open("rb") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if not allowed():
      raise PermissionError
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
      if select.select([fd], [], [], 0)[0]:
        if notifications is None:
          raise BlockingIOError
        # A pending arrival indication must not leave the watcher permanently busy.
        pending = os.read(fd, 4096)
        if not pending.endswith(b"\n"):
          raise BlockingIOError
        for line in pending.splitlines():
          if line.startswith(b"+CMTI:"):
            notifications.append(line)
          elif line and not line.startswith((b"+CREG:", b"+CGREG:", b"+CEREG:")):
            raise BlockingIOError
      yield fd
    finally:
      os.close(fd)


def operate(pdu, reserve=None, *, allowed=None):
  allowed = allowed or parked
  with modem(allowed) as fd:
    if pdu is not None:
      return submit(fd, pdu, reserve, allowed)
    return {"pdus": snapshot(lambda cmd: command(fd, cmd), allowed)}


def subscriber(lines):
  for line in lines:
    match = re.fullmatch(r'\+CNUM:\s*(?:"[^"]*"|[^,"]*)?,\s*"(\+?[0-9]{3,15})"\s*,\s*([0-9]{1,3})(?:,.*)?', line)
    if match and match[1].strip("+0"):
      number = match[1]
      return "+" + number if match[2] == "145" and not number.startswith("+") else number
  return ""


def sim_number():
  with modem(parked) as fd:
    try:
      number = subscriber(command(fd, "AT+CNUM"))
    except Rejected:
      number = ""
  return {"number": number}


def indicator():
  queued = []
  with modem(state_known, queued) as fd:
    lines = command(fd, "AT+CPMS?")
  # Keep all three counts: read storage can be SM while arrivals go to ME.
  signature = next((line for line in lines if line.startswith("+CPMS:")), None)
  if not signature:
    raise OSError
  return signature, bool(queued) or any(line.startswith("+CMTI:") for line in lines)


class RelayWatcher:
  def __init__(self):
    self.previous = None
    self.rescan = 0.0

  def tick(self):
    if not sms_forward.STATE.exists() or not state_known():
      self.previous = None
      return 1
    signature, notified = indicator()
    if not notified and signature == self.previous and time.monotonic() < self.rescan:
      return 1

    def automatic(pdu, reserve=None):
      return operate(pdu, reserve, allowed=state_known)

    # Do not acknowledge a change until a complete scan. Retry a busy modem.
    self.previous = None
    if sms_forward.poll(automatic, state_known):
      return 5
    self.previous = signature
    self.rescan = time.monotonic() + 15
    return 1


async def handle(request):
  def reply(status, **data):
    return web.json_response(data, status=status, headers=HEADERS)

  hosts = request.headers.getall("Host", [])
  origins = request.headers.getall("Origin", [])
  if (len(hosts) != 1 or len(origins) != 1 or origins[0] not in (f"http://{hosts[0]}", f"https://{hosts[0]}")
      or request.headers.get("X-Ssikssik-SMS") != "1" or request.headers.get("Sec-Fetch-Site") == "cross-site"):
    return reply(403)
  if request.path == "/api/sms/status":
    state = drive_state()
    if state is None:
      return reply(409)
    result = {"readOnly": state == "onroad", "lteUsage": request.app[USAGE].summary}
    if state == "offroad":
      result["forward"] = sms_forward.info()
    return reply(200, **result)

  inbox = request.path == "/api/sms/inbox"
  allowed = state_known if inbox else parked
  if not allowed():
    return reply(409)
  pdu = None
  configure = request.path == "/api/sms/forward"
  if configure or request.path == "/api/sms/send":
    if request.content_type != "application/json" or not 0 < (request.content_length or 0) <= 1024 or "Content-Encoding" in request.headers:
      return reply(400)
    try:
      data = json.loads((await request.read()).decode())
      if not isinstance(data, dict) or data.keys() != {"number", "sender" if configure else "text"}:
        return reply(400)
      if not configure:
        pdu = encode(data["number"], data["text"])
      elif not (data["number"] == data["sender"] == "" or sms_forward.valid(data["sender"], data["number"])):
        return reply(400)
    except (ValueError, RecursionError):
      return reply(400)
  try:
    if inbox:
      result = await asyncio.to_thread(operate, None, allowed=allowed)
    elif request.path == "/api/sms/number":
      result = await asyncio.to_thread(sim_number)
    elif configure:
      result = await asyncio.to_thread(sms_forward.configure, data["sender"], data["number"], operate, parked)
    else:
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
    return reply(503 if allowed() else 409)
  return reply(200, **result) if pdu is not None or allowed() else reply(409)


async def forward_context(app):
  async def worker():
    watcher = RelayWatcher()
    while True:
      try:
        delay = await asyncio.to_thread(watcher.tick)
      except BlockingIOError:
        delay = 0.25
      except (OSError, ValueError, IndexError, KeyError, TypeError):
        delay = 2
      await asyncio.sleep(delay)

  task = asyncio.create_task(worker())
  try:
    yield
  finally:
    task.cancel()
    await asyncio.gather(task, return_exceptions=True)


async def usage_context(app):
  meter = app[USAGE]
  stop = asyncio.Event()

  def poll(**options):
    try:
      meter.poll(params=Params() if HAS_PARAMS else None, **options)
    except Exception as exc:
      # A failed limit check keeps the current connection and is tried again.
      print(f"[lte_usage] {exc}")

  async def worker():
    while not stop.is_set():
      await asyncio.to_thread(poll)
      try:
        await asyncio.wait_for(stop.wait(), lte_usage.SAMPLE_SECONDS)
      except TimeoutError:
        pass
    await asyncio.to_thread(poll, flush=True)

  task = asyncio.create_task(worker())
  try:
    yield
  finally:
    stop.set()
    await task


def register(app):
  app[USAGE] = lte_usage.Meter(lte_usage.STATE)
  app.cleanup_ctx.append(usage_context)
  app.cleanup_ctx.append(forward_context)
  app.router.add_post("/api/sms/number", handle)
  app.router.add_post("/api/sms/forward", handle)
  app.router.add_post("/api/sms/status", handle)
  app.router.add_post("/api/sms/inbox", handle)
  app.router.add_post("/api/sms/send", handle)
