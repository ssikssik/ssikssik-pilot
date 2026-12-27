"""Monthly device traffic, independent of the SMS modem lock and the browser."""
from datetime import date, datetime, timedelta, timezone
import json
import os
from pathlib import Path
import re
import tempfile
import time

from openpilot.selfdrive.ssikssik.server.config import SSIKSSIK_STATE_DIR

STATE = Path(SSIKSSIK_STATE_DIR) / "lte_usage.json"
NETWORK = Path("/sys/class/net")
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
KST = timezone(timedelta(hours=9))
INTERFACES = ("ppp0", "wwan0")
SAMPLE_SECONDS = 5
SAVE_SECONDS = 60
MAX_LIMIT_MB = 1_000_000
LIMIT_MARGIN_BYTES = 100_000_000


def counters():
  links = {}
  try:
    boot = BOOT_ID.read_text().strip()
  except (OSError, ValueError):
    return links
  if not boot:
    return links
  for name in INTERFACES:
    path = NETWORK / name
    try:
      index = int((path / "ifindex").read_text())
      rx = int((path / "statistics/rx_bytes").read_text())
      tx = int((path / "statistics/tx_bytes").read_text())
      # The PPP interface can be replaced while reading its counters.
      if min(rx, tx) >= 0 and index > 0 and index == int((path / "ifindex").read_text()):
        links[name] = {"id": f"{boot}:{index}", "rx": rx, "tx": tx}
    except (OSError, ValueError):
      continue
  return links


def _total(record):
  if date.fromisoformat(record["since"]).isoformat() != record["since"]:
    raise ValueError
  if any(type(record[k]) is not int or not 0 <= record[k] < 2**64 for k in ("rx", "tx")):
    raise ValueError
  return {k: record[k] for k in ("since", "rx", "tx")}


def _read(path):
  try:
    state = json.loads(path.read_bytes())
    _total(state)
    if not state["links"]:
      return None
    try:
      state["before"] = _total(state["before"])
    except (ValueError, TypeError, KeyError, AttributeError):
      state.pop("before", None)  # Absent in older checkpoints. Never discard the current month for it.
    for name, link in state["links"].items():
      if name not in INTERFACES or not isinstance(link["id"], str) or not link["id"]:
        return None
    if all(type(link[k]) is int and 0 <= link[k] < 2**64 for link in state["links"].values() for k in ("rx", "tx")):
      return state
  except (FileNotFoundError, ValueError, TypeError, KeyError, AttributeError, RecursionError):
    pass
  return None


def today():
  return datetime.now(KST).date().isoformat()


def month_used(path=None):
  """Bytes used this month, for the settings screens. They can be up to a minute old."""
  try:
    state = _read(path or STATE)
  except OSError:
    return 0
  return state["rx"] + state["tx"] if state and state["since"][:7] == today()[:7] else 0


def parse_limit(text):
  """GB as typed on the device to MB. Blank or 0 is no limit, None is not a limit."""
  text = text.strip()
  if not text:
    return 0
  if not re.fullmatch(r"[0-9]{1,4}(\.[0-9]{1,3})?", text):
    return None
  limit = round(float(text) * 1000)
  return limit if limit <= MAX_LIMIT_MB else None


def limit_text(limit):
  return f"{limit / 1000:g}" if limit > 0 else ""


def limit_reached(limit, used):
  """SIM data stops a little early, so the last seconds before a check fit in the limit."""
  limit *= 1_000_000
  return limit > 0 and used >= limit - min(LIMIT_MARGIN_BYTES, limit // 2)


def usage_text(limit, used):
  used = f"{used / 1e9:.2f}"
  return f"{used} / {limit_text(limit)} GB" if limit > 0 else f"{used} GB"


def _save(path, state):
  path.parent.mkdir(parents=True, exist_ok=True)
  with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temp:
    try:
      temp.write(json.dumps(state, separators=(",", ":")).encode())
      temp.flush()
      os.fsync(temp.fileno())
      os.replace(temp.name, path)
    finally:
      Path(temp.name).unlink(missing_ok=True)


class Meter:
  def __init__(self, path):
    self.path = path
    self.state = None
    self.saved = None
    self.saved_at = 0.0
    self.save_failed = False
    self.summary = None
    self.readable = True

  def poll(self, *, flush=False, params=None):
    day = today()
    self.update(day, counters(), time.monotonic(), flush=flush)
    if params is None:
      return
    limit = params.get("GsmDataLimit") or 0
    blocked = self.reached(day, limit)
    if blocked is None or blocked == params.get_bool("GsmDataBlocked"):
      return
    if blocked:
      # The screens read the checkpoint: show the usage that reached the limit.
      self.update(day, counters(), time.monotonic(), flush=True)
    params.put_bool("GsmDataBlocked", blocked)

  def reached(self, today, limit_mb):
    """Whether SIM data must stop. None: the clock or storage cannot tell, so keep the last decision."""
    if limit_mb <= 0:
      return False
    if not self.readable:
      return None
    if self.state is None:
      return False
    month = self.state["since"][:7]
    if month > today[:7]:
      return None
    # Without a link the meter does not open the new month, but last month's total must not hold it off.
    return month == today[:7] and limit_reached(limit_mb, self.state["rx"] + self.state["tx"])

  def update(self, today, links, now, *, flush=False):
    if self.state is None:
      try:
        self.state = self.saved = _read(self.path)
        self.readable = True
      except OSError:
        self.readable = False
        return  # Never replace a checkpoint we could not access.
    previous = self.state
    month = today[:7]
    new_month = not previous or previous["since"][:7] != month
    if new_month and previous:
      # The clock can jump to another month and back. Keep the total it left behind.
      before = previous.get("before")
      # A record that starts later than today came from a wrong clock.
      if before and before["since"][:7] == month and before["since"] <= today:
        previous = {**before, "links": previous["links"], "before": _total(previous)}
        new_month = False
      elif previous["since"][:7] > month:
        self.summary = None  # A clock rollback must not erase the more recent month.
        return
    changed_month = self.state is None or self.state["since"][:7] != month
    if new_month:
      if not links:
        self.summary = None
        return
      # The first sample cannot tell how much was used before installation or midnight.
      state = {"since": today, "rx": 0, "tx": 0, "links": links}
      if previous:
        # A link that is briefly absent now must not count last month's bytes when it returns.
        state["links"] = {**previous["links"], **links}
        state["before"] = _total(previous)
    else:
      state = {**previous, "links": {**previous["links"], **links}}
      for name, link in links.items():
        old = previous["links"].get(name)
        for key in ("rx", "tx"):
          same = old and old["id"] == link["id"] and link[key] >= old[key]
          state[key] += link[key] - old[key] if same else link[key]

    self.state = state
    reconnected = any(previous["links"].get(k, {}).get("id") != v["id"] for k, v in links.items()) if previous else False
    if state != self.saved and (changed_month or reconnected or flush or not links or now - self.saved_at >= SAVE_SECONDS):
      try:
        _save(self.path, state)
        self.saved = state
        self.saved_at = now
        self.save_failed = False
      except OSError:
        self.save_failed = True
    self.summary = {"since": state["since"], "rxBytes": state["rx"], "txBytes": state["tx"],
                    "active": bool(links), "saveFailed": self.save_failed}
