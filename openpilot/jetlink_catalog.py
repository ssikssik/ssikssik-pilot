"""Offroad catalog sync. Keep network I/O out of the manager, UI and modeld."""
from functools import lru_cache
import json
import logging
from pathlib import Path
import re
import tempfile
import time

URL = "https://raw.githubusercontent.com/ssikssik/ssikssik-jetson/main/models.json"
LIMIT = 256 * 1024
REFRESH = 6 * 3600
RETRY = 300
_next_check = 0.


def cache_path():
  from openpilot.common.big_model_catalog import storage
  return storage() / "ssikssik-jetlink-v1.json"


def parse(data):
  from openpilot.jetlink_models import BEHAVIOR_SOURCE, MODELS
  if len(data) > LIMIT:
    raise ValueError("oversized Jetlink catalog")
  rows = json.loads(data)
  if not isinstance(rows, list) or not rows or len(rows) > 512:
    raise ValueError("invalid Jetlink catalog")
  extra = {}
  prefixes = {sha[:16] for sha in (*MODELS, BEHAVIOR_SOURCE)}
  names = {row[0].casefold() for row in MODELS.values()}
  seen = set()
  for row in rows:
    if not isinstance(row, dict):
      raise ValueError("invalid Jetlink model")
    sha, size = row.get("sha"), row.get("size")
    if not isinstance(sha, str) or not re.fullmatch("[0-9a-f]{64}", sha) or sha in seen:
      raise ValueError("invalid or duplicate Jetlink hash")
    seen.add(sha)
    if sha in MODELS:
      if size != MODELS[sha][1]:
        raise ValueError("built-in model size changed")
      continue
    # New navigation layouts require client and server support, not just an ONNX.
    if row.get("jetlink") != "standard-v1":
      continue
    name, export = row.get("name"), row.get("export")
    if (not isinstance(name, str) or not 1 <= len(name) <= 64 or not name.isprintable()
        or name.strip() != name or name.casefold() in names or name.upper().startswith("N16")
        or any(c in name for c in '<>&"/\\') or sha[:16] in prefixes
        or type(size) is not int or not 0 < size <= 4 << 30 or "url" in row):
      raise ValueError("invalid Jetlink entry")
    if export is not None and (not isinstance(export, str) or not re.fullmatch(r"[a-f0-9-]{36}/[0-9]{1,10}", export)):
      raise ValueError("invalid export path")
    prefixes.add(sha[:16])
    names.add(name.casefold())
    extra[sha] = (name, size, export)
  if not seen.issuperset(MODELS):
    raise ValueError("incomplete Jetlink catalog")
  return extra


@lru_cache(maxsize=2)
def _read(path: Path, inode: int, mtime_ns: int):
  with path.open("rb") as stream:
    return parse(stream.read(LIMIT + 1))


def additions():
  path = cache_path()
  try:
    stat = path.stat()
    return _read(path, stat.st_ino, stat.st_mtime_ns)
  except (OSError, ValueError, RecursionError):
    return {}


def refresh(params):
  """Called in the web server's existing maintenance thread, never in a request."""
  global _next_check
  from openpilot.jetlink_adapter import USB_KEY
  now = time.monotonic()

  def parked():
    return params.get_bool("IsOffroad") and not params.get_bool("IsOnroad") and params.get_bool(USB_KEY)

  if now < _next_check or not parked():
    return
  _next_check = now + RETRY
  import http.client
  import urllib.request
  path = cache_path()
  try:
    if path.is_file() and 0 <= (age := time.time() - path.stat().st_mtime) < REFRESH:
      stat = path.stat()
      _read(path, stat.st_ino, stat.st_mtime_ns)
      _next_check = now + REFRESH - age
      return
    with urllib.request.urlopen(URL, timeout=10) as response:
      data = response.read(LIMIT + 1)
    extra = parse(data)
    # The feed is append-only. A partial publish must not invalidate a saved choice.
    if any(extra.get(sha) != row for sha, row in additions().items()):
      raise ValueError("Jetlink catalog lost or changed a published model")
    if not parked():
      return
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=path.parent) as folder:
      tmp = Path(folder) / path.name
      tmp.write_bytes(data)
      tmp.replace(path)
    _next_check = now + REFRESH
  except (OSError, ValueError, RecursionError, http.client.HTTPException) as error:
    logging.warning("Jetlink catalog update skipped: %s", error)
