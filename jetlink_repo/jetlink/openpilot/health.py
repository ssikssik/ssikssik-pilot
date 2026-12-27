"""Jetson readings from the last inference reply. No USB or network probes."""
from __future__ import annotations

import ipaddress
import time


def host_health(client) -> dict | None:
  # Only the background record writer parses host data. A stale sample must
  # keep its original receive time even while modeld is writing new records.
  sample = getattr(client, 'host_sample', None)
  if not isinstance(sample, tuple) or len(sample) != 2:
    return None
  received, data = sample
  if not isinstance(data, dict) or not data:
    return None
  health = {'received': received}
  for key, low, high in (('temp_c', -20, 150), ('gpu_load_pct', 0, 100), ('gpu_clock_mhz', 0, 10000), ('power_w', 0, 500), ('fan_rpm', 0, 50000)):
    value = data.get(key)
    if type(value) in (int, float) and low <= value <= high and (value or key not in ('temp_c', 'gpu_clock_mhz', 'power_w')):
      health[key] = value
  addresses = host_addresses(data.get('addresses'))
  if addresses is not None:
    health['addresses'] = addresses
  return health if len(health) > 1 else None


def host_addresses(entries) -> list[str] | None:
  """Preserve absent vs explicitly empty addresses for the web status."""
  if isinstance(entries, list):
    addresses = []
    for value in entries[:4]:
      if not isinstance(value, str) or len(value) > 15:
        continue
      try:
        ip = ipaddress.IPv4Address(value)
      except ValueError:
        continue
      if not (ip.is_loopback or ip.is_unspecified or ip.is_link_local or ip.is_multicast or ip.is_reserved) and value not in addresses:
        addresses.append(value)
    return addresses
  return None


def current_health(record: dict) -> dict | None:
  health = record.get('health')
  if isinstance(health, dict):
    received = health.get('received')
    if type(received) in (int, float) and 0 <= time.monotonic() - received < 3:
      return health
  return None
