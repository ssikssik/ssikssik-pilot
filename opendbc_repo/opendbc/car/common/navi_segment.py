"""Select a stock navigation segment without treating fill bytes as a route.

Pass the DBC message name and just the raw segment byte signals, excluding
headers, checksums and derived fields. The caller owns route matching, resets
and expiry. No frame is cached here and padding never advances the clock.
"""

from collections.abc import Mapping
from typing import NamedTuple

from opendbc.can import CANParser


class RouteSegment(NamedTuple):
  received_ns: int
  values: Mapping[str, float]
  recovered: bool


def latest_route_segment(cp: CANParser, name: str, values: Mapping[str, float], *,
                         byte_fields: tuple[str, ...], after_ns: int, recover_batch: bool) -> RouteSegment | None:
  timestamp = max(cp.ts_nanos.get(name, {}).values(), default=0)
  if timestamp <= after_ns or not byte_fields or any(key not in values for key in byte_fields):
    return None
  if any(values[key] != 0xff for key in byte_fields):
    return RouteSegment(timestamp, values, recovered=False)
  if not recover_batch:
    return None

  # vl_all covers just this update. Only its matching tail in the timestamp
  # ring belongs to these samples. Never borrow a timestamp from an older batch.
  batch = cp.vl_all.get(name, {})
  count = len(batch.get(byte_fields[0], ()))
  if count < 2 or any(len(batch.get(key, ())) != count for key in byte_fields):
    return None
  state = cp.message_states.get(cp.dbc.name_to_msg[name].address)
  if state is None or count > len(state.timestamps) or state.timestamps[-1] != timestamp:
    return None

  for i in range(-2, -count - 1, -1):
    received_ns = state.timestamps[i]
    if not after_ns < received_ns <= timestamp:
      break
    if any(batch[key][i] != 0xff for key in byte_fields):
      return RouteSegment(received_ns, {key: batch[key][i] for key in byte_fields}, recovered=True)
  return None
