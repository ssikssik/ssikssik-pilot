"""한 주행의 연속된 EV4 rlog에서 Panda 재설정과 CAN 송수신 기록을 대조합니다.

canState 번호는 물리 제어기이고, CAN 프레임과 txq의 bus는 하네스 방향을 반영한 논리 버스입니다.
대기 ID는 초당 최대 한 번 남는 순간값입니다. 반환 프레임은 송신 요청 직후 기록되며 ACK 성공을
보증하지 않습니다. 같은 수신 묶음에 속해도 물리적인 동시 송신이나 충돌의 증거는 아닙니다.
비교 단위는 인접한 Panda 상태 사이의 관찰 구간입니다. 양쪽 모두 기준 0x1BB 값이 있을 때만
수신 묶음을 비교합니다. SPI 및 안전 거부 카운터는 공용이므로 제어기별 수치를 더하지 않습니다.
카운터 감소, SPI 포화, 안전 모드나 매개변수 전환으로 증가량을 알 수 없는 항목은 null입니다.
유효한 로그에서 펌웨어 조건에 맞는 원인만 집계합니다. 같은 리셋 번호의 상충하는 기록은 거절합니다.
선택적 hXXX는 직전 최대 6건의 원인만 담습니다. history_diagnostics에는 과거 원인과 이를 기록한
번호만 표시합니다. unreported_resets는 직접 문구가 없는 수, unresolved_resets는 이력으로도 모르는 수입니다.
"""
import argparse
import json
import re
from array import array
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict

import capnp
import zstandard

from openpilot.cereal import log

# panda/board/drivers/fdcan.h prints all fields, including the reset count, in hex.
RESET = re.compile(r"fdcan (0[012]) (ACK|BO) n=([0-9a-fA-F]{8}) id=([0-9a-fA-F]{8}) " +
                   r"tec=([0-9a-fA-F]{2}) lec=([0-9a-fA-F]{2}) dlec=([0-9a-fA-F]{2})(.*)")
HISTORY = re.compile(r" h([0-9a-fA-F]{3})")
MAX_BYTES = 256 * 1024 * 1024
ADDRESSES = frozenset((0x1BB, 0x1A0, 0xCB, 0x12A, 0x1BA, 0x1EA, 0x161))
PAYLOAD_1BB = b"\xff\xff" + bytes(30)
DELTAS = ("errors", "rx_lost", "bus_off", "spi_checksum", "safety_tx_blocked")
# can_tx_queue.h uses putui (decimal), unlike the hexadecimal FDCAN reset reports.
TXQ = re.compile(r"txq bus=([012]) q=(\d+) peak=(\d+) us=(\d+) id=(\d+) hw_us=(\d+) hw_id=(\d+) drop=(\d+)", re.ASCII)
BUFFERED = re.compile(r"txq bfwd_id=(\d+) q=(\d+) max_us=(\d+) expired=(\d+)", re.ASCII)


def recorded(path):
  with open(path, "rb") as fd, zstandard.ZstdDecompressor().stream_reader(fd) as stream:
    data = stream.read(MAX_BYTES + 1)
  if not data or len(data) > MAX_BYTES:
    raise ValueError("비어 있거나 너무 큰 구간입니다")
  ended = False
  for event in log.Event.read_multiple_bytes(data):
    if event.which() == "sentinel":
      ended = event.sentinel.type in ("endOfSegment", "endOfRoute")
    yield event
  if not ended:
    raise ValueError("구간 종료 기록이 없습니다")


def _panda_message(message):
  try:
    obj = json.loads(message)
  except (ValueError, RecursionError):
    return None
  msg = obj.get("msg") if isinstance(obj, dict) else None
  if not isinstance(msg, str) or obj.get("filename", "panda[0]") != "panda[0]":
    return None
  return msg.strip()


def queue_note(message):
  # These are interval peaks with different IDs, not the timestamp or ID of a reset.
  msg = _panda_message(message)
  if not msg or len(msg) > 160:
    return None
  match = TXQ.fullmatch(msg) or BUFFERED.fullmatch(msg)
  if not match:
    return None
  values = tuple(map(int, match.groups()))
  if max(values) > 0xFFFFFFFF:
    return None
  if match.re is BUFFERED:
    address, depth, age, expired = values
    if address > 0x1FFFFFFF:
      return None
    return {"buffered_id": hex(address), "depth": depth, "max_us": age, "expired": expired}
  bus, depth, peak, wait, wait_id, busy, busy_id, discarded = values
  if max(wait_id, busy_id) > 0x1FFFFFFF:
    return None
  return {"bus": bus, "depth": depth, "peak": peak, "wait_us": wait, "wait_id": hex(wait_id) if wait else None,
          "busy_us": busy, "busy_id": hex(busy_id) if busy else None, "discarded": discarded}


def _reset_history(suffix, counter):
  if not suffix:
    return ()
  match = HISTORY.fullmatch(suffix)
  if not match:
    return None
  # Low pair describes n-1. Neither missing entries nor the 32-bit wrap may be crossed.
  bits = int(match[1], 16)
  reasons = []
  while bits:
    code = bits & 3
    if code not in (1, 2) or counter <= len(reasons) + 1:
      return None
    reasons.append("ACK" if code == 1 else "BO")
    bits >>= 2
  return tuple(reasons)


def _reset_record(message):
  match = RESET.fullmatch(_panda_message(message) or "")
  if not match:
    return None
  controller, reason, count, address, tec_hex, lec_hex, dlec_hex, suffix = match.groups()
  key = int(controller, 16), int(count, 16)
  history = _reset_history(suffix, key[1])
  pending_id = int(address, 16)
  tec, lec, dlec = int(tec_hex, 16), int(lec_hex, 16), int(dlec_hex, 16)
  # Retain the key for conflict checks even if the snapshot cannot establish a cause.
  if history is None or (pending_id > 0x1FFFFFFF and pending_id != 0xFFFFFFFF) or lec > 7 or dlec > 7:
    return key, None, ()
  # fdcan.h prioritizes the BO interrupt. Only ACK resets require TEC > 127 and error code 3.
  if reason == "ACK" and (tec <= 127 or 3 not in (lec, dlec)):
    return key, None, ()
  return key, {
    "reason": reason, "pending": None if pending_id == 0xFFFFFFFF else hex(pending_id),
    "tec": tec, "lec": lec, "dlec": dlec,
  }, history


def reset_note(message):
  record = _reset_record(message)
  return record[:2] if record is not None and record[1] is not None else None


def frame_key(host, packet):
  address = packet.address
  if address not in ADDRESSES:
    return None
  # Only one Panda is supported. CANPacket_t sets bit 0 for reject and bit 1 for return.
  tag, bus = divmod(packet.src, 64)
  if bus >= 3 or tag == 1 or (host and tag):
    return None
  source = "host" if host else ("rx", "", "returned", "rejected")[tag]
  return f"{hex(address)}/{source}/{bus}"


def _rx_intervals(stamps, payload_ticks, invalid_ticks):
  # A single bus may appear in adjacent batches with the same logger timestamp.
  # Record actual co-membership in a CAN event, not equality of timestamps.
  def intervals(ticks):
    return {bisect_left(stamps, t) for t in ticks if stamps[0] < t <= stamps[-1]}

  paired = intervals(payload_ticks[0]) & intervals(payload_ticks[2])
  together = intervals(payload_ticks["both"])
  unusable = intervals(invalid_ticks)
  return ["unknown" if i in unusable or i not in paired else "same_batch" if i in together else "separate_batches"
          for i in range(1, len(stamps))]


def _history_summary(controller, resets, notes, histories, unreported):
  if not resets:
    return {}
  # Both source and target must have a reset increment in this controller's observed range.
  first = resets[0]["counter"] - resets[0]["resets"]
  claims = defaultdict(set)
  rejected = set()
  for window in resets:
    for note in window["diagnostics"]:
      source = note["counter"]
      variants = histories[controller, source]
      if len(variants) > 1:
        rejected.add(source)
      for history in variants:
        for offset, reason in enumerate(history, 1):
          target = source - offset
          if target <= first:
            break
          claims[target].add((source, reason))
  if not claims:
    return {}
  # One contradiction makes the whole suffix unreliable. Direct reports remain authoritative.
  conflicts = set()
  for target, evidence in claims.items():
    key = controller, target
    if key in notes:
      direct = notes[key]
      disputed = {n for n, reason in evidence if direct is None or direct["reason"] != reason}
      if disputed:
        conflicts.add(target)
        rejected.update(disputed)
    elif len({reason for _, reason in evidence}) > 1:
      conflicts.add(target)
      rejected.update(n for n, _ in evidence)

  ends = [w["counter"] for w in resets]
  recovered = Counter()
  for target, evidence in sorted(claims.items()):
    if (controller, target) in notes:
      continue
    trusted = sorted((n, reason) for n, reason in evidence if n not in rejected)
    if not trusted:
      conflicts.add(target)
      continue
    reason = trusted[0][1]
    recovered[reason] += 1
    window = resets[bisect_left(ends, target)]
    window.setdefault("history_diagnostics", []).append({
      "counter": target, "reason": reason, "source": "fdcan_history", "source_counters": [n for n, _ in trusted],
    })
  return {"history_reasons": dict(recovered), "history_conflicts": sorted(conflicts),
          "unresolved_resets": unreported - sum(recovered.values())}


def _controller_summary(controller, windows, intervals, records, histories):
  observed = [w for w in windows if w["controller"] == controller]
  resets = [w for w in observed if w["resets"]]
  notes = [note for w in resets for note in w["diagnostics"]]
  by_bus = Counter()
  for w in resets:
    by_bus[str(w["bus"]) if w["bus"] is not None else "unknown"] += w["resets"]
  count = sum(by_bus.values())
  history = _history_summary(controller, resets, records, histories, count - len(notes))
  hits = Counter(w["rx_1bb"] for w in resets)
  deltas = {}
  for name in DELTAS:
    changes = [w["deltas"][name] for w in resets]
    deltas[name] = None if None in changes else sum(changes)
  return {"resets": count, "tx_lost": sum(w["tx_lost"] for w in observed),
          "logical_bus_resets": dict(by_bus), "unreported_resets": count - len(notes),
          "reported_reasons": dict(Counter(n["reason"] for n in notes)),
          "reported_pending": dict(Counter(n["pending"] or "unknown" for n in notes)),
          "reset_interval_deltas": deltas, "rx_1bb_reset_intervals": dict(hits),
          "rx_1bb_other_intervals": dict(intervals - hits), **history}


def diagnose(paths):
  """Use adjacent state timestamps as observation bounds, never the delayed print time."""
  frames = defaultdict(lambda: array("Q"))
  notes, windows = {}, []
  histories = defaultdict(set)
  previous = None
  stamps, invalid_ticks = array("Q"), array("Q")
  payload_ticks = defaultdict(lambda: array("Q"))
  mismatches, queues = Counter(), []
  invalid = 0

  def read_segment(path):
    # Keep Cap'n Proto readers scoped to one file so the decompressed buffer can be released.
    nonlocal invalid
    states = []
    for event in recorded(path):
      kind, t = event.which(), event.logMonoTime
      if kind in ("logMessage", "errorLogMessage"):
        if not event.valid:
          continue
        text = getattr(event, kind)
        if "txq " in text:
          report = queue_note(text)
          if report is not None:
            queues.append({"observed_ns": t, **report})
        if "fdcan " not in text:
          continue
        parsed = _reset_record(text)
        if parsed is not None:
          key, note, history = parsed
          if key in notes and notes[key] != note:
            raise ValueError("재설정 번호가 중복됩니다. 한 주행만 지정하세요")
          notes[key] = note
          histories[key].add(history)
      elif kind == "pandaStates":
        if not event.valid or len(event.pandaStates) != 1:
          raise ValueError("유효한 Panda 한 대의 기록이 필요합니다")
        panda = event.pandaStates[0]
        counts = [(s.canCoreResetCnt, s.totalTxLostCnt, s.totalErrorCnt, s.totalRxLostCnt, s.busOffCnt,
                   panda.spiChecksumErrorCount, panda.safetyTxBlocked) for s in (panda.canState0, panda.canState1, panda.canState2)]
        states.append((t, str(panda.harnessStatus), counts, str(panda.safetyModel), panda.safetyParam, panda.controlsAllowed))
      elif kind in ("can", "sendcan"):
        if not event.valid:
          invalid += 1
          if kind == "can":
            invalid_ticks.append(t)
          continue
        rx = set()
        for packet in getattr(event, kind):
          key = frame_key(kind == "sendcan", packet)
          if key is not None:
            frames[key].append(t)
            # The rlog contains payloads but not the extended and FD bits inspected by the MCU.
            if packet.address == 0x1BB:
              if packet.dat != PAYLOAD_1BB:
                mismatches[key] += 1
                if kind == "can" and packet.src in (0, 2):
                  invalid_ticks.append(t)
              elif kind == "can" and packet.src in (0, 2):
                rx.add(packet.src)
                payload_ticks[packet.src].append(t)
        if len(rx) == 2:
          payload_ticks["both"].append(t)
    if not states:
      raise ValueError("Panda 상태 기록이 없습니다")
    return sorted(states)

  for path in paths:
    for state in read_segment(path):
      t, harness, counts, model, param, allowed = state
      stamps.append(t)
      if previous is not None:
        start, prior_harness, before, prior_model, prior_param, prior_allowed = previous
        if not 0 < t - start <= 250_000_000:
          raise ValueError("Panda 기록이 연속되지 않습니다. 구간 순서와 누락을 확인하세요")
        for controller, (prior, current) in enumerate(zip(before, counts, strict=True)):
          n0, lost0 = prior[:2]
          n, lost = current[:2]
          if n < n0 or lost < lost0:
            raise ValueError("카운터가 초기화됐습니다. 재시작 전후를 따로 확인하세요")
          if n == n0 and lost == lost0:
            continue
          bus = None
          if harness == prior_harness and harness in ("normal", "flipped"):
            bus = controller if harness == "normal" else 2 - controller
          # A decrease may indicate a reset or rollover. Neither has an exact delta.
          deltas = {name: b - a if b >= a else None for name, a, b in zip(DELTAS, prior[2:], current[2:], strict=True)}
          if current[-2] == 0xFFFF:  # drivers/spi.h saturates at UINT16_MAX.
            deltas["spi_checksum"] = None
          same_safety = model == prior_model and param == prior_param
          if not same_safety:  # set_safety_mode clears the counter before new rejections can accumulate.
            deltas["safety_tx_blocked"] = None
          windows.append({"start_ns": start, "end_ns": t, "controller": controller, "bus": bus, "deltas": deltas,
                          "safety_model": model if same_safety else None,
                          "controls_allowed": allowed if allowed == prior_allowed else None,
                          "counter": n, "resets": n - n0, "tx_lost": lost - lost0})
      previous = state

  # Topic flush order can differ from the monotonic times, including at segment boundaries.
  for ticks in frames.values():
    if any(ticks[i] < ticks[i-1] for i in range(1, len(ticks))):
      ticks[:] = array("Q", sorted(ticks))
  rx_intervals = _rx_intervals(stamps, payload_ticks, invalid_ticks)
  reported = [sorted(n for (i, n), note in notes.items() if i == controller and note is not None) for controller in range(3)]
  matched = 0
  pending = Counter()
  for w in windows:
    w["rx_1bb"] = rx_intervals[bisect_left(stamps, w["end_ns"]) - 1]
    w["frames"] = {k: bisect_right(ts, w["end_ns"]) - bisect_right(ts, w["start_ns"]) for k, ts in frames.items()}
    w["diagnostics"] = []
    numbers = reported[w["controller"]]
    first = bisect_right(numbers, w["counter"] - w["resets"])
    for n in numbers[first:bisect_right(numbers, w["counter"])]:
      note = notes[w["controller"], n]
      matched += 1
      pending[note["pending"] or "unknown"] += 1
      w["diagnostics"].append({"counter": n, **note})
  intervals = Counter(rx_intervals)
  return {"controllers": {str(i): _controller_summary(i, windows, intervals, notes, histories) for i in range(3)},
          "payload_1bb_mismatches": dict(mismatches), "queue_reports": sorted(queues, key=lambda q: q["observed_ns"]),
          "resets": sum(w["resets"] for w in windows), "tx_lost": sum(w["tx_lost"] for w in windows),
          "pending": dict(pending), "unmatched_diagnostics": sum(map(len, reported)) - matched, "invalid_can_batches": invalid,
          "frames": {k: len(v) for k, v in frames.items()}, "windows": windows}


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("paths", nargs="+", help="시간순으로 나열한 같은 주행의 연속 rlog.zst 파일")
  try:
    print(json.dumps(diagnose(parser.parse_args().paths), indent=2))
  except (OSError, ValueError, capnp.KjException, zstandard.ZstdError) as exc:
    parser.error(str(exc))
