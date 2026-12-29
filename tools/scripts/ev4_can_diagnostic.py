"""한 주행의 연속된 EV4 rlog에서 Panda 재설정과 CAN 송수신 기록을 대조합니다.

펌웨어의 대기 ID는 초당 최대 한 번 남는 순간값입니다. 반환 프레임은 Panda의
송신 기록이며, 상대 제어기의 수신이나 특정 명령의 성공을 보증하지 않습니다.
"""
import argparse
import json
import re
from array import array
from bisect import bisect_right
from collections import Counter, defaultdict

import capnp
import zstandard

from openpilot.cereal import log

# panda/board/drivers/fdcan.h prints all fields, including the reset count, in hex.
RESET = re.compile(r"fdcan (0[012]) (ACK|BO) n=([0-9a-fA-F]{8}) id=([0-9a-fA-F]{8}) " +
                   r"tec=([0-9a-fA-F]{2}) lec=([0-9a-fA-F]{2}) dlec=([0-9a-fA-F]{2})")
MAX_BYTES = 256 * 1024 * 1024
ADDRESSES = (0x1BB, 0x1A0, 0xCB)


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


def reset_note(message):
  try:
    obj = json.loads(message)
  except (ValueError, RecursionError):
    return None
  msg = obj.get("msg") if isinstance(obj, dict) else None
  match = RESET.fullmatch(msg.strip()) if isinstance(msg, str) else None
  if not match:
    return None
  controller, reason, count, address, tec, lec, dlec = match.groups()
  return (int(controller, 16), int(count, 16)), {
    "reason": reason, "pending": None if int(address, 16) == 0xFFFFFFFF else hex(int(address, 16)),
    "tec": int(tec, 16), "lec": int(lec, 16), "dlec": int(dlec, 16),
  }


def frame_key(host, packet):
  if packet.address not in ADDRESSES:
    return None
  # Only one Panda is supported. CANPacket_t sets bit 0 for reject and bit 1 for return.
  tag, bus = divmod(packet.src, 64)
  if bus >= 3 or tag == 1 or (host and tag):
    return None
  source = "host" if host else ("rx", "", "returned", "rejected")[tag]
  return f"{hex(packet.address)}/{source}/{bus}"


def diagnose(paths):
  """Use adjacent state timestamps as observation bounds, never the delayed print time."""
  frames = defaultdict(lambda: array("Q"))
  notes, windows = {}, []
  previous = None
  invalid = 0
  for path in paths:
    states = []
    for event in recorded(path):
      kind, t = event.which(), event.logMonoTime
      if kind == "logMessage":
        parsed = reset_note(event.logMessage)
        if parsed is not None:
          key, note = parsed
          if key in notes and notes[key] != note:
            raise ValueError("재설정 번호가 중복됩니다. 한 주행만 지정하세요")
          notes[key] = note
      elif kind == "pandaStates":
        if not event.valid or len(event.pandaStates) != 1:
          raise ValueError("유효한 Panda 한 대의 기록이 필요합니다")
        panda = event.pandaStates[0]
        counts = [(s.canCoreResetCnt, s.totalTxLostCnt) for s in (panda.canState0, panda.canState1, panda.canState2)]
        states.append((t, str(panda.harnessStatus), counts))
      elif kind in ("can", "sendcan"):
        if not event.valid:
          invalid += 1
          continue
        for packet in getattr(event, kind):
          key = frame_key(kind == "sendcan", packet)
          if key is not None:
            frames[key].append(t)
    if not states:
      raise ValueError("Panda 상태 기록이 없습니다")
    for state in sorted(states):
      t, harness, counts = state
      if previous is not None:
        start, prior_harness, before = previous
        if not 0 < t - start <= 250_000_000:
          raise ValueError("Panda 기록이 연속되지 않습니다. 구간 순서와 누락을 확인하세요")
        for controller, ((n0, lost0), (n, lost)) in enumerate(zip(before, counts, strict=True)):
          if n < n0 or lost < lost0:
            raise ValueError("카운터가 초기화됐습니다. 재시작 전후를 따로 확인하세요")
          if n == n0 and lost == lost0:
            continue
          bus = None
          if harness == prior_harness and harness in ("normal", "flipped"):
            bus = controller if harness == "normal" else 2 - controller
          windows.append({"start_ns": start, "end_ns": t, "controller": controller, "bus": bus,
                          "counter": n, "resets": n - n0, "tx_lost": lost - lost0})
      previous = state

  # Topic flush order can differ from the monotonic times, including at segment boundaries.
  for ticks in frames.values():
    if any(ticks[i] < ticks[i-1] for i in range(1, len(ticks))):
      ticks[:] = array("Q", sorted(ticks))
  reported = [sorted(n for i, n in notes if i == controller) for controller in range(3)]
  matched = 0
  pending = Counter()
  for w in windows:
    w["frames"] = {k: bisect_right(ts, w["end_ns"]) - bisect_right(ts, w["start_ns"]) for k, ts in frames.items()}
    w["diagnostics"] = []
    numbers = reported[w["controller"]]
    first = bisect_right(numbers, w["counter"] - w["resets"])
    for n in numbers[first:bisect_right(numbers, w["counter"])]:
      note = notes[w["controller"], n]
      matched += 1
      pending[note["pending"] or "unknown"] += 1
      w["diagnostics"].append({"counter": n, **note})
  return {"resets": sum(w["resets"] for w in windows), "tx_lost": sum(w["tx_lost"] for w in windows),
          "pending": dict(pending), "unmatched_diagnostics": len(notes) - matched, "invalid_can_batches": invalid,
          "frames": {k: len(v) for k, v in frames.items()}, "windows": windows}


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("paths", nargs="+", help="시간순으로 나열한 같은 주행의 연속 rlog.zst 파일")
  try:
    print(json.dumps(diagnose(parser.parse_args().paths), indent=2))
  except (OSError, ValueError, capnp.KjException, zstandard.ZstdError) as exc:
    parser.error(str(exc))
