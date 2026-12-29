import json

import pytest
import zstandard

from openpilot.cereal import log
from tools.scripts.ev4_can_diagnostic import diagnose, reset_note  # noqa: TID251 - repository script


def state(ms, count, lost, harness="flipped", size=1, valid=True):
  e = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid)
  p = e.init("pandaStates", size)[0]
  p.harnessStatus = harness
  p.canState0.canCoreResetCnt = count
  p.canState0.totalTxLostCnt = lost
  return e.to_bytes()


def note(count, addr=0x1BB, controller=0):
  msg = f"fdcan {controller:02x} ACK n={count:08x} id={addr:08x} tec=80 lec=07 dlec=03"
  return log.Event.new_message(logMonoTime=3_000_000_000, logMessage=json.dumps({"msg": msg})).to_bytes()


def packets(ms, source, *frames, valid=True):
  e = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid)
  for p, (addr, bus) in zip(e.init(source, len(frames)), frames, strict=True):
    p.address, p.src = addr, bus
  return e.to_bytes()


def segment(path, *messages, closed=True):
  data = b"".join(messages)
  if closed:
    end = log.Event.new_message()
    end.init("sentinel").type = "endOfSegment"
    data += end.to_bytes()
  path.write_bytes(zstandard.ZstdCompressor().compress(data))
  return path


def test_delayed_snapshot_matches_controller_and_hex_count_across_segments(tmp_path):
  a = segment(tmp_path / "a", state(100, 15, 6), packets(200, "can", (0x1BB, 0), (0x1BB, 130), (0x1A0, 192)))
  b = segment(tmp_path / "b", state(200, 17, 7), packets(180, "sendcan", (0x1A0, 0)),
              packets(190, "can", (0xCB, 128), (0x1BB, 2)), packets(100, "can", (0xCB, 128)),
              packets(201, "can", (0x1A0, 128)), packets(160, "can", (0x1A0, 128), valid=False),
              state(300, 18, 8), note(16), note(16), note(17, controller=1), note(18, 0xFFFFFFFF))
  report = diagnose([a, b])
  assert (report["resets"], report["tx_lost"], report["invalid_can_batches"]) == (3, 2, 1)
  assert report["pending"] == {"0x1bb": 1, "unknown": 1}
  assert report["unmatched_diagnostics"] == 1
  first, second = report["windows"]
  assert first["controller"] == 0 and first["bus"] == 2
  assert first["diagnostics"] == [{"counter": 16, "reason": "ACK", "pending": "0x1bb", "tec": 128, "lec": 7, "dlec": 3}]
  assert first["frames"] == {"0x1bb/rx/0": 1, "0x1bb/rx/2": 1, "0x1bb/returned/2": 1, "0x1a0/rejected/0": 1,
                             "0xcb/returned/0": 1, "0x1a0/host/0": 1, "0x1a0/returned/0": 0}
  assert second["frames"]["0x1a0/returned/0"] == 1 and second["diagnostics"][0]["pending"] is None
  assert report["frames"]["0xcb/returned/0"] == 2


@pytest.mark.parametrize("harness,after,bus", [("normal", "normal", 0), ("normal", "flipped", None), ("notConnected", "notConnected", None)])
def test_mapping_requires_stable_harness(tmp_path, harness, after, bus):
  path = segment(tmp_path / "log", state(100, 1, 1, harness), state(200, 2, 2, after))
  assert diagnose([path])["windows"][0]["bus"] == bus


@pytest.mark.parametrize("messages", [
  [state(101, 1, 2, size=2)], [state(102, 2, 2, valid=False)], [state(200, 0, 2)],
  [state(200, 1, 0)], [state(400, 2, 2)], [state(100, 1, 1)], [note(2), note(2, 0xCB)],
])
def test_reject_ambiguous_or_discontinuous_data(tmp_path, messages):
  with pytest.raises(ValueError):
    diagnose([segment(tmp_path / "log", state(100, 1, 1), *messages)])


def test_incomplete_file_and_unrelated_log_text(tmp_path):
  with pytest.raises(ValueError, match="종료"):
    diagnose([segment(tmp_path / "partial", state(100, 1, 1), closed=False)])
  for text in ("", "{}", "[]", '{"msg": null}', '{"msg": "fdcan 00 ACK n=12"}'):
    assert reset_note(text) is None
