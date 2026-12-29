import json

import pytest
import zstandard

from openpilot.cereal import log
from tools.scripts.ev4_can_diagnostic import diagnose, queue_note, reset_note  # noqa: TID251 - repository script


def state(ms, count, lost, harness="flipped", size=1, valid=True, *, other=0, allowed=False, errors=0, spi=0,
          safety="hyundaiCanfd", param=0, blocked=0, rx_lost=0, bus_off=0):
  e = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid)
  p = e.init("pandaStates", size)[0]
  p.harnessStatus = harness
  p.canState0.canCoreResetCnt = count
  p.canState0.totalTxLostCnt = lost
  p.canState0.totalErrorCnt = errors
  p.canState0.busOffCnt = bus_off
  p.canState0.totalRxLostCnt = rx_lost
  p.canState2.canCoreResetCnt = other
  p.controlsAllowed = allowed
  p.safetyModel = safety
  p.safetyParam = param
  p.spiChecksumErrorCount = spi
  p.safetyTxBlocked = blocked
  return e.to_bytes()


def note(count, addr=0x1BB, controller=0):
  msg = f"fdcan {controller:02x} ACK n={count:08x} id={addr:08x} tec=80 lec=07 dlec=03"
  return log.Event.new_message(logMonoTime=3_000_000_000, logMessage=json.dumps({"msg": msg})).to_bytes()


def printed(msg, valid=True):
  text = json.dumps({"filename": "panda[0]", "msg": msg})
  return log.Event.new_message(logMonoTime=3_000_000_000, valid=valid, logMessage=text).to_bytes()


def packets(ms, source, *frames, valid=True, payload=b""):
  e = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=valid)
  for p, (addr, bus) in zip(e.init(source, len(frames)), frames, strict=True):
    p.address, p.src, p.dat = addr, bus, payload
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


@pytest.mark.parametrize(("reason", "fields", "accepted"), [
  ("ACK", "tec=7f lec=03 dlec=03", False), ("ACK", "tec=80 lec=03 dlec=07", True),
  ("ACK", "tec=ff lec=07 dlec=03", True), ("ACK", "tec=80 lec=03 dlec=03", True),
  ("ACK", "tec=80 lec=07 dlec=07", False), ("ACK", "tec=80 lec=08 dlec=03", False),
  ("ACK", "tec=80 lec=03 dlec=ff", False), ("BO", "tec=ff lec=03 dlec=03", True),
  ("BO", "tec=00 lec=00 dlec=08", False),
])
def test_reset_fields_require_firmware_evidence(tmp_path, reason, fields, accepted):
  msg = f"fdcan 00 {reason} n=00000005 id=000001bb {fields}"
  assert (reset_note(json.dumps({"msg": msg})) is not None) == accepted
  path = segment(tmp_path / "fields", state(100, 4, 0), state(200, 5, 1), printed(msg))
  report = diagnose([path])
  assert report["controllers"]["0"]["reported_reasons"] == ({reason: 1} if accepted else {})
  assert report["controllers"]["0"]["unreported_resets"] == int(not accepted)
  assert report["pending"] == ({"0x1bb": 1} if accepted else {})


def test_invalid_events_cannot_supply_reset_or_queue_evidence(tmp_path):
  invalid = printed("fdcan 00 ACK n=00000005 id=000001bb tec=80 lec=07 dlec=03", valid=False)
  bad_queue = printed("txq bus=2 q=2 peak=65 us=20733 id=304 hw_us=19951 hw_id=443 drop=0", valid=False)
  path = segment(tmp_path / "bad", state(100, 4, 0), state(200, 5, 1), invalid, bad_queue,
                 state(300, 6, 2), note(6, 0xCB), note(6, 0xCB))
  report = diagnose([path])
  assert report["pending"] == {"0xcb": 1} and not report["queue_reports"]
  assert report["controllers"]["0"]["unreported_resets"] == 1 and not report["windows"][0]["diagnostics"]


@pytest.mark.parametrize("reason,tec", [("BO", "80"), ("ACK", "7f")])
@pytest.mark.parametrize("reverse", [True, False])
def test_same_counter_conflict_cannot_be_resolved_by_record_order(tmp_path, reason, tec, reverse):
  other = printed(f"fdcan 00 {reason} n=00000005 id=000001bb tec={tec} lec=07 dlec=03")
  events = [other, note(5)]
  if reverse:
    events.reverse()
  with pytest.raises(ValueError, match="재설정 번호"):
    diagnose([segment(tmp_path / "conflict", state(100, 4, 0), state(200, 5, 1), *events)])


def snapshot(n, suffix="", controller=0):
  return f"fdcan {controller:02x} ACK n={n:08x} id=000001bb tec=80 lec=07 dlec=03{suffix}"


@pytest.mark.parametrize("suffix", [" h", " h0", " h00", " h0000", " H001", " h00z", " h001 extra", " h003", " h004", " h011", " hD55"])
def test_invalid_or_partial_history_never_identifies_a_reset(tmp_path, suffix):
  msg = snapshot(7, suffix)
  assert reset_note(json.dumps({"msg": msg})) is None
  path = segment(tmp_path / "broken", state(100, 5, 0), state(200, 6, 1), state(300, 7, 2), printed(msg))
  report = diagnose([path])
  assert not report["pending"] and report["controllers"]["0"]["unreported_resets"] == 2
  assert not any(w.get("history_diagnostics") for w in report["windows"])


def test_history_never_references_counter_zero_or_wraps(tmp_path):
  for n, suffix in [(0, " h001"), (1, " h001"), (6, " h555")]:
    assert reset_note(json.dumps({"msg": snapshot(n, suffix)})) is None
  ordinary = [state(100, 0, 0), state(200, 1, 1), state(300, 2, 2)]
  legacy = diagnose([segment(tmp_path / "legacy", *ordinary, printed(snapshot(2)))])
  assert legacy == diagnose([segment(tmp_path / "zero", *ordinary, printed(snapshot(2, " h000")))])
  assert legacy["controllers"]["0"]["unreported_resets"] == 1
  with pytest.raises(ValueError, match="카운터"):
    diagnose([segment(tmp_path / "wrap", state(100, 0xffffffff, 0), state(200, 0, 1), printed(snapshot(0)))])


def test_six_previous_reasons_never_copy_current_id_or_error_fields(tmp_path):
  a = segment(tmp_path / "a", *(state(n * 100, n, n) for n in range(5)))
  b = segment(tmp_path / "b", *(state(n * 100, n, n) for n in range(5, 8)), printed(snapshot(7, " h999")))
  report = diagnose([a, b])
  controller = report["controllers"]["0"]
  assert controller["reported_reasons"] == {"ACK": 1} and controller["unreported_resets"] == 6
  assert controller["history_reasons"] == {"BO": 3, "ACK": 3} and controller["unresolved_resets"] == 0
  assert not controller["history_conflicts"] and report["pending"] == {"0x1bb": 1}
  for n, window in enumerate(report["windows"][:-1], 1):
    assert not window["diagnostics"]
    assert window["history_diagnostics"] == [{"counter": n, "reason": "BO" if n % 2 else "ACK",
                                               "source": "fdcan_history", "source_counters": [7]}]
  assert report["windows"][-1]["diagnostics"] == [{"counter": 7, "reason": "ACK", "pending": "0x1bb", "tec": 128, "lec": 7, "dlec": 3}]


def test_history_is_bounded_by_observed_resets_and_controller(tmp_path):
  path = segment(tmp_path / "range", state(100, 4, 0, other=4), state(300, 6, 2, other=6),
                 printed(snapshot(6, " h155")), printed(snapshot(7, " h555", 2)), printed(snapshot(7, " hAAA")))
  report = diagnose([path])
  assert report["unmatched_diagnostics"] == 2
  assert report["controllers"]["0"]["history_reasons"] == {"ACK": 1}
  assert report["windows"][0]["history_diagnostics"][0]["counter"] == 5
  assert not report["windows"][1].get("history_diagnostics")
  assert report["controllers"]["2"]["unreported_resets"] == 2


@pytest.mark.parametrize("reverse", [True, False])
def test_overlapping_reasons_require_agreement_and_direct_notes_win(tmp_path, reverse):
  def run(*messages):
    events = [printed(msg) for msg in messages]
    if reverse:
      events.reverse()
    path = segment(tmp_path / "overlap", *(state(n * 100, n, n) for n in range(5)), *events)
    return diagnose([path])

  agreed = run(snapshot(3, " h005"), snapshot(4, " h015"), snapshot(4, " h015"))
  assert agreed["controllers"]["0"]["history_reasons"] == {"ACK": 2}
  assert agreed["windows"][1]["history_diagnostics"][0]["source_counters"] == [3, 4]
  assert not agreed["windows"][2].get("history_diagnostics")
  for conflicted in (run(snapshot(3, " h001"), snapshot(4, " h009")), run(snapshot(3, " h001"), snapshot(3, " h002"))):
    assert 2 in conflicted["controllers"]["0"]["history_conflicts"]
    assert not conflicted["windows"][1].get("history_diagnostics")
  direct = run(snapshot(3), snapshot(4, " h002"))
  assert direct["controllers"]["0"]["reported_reasons"] == {"ACK": 2}
  assert 3 in direct["controllers"]["0"]["history_conflicts"]
  assert not direct["windows"][2].get("history_diagnostics")
  invalid = run(snapshot(3, " h003"), snapshot(4, " h001"))
  assert not invalid["windows"][2].get("history_diagnostics")
  assert invalid["controllers"]["0"]["unresolved_resets"] == 3


def test_contradictory_suffix_cannot_supply_evidence_for_other_resets(tmp_path):
  states = [state(n * 100, n, n) for n in range(5)]
  broken = [printed(snapshot(3)), printed(snapshot(4, " h006"))]  # 4 calls 3 BO despite its direct ACK.
  report = diagnose([segment(tmp_path / "broken", *states, *broken)])
  assert not report["windows"][1].get("history_diagnostics")
  assert report["controllers"]["0"]["unresolved_resets"] == 2
  assert report["controllers"]["0"]["reported_reasons"] == {"ACK": 2}
  # 3's claim about 1 is wrong. Only 4 independently supplies a consistent history for 2.
  trusted = [printed(snapshot(1)), printed(snapshot(3, " h009")), printed(snapshot(4, " h015"))]
  report = diagnose([segment(tmp_path / "trusted", *states, *trusted)])
  assert report["windows"][1]["history_diagnostics"][0]["source_counters"] == [4]
  assert report["controllers"]["0"]["history_reasons"] == {"ACK": 1}


def rx(ms, *buses, payload=b"\xff\xff" + bytes(30), valid=True):
  return packets(ms, "can", *((0x1BB, b) for b in buses), payload=payload, valid=valid)


def test_separate_physical_controller_reset_evidence_from_logical_bus_and_missing_notes(tmp_path):
  path = segment(tmp_path / "log", state(100, 14, 20, other=15, allowed=True, errors=5, spi=1, blocked=1),
                 rx(150, 0, 130, 2), state(300, 16, 22, other=16, allowed=True, errors=11, spi=2, blocked=3),
                 state(400, 16, 23, other=16, allowed=True, errors=19, spi=5), note(16), note(16), note(16, 0xCB, 2))
  report = diagnose([path])
  zero, two = (report["controllers"][k] for k in ("0", "2"))
  assert zero["logical_bus_resets"] == {"2": 2}
  assert zero["resets"] == 2 and zero["tx_lost"] == 3
  assert zero["unreported_resets"] == 1 and zero["reported_pending"] == {"0x1bb": 1}
  assert zero["reported_reasons"] == {"ACK": 1}
  assert zero["reset_interval_deltas"] == {"errors": 6, "rx_lost": 0, "bus_off": 0, "spi_checksum": 1, "safety_tx_blocked": 2}
  assert two["logical_bus_resets"] == {"0": 1}
  assert two["reported_pending"] == {"0xcb": 1} and two["unreported_resets"] == 0
  assert zero["rx_1bb_reset_intervals"] == {"same_batch": 1}
  assert zero["rx_1bb_other_intervals"] == {"unknown": 1}
  assert report["windows"][0]["controls_allowed"] and report["windows"][0]["safety_model"] == "hyundaiCanfd"


def test_transition_counters_are_not_inferred_and_bo_is_not_ack(tmp_path):
  msg = json.dumps({"filename": "panda[0]", "msg": "fdcan 00 BO n=00000001 id=ffffffff tec=00 lec=07 dlec=07"})
  event = log.Event.new_message(logMonoTime=2_000_000_000, logMessage=msg).to_bytes()
  report = diagnose([segment(tmp_path / "log", state(100, 0, 0, "normal", spi=65535, safety="noOutput"),
                             state(200, 1, 0, "flipped", spi=0, safety="elm327", allowed=True, bus_off=3, rx_lost=2), event)])
  w = report["windows"][0]
  assert w["controls_allowed"] is w["safety_model"] is w["bus"] is None
  zero = report["controllers"]["0"]
  assert zero["logical_bus_resets"] == {"unknown": 1} and zero["reported_reasons"] == {"BO": 1}
  assert zero["unreported_resets"] == 0 and zero["reported_pending"] == {"unknown": 1}
  assert zero["reset_interval_deltas"]["spi_checksum"] is None
  assert zero["reset_interval_deltas"]["bus_off"] == 3 and zero["reset_interval_deltas"]["rx_lost"] == 2


@pytest.mark.parametrize("before,after,expected", [(65533, 65534, 1), (65534, 65535, None), (65535, 65535, None)])
def test_saturated_spi_count_has_no_exact_delta(tmp_path, before, after, expected):
  path = segment(tmp_path / "spi", state(100, 0, 0, spi=before), state(200, 1, 1, spi=after),
                 state(300, 2, 2, spi=after, blocked=1))
  report = diagnose([path])
  assert report["windows"][0]["deltas"]["spi_checksum"] == expected
  totals = report["controllers"]["0"]["reset_interval_deltas"]
  assert totals["spi_checksum"] == expected
  assert totals["safety_tx_blocked"] == 1


@pytest.mark.parametrize("safety,param,prior,blocked", [("elm327", 0, 0, 0), ("elm327", 0, 2, 5), ("hyundaiCanfd", 1, 2, 5)])
def test_safety_reconfiguration_resets_blocked_counter_even_if_it_appears_to_increase(tmp_path, safety, param, prior, blocked):
  path = segment(tmp_path / "safety", state(100, 0, 0, blocked=prior),
                 state(200, 1, 1, safety=safety, param=param, blocked=blocked, spi=1),
                 state(300, 2, 2, safety=safety, param=param, blocked=blocked + 1, spi=2))
  report = diagnose([path])
  assert [w["deltas"]["safety_tx_blocked"] for w in report["windows"]] == [None, 1]
  totals = report["controllers"]["0"]["reset_interval_deltas"]
  assert totals["safety_tx_blocked"] is None
  assert totals["spi_checksum"] == 2


def test_receipt_requires_two_real_inputs_in_one_event_and_observation_bounds(tmp_path):
  a = segment(tmp_path / "a", state(100, 0, 0), rx(100, 0, 2), state(200, 1, 1), rx(250, 0), rx(250, 2))
  b = segment(tmp_path / "b", rx(200, 130, 2), state(300, 2, 2), rx(400, 2, 0, 130),
              state(400, 3, 3), rx(450, 0, 2), state(500, 3, 3), rx(501, 0, 2))
  report = diagnose([a, b])
  assert [w["rx_1bb"] for w in report["windows"]] == ["unknown", "separate_batches", "same_batch"]
  zero = report["controllers"]["0"]
  assert zero["rx_1bb_reset_intervals"] == {"same_batch": 1, "separate_batches": 1, "unknown": 1}
  assert zero["rx_1bb_other_intervals"] == {"same_batch": 1}
  assert report["frames"]["0x1bb/returned/2"] == 2 and not report["payload_1bb_mismatches"]


@pytest.mark.parametrize("bad", [rx(150, 2, payload=b"\xff\xff" + bytes(29) + b"\x01"), rx(150, 2, payload=b"\xff\xff"),
                                 rx(150, 2, valid=False)])
def test_corrupt_or_changed_rx_does_not_confirm_normal_1bb_pattern(tmp_path, bad):
  report = diagnose([segment(tmp_path / "bad", state(100, 0, 0), rx(140, 0, 2), bad, state(200, 1, 1))])
  assert report["windows"][0]["rx_1bb"] == "unknown"
  assert report["invalid_can_batches"] + report["payload_1bb_mismatches"].get("0x1bb/rx/2", 0) == 1


def test_tx_queue_peaks_are_decimal_logical_buses_and_never_synchronous_ack_evidence(tmp_path):
  msg = "txq bus=2 q=2 peak=65 us=20733 id=304 hw_us=19951 hw_id=443 drop=0"
  logline = json.dumps({"msg": msg, "filename": "panda[0]"})
  printed = log.Event.new_message(logMonoTime=2_000_000_000, logMessage=logline).to_bytes()
  report = diagnose([segment(tmp_path / "q", state(100, 15, 5), state(200, 16, 6), printed)])
  assert report["queue_reports"] == [{"observed_ns": 2_000_000_000, "bus": 2, "depth": 2, "peak": 65, "wait_us": 20733,
                                      "wait_id": "0x130", "busy_us": 19951, "busy_id": "0x1bb", "discarded": 0}]
  assert report["controllers"]["0"]["unreported_resets"] == 1 and report["pending"] == {}
  buffered = "txq bfwd_id=298 q=0 max_us=100020 expired=2"
  assert queue_note(json.dumps({"msg": buffered})) == {"buffered_id": "0x12a", "depth": 0, "max_us": 100020, "expired": 2}
  assert queue_note(json.dumps({"msg": msg.replace("hw_us=19951", "hw_us=0")}))["busy_id"] is None
  for invalid in (msg + " extra", msg[:-2], msg.replace("hw_id=443", "hw_id=536870912"), msg.replace("us=20733", "us=4294967296")):
    assert queue_note(json.dumps({"msg": invalid})) is None
  assert queue_note(json.dumps({"msg": msg, "filename": "panda[1]"})) is None
  assert reset_note(json.dumps({"msg": "fdcan 00 ACK n=00000001 id=000001bb tec=80 lec=07 dlec=03", "filename": "panda[1]"})) is None
  assert reset_note(json.dumps({"msg": "fdcan 00 ACK n=00000001 id=20000000 tec=80 lec=07 dlec=03"})) is None
