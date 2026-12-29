import sys

import pytest
import zstandard

from openpilot.cereal import log
from tools.scripts.ev4_pass_diagnostic import live_status, main, recorded, transition_key  # noqa: TID251 - repository tool outside openpilot.tools


def test_return_veto_release_and_unconfirmed_finish(tmp_path):
  data = []
  for tick, (reason, clear) in enumerate(((2, 1.50), (2, 1.55), (10, 0.), (15, 3.05), (255, 0.))):
    event = log.Event.new_message(logMonoTime=(tick + 1) * 50_000_000, valid=True)
    d = event.init("modelV2").init("meta").init("ev4LaneDecision")
    d.returnWaitReason, d.returnWaitSec, d.returnClearSec = reason, 120 + tick / 20, clear
    if tick == 3:
      d.laneChangeEnd = 2
    if tick == 4:
      d.manualBsdStart = True
    data.append(event.to_bytes())
  path = tmp_path / "trace.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(b"".join(data)))
  rows = [line for _, line in recorded(path)]
  assert transition_key(rows[0]) == transition_key(rows[1]) != transition_key(rows[2])
  assert "우측 추적 대상 변화" in rows[2] and "연속 허용 0.00초" in rows[2]
  assert "복귀 준비" in rows[3] and "복귀 타이머 120.15초" in rows[3] and "횡단 미확인" in rows[3]
  assert "복귀 판단 기타" in rows[4] and "사각지대" in rows[4]


def test_diagnostic_log_roundtrip(tmp_path):
  events = []
  for ms, kind, value in ((0, "carState", 0), (20, "modelV2", 0), (30, "carState", 5), (50, "modelV2", 5),
                          (300, "modelV2", 5), (310, "carState", 6), (320, "modelV2", 6)):
    event = log.Event.new_message(logMonoTime=ms * 1_000_000, valid=True)
    msg = event.init(kind)
    if kind == "carState":
      msg.ev4RearDiagnostic = value
    else:
      msg.meta.ev4PassDiagnostic = value
    events.append(event.to_bytes())
  path = tmp_path / "rlog.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(b"".join(events)))
  result = [line for _, line in recorded(path)]
  assert result == ["진단 기록 없음", "최초 교차 감지 대기 | 최초 교차 감지만 충족하면 추월 후보",
                    "후방 상태 미확인 | 최초 교차 감지만 충족하면 추월 후보", "왼쪽 후방 조건 충족 | 실제 정책의 추월 후보"]


def test_recorded_uses_sampled_car_and_distinguishes_the_right_request(tmp_path):
  car = log.Event.new_message(logMonoTime=100_000_000, valid=True)
  car.init("carState").blinkerLever = 0
  car.carState.ev4RearObservationMonoTime = 90_000_000
  later = log.Event.new_message(logMonoTime=120_000_000, valid=True)
  later.init("carState").blinkerLever = 1
  model = log.Event.new_message(logMonoTime=145_000_000, valid=True)
  meta = model.init("modelV2").init("meta")
  meta.laneChangeState = "laneChangeStarting"
  meta.laneChangeDirection = "right"
  meta.keepRightLaneChange = True
  d = meta.init("ev4LaneDecision")
  d.carStateMonoTime = car.logMonoTime
  d.sampleMonoTime = 105_000_000
  d.blinkerLever = car.carState.blinkerLever
  d.rearObservationMonoTime = car.carState.ev4RearObservationMonoTime
  d.radarStateMonoTime = 99_000_000
  d.returnLeadId = 34
  d.wouldRepass = True
  d.commandedLamps = 2
  d.cooldownSec = 10
  d.cancelReason = 1
  d.cityRecoveryMask = 2
  path = tmp_path / "trace.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(b"".join(x.to_bytes() for x in (car, later, model))))
  [(elapsed, message)] = list(recorded(path))
  assert round(elapsed, 3) == .045
  assert "오른쪽 차선 재확인 중" in message
  assert "후방 신호 경과 15ms" in message
  assert transition_key(message) == transition_key(message.replace("15ms", "16ms"))
  assert transition_key(message) != transition_key(message.replace("후방 신호 경과 15ms | ", ""))
  assert "레버 0" in message and "시스템 2" in message and "우측 유지" in message and "자동복귀" not in message
  assert "우측 후보 34" in message and "접근 예상" in message and "대기 10초" in message and "취소 주변 위험" in message


@pytest.mark.parametrize("cutoff", [0, 30, 50, 70])
def test_sparse_recording_keeps_decision_inputs_even_without_separate_car_state(tmp_path, cutoff):
  model = log.Event.new_message(logMonoTime=240_000_000, valid=True)
  meta = model.init("modelV2").init("meta")
  d = meta.init("ev4LaneDecision")
  d.blinkerLever = 2
  d.rearDiagnostic = 3
  d.maxDropPercent = cutoff
  d.driverBlinker = 1
  d.commandedLamps = 0
  path = tmp_path / "sample.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(model.to_bytes()))
  [(_, message)] = list(recorded(path))
  assert "왼쪽 순정 BSD 감지" in message
  assert "레버 2 / 입력 1 / 시스템 0" in message
  assert f"제한 설정 {cutoff}%" in message
  assert "입력 유효성 미충족" in message


@pytest.mark.parametrize(("direction", "source", "label"), [
  ("left", "autoOvertakeDirection", "자동추월"), ("right", "autoOvertakeDirection", "자동복귀"),
  ("right", "keepRightLaneChange", "우측 유지"), ("left", "atcLaneChange", "내비 변경"),
  ("left", None, "출처 미확정"),
])
def test_legacy_lane_change_keeps_recorded_origin_without_car(tmp_path, direction, source, label):
  event = log.Event.new_message(logMonoTime=10_000_000, valid=True)
  meta = event.init("modelV2").init("meta")
  meta.laneChangeState = "laneChangeStarting"
  meta.laneChangeDirection = direction
  if source:
    setattr(meta, source, direction if source == "autoOvertakeDirection" else True)
  path = tmp_path / "legacy.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(event.to_bytes()))
  [(_, message)] = list(recorded(path))
  assert f"상태 laneChangeStarting {direction}" in message and label in message
  assert "레버" not in message and "후방 상태 미확인" in message


def test_recorded_sorts_interleaved_topics_and_skips_route_init_time(tmp_path):
  # The original route init is copied at the beginning of every segment.
  init = log.Event.new_message(logMonoTime=1, valid=True)
  init.init("initData")
  start = log.Event.new_message(logMonoTime=240_000_000_000, valid=True)
  start.init("sentinel").type = "startOfSegment"
  end = log.Event.new_message(logMonoTime=start.logMonoTime + 900_000_000, valid=True)
  end.init("sentinel").type = "endOfSegment"

  def car(ms, rear, valid=True):
    event = log.Event.new_message(logMonoTime=start.logMonoTime + ms * 1_000_000, valid=valid)
    event.init("carState").ev4RearDiagnostic = rear
    return event

  def model(ms, latency=.03, valid=True):
    event = log.Event.new_message(logMonoTime=start.logMonoTime + ms * 1_000_000, valid=valid)
    msg = event.init("modelV2")
    msg.modelExecutionTime = latency
    msg.init("meta").ev4PassDiagnostic = 6
    return event

  items = [init, start, car(10, 1), car(130, 6), model(150), car(100, 3), model(110), model(170),
           car(156, 5, False), model(200), model(245, valid=False), car(295, 3), model(350, .25), model(600), end]
  path = tmp_path / "segment.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(b"".join(x.to_bytes() for x in items)))
  rows = list(recorded(path))
  assert [round(t, 3) for t, _ in rows] == [.11, .15, .17, .2, .245, .35, .6]
  messages = [m for _, m in rows]
  assert "수신 대기 또는 불완전" in messages[0]
  assert "왼쪽 순정 BSD 감지" in messages[1]
  assert "왼쪽 후방 조건 충족" in messages[2]
  for i in (3, 5, 6):
    assert "후방 상태 미확인" in messages[i] and "실제 정책의 추월 후보" in messages[i]
  assert messages[4] == "유효한 동시 입력 대기"


def test_unknown_rear_code_does_not_hide_lane_change(tmp_path):
  car = log.Event.new_message(logMonoTime=1, valid=True)
  car.init("carState").ev4RearDiagnostic = 200
  event = log.Event.new_message(logMonoTime=2, valid=True)
  meta = event.init("modelV2").init("meta")
  meta.laneChangeState = "laneChangeFinishing"
  meta.laneChangeDirection = "right"
  meta.autoOvertakeDirection = "right"
  path = tmp_path / "unknown.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(car.to_bytes() + event.to_bytes()))
  [(_, message)] = list(recorded(path))
  assert "알 수 없는 진단 코드" in message and "자동복귀" in message and "laneChangeFinishing" in message


def test_live_legacy_never_attributes_a_newer_car_to_an_older_model():
  class Stream(dict):
    recv_time = {"modelV2": 1., "carState": 1.}
    logMonoTime = {"modelV2": 1_000_000_000, "carState": 995_000_000}

    def all_checks(self, services):
      return all(s in self for s in services)

  model = log.Event.new_message().init("modelV2")
  model.modelExecutionTime = .03
  meta = model.init("meta")
  meta.laneChangeState = "laneChangeStarting"
  meta.laneChangeDirection = "left"
  meta.autoOvertakeDirection = "left"
  car = log.Event.new_message().init("carState")
  car.ev4RearDiagnostic = 3
  sm = Stream(carState=car, modelV2=model)
  assert "후방 상태 미확인" in live_status(sm, 1.05)
  assert "자동추월" in live_status(sm, 1.05)
  sm.logMonoTime["carState"] = 968_000_000
  assert "왼쪽 순정 BSD 감지" in live_status(sm, 1.05)
  del sm["carState"]
  assert "후방 상태 미확인" in live_status(sm, 1.05)
  meta.init("ev4LaneDecision").rearDiagnostic = 6
  assert "왼쪽 후방 조건 충족" in live_status(sm, 1.05)
  assert live_status(sm, 1.3) == "유효한 동시 입력 대기"
  del sm["modelV2"]
  assert live_status(sm, 1.05) == "유효한 동시 입력 대기"


def _segment(*, route=False):
  start = log.Event.new_message(logMonoTime=10, valid=True)
  start.init("sentinel").type = "startOfRoute" if route else "startOfSegment"
  model = log.Event.new_message(logMonoTime=20, valid=True)
  model.init("modelV2").init("meta").init("ev4LaneDecision").returnPending = True
  end = log.Event.new_message(logMonoTime=30, valid=True)
  end.init("sentinel").type = "endOfRoute" if route else "endOfSegment"
  return start.to_bytes() + model.to_bytes(), end.to_bytes()


@pytest.mark.parametrize("tail", ["partial", "missing_end", "empty", "bad_zstd", "missing_file", "complete"])
def test_batch_preserves_prefix_and_reads_next_file(tmp_path, monkeypatch, capsys, tail):
  first, next_path = tmp_path / "first.zst", tmp_path / "next.zst"
  prefix, end = _segment()
  compress = zstandard.ZstdCompressor().compress
  if tail != "missing_file":
    first.write_bytes({
      "partial": compress(prefix + end[:-8]), "missing_end": compress(prefix),
      "empty": compress(b""), "bad_zstd": b"invalid stream", "complete": compress(prefix + end),
    }[tail])
  next_path.write_bytes(compress(b"".join(_segment(route=True))))
  monkeypatch.setattr(sys, "argv", ["ev4_pass_diagnostic", str(first), str(next_path)])
  assert main() == (0 if tail == "complete" else 1)
  out, err = capsys.readouterr()
  assert out.count("복귀 대기") == (2 if tail in ("partial", "missing_end", "complete") else 1)
  assert "복귀 대기" in out.split(str(next_path))[-1]
  assert "모델 기록 없음" not in out
  assert (str(first) in err) == (tail != "complete")
  assert str(next_path) not in err
