import zstandard

from openpilot.cereal import log
from tools.scripts.ev4_pass_diagnostic import recorded, transition_key  # noqa: TID251 - repository tool outside openpilot.tools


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
                    "유효한 동시 입력 대기", "왼쪽 후방 조건 충족 | 실제 정책의 추월 후보"]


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

def test_sparse_recording_keeps_decision_inputs_even_without_separate_car_state(tmp_path):
  model = log.Event.new_message(logMonoTime=240_000_000, valid=True)
  meta = model.init("modelV2").init("meta")
  d = meta.init("ev4LaneDecision")
  d.blinkerLever = 2
  d.rearDiagnostic = 3
  d.driverBlinker = 1
  d.commandedLamps = 0
  path = tmp_path / "sample.zst"
  path.write_bytes(zstandard.ZstdCompressor().compress(model.to_bytes()))
  [(_, message)] = list(recorded(path))
  assert "왼쪽 순정 BSD 감지" in message
  assert "레버 2 / 입력 1 / 시스템 0" in message
  assert "입력 유효성 미충족" in message
