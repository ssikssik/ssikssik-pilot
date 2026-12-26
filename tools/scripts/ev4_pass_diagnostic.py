"""EV4 자동추월과 복귀를 관찰합니다. 인수 없이 실행하면 실시간으로, 로그 경로를 주면 기록에서 상태 변화를 읽습니다."""
import argparse
import sys

REAR = ("후방 진단 없음", "수신 대기 또는 불완전", "왼쪽 0x36A 감지", "왼쪽 순정 BSD 감지",
        "물체 추적 또는 빈 공간 확인 중", "최초 교차 감지 대기", "왼쪽 후방 조건 충족")
PASS = ("추월 진단 없음", "추월 평가 대기 또는 제한", "앞차 또는 속도 조건 미충족", "차선 또는 주변 차량 조건 미충족",
        "확인 시간 누적 중", "최초 교차 감지만 충족하면 추월 후보", "실제 정책의 추월 후보")
CANCEL = ("", "주변 위험", "반대 조향", "내비 취소", "횡제어 해제", "시간 초과")


def describe(car, meta):
  d = meta.ev4LaneDecision if meta._has("ev4LaneDecision") else None
  # A conflated live carState can be newer than the input the model used.
  if d is None and car is None:
    return "유효한 동시 입력 대기"
  rear = int(d.rearDiagnostic if d is not None else car.ev4RearDiagnostic)
  display = d.rearDisplayActive if d is not None else car.ev4RearDisplayActive
  passing = int(meta.ev4PassDiagnostic)
  if not 0 <= rear < len(REAR) or not 0 <= passing < len(PASS):
    return "알 수 없는 진단 코드"
  source = "순정 후방 표시 활성" if display else REAR[rear]
  label = f"{source} | {PASS[passing]}" if passing or rear else "진단 기록 없음"
  if d is None:
    return label
  parts = [label, f"상태 {meta.laneChangeState} {meta.laneChangeDirection}"]
  if not d.inputValid:
    parts.append("입력 유효성 미충족")
  if meta.autoOvertakeDirection.raw:
    parts.append("자동추월" if meta.autoOvertakeDirection.raw == 1 else "자동복귀")
  elif meta.keepRightLaneChange:
    parts.append("우측 유지")
  elif meta.atcLaneChange:
    parts.append("내비 변경")
  if d.crossed:
    parts.append("차선 통과 감지")
  if d.cancelReason:
    reason = CANCEL[d.cancelReason] if d.cancelReason < len(CANCEL) else "기타"
    parts.append(f"취소 {reason}")
  if d.cityNoLineFrames >= 4:
    parts.append("네 차선 모두 불분명")
  elif 0 < d.cityRecoveryMask <= 3:
    side = ("", "왼쪽", "오른쪽", "양쪽")[d.cityRecoveryMask]
    parts.append(f"{side} 차선 재확인 중")
  if d.returnPending:
    parts.append("복귀 대기")
  if d.wouldRepass:
    parts.append("복귀 후 앞차 접근 예상")
  if d.leadId >= 0 or d.returnLeadId >= 0:
    parts.append(f"앞차 {d.leadId} / 우측 후보 {d.returnLeadId}")
  parts.append(f"레버 {d.blinkerLever} / 입력 {d.driverBlinker} / 시스템 {d.commandedLamps} / 외부 {d.remoteLane}")
  parts.append(f"후방 확인 비트 {d.rearObjectClear}" if d.rearInputsAvailable else "후방 입력 없음")
  observed = d.rearObservationMonoTime
  if 0 < observed <= d.sampleMonoTime:
    parts.append(f"후방 신호 경과 {(d.sampleMonoTime - observed) // 1_000_000}ms")
  parts.append(f"추월 {int(d.passEnabled)} / 복귀 {int(d.returnEnabled)} / 최저 {d.minSpeedKph}km/h / " +
               f"속도 저하 {d.dropPercent}% / 상한 {min(40, d.maxDropPercent or 40)}% / 속도 차 {d.fastDiffKph}km/h / " +
               f"저속 {d.slowTimeSec}초 / 대기 {d.cooldownSec}초 / 남은 시간 {d.cooldownRemainingSec:.0f}초 / 우측 유지 {d.keepRightSec}초")
  return " | ".join(parts)


def recorded(path):
  import zstandard
  from openpilot.cereal import log

  with open(path, "rb") as fd, zstandard.ZstdDecompressor().stream_reader(fd) as stream:
    data = stream.read()
  if not data:
    raise EOFError("읽을 수 있는 메시지가 없습니다")
  start = stamp = car = None
  open_segment = False
  for event in log.Event.read_multiple_bytes(data):
    t = event.logMonoTime
    if start is None:
      start = t
    if event.which() == "sentinel":
      # A short zstd stream may end exactly between two complete Cap'n Proto events.
      open_segment = event.sentinel.type in ("startOfRoute", "startOfSegment")
    elif event.which() == "carState":
      stamp, car = t, event.carState if event.valid else None
    elif event.which() == "modelV2":
      meta = event.modelV2.meta
      latest = car if stamp is not None and 0 <= t - stamp <= 200_000_000 else None
      yield (t - start) * 1e-9, describe(latest, meta) if event.valid else "유효한 동시 입력 대기"
  if open_segment:
    raise EOFError("시작 표시는 있지만 구간 종료 표시가 없습니다")


def live():
  import time
  from openpilot.cereal import messaging

  sm = messaging.SubMaster(["carState", "modelV2"], poll="modelV2")
  start = time.monotonic()
  while True:
    sm.update(250)
    now = time.monotonic()
    valid = sm.all_checks() and all(0 <= now - sm.recv_time[k] < .2 for k in ("carState", "modelV2"))
    yield now - start, describe(sm["carState"], sm["modelV2"].meta) if valid else "유효한 동시 입력 대기"


def transition_key(message):
  # Keep the measured age in the printed row, but do not print a row for every millisecond of jitter.
  return tuple(part if not part.startswith("후방 신호 경과 ") else "후방 신호 시간 있음" for part in message.split(" | "))


def print_changes(rows):
  previous = None
  for elapsed, message in rows:
    key = transition_key(message)
    if previous != key:
      print(f"+{elapsed:8.2f}s  {message}", flush=True)
      previous = key
  if previous is None:
    print("모델 기록 없음")


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("logs", nargs="*", help="rlog.zst 또는 qlog.zst")
  paths = parser.parse_args().logs
  print("EV4 추월·복귀 진단 | 실제 시작은 차로 변경 상태와 출처를 함께 확인하세요.")
  if not paths:
    print_changes(live())
    return 0

  import capnp
  import zstandard

  failed = False
  for path in paths:
    print(path, flush=True)
    try:
      print_changes(recorded(path))
    except BrokenPipeError:
      raise
    except (EOFError, OSError, capnp.KjException, zstandard.ZstdError) as exc:
      failed = True
      if isinstance(exc, capnp.KjException):
        reason = "메시지가 잘렸거나 손상됐습니다"
      elif isinstance(exc, zstandard.ZstdError):
        reason = "압축 데이터를 읽을 수 없습니다"
      else:
        reason = str(exc)
      print(f"경고 | {path} | {reason} | 이 파일의 결과가 불완전할 수 있습니다.", file=sys.stderr)
  return int(failed)


if __name__ == "__main__":
  try:
    sys.exit(main())
  except KeyboardInterrupt:
    pass
