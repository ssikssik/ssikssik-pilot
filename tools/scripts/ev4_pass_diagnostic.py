"""EV4 자동추월과 복귀를 관찰합니다. 인수 없이 실행하면 실시간으로, 로그 경로를 주면 기록에서 상태 변화를 읽습니다."""
import argparse
import sys
from bisect import bisect_right
from operator import itemgetter

REAR = ("후방 진단 없음", "수신 대기 또는 불완전", "왼쪽 0x36A 감지", "왼쪽 순정 BSD 감지",
        "물체 추적 또는 빈 공간 확인 중", "최초 교차 감지 대기", "왼쪽 후방 조건 충족")
PASS = ("추월 진단 없음", "추월 평가 대기 또는 제한", "앞차 또는 속도 조건 미충족", "차선 또는 주변 차량 조건 미충족",
        "확인 시간 누적 중", "최초 교차 감지만 충족하면 추월 후보", "실제 정책의 추월 후보")
CANCEL = ("", "주변 위험", "반대 조향", "내비 취소", "횡제어 해제", "시간 초과")
RETURN_WAIT = ("", "최소 대기 시간", "연속 허용 시간 확인", "경로 또는 분기", "운전자 개입 또는 보류", "차로 이용 불가",
               "차선 표시", "사각지대", "후방 간격", "전방 간격", "우측 추적 대상 변화", "재추월 예상", "마지막 차로",
               "입력 유효성 미충족", "측면 근접", "복귀 준비")
END = ("", "횡단 확인", "횡단 미확인", "중단")


def diagnostic_label(car, meta, decision):
  passing = int(meta.ev4PassDiagnostic)
  if not 0 <= passing < len(PASS):
    return "알 수 없는 진단 코드"
  if decision is None and car is None:
    return f"후방 상태 미확인 | {PASS[passing]}"
  rear = int(decision.rearDiagnostic if decision is not None else car.ev4RearDiagnostic)
  display = decision.rearDisplayActive if decision is not None else car.ev4RearDisplayActive
  if not 0 <= rear < len(REAR):
    return "알 수 없는 진단 코드"
  source = "순정 후방 표시 활성" if display else REAR[rear]
  return f"{source} | {PASS[passing]}" if passing or rear or display else "진단 기록 없음"


def describe(car, meta):
  d = meta.ev4LaneDecision if meta._has("ev4LaneDecision") else None
  label = diagnostic_label(car, meta, d)
  # Older logs already stored the maneuver and origin on modelV2. Neither
  # needs a contemporaneous carState or the newer detailed input snapshot.
  if d is None and not meta.laneChangeState.raw:
    return label
  parts = [label, f"상태 {meta.laneChangeState} {meta.laneChangeDirection}"]
  if d is not None and not d.inputValid:
    parts.append("입력 유효성 미충족")
  if meta.autoOvertakeDirection.raw in (1, 2):
    parts.append("자동추월" if meta.autoOvertakeDirection.raw == 1 else "자동복귀")
  elif meta.keepRightLaneChange:
    parts.append("우측 유지")
  elif meta.atcLaneChange:
    parts.append("내비 변경")
  elif meta.laneChangeState.raw in (2, 3):
    parts.append("출처 미확정")
  if d is None:
    return " | ".join(parts)
  if d.crossed:
    parts.append("차선 통과 감지")
  if d.laneChangeEnd:
    end = END[d.laneChangeEnd] if d.laneChangeEnd < len(END) else "기타"
    parts.append(f"차선 변경 종료 {end}")
  if d.manualBsdStart:
    parts.append("운전자 신호·토크와 사각지대 경고가 겹친 시작")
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
  if d.returnWaitReason:
    reason = RETURN_WAIT[d.returnWaitReason] if d.returnWaitReason < len(RETURN_WAIT) else "기타"
    parts.append(f"복귀 판단 {reason}")
    parts.append(f"복귀 타이머 {d.returnWaitSec:.2f}초 / 연속 허용 {d.returnClearSec:.2f}초")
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
               f"속도 저하 {d.dropPercent}% / 제한 설정 {d.maxDropPercent}% / 속도 차 {d.fastDiffKph}km/h / " +
               f"저속 {d.slowTimeSec}초 / 대기 {d.cooldownSec}초 / 남은 시간 {d.cooldownRemainingSec:.0f}초 / 우측 유지 {d.keepRightSec}초")
  return " | ".join(parts)


def legacy_sample_time(t, model):
  if model.meta._has("ev4LaneDecision") or not 0 <= model.modelExecutionTime <= .15:
    return None
  return t - round(model.modelExecutionTime * 1e9)


def recorded(path):
  import capnp
  import zstandard
  from openpilot.cereal import log

  with open(path, "rb") as fd, zstandard.ZstdDecompressor().stream_reader(fd) as stream:
    data = stream.read()
  if not data:
    raise EOFError("읽을 수 있는 메시지가 없습니다")
  start = error = None
  cars, models = [], []
  open_segment = False
  try:
    for event in log.Event.read_multiple_bytes(data):
      t, kind = event.logMonoTime, event.which()
      # initData in each file can carry the original route timestamp.
      if start is None and kind != "initData":
        start = t
      if kind == "sentinel":
        open_segment = event.sentinel.type in ("startOfRoute", "startOfSegment")
      elif kind == "carState":
        cars.append((t, event.carState if event.valid else None))
      elif kind == "modelV2":
        models.append((t, event.modelV2 if event.valid else None))
  except capnp.KjException as exc:
    error = exc  # Still emit every complete model message before the bad tail.

  # The logger can drain a batch of newer carState messages before an older
  # modelV2. Pair by time, without skipping an intervening invalid observation.
  cars.sort(key=itemgetter(0))
  models.sort(key=itemgetter(0))
  for t, model in models:
    start = min(start, t)
    elapsed = (t - start) * 1e-9
    if model is None:
      yield elapsed, "유효한 동시 입력 대기"
      continue
    car = None
    sample = legacy_sample_time(t, model)
    if sample is not None:
      i = bisect_right(cars, sample, key=itemgetter(0)) - 1
      if i >= 0 and sample - cars[i][0] <= 200_000_000:
        car = cars[i][1]
    yield elapsed, describe(car, model.meta)
  if error is not None:
    raise error
  if open_segment:
    raise EOFError("시작 표시는 있지만 구간 종료 표시가 없습니다")


def live_status(sm, now):
  if not (sm.all_checks(["modelV2"]) and 0 <= now - sm.recv_time["modelV2"] < .2):
    return "유효한 동시 입력 대기"
  model = sm["modelV2"]
  sample = legacy_sample_time(sm.logMonoTime["modelV2"], model)
  car = None
  if (sample is not None and sm.all_checks(["carState"]) and 0 <= now - sm.recv_time["carState"] < .2
      and 0 <= sample - sm.logMonoTime["carState"] <= 200_000_000):
    car = sm["carState"]
  return describe(car, model.meta)


def live():
  import time
  from openpilot.cereal import messaging

  sm = messaging.SubMaster(["carState", "modelV2"], poll="modelV2")
  start = time.monotonic()
  while True:
    sm.update(250)
    now = time.monotonic()
    yield now - start, live_status(sm, now)


def transition_key(message):
  # Show timings on state changes without printing every timer tick.
  return tuple(part.split()[0] if part.startswith(("후방 신호 경과 ", "복귀 타이머 ")) else part for part in message.split(" | "))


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
