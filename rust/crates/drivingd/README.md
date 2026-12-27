# 콤마 4 주행 모델 프로그램

이 브랜치의 `modeld`는 카메라 수신, 영상 변환, 추론, 상태 갱신, 출력 해석과 메시지 전송을 Rust 실행 파일에서 처리합니다. 기존 모델 가중치를 사용합니다. Python은 호스트에서 모델을 준비하고 비교할 때 사용합니다. 매니저의 `SSIKSSIK_RUST=pose` 설정은 주행 모델을 전환하지 않습니다.

## 콤마 4의 Scarab (1.0) 전용 실행기

Scarab은 이전에 `springbock`이라는 ID로 저장됐습니다. 이 값이 남아 있으면 Scarab으로 읽습니다. eGPU·젯슨용 Springbok 모델과는 다른 모델입니다.

`ssikssik-scarab`은 기존 Python 매니저와 젯링크를 유지합니다. 내부 Scarab 경로에서만 영상 변환과 GPU 추론, 이전 프레임 상태 교환을 Rust가 맡습니다. 아래의 독립 실행형 `openpilot-driving-modeld`와 설치 경로가 다릅니다.

- 기존 공통 ONNX 변환기로 만든 Scarab은 콤마 4에서 기준 출력과 달랐습니다. 해당 카탈로그의 구조 검사만으로 출력 일치를 판정할 수 없습니다.
- [전용 변환 도구](../../tools/ssikssik_scarab.py)는 기존 Python 실행기와 같은 tinygrad `9ae5c0bd`로 컴파일합니다. 영상과 특징, 방향 지시 이력은 두 버퍼를 번갈아 사용합니다. Rust 실행 파일이 고정한 그래프 SHA-256과 각 커널, 가중치 검사를 통과해야 합니다.
- 빌드 호스트에서는 `rust/tools/ssikssik_build.sh scarab`으로 실행 파일을 만듭니다. 차량에서 분리한 시험용 콤마 4에서는 Scarab이 선택된 상태로 저장소 루트에서 `PYTHONPATH=/data/openpilot /usr/local/venv/bin/python rust/tools/ssikssik_scarab.py /data/scarab-test`를 실행합니다. 출력 폴더는 새 경로여야 합니다. 이 명령은 설치나 활성화를 수행하지 않습니다.
- 검증한 기기에서만 `rust/bin/scarab`의 실행 파일과 `enabled.sha256`으로 선택합니다. 대상은 AGNOS 20.8-ssikssik-bt2, Adreno630v2, 1344×760, `SSIKSSIK_RUST=estimators`입니다. 모델 파일이 바뀌거나 실행기 초기화에 실패하면 기존 Python 작업자를 시작합니다. 실행 중 오류가 나면 해당 세션을 닫습니다. 주행 중 다른 모델로 바꾸지 않습니다.
- 검증 범위는 차량에서 분리한 콤마 4와 합성 영상입니다. EV4 로그 네 건에서 얻은 전방·광각 카메라 보정값 34쌍을 사용했습니다. 기존 24프레임을 포함한 240프레임에서 원시 출력 619,200개와 해석 결과를 바이트 단위로 비교했습니다. 실제 도로 영상, 젯슨 USB 연결 및 차량 제어는 포함하지 않았습니다.

### 콤마 4의 모델 선택과 출력 해석

같은 기기에서 [빌드 스크립트](../../tools/ssikssik_policy.sh)로 만든 `rust/bin/model-policy/libssikssik_policy.so`를 사용할 수 있습니다. Linux AArch64 빌드 호스트에서 Rust 단위 시험을 먼저 실행합니다. 설치 파일의 SHA-256과 ABI, 콤마 4의 bt2 및 `estimators` 설정이 맞아야 라이브러리를 불러옵니다. 파일이 없거나 검증에 실패하면 기존 Python 경로를 유지합니다.

- Rust는 부팅 시 내부·eGPU 모델 선택, 젯링크 모델 식별과 예약 적용 시점, 단일 프레임의 float32 출력 해석을 담당합니다. Python은 파일 잠금, 설정 저장, 주차 상태 재확인, USB 통신 및 메시지 발행을 담당합니다.
- 차선, 경로 후보, 선행차, 확률, 표준편차와 DTR6 곡률을 해석합니다. 다른 크기나 자료형, 비정상 수치가 들어오면 입력을 바꾸지 않고 기존 파서에 넘깁니다.
- [동등성 테스트](../../../openpilot/selfdrive/modeld/tests/test_rust_model_policy.py)는 콤마 4에서 Python과 원본 버퍼 및 해석 결과를 바이트 단위로 비교합니다. 검증된 라이브러리가 없으면 네이티브 비교 항목은 건너뜁니다.

## 내부 모델 선택

매니저가 부팅 시 확정한 `internal-boot-selection.json`만 읽습니다. 시동이 꺼져 있거나 내부 모델로 P단에 멈춰 있으면 매니저가 이 파일을 저장된 선택으로 바꾸고 `modeld`를 다시 시작합니다. `modeld`가 혼자 다시 시작할 때는 바뀌지 않습니다. 부팅 식별값이 오래됐거나 파일이 없거나 손상되면 시작을 중단합니다. 선택한 모델을 불러오지 못하면 CD210으로 시작하고 같은 파일에 실패를 기록합니다. 이번 부팅에는 다시 시작해도 CD210을 사용합니다. 저장한 선택은 바꾸지 않습니다. CD210도 불러오지 못하면 기록 없이 종료합니다. 모델 이름, ONNX SHA-256, 체크포인트, 입력과 출력 구조를 [고정한 정보](models.json)와 대조합니다.

| 모델 | 파일을 찾는 디렉터리 | 입력과 출력 처리 |
| --- | --- | --- |
| Scarab (1.0) | `driving-models-scarab` | 콤마 4 전용 그래프에서 두 상태 버퍼를 번갈아 사용 |
| Cheddar | `driving-models-cheddar` | Scarab과 입력 크기가 같아도 별도 모델로 검증 |
| CD210 | `driving-models` | 이전 프레임의 특징을 다음 입력으로 전달 |
| DTR6 | `driving-models-dtr6` | 속도와 측정 지연을 입력하고 다섯 경로에서 하나를 선택 |

DTR6의 속도와 지연 입력은 내부 모델에만 적용합니다. 젯링크와 eGPU에는 기존 예측 시점을 전달합니다. 젯링크는 USB 설정이 켜져 있고 현재 모델의 SHA-256이 일치할 때만 사용합니다. 다음 주행 예약은 기존 매니저가 관리합니다. Rust 프로그램의 젯링크 연결에는 전용 `jetlinkd-rs`가 필요합니다. 기존 Python 젯링크 서비스와 동시에 실행하지 마세요. 기존 Python 서비스의 와이파이 공유나 서버 업데이트까지 이 시험으로 검증할 수는 없습니다.

## 독립 실행기의 젯링크

`openpilot-driving-modeld`가 Scarab 전용 그래프를 직접 로드합니다. 젯링크용 영상 변환은 그래프의 처음 7개 연산만 실행합니다. 이때 내부 모델의 상태 버퍼는 교체하지 않습니다. 외부 모델에서 내부 모델로 돌아올 때는 이전 상태를 초기화합니다. `jetlinkd-rs`가 USB 연결과 젯슨 모델 요청을 담당합니다.

- 카메라 누락률이 0.25%를 넘거나 유효하지 않으면 다시 10프레임 연속 안정될 때까지 전환을 보류합니다. 제어가 활성화됐거나 상태가 불확실하면 새 전환을 막습니다. 외부 모델 사용 중 누락률이 0.75%를 넘으면 내부 모델로 돌아갑니다. 기존 Rust의 응답 속도와 차량 상태 검사도 유지합니다.
- 주차 확인이 있어야 USB 역할을 바꿀 수 있습니다. 이미 연결됐거나 USB가 일시 정지된 경우에는 복구 동작을 하지 않습니다. 선택한 모델이 젯슨에 없으면 서버가 지원하는 모델을 요청하거나 콤마의 기존 캐시를 검사합니다. 기존 파일은 전체 해시와 크기를 확인한 뒤 전송합니다. 서버와 콤마 양쪽에 없는 특수 모델은 미리 준비해야 할 수 있습니다.
- N16 지도는 경로 식별값이 같고 경로 안내가 2초 미만, 지도가 0.5초 미만일 때만 허용합니다. 같은 지도는 재사용하고 새 연결과 초기화 때는 다시 보냅니다. 지도 없음과 빈 지도는 구별합니다.
- `NavModelCommand=1`은 경로별 접근 이력에 따라 0m 안내를 유지합니다. 경로가 바뀌거나 유효한 안내가 끊기면 이력을 지웁니다. 지도와 함께 좌회전을 안내할 때도 이동 시간과 거리에 상한을 둡니다. `0`은 명령을 보내지 않습니다. 실험 기능인 `2`의 카메라 기반 미등록 회전 안내는 아직 지원하지 않아 명령이 0으로 유지됩니다.
- 오프라인 비교는 입력 묶음과 전환 조건을 대상으로 합니다. 실제 카메라, GPU 출력, 젯슨 추론과 케이블 복귀, Wi-Fi 공유 및 서버 갱신은 이 시험 범위에서 제외됩니다.

## 호스트에서 빌드하고 비교하기

저장소 루트에서 [ARM64 빌드 환경](../../README.md)과 저장소의 Python 환경을 사용합니다. `modeld-test`는 내보내기 시험용 임시 공간이 25 GiB 이상 필요합니다. 아래 명령은 기기에 설치하거나 주행 프로그램을 시작하지 않습니다.

```bash
rust/tools/ssikssik_build.sh modeld-test
mapfile -t bins < <(rust/tools/ssikssik_build.sh modeld)
PYTHONPATH="$PWD:$PWD/tinygrad_repo" python3 rust/tools/ssikssik_prediction_parity.py --frames 240 "${bins[2]}"
PYTHONPATH="$PWD" python3 rust/tools/ssikssik_jetlink_parity.py "${bins[4]}"
```

CPU에서 ONNX Runtime으로 합성 영상을 처리합니다. 같은 원시 출력으로 Python과 Rust의 모델 입력, 경로, 차선, 선행차, 자세, 정지 판단과 동작 계산을 비교합니다. 정지 판단과 입력은 일치해야 합니다. 연속값은 절대 오차 1e-6과 상대 오차 2e-6을 결합한 허용 범위를 씁니다. 이 비교에는 실제 카메라와 GPU 실행이 포함되지 않습니다.

다음 명령은 콤마 4 해상도인 1344×760용 파일을 호스트에 생성합니다. `QCOM_LIBRARY`에 로컬 AGNOS의 검증 대상 `libllvm-qcom.so` 경로를 지정합니다. 코드를 실행할 수 있는 파일이 포함되므로 직접 빌드한 신뢰할 수 있는 디렉터리를 사용하세요.

```bash
out=$(mktemp -d)
DEV=CPU:LLVM PYTHONPATH="$PWD:$PWD/tinygrad_repo" python3 rust/tools/ssikssik_model_contracts.py \
  --compiler "${bins[3]}" --library "$QCOM_LIBRARY" --output "$out"
mkdir "$out/selection"
for model in cheddar cd210 dtr6; do
  printf '{"boot":"%s","selected":"%s"}\n' "$(cat /proc/sys/kernel/random/boot_id)" "$model" > "$out/selection/internal-boot-selection.json"
  CARROT_BIG_MODEL_DIR="$out/selection" "${bins[0]}" --check --trusted-catalog "$out/driving-models" || exit 1
done
```

Scarab은 위 공통 변환 경로에서 제외됩니다. [전체 패키지 빌드](../../README.md)에서 전용 그래프를 지정하면 기본 선택과 모든 포함 모델을 검사합니다.

`--check`는 선택한 모델의 메타데이터와 가중치, GPU 코드 파일을 검사합니다. 실제 콤마 4에서 카메라 두 개의 동기화, 추론 속도와 프레임 누락, 젯슨 연결과 복귀는 별도 검증이 필요합니다.

## 콤마 4에서 확인한 차이

`49a15617e4`의 Scarab을 차량과 분리한 콤마 4에서 시험했습니다. 같은 합성 NV12 입력과 변환 행렬을 사용해 Python의 모델 실행기와 Rust의 `qcom-model-run`에서 준비 단계와 추론 단계를 실행했습니다. 같은 구현으로 반복한 결과는 각각 일치했지만 두 구현을 비교하면 24프레임 모두 원시 예측값에 차이가 있었습니다. 61,920개 값 중 61,012개가 절대·상대 허용 오차 `1e-6`을 벗어났고 최대 절대차는 0.134079였습니다. 이 값은 모델의 원시 출력 단위입니다. 실제 조향각이나 가속도에 미치는 영향은 확인하지 못했습니다. 기본 매니저에서는 Python 주행 모델과 젯링크를 유지합니다.
