# Native USB GPU runtime (in progress)

This crate ports project USB GPU policy and tinygrad's USB/AMD host runtime to
Rust. It is an intermediate foundation, not a complete runtime or device-test
candidate. See `docs/naver/rust-usbgpu-154.md` for responsibilities and evidence.
The native GPU probe now has a bounded source/emulator comparison; physical
GPU execution remains unvalidated. Issue 269 stages the genuine source-pinned
generic model and native companions, with ARM/QEMU admission and offline model
setup evidence in `docs/naver/rust-usbgpu-package-assets-269.md`.

Source families are explicit: the repository's tinygrad runtime and the pinned
Cinque v3 artifact's newer HCQ2 runtime have different graph representations.
The preserved implementation includes bridge, allocation, discovery, firmware,
AMD queues, HCQ2 loading/dispatch and worker/client code. Full pinned-model
numerical acceptance is unresolved: the current emulator run produced NaNs and
its source replay timed out. The native provider runs in Rust. When a catalog
requires the pinned Python provider, the launcher and drivingd both resolve
`openpilot/selfdrive/modeld/precompiled_worker.py` in the checkout, even when
`rust/bin` points into `rust/.runtime-packages/gen-*/rust/bin`. On AGNOS the
worker uses `/usr/local/venv/bin/python` when present. The model directory
supplies the catalog-pinned tinygrad runtime.

A missing Python worker at load or boot validation invalidates the validation
receipt. A matching rejection from an older boot with that exact error can
retry through normal delivery and validation on a subsequent boot. Preserve
the failure record and rejection marker until delivery finishes. A worker
path alone never proves that the model passed validation.

The tinygrad-derived code and generated register/C-layout data retain the MIT
notice in `LICENSE.tinygrad`. `assets/amd-metadata.json` records each original
source path and SHA-256. Regenerate/verify it with
`rust/tools/generate_usbgpu_amd_metadata.py`; this reads declarative syntax only.
The original generator records ROCm kernel-driver and linux-firmware revisions
in `tinygrad_repo/tinygrad/runtime/autogen/am/__init__.py`.

Firmware remains an external native dependency. Every loaded blob must match
the original pinned SHA-256 table. The issue 269 package includes the eight
matching AMD firmware files with their original linux-firmware notice; small
validation graphs remain outside the production package. The libusb ABI header
has separate LGPL terms and provenance in `native/README.md`.

The inherited stock-UAS stale result-window bug is intentionally corrected;
see `docs/naver/rust-usbgpu-uas-160.md`. All other stated comparisons are bounded
to their recorded scenarios and do not establish device timing or performance.

## 콤마 4에서 eGPU 시작과 전환

부팅 때 USB 3 연결과 선택한 네이티브 모델을 확인하면 내장 모델부터 시작한다.
모델 다운로드와 네트워크 재시도는 백그라운드에서 진행한다. 내장 모델이
3초 동안 안정적으로 출력을 보낸 뒤 eGPU를 준비한다. 실제 사용할 워커에서
시험 영상 두 장으로 예열하고 다음 세 장이 각각 50ms 안에 처리돼야 한다.
시험을 마치면 모델의 이전 입력 상태를 초기화한다.

차량 정보가 최신이고 조향·가감속 제어가 모두 꺼져 있을 때, 정차 중이거나
운전자가 핸들을 조작하면 전환할 수 있다. 조건이 맞을 때까지 내장 모델을 유지한다.
전환 후 50ms를 넘긴 처리 직후 카메라 프레임이 빠지는 일이 3회 연속 발생하면
다음 새 영상부터 내장 모델로 복귀한다. 이 사유로 모델 파일을 격리하지 않는다.

별도 영상 변환 단계가 있는 SPT 모델도 HCQ와 같은 두 버퍼를 사용한다.
버퍼가 서로 독립적인지 검사하고 시험 영상 전체를 읽어 원본과 대조한 뒤에만
묶음 전송을 사용한다. SPT 시작 로그의 `upload_us`와 `warp_us`는 각각
영상 전송과 변환 명령 처리에 걸린 시간이다. GPU 작업 완료 대기는 출력 읽기에 포함된다.

## 체스트넛 gfx1200 네이티브 모델

`rust/ci/runtime/{egpu-test,ssikssik-egpu}.sha256`에 등록한 모델은 부팅 검증,
주행 프로세스, 복구 프로세스에서 같은 Rust 워커를 사용한다. 기존 캐시에
Python 런타임이 남아 있어도 선택에 영향을 주지 않는다. 새 설치는 원본
모델만 다운로드한다. 실행 정보가 없거나 손상되면 외장 모델 검증을 중단한다.

Springbok의 카탈로그 키는 `springbock`이다. 원본 SHA-256이 `165e00a3…`인
버전의 버퍼 범위, 초기값, 주소 패치, 출력 구간을 추출해
`rust/ci/runtime/usbgpu-models`에 넣었다. 가중치와 커널 본문은 원본 파일에서
읽는다. 실행을 지시하는 프로그램은 Light Speed 2의 HCQ2 형식을 사용하며
명령 버퍼 크기, 캐시 길이, 주소 상수는 Springbok 원본에 맞췄다. 큐는
Rust가 할당하는 1 MiB 링을 사용한다. 469개 커널의 scratch 설정 중 하위
12비트는 장치에서 읽은 연산 유닛 수와 셰이더 엔진 수로 계산한다.
원본이 바뀌면 실행 정보를 다시 생성하고 해시를 갱신해야 한다.

HCQ2 프로그램은 USB 전송을 자료형이 없는(`void`) `range`로 묶는다. 이 반복은
횟수가 아니라 `End` 조건이 풀릴 때까지 돈다. 건너뛰면 명령 묶음이 링에 쓰이지
않은 채 큐 포인터만 움직여 GPU가 첫 제출을 끝내지 못한다. `dispatch_tests`는
저장소에 있는 모든 실행 정보를 가상 버스에서 돌려 링 내용과 제출 순서를 확인하고,
Springbok 커널 인자의 주소 위치를 원본 프로그램에서 얻은 값과 비교한다.

오프라인 재검사 시 `SSIKSSIK_NATIVE_PROBE`에 테스트 디렉터리를 지정한다.
그 아래 `assets/`에 배포용 usbgpu-assets 내용 전체를 복사하고
`precompiled/<SHA-256>/`에 각 모델의 model.pkl과 catalog_url을 포함한
installed.json을 둔다. rust 디렉터리에서 다음 명령으로 검사한다.

```sh
cargo test -p openpilot-usbgpu --lib --no-default-features native_dispatch_without_python -- --ignored --nocapture
```

가상 장치는 USB 읽기에 0을 반환한다. 이 검사는 파일 무결성, 주소 연결,
두 번의 명령 제출과 상태 초기화를 확인한다. 실제 GPU 추론값과 처리 시간은
실물에서 따로 검증해야 한다.
