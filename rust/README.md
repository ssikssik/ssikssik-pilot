# ssikssik-pilot Rust 개발 브랜치

현재 브랜치의 실행 조건과 설치 안내는 [저장소 첫 화면](../README.md)을 기준으로 확인합니다. 콤마 4 AGNOS 20.8은 전체 Rust 런타임이 기본이며, C3X의 AGNOS 20.8·20.8-carrot-bt1도 시험 지원합니다. Python 실행은 `SSIKSSIK_RUST_ALLOW_PYTHON=1`로 선택할 수 있습니다.

이 문서의 기능별 시험 수치와 Python 혼합 실행 묶음은 해당 전환 단계의 개발 기록입니다. 현재 서비스 수, 웹 API 대응 상태와 기기 검증 결과는 당시 기록 이후 달라질 수 있습니다. 아래 빌드 명령과 함께 소스 및 최신 배포본을 확인하세요.

## 업데이트 시간과 데이터 사용량 줄이기

별도 설정 없이 설치된 파일을 확인해 같은 파일은 재사용합니다. 새 설치기로 재부팅한 뒤부터 파일 목록과 패치 정보를 한 번에 압축해 받습니다. 이름만 다른 같은 실행 파일도 한 번만 받습니다.

- 배포 서버는 기본으로 보관하는 최근 8개 배포본을 기준으로 실행 파일 패치를 만듭니다. 설치된 파일과 맞는 패치가 있고 용량이 더 작을 때 사용합니다.
- 차량 신호 정의 파일(DBC)은 새 소스에 같은 내용이 있으면 복사합니다. 메타데이터 중 Panda 펌웨어만 필요하면 작은 전용 묶음을 받습니다.
- 다운로드한 파일은 목표 배포본의 SHA-256과 대조합니다. 패치가 없거나 검증에 실패하면 기존 방식으로 필요한 파일이나 전체 묶음을 받습니다. 최초 설치, 오래된 버전, 모델 교체 시에는 전송량이 클 수 있습니다.

### Git 소스와 JetLink 모델

- 콤마의 GitHub 간편 설치본에 병합 이력이 없으면 웹 업데이트가 커밋과 파일 목록을 먼저 받고 설치할 버전의 파일만 요청합니다. 작은 업데이트에서도 요청이 한 번 늘 수 있습니다. 병합 이력이 생기면 작은 소스를 한 번에 받고, 큰 파일은 설치할 정식 빌드에 필요한 버전만 받습니다.
- `ssikssik-rust` 정식 빌드는 리얼리티뷰 실행에 필요한 `view.bin`을 유지합니다. 이 파일이 있으면 Python 전용 `view.npz`와 `programs_<16자리 키>.pkl.zst`를 설치 대상에서 제외합니다. Git 저장소 원본과 Python 설치본은 그대로입니다. 최초 설치, 기기 직접 빌드, 부분 전송을 지원하지 않는 서버에서는 전체 파일을 받을 수 있습니다.
- 콤마가 JetLink 모델을 받다 끊기면 다음 요청에서 저장한 부분을 확인하고 이어받습니다. 서버가 이어받기를 지원하지 않으면 처음부터 다시 받습니다. 전체 크기와 SHA-256이 일치해야 기존 파일을 교체합니다.

## Wi-Fi와 LTE로 업데이트 파일 나눠 받기

콤마의 네트워크 설정에서 **Wi-Fi + LTE updates**를 켜거나 웹의 **설정 → 기기 → 네트워크 → Wi-Fi + LTE 분할 다운로드**를 켭니다. 두 스위치는 같은 설정을 사용합니다. 기본값은 꺼짐입니다.

- 켜면 Wi-Fi에 연결돼 있어도 LTE 데이터를 사용합니다. 셀룰러를 끄거나 월간 한도에 도달하면 LTE를 추가로 사용하지 않습니다. 끄면 기존 기본 회선으로 다운로드하며, 기본 회선 자체가 LTE일 수 있습니다.
- Rust 설치기가 GitHub Releases에서 받는 패키지와 패치 중 남은 용량이 2 MiB 이상인 파일에 적용합니다. 일반 Git 전송, 최초 설치기 자체 다운로드, 차량 내부 통신은 그대로 유지합니다.
- 두 회선에 모두 인터넷 경로가 있어야 합니다. 동시에 한 파일만 분할하고, 한쪽이 실패하면 다른 쪽으로 다시 시도합니다. 두 회선의 속도 차이나 재시도 때문에 더 느려질 수도 있습니다.

<details>
<summary>초기 전환 단계의 Python 혼합 실행 구성 기록</summary>

| 범위 | 현재 동작 |
| --- | --- |
| 로그·통계 | `logmessaged`, `proclogd`, `statsd`를 함께 Rust로 선택할 수 있습니다. 시작 조건과 서비스 이름은 유지됩니다. |
| 센서 수집과 자세 추정 | `pose`는 진단 3개에 `sensord`와 `locationd`만 추가합니다. GPS, 보정, 차량 파라미터와 지연 추정은 그대로 유지합니다. 별도의 전체 센서 묶음은 분리 시험용입니다. |
| 보정·차량 특성·조향 지연 | `estimators`는 `pose`에 `calibrationd`, `paramsd`, `lagd`를 추가합니다. GPS 수신은 아래의 추가 묶음에 따라 달라집니다. 모델 실행은 기존 경로를 유지합니다. |
| 추가 서비스 | bt2에서 검증된 9개 구성에 `support`를 별도 설치하면 GPS 수신, 녹음 입력 처리, 북마크, 시스템 로그, 시계, 로그 정리, 웹 주소 알림, 오류 기록까지 총 17개를 선택합니다. |
| EV4 조향·가감속·차로변경·추월 | 기존 씩씩파일럿을 사용합니다. Rust 후보는 오프라인 비교용입니다. EV4 조향각 한도는 ±175°입니다. |
| 내비 안내와 알림음 | 기존 17개에 검증한 `guidance`를 추가하면 `navd`와 `soundd`까지 총 19개를 선택합니다. |
| OBD 동글·순정 내비 차선 인식·Xiaoge 데이터 공유 | 기존 19개에 `obd`, `ccnc`, `xiaoge`를 개별로 추가할 수 있습니다. 이 세 가지까지 포함하면 22개입니다. 각 기능은 기존 실행 조건을 따릅니다. |
| 외부 내비 수신·리모컨·영상·기록 | `offline`으로 만든 6개 묶음에서 7개 서비스를 추가할 수 있습니다. 모두 포함하면 65개 중 29개를 선택합니다. |
| vNAVI·ATC·지도 처리(`mapsd`)·화면·웹 | 기본 구성은 기존 경로를 유지합니다. 독립 패키지는 Rust 실행 파일을 선택합니다. 아래에 기능별 검증 범위를 정리했습니다. |
| 블루투스 OS 설치 관리·순정 내비 차선 인식·OBD 동글 | Rust 매니저에 세 실행 파일을 연결했습니다. Rust 전용 구성에서도 계기판·차로변경 판단에 차선 인식 결과를 반영하고, 웹 진단기에서 OBD 동글을 이용할 수 있습니다. |
| 젯링크 | Rust 후보에 N16 KR T6w5 (v9) 등 N16 4종과 LS2 Nav 2종을 포함한 기본 모델 43개를 등록했습니다. 모의 USB 요청을 확인했습니다. 젯슨에서의 엔진 준비와 추론은 검증하지 않았습니다. |

</details>

## 전체 Rust 모드의 내비 모델과 ATC

[carrot-rust-dev의 변경분](https://github.com/ajouatom/openpilot/commit/599d846568f24eb877620128d42f0b0df0accfac)을 씩씩파일럿에 맞춰 반영했습니다. 설정은 주행 메뉴의 ATC에서 찾을 수 있습니다.

| 설정 | 기본값 | 동작 |
| --- | --- | --- |
| `NavModelCommand` | 0 | 0은 지도만, 1은 기존 안내입니다. Python의 미등록 회전 보조는 2를 유지합니다. 3은 전체 Rust에서 젯슨 N16 KR T6w5에만 NOO 형식의 47개 값을 전달합니다. 다른 모델의 명령 입력은 0입니다. |
| `NooSignalStop` | 0 | 신호와 정지선 판단을 기록합니다. 1은 호환 모델의 판단을 감속에 쓰는 실험 기능입니다. 상태를 바꾸면 이전 적색 신호 확인 이력을 비웁니다. |
| `NooLaneLineGuard` | 0 | 1은 실선·황색선 방향의 자동 차로변경 시작을 보류합니다. 2는 운전자 요청에도 적용합니다. 기존 CCNC 차선 확인은 별도로 유지합니다. |
| `AtcLaneChangeTime` | 8초 | 유효한 차로 안내로 분기점까지 건너야 할 차로 수를 알 수 있을 때 준비 거리를 계산합니다. 전체 차로 수만으로 현재 차로를 정하지 않습니다. |
| `AtcGapSeek` | 0 | 1은 ATC가 사각지대 차량 때문에 대기할 때 속도를 낮추는 실험 기능입니다. |

- `nooInput`은 내비나 인식 정보가 있을 때 5Hz로 남기는 비교용 입력입니다. 외부 인식기 값은 모델에 보낼 때 제외합니다. `nooAux`는 보조 출력 17개가 있는 모델에서만 생성합니다. `nooStop.enabled=false`일 때는 `active=true`여도 정지 명령으로 쓰지 않습니다.
- 콤마와 씩씩비전의 NOO 표시는 지도 사용 가능, 목적지 대기, 지도 누락을 나타냅니다. 이 표시로 실제 경로 추종이나 신호 정지 작동 여부를 판단할 수 없습니다.
- Rust 조향 지연 추정기(`lagd`)는 `main`과 동일하게 완화 후 목표 곡률(`desiredCurvature`)을 사용하며 `LiveDelay`에 직접 저장합니다. 완화 전 기준 캐시(`fromControlsTarget=true`)는 호환되지 않아 복원 시 삭제합니다. 센서 시험 구성을 포함해 메시지 정의가 바뀌었으므로 실행 파일을 함께 다시 빌드해야 합니다.
- EV4의 조향각 한도 ±175°, 전용 추월·복귀, CCNC 인식과 젯슨 전송 규약을 유지합니다. 이 변경은 실차 주행 검증을 거치지 않았습니다.

## 전환 범위

기준은 이 개발 브랜치의 매니저에 등록된 서비스 65개입니다. 하드웨어와 설정에 따라 서로 다른 서비스가 실행됩니다. 소스 줄 수나 실제 주행 시 CPU 사용률을 나타내는 수치는 아닙니다.

| 확인한 내용 | 결과 |
| --- | --- |
| Python 매니저가 선택할 수 있는 Rust 서비스 | 진단 3개, 자세 추정 포함 5개, 보정·차량 특성·지연 추정 포함 8개 또는 센서 시험용 11개 |
| Rust 매니저 후보에 실행 파일이 연결된 서비스 | 65개 모두 연결 |
| ARM64 호스트에서 실행 파일과 필요한 자료의 사전 검사 통과 | Cargo 빌드 결과만으로 53개, 별도 `runtime` 묶음에서 65개 전부 |
| Python과 Rust 매니저의 서비스 실행 판단 비교 | 기기·설정 20개 조합에서 각 96회, 총 122,880건 일치 |

[비교 도구](tools/ssikssik_manager.py)는 기기 상태와 설정을 모의로 넣어 순서와 실행 조건을 대조합니다. GPS 선택과 bt2 대기 시간도 포함합니다. 실제 기기 부팅과 각 서비스의 전체 기능은 별도 검증이 필요합니다.

### 젯링크와 웹 설정

- Rust 매니저 후보는 젯링크 설정과 USB 장치를 확인합니다. 외장 GPU의 실행 모드와 복구 모드를 구분해 포트 중복 사용을 막습니다. 현재 모델과 다음 주행 예약은 별도로 저장합니다. 같은 부팅에서 주행 중 매니저나 USB 연결이 다시 시작돼도 예약 모델로 바꾸지 않습니다.
- [기본 모델 목록](crates/ssikssik/src/models.json)은 Python의 이름·SHA-256·바이트 수만 포함합니다. 목록을 바꾸면 `python3 rust/tools/ssikssik_catalog.py`로 다시 만들고 `--check`로 대조합니다. 43개 모델 각각에 대해 주차 중 요청의 식별값과 크기, 주행 중 다른 모델을 준비하지 않는 동작을 모의 통신으로 확인했습니다. 이 시험은 엔진 준비 완료 응답 전에 끝납니다. N16의 별도 시험도 실제 젯슨의 절전 복귀나 추론을 보장하지 않습니다.
- Rust 웹 라이브러리에 모델 목록·활성 모델·예약·USB 설정·주차 중 준비 진행률을 연결했습니다. Wi-Fi 공유는 기기 승인을 처리하는 기존 Python 경로에만 남겼습니다. Rust 클라이언트는 상대가 구형 Wi-Fi 기능을 알리더라도 Wi-Fi 정보를 자동으로 보내지 않습니다.
- `python3 rust/tools/ssikssik_web_audit.py`로 Python 웹 API 등록 코드와 Rust 서버의 경로 문자열을 비교합니다. 고정된 메서드·경로 103쌍 중 83쌍은 경로 문자열이 있고, 11쌍은 분리된 주소 조각이 있습니다. Wi-Fi 공유, 모델 재검증, 영상 공유·업로드에 해당하는 9쌍은 대응 후보가 없습니다. 경로 변수가 있는 28쌍과 동적으로 만든 경로는 별도 검토가 필요합니다. 문자열 비교로 HTTP 동작이나 권한 검사를 확인할 수는 없습니다.
- 웹 화면이 참조하는 `orin_*` 필드 8개 중 `orin_server`는 Rust 응답에 없습니다. 콤마 4 화면의 주차·정차 유지 타이머도 Rust 화면과의 동등성을 확인하지 못했습니다. 기본 웹 서버와 기기 화면을 유지합니다.

### 블루투스 OS 설치 관리·순정 내비 차선 인식·OBD 동글

| 서비스 | Rust 실행 파일 | 확인한 범위 |
| --- | --- | --- |
| `ssikssik_bt2` | [ssikssik-bt2](crates/ssikssik-services/src/bt2/main.rs) | 콤마 4 AGNOS 20.8 전용입니다. 주차 상태와 전압, CAN 수신 변화, 두 슬롯의 부트로더와 복귀 이미지를 확인합니다. 비활성 슬롯의 `boot`와 `system`만 기록하고 전체를 다시 읽어 검증합니다. 활성화 시도 전에 재설치 방지 표시를 저장합니다. 자동 재부팅은 하지 않습니다. |
| `ccnc_lane_type` | [ssikssik-ccnc-lane-type](crates/ssikssik-services/src/lane/main.rs) | 전방 카메라 영상과 `modelV2`를 맞춰 StripNet v4로 차선 종류와 색상을 인식합니다. 5·10·20 Hz 설정, 차로변경 중 추적 초기화와 종류·색상별 0.5초 만료를 적용해 `customReservedRawData2`에 발행합니다. |
| `obdd` | [ssikssik-obdd](crates/ssikssik-services/src/obd/main.rs) | 주행 중 설정된 동글만 BlueZ BLE 또는 페어링된 SPP로 연결합니다. 전기차와 내연기관의 폴링을 구분하고 `obdData`와 기존 웹 진단 파일을 갱신합니다. 고장코드 삭제 요청은 유효 기한과 최신 P단 정차 상태를 전송 직전에도 확인하며 재전송하지 않습니다. |

`peripherals-test`는 임시 설정과 별도 메시지 공간에서 세 실행 파일을 시작합니다. OS 자동 설치가 보류되는지, OBD 대기 상태가 수신되는지, 합성 카메라와 모델 입력에서 차선 메시지가 나오는지, 설정 해제 후 종료되는지 확인합니다. OS 이미지 검증에는 임시 파일을, 진단 요청에는 모의 동글을 사용합니다. 분리된 메시지 공간이나 모의 실행에서는 OS 변경과 실제 동글 연결을 차단합니다.

ARM64에서 합성 영상의 좌우 모델 입력을 Python과 바이트 단위로 대조했습니다. 별도 비교에서는 가상 인식 결과 4,800프레임의 차선 종류·색상과 각 판정 이후 경과 시간, 저장소의 아이오닉 5 응답 13개에서 해석한 40개 항목이 일치했습니다. 실제 슬롯 전환, 동글 통신, 계기판 표시와 주행은 검증하지 않았습니다.

### Rust 전용 구성의 차선 표시와 차로변경

HDA1 CCNC 차량에서 `CcncLaneTypeDetection`이 1·2·3일 때만 [차선 메시지](crates/ssikssik/src/lane_input.rs)를 사용합니다. 순정 카메라가 색상을 제공하는 쪽은 그 정보를 우선합니다.

- [계기판](crates/card/src/brands/hyundai/cluster_hud.rs)은 처음 색상을 확인하기 전까지 차선을 숨깁니다. 흰색 점선은 차로변경 가능 여부에 따라 흰색이나 녹색 점선으로, 황색선은 주황색으로 표시합니다. 주행 중에는 종류와 색상을 각각 5초까지 유지하고, 저속이나 차로변경 중에는 마지막 표시를 유지합니다. 차선 이탈과 사각지대 경고는 그대로 표시합니다.
- [차로변경 판단](crates/desire/src/helper.rs)은 `LaneLineCheck=0`일 때 인식한 황색선 쪽으로 새 변경을 시작하지 않습니다. ATC가 새 차로를 감지하거나 방향지시등과 안내 방향이 일치해도 같은 조건을 적용합니다. 5초 안에 방향지시등이 켜지거나 변경 대기 상태가 되면 차단을 유지합니다. 흰색선을 다시 확인하거나 차선을 넘으면 이전 황색선 기록을 지웁니다. 표시용 점선·실선은 변경 시작 신호로 쓰지 않습니다.

### Rust 웹 OBD 진단기

기존 **도구 › OBD 진단기** 화면과 [Rust 웹 서버](crates/ssikssik-server/src/obd/mod.rs)를 연결했습니다. 동글 통신은 `obdd`가 담당합니다. 서버와 동글은 [같은 요청 규칙](crates/ssikssik/src/obd.rs)을 적용합니다.

| 경로 | 처리 |
| --- | --- |
| `GET /api/obd/live?watch=7E4` | 5초 이내의 상태와 선택한 ECU의 데이터를 반환합니다. `watch` 없이 조회하면 추가 수집을 종료합니다. |
| `POST /api/obd/request` | ECU 한 곳에 데이터·고장코드·OBD 표준 조회만 요청합니다. |
| `POST /api/obd/clear` | 화면에서 두 번 확인한 뒤 서버가 P단 정차 여부를 확인합니다. 고장코드가 있으면 원문과 목록을 `/data/media/0/obd_diag`에 저장하고 정차 여부를 다시 확인합니다. 읽기나 백업이 실패하면 삭제 요청을 보내지 않습니다. |

ARM64에서 Python 기준과 계기판 표시 8,000건, OBD 응답 해석 2,348건과 ECU 목록을 대조했습니다. 임시 디렉터리와 모의 동글로 웹 요청부터 백업과 응답까지 확인했습니다. 아래의 `runtime` 묶음에 웹 서버용 Brotli와 웹 화면 자료를 포함합니다.

## ARM64 Linux에서 빌드

Ubuntu 24.04 ARM64 기준으로 Python 3, Git, curl, zstd, GNU tar, GCC와 G++ 13, CMake, pkg-config, flock, LLVM과 libclang 18이 필요합니다. 저장소 루트에서 실행합니다.

```bash
rust/tools/ssikssik_build.sh services
sha256sum -c rust/bin/ssikssik-services.sha256
```

첫 빌드에서 고정한 두 SDK 파일을 받아 SHA-256을 대조합니다. 이미 받은 파일은 `device-inputs/sdk.tar.zst.000`과 `device-inputs/sdk.tar.zst.001`에 둘 수 있습니다. 기본 캐시는 `~/.cache/ssikssik-rust`입니다. `OPENPILOT_BUILD_STORE`로 위치를 바꿀 수 있습니다. Cargo는 SDK의 Rust 1.94와 잠금 파일을 사용해 오프라인으로 컴파일합니다.

- `services`는 진단 서비스 3개를 빌드합니다.
- `pose`는 `rust/bin/pose`에 진단 3개와 센서 수집, 자세 추정 및 자식 프로세스 실행 도구를 빌드합니다. `sha256sum -c rust/bin/pose/ssikssik-services.sha256`으로 확인합니다.
- `estimators`는 `rust/bin/estimators`에 8개 서비스와 자식 프로세스 실행 도구를 빌드합니다. `sha256sum -c rust/bin/estimators/ssikssik-services.sha256`으로 확인합니다.
- `sensors`는 `rust/bin/sensors`에 진단 3개와 센서 8개, 자식 프로세스 실행 도구를 따로 준비합니다. 센서는 `sensord`, `qcomgpsd`, `ubloxd`, `pigeond`, `locationd`, `calibrationd`, `paramsd`, `lagd`입니다.
- `sensor-compare`는 센서 결과 비교 도구만 빌드하고 실행 파일 경로를 출력합니다. 서비스 실행 폴더에는 복사하지 않습니다.
- `peripherals`는 블루투스 OS 설치 관리, 순정 내비 차선 인식, OBD 동글의 실행 파일을 빌드하고 경로를 출력합니다. 콤마의 실행 구성을 바꾸지 않습니다.
- `obd`, `ccnc`, `xiaoge`는 기존 Python 매니저가 각각 선택할 수 있는 추가 묶음을 만듭니다.
- `offline`은 내비 수신, 리모컨, 메시지 브리지, 로그 저장, WebRTC, 웹캠을 별도 폴더에 빌드합니다. `offline-test`는 차량과 분리된 ARM64 Linux에서 관련 Rust 시험을 실행합니다.
- `peripherals-test`는 세 서비스의 단위 시험과 격리 실행 시험, Xiaoge의 모델 추론 및 오류 복구 시험을 수행합니다. 카메라 입력에는 Linux 공유 메모리를 사용합니다.
- `all`은 [전체 빌드 목록](ci/runtime/build-args.json)을 컴파일합니다. 실행 폴더에 복사하는 것은 같은 진단 서비스 3개뿐입니다.
- `runtime cd210`, `runtime cheddar`, `runtime dtr6`는 첫 부팅에 사용할 내부 모델을 명시해 아래의 전체 Rust 시험 묶음을 만듭니다. 현재 사용 중인 실행 폴더를 변경하지 않습니다.
- `test`는 진단 서비스, EV4, 젯링크와 주행 판단 관련 라이브러리 및 위 세 실행 파일의 단위 시험을 수행합니다.
- `verify`는 ARM64 실행 파일 93개와 매니저·제어 비교 도구를 빌드하고 서비스 실행 조건 및 라이브러리 테스트를 검사합니다. 선택된 실행 폴더는 변경하지 않습니다. eGPU 시험용 JSON 파일 12개는 [체크섬](ci/runtime/egpu-test.sha256)으로 확인합니다. 로컬 `device-inputs/usbgpu-models` 디렉터리가 없으면 고정된 원본에서 해당 파일만 받습니다. 모델 내보내기 시험을 위해 `TMPDIR`에 25 GiB보다 넉넉한 여유 공간이 필요합니다.
- `replay`는 EV4 차로변경 비교용 `desire_replay` 실행 파일 경로를 출력합니다.

빌드 도구는 OS·판다·CPU 설정을 변경하지 않습니다. 실행 파일과 SDK는 Git에 포함하지 않습니다. 원본의 `device_build.sh`는 이 브랜치의 빌드 경로에서 사용하지 않습니다.

### Git 업데이트 후 Rust 서비스 교체

콤마 4의 Git 설치본에서 `SSIKSSIK_RUST`로 사용 중인 서비스 묶음만 갱신합니다. 처음 이 기능이 들어 있는 커밋을 받은 뒤에는 새 매니저가 한 번 시작돼야 합니다. 이후 터미널의 `git pull`과 웹 업데이트 모두 매니저가 확인하는 Git 커밋을 기준으로 처리합니다. 별도 Git 훅을 설치할 필요가 없습니다.

1. 시동·제어가 꺼져 있고 판다와 기기 상태가 유효하며 온도가 정상인 상태가 10초간 유지되면 백그라운드 작업을 시작합니다. 시동이 켜지거나 상태가 오래되거나 커밋이 바뀌면 빌드 프로세스 그룹을 종료합니다. 빌드 실패 시 기존 파일을 유지하고 다시 시도합니다.
2. 마지막으로 반영한 커밋과 새 커밋 사이에서 변경된 패키지와 역방향 의존 관계를 계산합니다. 예를 들어 `soundd`만 바뀌면 `guidance`에서 알림음만 빌드합니다. 공통 메시지 정의·도구 체인 변경이나 기준 기록이 없는 첫 설치에는 여러 모듈 또는 설치된 전체 묶음을 다시 빌드할 수 있습니다.
3. 캐시를 재사용해 별도 폴더에 빌드합니다. 변경하지 않은 파일은 하드 링크로 유지합니다. 기존 매니저의 실행 파일 형식, SHA-256, 메시지 정의, 승인된 묶음 해시와 공유 라이브러리 검사를 통과해야 `rust/.pull/pending/ready.json`이 만들어집니다. 해시가 고정된 서비스는 릴리스 검증 후 저장소의 승인값도 함께 갱신해야 합니다. 기기가 새 승인값을 임의로 만들지 않습니다.
4. **다음 매니저 기동 시** 시작 잠금을 잡은 상태에서 커밋과 패키지를 재검사합니다. `rust/bin`을 한 번에 교환하고 활성화 검사에 실패하면 즉시 원복합니다. 성공 시 직전 실행 파일은 `rust/.pull/previous/rust/bin`에 남깁니다. 자동 빌드는 재부팅을 요청하지 않습니다. 이미 켜 둔 웹 자동 재부팅 기능은 기존 설정을 따릅니다.

첫 빌드에는 네트워크와 여유 공간 6 GiB 이상이 필요합니다. SDK와 필요한 Ubuntu ARM64 도구는 SHA-256을 확인하고 `rust/.pull/store`에만 풉니다. 시스템 패키지를 설치하지 않습니다. 빌드 결과는 `rust/.pull/target`, 반영한 커밋과 묶음 해시는 `rust/.pull/last.json`에 저장합니다. 로그에서 `Rust:`와 `Rust update deferred`를 확인하세요.

이미 실행 중인 서비스는 그대로 유지합니다. 새 소스와 기존 실행 파일의 메시지 정의가 맞지 않으면 매니저는 해당 서비스의 원래 구현을 사용합니다. Git 없는 독립 패키지와 별도 시험용 실행 파일은 이 갱신 경로에 포함되지 않습니다. 주행 모델, 차량 제어, 판다와 OS는 이 기능으로 Rust 전환하거나 설치하지 않습니다.

### 전체 Rust 기동용 파일 준비

차량에서 분리한 Ubuntu 24.04 ARM64 호스트에서 실행합니다. Python 3.12, ARM64용 `libx264-164`(Ubuntu 24.04의 `2:0.164.3108+git31e19f9-1`), SCons, `arm-none-eabi-gcc`와 binutils, newlib 헤더, PyCryptodome이 추가로 필요합니다. 운전자 감시와 DTR6 모델을 처음 변환할 때는 저장소의 Python 의존성 및 tinygrad, 호스트 LLVM과 AGNOS에서 가져온 `libllvm-qcom.so`를 사용합니다. `QCOM_LIBRARY`에 해당 파일 경로를 지정하세요. [오프라인 컴파일러](crates/model-runtime/src/qcom_compiler.rs)가 사용 전에 SHA-256을 검사합니다.

```bash
rust/tools/ssikssik_build.sh runtime cd210
# 콤마 4에서 내보낸 전용 그래프가 있을 때
SSIKSSIK_SCARAB_DIR=/path/to/scarab rust/tools/ssikssik_build.sh runtime scarab
```

마지막 줄에 출력되는 디렉터리가 검사에 통과한 묶음입니다. 웹 서버는 이 묶음 안에 압축 캐시를 생성하지 않고 원본 파일을 제공합니다. 기본 위치는 `$OPENPILOT_BUILD_STORE/target/ssikssik-runtimes/`이며 `CARGO_TARGET_DIR`을 지정하면 그 아래에 만듭니다. 현재 저장소의 `rust/bin`, 판다 빌드 폴더, 기기 설정은 그대로 둡니다. 설치나 자동 기동 단계는 없습니다. [독립 Rust 실행기](crates/runtime-launcher/src/bootstrap/system.rs)는 기기에서 콤마 4와 정확히 `20.8`인 AGNOS 버전을 요구합니다. 기존 Python 매니저의 bt1·bt2 호환 조건은 그대로입니다.

| 구성 | 준비 및 확인 방법 |
| --- | --- |
| 실행 파일과 라이브러리 | 이 브랜치에서 빌드한 93개 실행 파일, FFmpeg·FFprobe·OpenSSL, Brotli·GEOS와 공유 라이브러리를 묶습니다. 콤마 4에 없는 libx264와 저작권 안내는 해시를 검증해 포함합니다. SDK 없이 의존성을 확인하고 수치 계산 라이브러리 4개와 조향·가감속 솔버를 불러옵니다. |
| 모델 | CD210과 Cheddar는 고정한 배포본을 사용합니다. Scarab은 콤마 4에서 내보낸 전용 그래프를 해시로 고정해 사용합니다. 운전자 감시와 DTR6, K-model Nav는 배포본의 원본 모델이 달라 저장소의 ONNX에서 콤마 4 해상도용으로 다시 만듭니다. [기존 주행 모델 변환기](tools/ssikssik_model_contracts.py)와 `modeld --check`를 사용합니다. |
| 차량별 자료 | 현재 브랜치의 DBC와 토크 자료를 반영합니다. 판다 펌웨어 4개와 부트스텁 2개는 임시 폴더에서 이 브랜치의 안전 코드로 개발용 빌드를 하고 파일에 들어간 버전을 확인합니다. |
| 웹·화면·차선 인식 | 저장소의 웹 파일, 글꼴, 아이콘, 음향, 계기판 자료, 차선 인식 및 Xiaoge 모델과 OS 검사에 필요한 JSON을 포함합니다. |

[입력 파일 13개](ci/runtime/ssikssik-assets.sha256)는 `device-inputs` 또는 `SSIKSSIK_RUNTIME_INPUTS` 경로에서 찾고, 없으면 고정된 커밋에서 받아 캐시에 보관합니다. 미리 만든 `driver-models`, `driving-models-dtr6`, `driving-models-k-model`도 같은 입력 폴더에 둘 수 있습니다. 지정한 인덱스 해시와 저장소의 ONNX가 일치해야 합니다. [빌드 도구](tools/ssikssik_runtime.py)는 검사에 실패한 묶음을 결과 폴더로 옮기지 않습니다.

독립 Rust 매니저는 이 묶음에만 있는 `ssikssik-internal-model.json`을 처음 선택할 때 사용합니다. 같은 부팅에서 이미 확정한 모델, 다음 부팅에 사용하도록 저장한 모델, 빌드할 때 지정한 모델 순으로 확인합니다. K-model Nav는 첫 선택을 확정하기 전에 `openpilot-driving-modeld --check`로 모델과 가중치, 커널을 확인합니다. K-model Nav가 이 검사에 실패하거나 선택한 모델이 패키지에 없으면 검증을 통과한 CD210을 해당 부팅에만 사용합니다. 패키지에 있는 모델을 실행 단계에서 불러오지 못하면 `openpilot-driving-modeld`가 CD210으로 전환합니다. CD210도 실패하거나 선택 파일이 손상되면 시작을 중단합니다. 이 경우를 빼면 부팅 중 확정한 모델을 바꾸지 않습니다. K-model Nav의 콤마 4용 파일은 [고정한 해시](ci/runtime/ssikssik-k-model.sha256)로 검증합니다. Scarab을 쓸 때는 [콤마 4 전용 변환 도구](tools/ssikssik_scarab.py)로 만든 디렉터리를 지정합니다. 기본값은 입력 폴더 아래의 `scarab`입니다. `SSIKSSIK_SCARAB_DIR`을 지정하거나 입력 폴더에 `scarab` 디렉터리가 있으면 다른 모델을 기본값으로 빌드해도 같이 들어갑니다. 배포 패키지(`release-pack`)는 [고정한 해시](ci/runtime/ssikssik-scarab.sha256)의 `runtime-scarab-v1` 압축 파일을 받아 항상 Scarab을 포함하고, 기본 내부 모델도 Scarab으로 정합니다. 패키지에는 해시가 일치하는 그래프와 가중치, 커널 87개만 복사합니다. 공통 변환본은 허용하지 않습니다.

### 콤마 4 글꼴과 화면 진단

빌드용 Python에서 `comma-deps-raylib==6.0.0.1.post103`, `fonttools==4.65.0`, `Pillow==12.3.0`으로 아래처럼 생성합니다. C4 화면은 `WantedSans-SemiBold`/`WantedSans-KR-SemiBold`(`Pretendard-SemiBold` 보충 글리프 포함)와 `unifont`를 사용하고, `BIG=1` 화면은 `Inter`/`KaiGenGothicKR-Bold`를 유지합니다. 입력 폴더로 옮길 때는 생성한 파일 16개를 함께 옮깁니다.

```bash
python3 rust/tools/ssikssik_fonts.py /tmp/ssikssik-font-atlas
SSIKSSIK_FONT_ATLAS_DIR=/tmp/ssikssik-font-atlas rust/tools/ssikssik_build.sh runtime cd210
```

입력 폴더의 `font-atlas`도 자동으로 인식합니다. [저장소 해시](ci/runtime/ssikssik-fonts.sha256)와 다르거나 일부 파일만 있으면 빌드를 중단합니다. 글꼴 묶음을 지정하지 않았고 기본 디렉터리도 없을 때만 원본 글꼴을 그대로 씁니다. 번역이나 원본 글꼴을 바꾸면 다시 생성한 뒤 글리프와 실제 표시를 점검하고 해시를 갱신합니다.

[화면 진단 도구](tools/ssikssik_panel.py)는 콤마에서 읽기 전용으로 동작합니다. `bl_power`는 패널 전원, `brightness`는 요청값, `actual_brightness`는 드라이버가 반환한 값입니다. 요청값이 양수여도 반환값이 0일 수 있습니다. 디버그 파일을 읽을 수 있을 때만 프레임 증가량을 계산합니다. `leprop` 연결 경고와 화면 출력 실패는 따로 확인합니다.

[단독전원 시험 결과와 실차 확인 범위](c4-bench-20261215.md)

[EV4 실차 전 16항목 점검과 최종 출력 차이](c4-preflight-20261215.md)

[독립 실행기의 젯링크 비교 절차](crates/drivingd/README.md)는 모델 전환과 N16 전송 데이터를 Python과 대조합니다. 기존 Python 매니저에 연결된 전용 실행기와 독립 실행기는 각각 별도로 검증해야 합니다.

[기동 스크립트](tools/ssikssik_launch.sh)는 독립 패키지의 `launch_openpilot.sh`와 `launch_chffrplus.sh` 두 이름으로 제공됩니다. 두 파일 모두 `--check-services`를 지정하면 파일과 기동 조건만 검사하고 종료합니다. 인자 없이 기동하려면 독립 패키지에서 `SSIKSSIK_RUST=full`을 명시해야 합니다. 기존 저장소의 Python 매니저에는 이 모드가 없습니다. 두 구성을 섞거나 동시에 실행하지 마세요.

Git 이력이 없는 독립 패키지에서는 `build.json`에 기록된 커밋 시각을 사용합니다. 실행기는 파일 목록과 SHA-256, 커밋과 시각 형식을 먼저 확인합니다. 기동 전 검사로는 시스템 시각을 변경하지 않습니다. 실제 AGNOS 기동 시에는 기존처럼 시계가 커밋보다 뒤처졌을 때만 시간을 앞으로 맞춥니다.

다시 검사할 때는 `package`에 위의 결과 디렉터리를 지정합니다. 첫 명령은 매니저의 서비스 검사만 실행합니다. 마지막 명령은 차량과 분리한 빌드 호스트에서 사용합니다. `--check-web`은 로컬 주소에 웹 서버를 잠시 띄워 화면·주행 스크립트·설정·OBD 대기 상태를 조회한 뒤 종료합니다. 이 옵션을 빼면 웹 서버도 시작하지 않습니다.

```bash
"$package/launch_openpilot.sh" --check-services
store=${OPENPILOT_BUILD_STORE:-"$HOME/.cache/ssikssik-rust"}
release="${CARGO_TARGET_DIR:-$store/target}/aarch64-unknown-linux-gnu/release"
python3 rust/tools/ssikssik_runtime.py "$release" --check "$package" --check-web
```

## 선택 조건과 복귀

매니저 시작 시 `SSIKSSIK_RUST=1`이면 진단 3개, `SSIKSSIK_RUST=pose`이면 5개, `SSIKSSIK_RUST=estimators`이면 8개, `SSIKSSIK_RUST=sensors`이면 별도 시험 묶음 11개를 검사합니다. 환경 변수를 지정하지 않으면 기존 동작을 유지합니다. 콤마 4, ARM64 Linux, AGNOS 20.8 또는 씩씩파일럿 bt1·bt2와 빌드 메타데이터가 필요합니다. 매니저는 실행 파일 형식·실행 권한·체크섬과 cereal 메시지 및 서비스 정의를 검사합니다. 이 체크섬은 파일 변경 감지용입니다. 신뢰할 수 있는 소스에서 직접 빌드한 파일만 사용하세요.

bt2의 `estimators` 구성에서는 추가로 `ubloxd` 실행 파일과 메시지 정의 5개의 해시를 확인합니다. 검증한 두 버전의 메시지 정의 중 하나와 일치하고 실행 파일도 일치하면 GPS 해석기까지 9개를 선택합니다. 이 추가 검사만 실패하면 기존 8개를 유지합니다. 추가 묶음이 없으면 GPS 수신기 전원과 직렬 포트는 기존 프로세스가 담당합니다.

### 콤마 4 추가 서비스

`bash rust/tools/ssikssik_build.sh support`는 별도 경로 `rust/bin/support`에 실행 파일 8개와 자식 프로세스 실행 도구를 만듭니다. 빌드 후 저장소 루트에서 `sha256sum -c rust/bin/support/ssikssik-services.sha256`으로 확인합니다. 실행 여부는 기존 `estimators` 구성에서 결정됩니다. `SSIKSSIK_RUST=support`는 유효한 모드가 아닙니다.

- 기존 9개가 모두 선택되고, 검증한 목록 파일의 SHA-256과 각 실행 파일·메시지 정의가 모두 일치할 때만 8개를 추가합니다. 새 빌드의 해시가 다르면 비교 검증 후 `rust_runtime.py`의 `SUPPORT_MANIFEST_SHA256`을 갱신해야 합니다.
- 대기 중에는 `timed`, `deleter`, `cweb_push`, `tombstoned`가 추가됩니다. `journald`, `feedbackd`, `micd`, `pigeond`는 매니저의 기존 주행·차량·GPS 조건을 따릅니다. `pigeond`와 `tombstoned`는 같은 폴더의 실행 도구를 사용합니다.
- 매니저는 `deleter --whole-segments`로 Python의 구간 단위 보관 정책을 유지합니다. 잠긴 구간을 건너뛰고, 북마크와 앞 두 구간을 후순위로 둡니다. 별도로 실행하는 Rust 매니저의 기본 보관 정책은 그대로입니다.
- 추가 묶음만 누락되거나 검사에 실패하면 해당 8개는 기존 Python 경로로 시작합니다. 이전 구성으로 돌아가려면 정차·시동 OFF 상태에서 `rust/bin/support`만 설치 경로 밖으로 옮기고 매니저를 다시 시작합니다. 실행 중에는 자동으로 교체하지 않습니다.

필수 파일이 하나라도 검사에 실패하면 해당 묶음 전체가 Python으로 시작합니다. 묶음별로 설치 경로가 달라 서로 덮어쓰지 않습니다. 실행 중 자동 교체는 하지 않습니다. 회귀 시험은 차량과 분리한 환경에서 진행하세요. `pose`에서 진단 전용 구성으로 돌아가려면 기존 진단 묶음을 확인하고 시작 설정을 `SSIKSSIK_RUST=1`로 변경한 뒤 매니저를 다시 시작합니다.

`pose`에서도 대기 중에는 로그와 통계만 실행합니다. 센서 수집과 자세 추정, 프로세스 수집은 기존 매니저의 주행 세션 조건을 따릅니다. 자세 추정은 Python과 동일하게 20 Hz 기준 관측 오류 10회와 10초 복구 기준을 사용합니다. 같은 입력의 재생 시험과 분리 상태의 센서 시험으로 도로 주행 성능까지 확인할 수는 없습니다.

### 콤마 4 내비 안내와 알림음

`bash rust/tools/ssikssik_build.sh guidance`로 빌드한 뒤 저장소 루트에서 `sha256sum -c rust/bin/guidance/ssikssik-services.sha256`으로 확인합니다. 기존 `estimators` 설정을 사용합니다. 새 묶음의 해시는 검증 후에만 `GUIDANCE_MANIFEST_SHA256`에 반영합니다.

- 기존 17개가 선택되고 목록과 두 실행 파일, 메시지 정의가 일치해야 두 서비스를 함께 전환합니다. 이 묶음만 누락되거나 손상되면 기존 17개를 유지하고 두 서비스는 Python으로 시작합니다. 재시작 전에는 실행 파일을 교체하지 않습니다.
- 두 서비스는 기존 매니저의 시작 조건을 따릅니다. `navd`는 외부 내비가 안내를 맡으면 중복 안내를 멈춥니다. `soundd`는 재생이 끝나면 바뀐 음원만 다시 읽습니다.
- 모의 경로와 가상 오디오 출력으로 확인한 범위에는 실제 도로 안내와 스피커 출력이 포함되지 않습니다.

### 콤마 4의 OBD 동글, 차선 인식과 데이터 공유

AGNOS 20.8-ssikssik-bt2에서 기존 `SSIKSSIK_RUST=estimators`와 `support`, `guidance`까지 19개가 선택돼야 추가 묶음을 검사합니다. 아래 세 묶음까지 더하면 매니저가 22개를 선택할 수 있습니다. 동시에 실행되는 수는 차종, 주행 상태, 설정에 따라 달라집니다.

| 빌드 이름 | 서비스 | 기존 시작 조건 |
| --- | --- | --- |
| `obd` | `obdd` | 주행 세션에서 `ObdBleDongle`이 켜진 경우에만 동글을 사용합니다. |
| `ccnc` | `ccnc_lane_type` | 주행 세션에서 HDA1 CCNC 대상 차종이고 `CcncLaneTypeDetection`이 1·2·3일 때 각각 5·10·20 Hz로 동작합니다. |
| `xiaoge` | `xiaoge_data` | `ShareData`가 켜져 있고 현재 주행 세션의 시작 상태 검사를 통과해야 합니다. |

ARM64 Linux 빌드 환경에서 필요한 묶음만 선택해 빌드할 수 있습니다. 아래 명령은 차량에 설치하거나 기능을 켜지 않습니다.

```bash
set -e
for bundle in obd ccnc xiaoge; do
  bash rust/tools/ssikssik_build.sh "$bundle"
  sha256sum -c "rust/bin/$bundle/ssikssik-services.sha256"
done
bash rust/tools/ssikssik_build.sh peripherals-test
```

매니저는 기동 시 각 목록의 SHA-256을 [검증한 값](../openpilot/system/manager/rust_runtime.py)과 대조하고 실행 파일과 메시지 정의를 검사합니다. 두 영상 서비스는 저장소의 모델과 부속 파일, 각 묶음의 OpenCV 라이브러리 3개도 검사합니다. 빌드 경로나 도구가 달라 목록 해시가 바뀌면 재검증이 필요합니다. 검사를 통과하지 못한 서비스만 Python으로 유지합니다. 실행 도중 프로세스를 자동으로 바꾸지 않습니다.

ARM64 격리 시험에서 묶음별 누락과 손상, 시작과 종료, Xiaoge의 TCP 연속 응답과 웹 설정·상태 조회를 확인했습니다. 실제 동글·ECU 통신과 차량 카메라를 사용한 주행 중 동작은 별도 검증이 필요합니다. 차로변경 판단과 조향·가감속, 블루투스 OS 설치 절차는 그대로 유지합니다.

### 외부 내비 수신, 리모컨, 영상과 로그

기존 19개 구성이 검증되면 [추가 묶음](../openpilot/system/manager/rust_offline.py)을 각각 확인합니다. OBD·CCNC·Xiaoge 설치 여부와 무관합니다. 6개 묶음을 모두 추가하면 기존 19개에서 26개로 늘어납니다. 앞의 세 기능까지 포함한 29개는 Python 54개 중 27개와 기존 C++ 서비스 2개입니다. 이 숫자는 코드 이식률이나 실제 실행 중인 프로세스 수를 나타내지 않습니다.

| 폴더 | 서비스 | 기존 실행 조건과 확인한 동작 |
| --- | --- | --- |
| `receiver` | `ssikssik_navi` | 상시 실행합니다. 외부 내비의 28개 항목 협상과 차량 정보 수신, 연결 종료 후 새 세션을 확인했습니다. 잘못된 지도 설정은 기본값으로 복구합니다. |
| `buttons` | `ssikssik_bluetooth` | 콤마에서 상시 실행합니다. 리모컨 입력 처리, 일반·빠른 비상등 설정과 기록 분리, 중지 처리를 확인했습니다. OS 설치 절차는 유지합니다. |
| `recording` | `loggerd` | 기존 기록 조건과 실행 폴더를 유지합니다. 합성 영상을 넣어 구간 교체 후 각 구간의 `rlog.zst`, `qlog.zst`, `qcamera.ts`를 읽었습니다. |
| `webrtc` | `ssikssik_webrtcd`, `webrtcd` | 차량에서는 Vision 설정을 따르고 비차량 모드에서는 일반 서비스를 실행합니다. 두 서비스의 로컬 H.264 수신·재연결과 Vision 중복 접속 거절을 확인했습니다. |
| `ipc` | `bridge` | 비차량 모드에서만 실행합니다. 합성 영상이 메시지 큐에서 ZMQ로 전달되는지 확인했습니다. |
| `webcam` | `webcamerad` | `USE_WEBCAM`을 지정한 환경에서만 기존 시작 조건을 따릅니다. 공유 메모리로 가상 카메라 3대의 프레임을 확인했습니다. 기본 카메라에는 영향이 없습니다. |

각 묶음의 실행 파일, 메시지 정의, 필요한 라이브러리의 목록과 SHA-256을 검사합니다. 실패한 묶음만 다음 기동에서 원래 구현을 사용합니다. WebRTC 두 서비스는 한 묶음입니다. 실행 중 장애가 발생했을 때 다른 구현으로 자동 교체하지 않습니다.

Ubuntu 24.04 ARM64 호스트에서 아래 순서로 시험할 수 있습니다. 마지막 통합 시험은 Python 3.12 환경의 aiortc 1.14, websockets 15, requests, pyzmq, zstandard, PyAV를 사용합니다. `offline`은 SDK와 Ubuntu ARM64의 `libx264-164`가 필요합니다. 빌드마다 목록 해시가 달라질 수 있으므로 검증한 값과 다른 결과물을 설치하지 마세요.

```bash
export OPENPILOT_BUILD_STORE="${OPENPILOT_BUILD_STORE:-$HOME/.cache/ssikssik-rust}"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$OPENPILOT_BUILD_STORE/target}"
bash rust/tools/ssikssik_build.sh offline
bash rust/tools/ssikssik_build.sh offline-test
PYTHONPATH=. python3 rust/tools/ssikssik_offline_check.py "$CARGO_TARGET_DIR/aarch64-unknown-linux-gnu/release"
```

기기에서 확인할 항목은 실제 리모컨, 외부 내비 앱, 차량 카메라 인코더와 장시간 로그 보존입니다. 차량과 분리한 호스트의 결과만으로 주행 중 동작을 판단할 수 없습니다.

### 독립 패키지에서 추가로 선택하는 35개

[검사 도구](tools/ssikssik_manager.py)가 아래 35개의 실행 파일, 인자, 작업 폴더와 상주 프로세스 정책을 대조합니다. 인코더 3개는 한 파일을 서로 다른 인자로 실행합니다. 별도 임시 폴더에서 실행 파일 33개를 하나씩 누락시켜 시작이 거부되는지도 확인합니다. 전체 패키지는 모델·수치 계산·신호 인식 자료까지 기동 전에 검사합니다. 필수 항목이 빠지면 다른 구현으로 자동 교체하지 않습니다.

5가지 기기 환경의 기동 판단 122,880건을 Python과 대조합니다. 콤마 4 시나리오에서 63개가 한 번 이상 선택되고 `_pandad`는 별도로 시작하지 않습니다. `pandad`가 자식 프로세스를 관리합니다. 외부 웹 감시를 쓰면 매니저가 웹 서버를 중복 기동하지 않습니다. 블루투스 OS 작업은 기존의 대기·정차 조건을 유지하며 `--check-services`로 설치되지 않습니다.

지도 오류가 발생하면 2·4·8·16·30초 간격으로 재시도합니다. 정상 렌더링 후에는 첫 대기 시간으로 돌아갑니다. 지도 방향 설정이 없거나 잘못된 경우 2번 모드를 사용합니다. 렌더링 주기는 CPU 사용 시간으로 계산하고, 0.5초 이상 걸린 지도는 계속 무효 처리합니다. 로그 삭제는 기존과 같이 구간 단위로 처리합니다.

아래 항목은 후속 검증 범위입니다. 65개 연결 확인만으로 개별 서비스의 기능이 모두 동일하거나 실제 주행에 사용할 수 있다고 판단할 수 없습니다.

| 범위 | 서비스 | 다음 확인 사항 |
| --- | --- | --- |
| 차량 입출력 및 판단 10개 | `card`, `controlsd`, `selfdrived`, `plannerd`, `torqued`, `radarcan`, `radard`, `pandad`, `_pandad`, `ssikssik_man` | 차량 신호, 운전자 개입, 주행 판단 및 제어 결과를 대조합니다. 비활성 항목도 매니저 집계에 포함됩니다. |
| 모델과 카메라 10개 | `modeld`, `dmonitoringmodeld`, `dmonitoringd`, `signalcolord`, `realityviewd`, `camerad`, `encoderd`, `stream_encoderd`, `ssikssik_vision_encoderd`, `jetlinkd` | 실제 카메라와 가속기, USB 연결과 프레임 지연을 확인합니다. |
| 지도·화면·웹 4개 | `mapsd`, `ui`, `ssikssik_cluster`, `ssikssik_server` | 순정 내비와 N16 지도 요청, 누락 분기 발행, 실제 화면·HUD 출력, 외부 웹 감시 프로세스와 전용 API를 대조합니다. |
| 기기·OS·통신 7개 | `hardwared`, `modem`, `qcomgpsd`, `beep`, `updated`, `ssikssik_bt2`, `manage_athenad` | 전원, 모뎀, GPS 수신기, 부저, 업데이트와 복구, 선택적 외부 연결을 확인합니다. |
| 조작·시험 모드 5개 | `joystick`, `joystickd`, `webjoystick`, `maneuversd`, `lateral_maneuversd` | 제어 입력을 만드는 도구입니다. 실제 차량과 분리된 별도 제어 시험 환경에서 확인합니다. |

### EV4 추정기 비교

기본 `estimators` 8개 중 대기 중에는 로그와 통계만 실행합니다. 나머지 6개는 주행 세션에서 시작합니다. 보정값과 추정치는 이후 주행 판단에 쓰입니다. 별도로 보존한 `pose` 묶음이 있다면 시작 설정을 `SSIKSSIK_RUST=pose`로 되돌리고 기기가 차량과 분리된 상태에서 매니저를 다시 시작할 수 있습니다.

`49a15617e4`의 Python과 ARM64 Rust 추정기에 EV4 주행 6회분 174개 구간의 기술 필드를 시간순으로 재생했습니다. 끝부분이 잘린 파일 2개는 읽을 수 있는 메시지까지만 사용했습니다. 각 주행 시작마다 학습값을 초기화했고, 같은 입력 유효 조건을 적용했습니다. 발행 시각을 제외하고 상태와 판정은 정확히 비교하고 실수는 절대·상대 허용 오차 `1e-6`을 사용했습니다.

| 비교 범위 | 결과 |
| --- | --- |
| 카메라 보정 | 205,141건 중 411건에서 소수점 차이가 났습니다. 최대 절대차는 1e-24 미만이고 채택·저장 판정은 모두 같았습니다. |
| 보정 저장과 재시작 | 저장·복원 각 91건과 각도 보정으로 학습을 멈춘 상태의 출력 39,211건이 일치했습니다. |
| 차량 특성 추정 | 205,137건의 메시지 필드가 모두 일치했습니다. |
| 조향 지연 추정 | 41,030건의 출력과 갱신 여부가 일치했습니다. 추정값을 갱신한 사례가 1,944건입니다. |

기록 당시의 프로세스 실행 순서나 저장된 개인별 초기값은 복원하지 않았습니다. GPS 위치 저장, 실제 카메라 추론, 조향·가감속 명령 및 차량 반응은 이 비교에 포함되지 않습니다.

### 센서 묶음의 호스트 시험

차량 장치가 없는 ARM64 Linux 호스트에서 저장소 루트 기준으로 실행합니다. 빌드 메타데이터가 있는 체크아웃이 필요합니다.

```bash
rust/tools/ssikssik_build.sh sensors
sha256sum -c rust/bin/sensors/ssikssik-services.sha256
python3 rust/tools/ssikssik_sensor_probe.py
```

기기 종류만 콤마 4 bt2로 가정하고 실제 파일로 검사합니다. 센서 8개의 실행 인자와 로딩을 확인합니다. 이 중 위치·지연·보정·차량 파라미터·GPS 해석기 5개를 임시 메시지 공간에서 함께 실행해 발행 채널 등록과 SIGINT·SIGTERM 종료를 확인합니다. 실제 센서나 모뎀 데이터의 정확도는 별도 검증이 필요합니다.

### 센서 처리 결과 비교

차량과 분리한 ARM64 Linux 개발 환경에서 실행합니다. 이 브랜치의 Python 모듈과 같은 버전으로 빌드한 cereal·msgq·params, rednose와 위치 추정 모델 `libpose.so`·`libcar.so`가 필요합니다. 비교 프로그램은 임시 폴더에서 합성 입력을 사용하고 실제 센서, 모뎀, 통신 채널을 모의 객체로 대체합니다.

```bash
binary=$(rust/tools/ssikssik_build.sh sensor-compare)
PYTHONPATH="$PWD" python3 rust/tools/ssikssik_sensor_compare.py "$binary"
```

| 서비스 | 비교 항목 | 합성 사례 |
| --- | --- | ---: |
| sensord | 가속도·각속도·온도, 칩 종류, 데이터 준비 상태 | 384 |
| qcomgpsd | 이스케이프 처리, CRC 오류, 위치 보고·무효 처리 | 71 |
| pigeond | 체크섬, 응답 분할, 수락·거부·시간 초과 | 83 |
| ubloxd | NAV-PVT·NAV-SAT 해석, 분할·연속·손상 패킷 | 122 |
| locationd | 센서·카메라 융합, 시간 오류, 보조 센서·이상값 거부 | 367 |
| paramsd | 정차·이동과 조향각 변화, 추정치와 유효 상태 | 480 |
| calibrationd | 저속·회전·불확실한 관측, 보정 완료까지의 상태 | 750 |
| lagd | 신호 길이, 지연 시간, 표본 누락에 따른 지연·상관·신뢰도 | 30 |

출력 메시지를 발행한 시각인 `logMonoTime`만 제외합니다. 센서 시각, 필드 구성, 정수와 상태는 정확히 일치해야 합니다. 실수에는 상대·절대 허용 오차 `1e-6`을 적용하고 무한대와 NaN은 실패로 처리합니다. 자세 추정 시작 시 자이로 편향의 초기 표준편차는 Python `PoseKalman`과 동일한 세 축 각각 0.10 rad/s입니다. 원본 모델을 바꿀 때는 `rust/tools/generate_pose_model.py`로 재생성한 뒤 비교합니다.

위 2,287건 외에 잡음 직후 UBX 시작 바이트 `0xB5`와 `0x62`가 서로 다른 수신 덩어리에 들어오는 경우를 따로 검사합니다. 현재 Python은 앞 바이트를 버리고 Rust는 보관합니다. Rust가 완전한 NAV-SAT 패킷을 한 번에 받았을 때와 같은 메시지를 정확히 한 번 복구해야 통과합니다. 실제 장치 초기화, 수신 품질과 실시간 처리 지연은 이 시험으로 확인할 수 없습니다.

## EV4 오프라인 비교

### 조향과 가감속 계산

[기준값 생성기](tools/ssikssik_control_reference.py)의 `write_segment(events, output)`에 구간별 cereal 이벤트와 바이너리 출력 스트림을 넘깁니다. 결과를 이어 붙인 파일로 아래 명령을 실행합니다.

```bash
SSIKSSIK_EV4_REFERENCE=/path/to/technical.bin rust/tools/ssikssik_build.sh verify
```

609개 로그 중 차종·차량 상태·제어 입력이 확보된 601개에서 2,255,906프레임을 비교했습니다. 이 중 조향 보조가 켜진 입력은 1,350,629프레임입니다. 조향각 평활화, 각도 제한, 진동 억제 상한, 가감속 변화율 상·하한과 출력용 조향각·가속도 변환까지 일곱 계산에서 절대 오차가 `1e-8`을 넘은 프레임은 없었습니다. 별도 경계 입력 9,600개도 같은 기준을 통과했습니다.

구간마다 필터를 초기화하고 EV4 진동 억제를 켠 상태로 비교했습니다. 로그 비교에서는 가감속 추종 오차를 0으로 가정했습니다. 출력 두 항목은 같은 명령 입력에 한도와 Float32 변환을 적용한 값입니다. 이전 18열 기준 파일은 20열로 다시 생성해야 합니다. 플래너부터 컨트롤러까지의 연속 실행, 최종 CAN 송신, 판다 및 차량 반응은 시험 범위에 포함되지 않습니다.

### vNAVI와 코너레이더

[관측값 생성기](tools/ssikssik_observations.py)의 `write_segment(events, nav, radar)`에 구간별 이벤트와 두 바이너리 출력 스트림을 넘깁니다. 같은 디렉터리의 `curve.bin`과 `scans.bin`에 각각 이어 씁니다.

```bash
SSIKSSIK_EV4_OBSERVATIONS=/path/to/directory rust/tools/ssikssik_build.sh verify
```

| 비교 항목 | 입력 | 차이 |
| --- | ---: | ---: |
| 순정 내비 곡선 정보 사용 가능 여부와 곡선 제어 적용 여부 | 3,591,909건 | 0건 |
| 최근 레이더 수신 시각의 유효성·연속성·갱신 여부 | 717,522건 | 0건 |

외부 내비는 끄고 일반 곡선·램프·예상 경로 옵션을 켠 조건입니다. 적용 대상 666,811건 중 램프가 11,984건이었습니다. 레이더는 모델 시각과 마지막 `liveTracks`를 대조했고, `corner235` 객체가 포함된 입력은 370,641건입니다. 관측 간격 기준은 200ms입니다. 실제 목표 속도, 개별 객체 연결, 끼어들기 감속과 차로변경 보호 전체에 대한 시험은 남아 있습니다.

### 차로변경

같은 [시험 설정](tools/ssikssik_ev4.json)으로 Python과 Rust의 차로변경 상태·방향, 모델에 요청하는 동작, 자동 방향지시등, 지시등 유지 방향을 비교합니다. 실제 주행 때의 모든 사용자 설정을 복원한 시험은 아닙니다. 차량 제어 출력과 운전자 반응을 재현하지 않습니다.

아래 수정 전후 표의 기존 기준은 씩씩파일럿 `db903b2817`입니다. 이번에는 `9be4b3e9b4`의 Python 기준값을 다시 생성해 같은 다섯 항목에서 차이가 없음을 확인했습니다. EV4 로그 609개를 시간 순서가 이어지는 44개 구간으로 나눴습니다. 끝부분이 잘린 로그 9개는 읽을 수 있는 부분만 사용했고, 초기 입력이 부족한 42프레임은 제외했습니다.

**717,549프레임에서 다섯 항목이 모두 일치했습니다.** 조향 보조가 켜져 있던 427,137프레임이 포함됩니다. 수정 전 Rust `6e4268aca1`과 수정 후 Rust에 같은 입력과 설정을 사용했습니다. 프레임 수와 모델 시각을 대조하고, Python 기준값도 별도로 재생성해 같은 결과를 확인했습니다.

| 비교 항목 | 수정 전 불일치 | 수정 후 불일치 |
| --- | ---: | ---: |
| 차로변경 상태 | 11,207 | 0 |
| 차로변경 방향 | 12,440 | 0 |
| 모델에 요청하는 동작 | 10,831 | 0 |
| 자동 방향지시등 | 4,469 | 0 |
| 지시등 유지 방향 | 0 | 0 |
| 하나 이상 다른 프레임 | 16,460 | 0 |
| 차이가 있는 연속 구간 묶음 | 20 / 44 | 0 / 44 |

### 차이가 발생한 원인

한 번의 시작·취소 시점 차이가 다음 프레임의 방향과 복귀 대기에도 영향을 줍니다. 아래 숫자는 수정 사항을 순서대로 누적하며 전체 로그를 다시 비교한 결과입니다. 각 원인의 독립적인 발생 횟수로 해석할 수 없습니다.

| 누적 수정 단계 | 남은 불일치 프레임 | 연속된 불일치 구간 |
| --- | ---: | ---: |
| 수정 전 | 16,460 | 244 |
| 자동으로 켠 방향지시등과 운전자 입력 구분, 앞선 진출로와 준비 시점 반영 | 9,851 | 191 |
| 앞차 거리·상대속도와 커브·단속 속도 반영, 동일 레이더 객체의 빠른 추월 확인 시간 적용 | 6,971 | 129 |
| 차선 통과 또는 같은 차로 수에서 왼쪽 한 차로 이동 확인 후 복귀 준비, 재시도 대기 시간 반영 | 1,983 | 42 |
| 안내와 반대 방향인 미확인 방향지시등 구별, 연속 점선 확인 | 1,000 | 23 |
| 운전자 개입과 측후방 위험에 따른 보류, 도심 방향지시등 확인 | 484 | 12 |
| 경로 안내와 추월·복귀 목적별 앞차 간격 구분, 차선 색상과 후측방 접근 처리 | 22 | 1 |
| 분기점에서 운전자가 반대 방향으로 조향해 취소한 후 늦게 들어온 방향지시등 구별 | 0 | 0 |

빠른 추월은 기존 씩씩파일럿과 같이 동일한 레이더 객체를 0.8초 확인합니다. 교통 상황에 따라 추월을 보류하며, 준비 중에 객체가 바뀌면 해당 요청을 취소합니다. 차로변경 요청이 끝났다는 이유만으로 복귀를 시작하지 않습니다.

비교는 고정 설정과 기록된 입력으로 한정합니다. 원본의 위치·영상·차대번호는 시험에 사용하지 않습니다. 도심 방향지시등 요청 번호와 실제 점등 시간·이동 거리 조건은 추가로 모의 입력을 사용해 검사했습니다. 기록에 없는 센서 조합, 실시간 응답 지연, 실제 차량의 반응은 확인할 수 없습니다. 주행 판단은 계속 Python이 담당합니다.

### 다시 비교하는 방법

연속 구간별로 Python 기준 파일과 같은 입력을 사용합니다. 기준 파일은 한 줄에 모델 시각(나노초), 상태, 방향, 요청, 지시등, 유지 방향, 조향 활성 여부를 정수로 기록합니다. 센서 시각 순으로 정렬된 압축 해제 Cap’n Proto 이벤트 파일을 사용하세요. 각 묶음의 시작에 `KIA_EV4` 차량 식별 메시지가 필요합니다. 모델 프레임마다 직전 `carState`, `carControl`, `radarState`, `carrotMan`, `carrotNavi`를 유지한 기술 데이터만 입력합니다. 기록된 자동 방향지시등이 운전자 입력으로 다시 잡히지 않도록 양쪽에서 같은 1초를 제외합니다. Python 기준 도구는 별도 프로세스에서 고정 설정을 사용합니다. 실제 차량 파라미터를 읽거나 변경하지 않습니다.

```bash
set -o pipefail
replay=$(rust/tools/ssikssik_build.sh replay)
python3 -m rust.tools.ssikssik_reference segment0.bin segment1.bin > python_trace.txt
"$replay" rust/tools/ssikssik_ev4.json segment0.bin segment1.bin | python3 rust/tools/ssikssik_compare.py python_trace.txt
python3 -m unittest openpilot.system.manager.test.test_rust_runtime rust.tools.test_ssikssik_compare
```

입력이 비거나 프레임 수와 시각이 일치하지 않으면 검사를 중단합니다. 결과에 차이가 있으면 해당 항목별 건수와 중복을 제외한 프레임 수를 출력하고 종료 코드 1을 반환합니다. 원본 주행 로그와 개인 데이터는 배포하지 않습니다.

## 개발 기여와 출처

- **bin9208, ajouatom 및 CarrotPilot 기여자**의 [carrot-rust-dev 소스](https://github.com/ajouatom/openpilot/tree/dc2179ef31dc07d33ea692b7002702c76799b4b5/rust)에서 Rust 워크스페이스, 도구 및 빌드 목록을 가져왔습니다. [원본 개발 기록](https://github.com/ajouatom/openpilot/blob/dc2179ef31dc07d33ea692b7002702c76799b4b5/rust/README.md)과 `port-status.json`은 원본 프로젝트 기준입니다.
- **ssikssik**의 [carrot-rust-ssikssik](https://github.com/ssikssik/openpilot/tree/4a2768c1267b79b8afe81d9edf4633388dfeae99/rust)에서 EV4와 주행 로그 비교 관련 코드를 통합했습니다. 이 브랜치에서는 메시지 번호, 설정, 콤마 4 실행 조건, N16 모델 식별과 진단 서비스 선택을 씩씩파일럿에 맞췄습니다.
- **comma.ai와 openpilot 기여자**의 [라이선스](../LICENSE) 및 개별 의존성의 라이선스가 적용됩니다. [전체 기여자 안내](../README.md)를 참고하세요.
