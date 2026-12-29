# 씩씩파일럿 · Rust

![광안대교와 부산 해안의 야경을 따라 달리는 흰 차](rust/docs/overview/busan.webp)

**`ssikssik-rust`는 콤마용 ARM64 Rust 실행판입니다.** 지원 기기에서 차량 통신, 주행 계획, 모델 실행, 화면과 웹 서비스를 Rust로 구동합니다. 처음 설치할 때는 [main의 통합 설치기](https://github.com/ssikssik/ssikssik-pilot/tree/main#설치와-업데이트)로 시작하세요.

[기기 확인](#기기별-실행-조건) · [업데이트](#전환과-업데이트) · [빌드 현황](https://github.com/ssikssik/ssikssik-pilot/actions/workflows/rust-runtime-release.yaml) · [브랜치 비교](docs/branches.md)

> **주차 후에 전환하세요.** 소스와 그 커밋용 실행 파일이 모두 준비되어야 합니다. 빌드가 성공해도 실차에서의 동작과 호환성은 별도 확인이 필요합니다.

## 기기별 실행 조건

| 기기 | 기본 동작 |
| --- | --- |
| **콤마 4** · mici | AGNOS `20.8`에서 전체 Rust 실행판을 시작합니다. 콤마 4용 bt2도 시스템 버전 파일에는 `20.8`로 표시됩니다. |
| **콤마 3X** · tizi | AGNOS `20.8` 또는 `20.8-carrot-bt1`에서 시험 지원합니다. 카메라 규격에 따라 쓸 수 있는 내부 모델이 다릅니다. |
| 그 외 기기와 OS | [시작 스크립트](launch_openpilot.sh)가 기존 Python 실행 경로를 선택합니다. 기기별 설치와 부팅 지원 범위를 먼저 확인하세요. |

### 3X에서 선택한 모델과 실행 모델이 다를 때

1928×1208 카메라에서는 내부 모델로 CD210과 Cheddar를 지원합니다. Scarab, DTR6, K-model Nav를 선택해도 저장값은 유지하고 [실행할 때 CD210을 사용](rust/crates/drivingd/src/ssikssik.rs)합니다. 외부 eGPU 선택은 유지합니다.

## 전환과 업데이트

1. **처음 설치한다면** 콤마 3X·4의 Custom Software에 `ssikssik.github.io/install/main`을 입력하면 main을 받습니다. [첫 부팅 검증 전인 통합 설치기](tools/ssikssik_installer/README.md)입니다. 콤마 4는 주차·시동 OFF 상태에서 별도 확인 없이 [bt2 시험판](tools/agnos/c4_bluetooth/README.md)을 비활성 슬롯에 설치할 수 있습니다.
2. **현재 설정을 백업합니다.** 콤마와 같은 네트워크에서 `http://장치-IP:7000`을 열고 [씩씩웹](docs/user/ko/ssikssik-web.md)의 **도구 → 브랜치**에서 `ssikssik-rust`를 선택합니다. 이미 Rust를 사용하면 **도구 → 업데이트**로 이동하세요.
3. **패키지 준비 상태를 확인합니다.** [브랜치 변경 기록](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik-rust/)에서 대상 커밋을 확인하고 [빌드 결과](https://github.com/ssikssik/ssikssik-pilot/actions/workflows/rust-runtime-release.yaml)와 [배포 목록](https://github.com/ssikssik/ssikssik-pilot/releases)을 대조합니다. 패키지 준비가 끝난 뒤 화면 안내에 따라 재시작합니다.

![씩씩웹 도구의 업데이트 영역에 변경 기록과 브랜치가 보이는 예시](docs/overview/tools.png)

*공통 도구 화면과 아래 Rust 설정은 예시 데이터를 사용한 미리보기입니다.*

### 업데이트가 빌드를 기다릴 때

`runtime-` 뒤에 **같은 커밋의 전체 번호**가 붙은 사전 배포본을 확인하세요. 다른 시험 브랜치에도 같은 형식의 배포본이 생길 수 있습니다. 가장 최근에 올라온 파일을 임의로 섞으면 소스와 실행 파일이 맞지 않을 수 있습니다.

| 확인한 상태 | 다음에 할 일 |
| --- | --- |
| 빌드가 진행 중 | 해당 커밋의 빌드가 끝날 때까지 기다립니다. |
| 빌드 성공, 다운로드 미완료 | 인터넷 연결과 기기 여유 공간을 확인한 뒤 업데이트를 다시 확인합니다. |
| 버전명이 그대로임 | 앱 버전 [1.0-ssikssik](openpilot/common/version.h) 외에 실제 브랜치와 커밋을 확인합니다. |

### Wi-Fi와 LTE로 나눠 받기

![기본값이 꺼짐인 Wi-Fi와 LTE 분할 다운로드 스위치](rust/docs/overview/network.png)

씩씩웹 **설정 → 디바이스 → 네트워크 → Wi-Fi + LTE 분할 다운로드**에서 선택합니다. 기본은 꺼짐입니다.

- 켜면 두 연결을 모두 사용할 수 있을 때 남은 용량이 2 MiB 이상인 Rust 배포 패키지와 패치를 나눠 받습니다. 일반 Git 전송은 그대로입니다.
- **Wi-Fi에 연결돼도 모바일 데이터를 씁니다.** 회선 속도 차이와 재시도에 따라 더 느려질 수 있습니다. 끄면 기기의 기본 회선만 쓰며 기본 회선이 LTE일 수도 있습니다. [분할 다운로드 처리](rust/crates/runtime-installer/src/transport/split.rs)

## 화면과 주행 설정

### 외부 HUD의 낮과 밤

![외부 HUD에서 시간 자동을 고르고 주간 시작 07시 30분, 야간 시작 16시 50분을 설정한 예시](rust/docs/overview/hud-time.png)

**화면 색상**은 시간 자동, 항상 어둡게, 항상 밝게, 차량 조도센서 중에서 고릅니다. **밝기**는 0일 때 자동입니다. 밝기 기준을 차량 조도센서로 정해도 센서값을 받지 못하면 콤마 본체를 따릅니다. [외부 HUD 설정](docs/user/ko/settings.md#화면-표시) · [밝기 처리](rust/crates/cluster/src/live/brightness.rs)

### 기능별로 확인할 점

- **광각 좌회전과 하이패스**는 [시스템 → 개발자 설정 → 실험 기능](docs/user/ko/settings.md)에서 확인합니다. 좌회전은 보조, 하이패스는 관찰만이 기본입니다. 하이패스는 제한 보조를 선택한 경우에만 조건에 따라 조향 요청을 줄일 수 있습니다.
- **EV4 조향각 한도**는 ±175°입니다. 저속에서 운전자가 다시 조향할 때의 보조 복귀 처리와 좌회전 감속 변경은 [변경 기록](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik-rust/)에서 확인하세요.
- **차량별 설정** 중 Python 전용 항목은 Rust 설정과 복원 대상에서 빠질 수 있습니다. [현재 설정 목록](openpilot/selfdrive/ssikssik_settings.json) · [Tesla 설정](docs/user/ko/tesla.md)
- **주행 설정**은 [차간거리 배율과 단계별 증가폭](docs/user/ko/cruise-gap.md), [차로 변경과 운전자 개입](docs/user/ko/lane-change.md) 문서를 참고하세요.
- **주행 기록**은 [블랙박스에서 구간을 선택](docs/user/ko/dashcam-log-sharing.md)한 뒤 [영상과 로그를 업로드](docs/ssikssik_web_upload.md)할 수 있습니다.

유도선 기능은 실차 검증 전입니다. 교차로와 요금소에서는 운전자가 직접 조향하세요.

## 젯슨 연결

콤마 4에서 외부 모델을 쓸 때는 젯슨에 [ssikssik-jetson](https://github.com/ssikssik/ssikssik-jetson)을 설치하고 JetLink USB를 켜세요. 선택한 모델의 엔진 준비가 끝났는지 확인합니다. [Rust에서 확인하는 서버 버전](rust/crates/ssikssik/src/jetson_version.rs)은 **0.9.8a**입니다.

![씩씩웹의 젯슨 서버 0.9.4a에서 0.9.8a로 자동 업데이트 대기 예시](docs/overview/jetlink-update.png)

화살표 왼쪽은 콤마가 마지막으로 확인한 서버 버전, 오른쪽은 받을 버전입니다. 위 화면은 `0.9.4a`에서 `0.9.8a`로 업데이트를 기다리는 예시입니다.

[JetPack 7.2.1과 7.2.2 갱신 안내](https://github.com/ssikssik/ssikssik-jetson/blob/main/upgrade.md) · [NOO v8 사용 조건](https://github.com/ssikssik/ssikssik-jetson/tree/main/noo-v8) · [USB 주차 절전과 복귀](https://github.com/ssikssik/ssikssik-jetson/tree/main/usb-sc7)

<details>
<summary>개발자용 빌드와 실행 경로</summary>

- [ARM64 Linux 빌드 안내](rust/README.md#arm64-linux에서-빌드)와 [빌드 구성](rust/ci/runtime/build-args.json)을 먼저 확인합니다. 실행 파일과 모델, 메시지 정의, 기기별 자료가 같은 소스에 맞아야 합니다.
- 저장소 루트에서 `rust/tools/ssikssik_build.sh runtime cd210`으로 패키지를 빌드합니다. [실행 준비](rust/crates/runtime-launcher/src/bootstrap/system.rs)와 [패키지 적용](rust/crates/runtime-installer/src/activation.rs)을 확인하세요.
- `SSIKSSIK_RUST_ALLOW_PYTHON=1`은 Python 실행 경로를 선택합니다. 현행 작업 범위는 [분담표](rust/TEAM.md)와 [진행 현황 #10](https://github.com/ssikssik/ssikssik-pilot/issues/10)에 있습니다.

</details>

[전체 설명서](docs/user/README.md) · [씩씩웹](docs/user/ko/ssikssik-web.md) · [안드로이드 앱](docs/user/ko/ssikssik-assist.md) · [리모컨과 방향지시등 장치](docs/user/ko/indicator-adapters.md)

## 사용 전 확인

씩씩파일럿은 개발 중인 운전자 보조 소프트웨어입니다. comma.ai의 공식 지원을 받지 않으며 차량 제어와 운전자 모니터링이 공식 openpilot과 다를 수 있습니다. 운전자는 항상 도로를 살피고 직접 조향·제동할 준비를 해야 합니다.

차량 소프트웨어를 변경하거나 사용할 때는 지역별 법령, 안전기준, 검사와 보험 조건을 확인하세요. 국내에서는 [자동차관리법 제35조](https://www.law.go.kr/법령/자동차관리법/제35조)가 안전 운행에 지장을 줄 수 있는 소프트웨어의 임의 변경·설치·추가·삭제를 제한합니다.

이 프로젝트는 특정 차량에서의 적합성, 법적 적합성이나 안전성을 보증하지 않습니다. 설치·설정·사용에 따른 책임은 사용자에게 있습니다. 이 안내는 법률 자문을 대신하지 않습니다.

## 개발자 크레딧

**ssikssik-pilot**은 **comma.ai와 openpilot 기여자**가 만든 기반 위에 **ajouatom과 CarrotPilot 기여자**가 개발한 기능을 담았습니다. **ssikssik**은 `carrot-ssikssik`을 바탕으로 EV4 지원, 콤마 4 화면과 젯슨 연동을 통합했습니다.

- **Zeph Leggett와 zoompilot 기여자**가 개발한 Jetlink를 젯슨 연결에 사용합니다.
- **leehyuk1108의 WIP-FR·Wayon**에서 주행 화면과 설정 화면을 가져왔습니다. 사각지대와 운전자 상태 표시에는 **Haibin Wen, SUNNYPILOT LLC와 sunnypilot 기여자**의 작업이 포함됩니다.

[라이선스](LICENSE) · [기능별 출처와 전체 작성자 기록](CREDITS.md) · [Wayon·sunnypilot 원저작자 및 라이선스 고지](docs/third_party/sunnypilot-bsm-license.md)

> This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
