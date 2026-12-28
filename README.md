<div align="center">

# ssikssik-pilot · Rust

**씩씩파일럿의 ARM64 Rust 런타임과 콤마·JetLink 연동**

[main](https://github.com/ssikssik/ssikssik-pilot) · [빌드와 개발 안내](rust/README.md) · [사용 설명서](docs/user/README.md) · [런타임 배포본](https://github.com/ssikssik/ssikssik-pilot/releases) · [Jetson 서버](https://github.com/ssikssik/ssikssik-jetson)

</div>

---

이 페이지는 **ssikssik-rust 브랜치** 안내입니다. main의 기능과 사용자 설정을 바탕으로 매니저·차량 인터페이스·플래너·모델·화면·웹 서비스를 Rust 실행 파일로 구성합니다. 앱 버전은 [1.0-ssikssik](openpilot/common/version.h)입니다.

> **먼저 읽어 주세요**
> - 계속 바뀌는 개발 브랜치입니다. 업데이트 뒤에는 언제든 직접 운전할 수 있는 상태에서 동작을 확인하세요.
> - 개발과 실기 확인은 콤마 4 중심입니다. C3X는 시험 지원이며, 빌드·패키지 검증이 실제 주행 검증을 뜻하지는 않습니다.
> - **(실차 확인 전)** 은 오프라인 시험만 하고 실제 차로 확인하지 못했다는 뜻입니다. 표시가 없다고 모든 차종에서 확인된 것은 아닙니다.
> - **(기본 꺼짐)** 기능은 씩씩웹 설정에서 직접 켜야 동작합니다.

## 시작하기

| 기기·조건 | 실행 경로 |
| --- | --- |
| 콤마 4 · AGNOS 20.8 | 전체 Rust 런타임을 기본으로 시작합니다. |
| 콤마 3X · AGNOS 20.8 또는 20.8-carrot-bt1 | Rust 런타임과 네이티브 eGPU 워커를 시험 지원합니다. C4 전용 bt2를 설치하지 않습니다. |
| 그 외 OS·기기 또는 Python 실행 선택 | [시작 스크립트](launch_openpilot.sh)의 기존 Python 경로를 사용합니다. `SSIKSSIK_RUST_ALLOW_PYTHON=1`로 선택할 수 있습니다. |

C3X의 1928×1208 카메라는 내부 CD210·Cheddar를 지원합니다. Scarab·DTR6·K-model을 선택한 경우 저장한 선택은 유지하고 CD210으로 실행합니다. 외부 eGPU 선택은 유지합니다. 체스트넛 초기 인식 복구 후에도 5Gbps 이상 연결이 안 되면 내부 모델을 사용합니다. [C3X 실행 조건](launch_openpilot.sh)

## 설치와 업데이트

이미 씩씩파일럿을 쓰는 기기는 씩씩웹 **도구 → 업데이트**에서 변경 내용을 확인한 뒤 받습니다. 브랜치를 바꿀 때는 실행 방식과 지원 기기를 먼저 확인하세요. Jetson 서버는 콤마 앱과 별도로 설치합니다.

> **콤마 3X·4 통합 초기 설치용 시험판** · Custom Software에서 `ssikssik.github.io/install/main`을 입력하면 설치 시점의 main을 받습니다. AGNOS 20.8과 20.8-carrot-bt1용이며 실기기 첫 부팅은 아직 검증하지 않았습니다. 3X는 20.8-carrot-bt1을 사용합니다. 콤마 4는 주차·시동 OFF 조건에서 bt2 시험판이 별도 확인 없이 설치될 수 있습니다. [설치 전 확인 사항](tools/ssikssik_installer/README.md) · [OS 변경과 복귀 안내](tools/agnos/c4_bluetooth/README.md)
>
> `installer.comma.ai/ssikssik/…`는 다른 저장소인 [ssikssik/openpilot](https://github.com/ssikssik/openpilot)에 연결됩니다.

## 최근 바뀐 점

2026년 12월 22~23일 변경입니다. 전체 내역은 씩씩웹 업데이트 창과 [커밋 기록](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik-rust)에서 볼 수 있습니다.

- **EV4 조작을 다른 현대·기아 차와 똑같이 맞췄습니다.** 메인 버튼은 가감속만 끝내고 상시 조향은 유지합니다. 조향까지 끄려면 CANCEL을 길게 누르거나 LFA 버튼을 씁니다. 페달과 자동 크루즈 켜기도 같은 규칙을 씁니다. **(실차 확인 전)**
- **차간거리**는 배율과 단계별 증가폭 눈금자 하나로 조절합니다.
- **젯슨 서버 자동 업데이트**는 시동을 켠 채 P단에 정차한 상태에서도 진행합니다. 대상 버전은 0.9.8a이며 JetPack 7.2.1과 7.2.2에 맞는 파일을 자동으로 고릅니다.
- **씩씩웹**에서 업데이트마다 바뀐 내용을 보고, 정차 중 재부팅 없이 eGPU를 다시 연결하고, tmux 로그를 바로 보낼 수 있습니다.

## 런타임 패키지

- 씩씩웹에서 소스를 업데이트하면 해당 커밋에 맞는 ARM64 런타임 패키지를 준비합니다. 빌드 중이거나 다운로드가 끝나지 않은 상태를 설치 완료로 보지 마세요.
- [배포 목록](https://github.com/ssikssik/ssikssik-pilot/releases)의 `runtime-커밋` 사전 배포본과 현재 소스 커밋을 함께 확인합니다.
- 전체 Rust 실행에는 서비스 실행 파일과 모델·메시지 정의·기기별 자료가 함께 필요합니다. [빌드와 서비스 교체](rust/README.md#arm64-linux에서-빌드)
- 소스만 바꾼 뒤 일부 실행 파일을 섞어 쓰지 않도록 [패키지 확인 도구](launch_openpilot.sh)를 사용합니다.

<details>
<summary>개발자용 ARM64 Linux 빌드</summary>

저장소 루트에서 실행합니다. SDK, 도구와 출력 경로는 [빌드 안내](rust/README.md#arm64-linux에서-빌드)에 정리돼 있습니다.

```sh
rust/tools/ssikssik_build.sh runtime cd210
```

[런타임 빌드 목록](rust/ci/runtime/build-args.json) · [공동작업 현황](https://github.com/ssikssik/ssikssik-pilot/issues/10)

</details>

## 화면과 설정

- **콤마 주행 화면**에서 차선, 앞차, 사각지대와 감속 사유를 확인합니다. 화면 모드와 정보 표시는 차종과 기기에 따라 다릅니다.
- **씩씩웹**에서 모델 선택, 설정 검색·즐겨찾기·프로필, 변경 기록과 백업·복원을 사용합니다. 콤마와 같은 네트워크에서 화면의 QR 코드를 스캔하거나 `http://장치-IP:7000`으로 접속합니다.
- **외부 HUD와 씩씩비전**에서 주행·내비 정보를 표시합니다. 장치별 연결과 표시 설정은 [화면 안내](docs/user/ko/settings.md)를 확인하세요.
- **블랙박스**에서 주행 영상과 로그를 확인하고 구간 다운로드·공유를 준비합니다. [로그 전송 안내](docs/user/ko/dashcam-log-sharing.md)

## 크루즈·차간거리와 차로 변경

**차간거리 배율**로 1단계 시간을 정하고, WIP-FR 방식의 **단계별 증가폭** 눈금자 하나로 2~4단계를 조절합니다. 증가폭이 0이면 **기본간격**으로 표시하고 선택한 배율의 기본 차간거리표를 적용합니다. 눈금자를 놓을 때 저장하며 다음 주행부터 적용합니다.

예를 들어 100% 배율과 +10% 증가폭은 1.10초·1.21초·1.32초·1.43초입니다. EV4도 같은 계산을 쓰며 이전의 단계별 최소 시간 제한은 없습니다. 속도·주행 모드·감속 보정은 별도로 반영됩니다. [크루즈·차간거리 안내](docs/user/ko/cruise-gap.md)

- 차로 변경과 ATC는 운전자 입력, 내비 안내, 차선과 사각지대 조건을 함께 확인합니다. [차로 변경 안내](docs/user/ko/lane-change.md)
- EV4 조향각 한도는 ±175°입니다. 차종별 기능과 입력 신호의 지원 범위는 서로 다릅니다.
- **ej 차선 중앙 유지**는 삭제했습니다. 모델 조향과 카메라 오프셋·차선 경계 클램프 설정은 [조향 안내](docs/user/ko/lane-centering.md)를 참고하세요.

## 모델과 JetLink

콤마 내부 모델과 Jetson의 외부 주행 모델을 각각 선택할 수 있습니다. [내부 모델 자료](openpilot/selfdrive/modeld/models/README.md) · [젯슨 설치 안내](https://github.com/ssikssik/ssikssik-jetson)

| 구성 | 사용 안내 |
| --- | --- |
| 콤마 내부 모델 | 씩씩웹 **도구 → 모델 변경**에서 Scarab (1.0, 기본)·CD210·Cheddar·DTR6·K-model Nav 중 다음 부팅 모델을 선택합니다. 기기별 지원 모델을 확인한 뒤 주차하고 재부팅합니다. |
| JetLink V3 | JetLink USB를 켜고 젯슨 모델을 선택합니다. N16·LS2 Nav 등 모델별 호환 조건과 준비 상태를 확인합니다. |
| Springbok NOO v8 | **(기본 꺼짐)** 실제 도로에서 검증하지 않은 실험 기능입니다. 호환 Orin NX와 서버, 통합 모델이 필요합니다. [설치 조건](https://github.com/ssikssik/ssikssik-jetson/tree/main/noo-v8) |
| 젯슨 신규 모델 | 호환 목록에 추가된 모델을 고르면 콤마가 파일을 검증하고 USB로 전송합니다. 젯슨에서 엔진 준비가 완료될 때까지 기다립니다. |

젯슨 서버의 현재 자동 업데이트 대상은 **0.9.8a**이며 JetPack 7.2.1과 7.2.2에 맞는 파일을 자동으로 고릅니다. 구형 서버는 수신기 호환성에 따라 중간 버전을 거쳐 갱신됩니다. 서버 자동 업데이트는 시동 OFF 상태나, 시동을 켠 채 P단에 완전히 정차하고 주행 보조를 해제한 상태에서 진행합니다. [기존 사용자 업데이트 안내](https://github.com/ssikssik/ssikssik-jetson/blob/main/upgrade.md)

## 연결·확장 기능

| 기능 | 자세한 안내 |
| --- | --- |
| 리모컨·방향지시등 장치 | [지원 장치와 설정](docs/user/ko/indicator-adapters.md) |
| 블루투스 OBD 동글 | [씩씩웹과 진단 기능](docs/user/ko/ssikssik-web.md) |
| ssikssik Assist | [안드로이드 연결과 음성 기능](docs/user/ko/ssikssik-assist.md) |
| NAS·영상·로그 업로드 | [업로드 서버](tools/ssikssik_upload_server/) · [사용 안내](docs/ssikssik_web_upload.md) |
| 웹 터미널 | [ssikssik 명령 안내](openpilot/selfdrive/ssikssik/server/terminal_commands/README.md) |

## 주차 절전과 USB 복귀

Jetson 주차 절전은 호환 하드웨어, 호스트 전용 설정과 기기별 페어링을 따로 준비한 경우에만 사용합니다. 일반 서버 업데이트가 자동으로 절전을 켜지는 않습니다.

지원 구성에서는 P단·시동 OFF·문 닫힘을 확인한 뒤 5분 후 절전하고 문 열림 신호로 USB 복귀를 요청합니다. 해당 절차는 Wi-Fi 없이 동작합니다. 모든 보드와 케이블에서 같은 복귀 결과를 보장하지 않으므로 [USB 주차 절전 조건](https://github.com/ssikssik/ssikssik-jetson/tree/main/usb-sc7)을 먼저 확인하세요.

설정 파일은 [ssikssik_settings.json](openpilot/selfdrive/ssikssik_settings.json)입니다. 기존 사용자 데이터와 외부 연결의 호환 이름은 유지합니다.

## 더 알아보기

[한국어·영어 사용자 설명서](docs/user/README.md) · [원본 주요 업데이트](CHANGELOG.md) · [기반 CarrotPilot](https://github.com/ajouatom/openpilot/tree/carrot-wip)

## 사용 전 확인

ssikssik-pilot은 comma.ai가 공식적으로 지원하는 배포판이 아닙니다. 차량 제어와 운전자 모니터링 동작은 공식 openpilot과 다를 수 있습니다.

차량에 설치되는 소프트웨어의 변경 또는 사용은 국가와 지역, 차량 구성에 따라 법률, 자동차 안전기준, 검사 및 보험 조건의 적용을 받을 수 있습니다.

대한민국 자동차관리법은 자동차의 안전한 운행에 지장을 줄 수 있는 소프트웨어의 임의 변경·설치·추가 또는 삭제를 제한합니다. 자세한 내용은 [국가법령정보센터의 자동차관리법](https://www.law.go.kr/lsInfoP.do?chrClsCd=010102&lsId=001747&lsiSeq=260419&viewCls=lsRvsDocInfoR)을 확인하세요.

ssikssik-pilot은 개발 중인 운전자 보조 소프트웨어이며 인증된 완성차 부품이나 자율주행 제품이 아닙니다. 이 저장소는 특정 차량에 대한 적합성, 법적 적합성 또는 안전성을 보증하지 않습니다. 사용자는 적용되는 법률과 규정을 직접 확인하고 자신의 장치, 설치, 설정 및 사용에 대한 책임을 부담합니다. 이 안내는 법률 자문이 아닙니다.

## 개발자 크레딧

**ssikssik-pilot**은 **comma.ai와 openpilot 기여자**가 만든 기반 위에 **ajouatom과 CarrotPilot 기여자**가 개발한 기능을 담았습니다. **ssikssik**은 `carrot-ssikssik`을 바탕으로 EV4 지원, 콤마 4 화면과 젯슨 연동을 통합했습니다.

- **Zeph Leggett와 zoompilot 기여자**가 개발한 Jetlink를 젯슨 연결에 사용합니다.
- **leehyuk1108의 WIP-FR·Wayon**에서 주행 화면과 설정 화면을 가져왔습니다. 사각지대와 운전자 상태 표시에는 **Haibin Wen, SUNNYPILOT LLC와 sunnypilot 기여자**의 작업이 포함됩니다.

[기능별 출처와 전체 작성자 기록](CREDITS.md) · [Wayon·sunnypilot 원저작자 및 라이선스 고지](docs/third_party/sunnypilot-bsm-license.md)

> This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
