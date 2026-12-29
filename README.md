# 씩씩파일럿 · main

![해가 떠오르는 한강과 서울 도심을 배경으로 강변 도로를 달리는 흰 차](docs/overview/seoul.webp)

**ssikssik-pilot**은 CarrotPilot을 바탕으로 콤마 4와 기아 EV4를 중심으로 개발하는 운전자 보조 소프트웨어입니다. 처음 설치하면 이 브랜치에서 시작합니다. 콤마만으로 사용할 수 있고, 젯슨을 연결해 외부 모델을 쓸 수도 있습니다.

[처음 설치](#설치와-업데이트) · [설정 찾기](#자주-쓰는-설정) · [브랜치 비교](docs/branches.md) · [변경 기록](https://github.com/ssikssik/ssikssik-pilot/commits/main/)

> **운전자가 항상 도로를 살피고 직접 조향·제동할 수 있어야 합니다.** 이 개발판은 차종과 장치에 따라 동작이 다릅니다. 설치와 설정 변경은 주차 후 진행하세요.

## 설치와 업데이트

### 콤마 3X 또는 4에 처음 설치할 때

초기 설정의 **Custom Software**에 아래 주소를 입력하면 기기를 구분해 `main`을 받습니다.

```text
ssikssik.github.io/install/main
```

**첫 부팅을 실기기에서 검증하기 전인 시험판입니다.** 지원하는 시작 OS는 AGNOS `20.8`과 `20.8-carrot-bt1`입니다. 설치기가 끝난 뒤 앱을 처음 실행할 때 OS가 바뀔 수 있습니다.

- **콤마 4**는 주차·시동 OFF 상태에서 **별도 확인 없이** `20.8-ssikssik-bt2` 시험판을 설치할 수 있습니다. 비활성 슬롯의 이전 OS를 교체하고 다음 부팅에 적용합니다. [설치 조건과 복귀 방법](tools/agnos/c4_bluetooth/README.md)
- **콤마 3X**는 `20.8-carrot-bt1`을 사용합니다. 다른 지원 버전에서 처음 실행하면 OS 갱신 절차가 시작됩니다.
- **콤마 3**에서는 통합 설치기가 시작되지 않습니다. 기존 설치의 OS 선택은 [기기별 실행 설정](launch_env.sh)을 참고하세요.

콤마 4용 bt2 이미지는 3·3X에 설치하지 마세요. 3X Lite를 사용한다면 [기기 하드웨어 설정](docs/user/ko/settings.md)에서 `HardwareC3xLite`도 확인하세요.

[통합 설치기 안내](tools/ssikssik_installer/README.md)에서 기기와 OS를 먼저 확인하세요. `installer.comma.ai/ssikssik/…`는 [별도 저장소](https://github.com/ssikssik/openpilot)에 연결됩니다.

### 이미 설치했다면

1. 콤마와 휴대폰을 신뢰할 수 있는 같은 네트워크에 연결하고 휴대폰에서 `http://장치-IP:7000`을 엽니다. `장치-IP`에 콤마의 IP 주소를 넣으세요.
2. **씩씩웹 → 도구 → 업데이트**에서 변경 기록을 읽고 현재 브랜치의 업데이트를 받습니다.
3. Rust로 전환하려면 먼저 설정을 백업하고 [지원 기기와 빌드](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust#기기별-실행-조건)를 확인한 뒤 **도구 → 브랜치**에서 `ssikssik-rust`를 선택하세요.

![씩씩웹 도구 화면에서 업데이트 받기, 변경 기록, 브랜치 메뉴가 있는 위치](docs/overview/tools.png)

*이 페이지의 화면은 예시 데이터를 넣어 만든 미리보기입니다. 설치 버전과 실제 차량 상태에 따라 표시가 달라집니다.*

## 주행 화면 읽기

![외부 HUD 화면 9에서 현재 속도와 설정속도, 주변 차량, 앞차 거리와 왼쪽 사각지대 안내가 보이는 예시](docs/overview/hud-9.png)

**외부 HUD 화면 9**에서는 왼쪽에 현재 속도와 설정속도, 가운데에 내 차와 주변 차량, 오른쪽에 앞차 거리와 차간 단계가 보입니다. 위 예시는 3개 차로 중 2차로에서 74 km/h로 주행하고 앞차까지 42 m가 남은 상황입니다. 오른쪽 아래의 주황색 문구는 **왼쪽** 사각지대 알림입니다.

| 콤마 4에서 주행을 시작할 때 | 주행을 마칠 때 |
| --- | --- |
| ![안녕하세요 인사 화면](docs/overview/welcome.png) | ![주행 거리 23.4 km와 소요 시간 38분을 보여 주는 요약 화면](docs/overview/summary.png) |

## 자주 쓰는 설정

### 차간거리와 차로 변경

**주행 제어 → 크루즈·차간**에서 배율로 1단계 시간을 정하고, 증가폭으로 2~4단계를 조절합니다. 배율이 100%일 때의 예입니다.

| 차간 단계 | 기본간격 | 증가폭 +10% |
| :--- | ---: | ---: |
| 1단계 | 1.10초 | 1.10초 |
| 2단계 | 1.20초 | 1.21초 |
| 3단계 | 1.40초 | 1.32초 |
| 4단계 | 1.60초 | 1.43초 |

변경값은 다음 주행부터 적용합니다. 실제 목표 시간에는 속도·주행 모드·감속 보정도 반영됩니다. [차간거리 계산](docs/user/ko/cruise-gap.md) · [차로 변경 조건과 취소](docs/user/ko/lane-change.md) · [차로 중앙 유지](docs/user/ko/lane-centering.md)

### 좌회전과 하이패스 유도선

**시스템 → 개발자 설정 → 실험 기능**에서 확인합니다. 두 기능은 처음 선택되어 있는 값이 다릅니다.

![광각 좌회전은 보조, 하이패스는 관찰만으로 설정된 화면](docs/overview/guides.png)

- **광각 좌회전은 기본 보조**입니다. 2차로 이후에서 정차 후 좌회전할 때 모델 경로가 유도선 안쪽으로 쏠리는 등 조건이 맞으면 기존 좌회전 요청을 최대 10% 줄입니다.
- **하이패스는 기본 관찰만**입니다. 파란 선을 인식한 결과를 기록하고 조향은 그대로 둡니다. 직접 **제한 보조**를 선택하면 조건이 맞을 때 기존 조향 요청을 최대 8% 줄일 수 있습니다. 요금소 차로 선택이나 감속은 별개입니다.

두 기능 모두 실차 검증 전입니다. 교차로와 요금소에서는 직접 조향하세요. [작동 조건과 중단 기준](docs/user/ko/settings.md)

### 기기와 차량

| 하고 싶은 일 | 어디에서 확인하나요? |
| --- | --- |
| 유심 문자와 LTE 사용량 보기 | [도구 → 기기 → 문자 메시지](docs/user/ko/ssikssik-web.md#문자-메시지)에서 콤마가 이번 달에 직접 집계한 양을 확인합니다. 통신사 집계와 차이가 날 수 있습니다. |
| 순정 계기판의 녹색 AUTO 표시 설정 | [차량·하드웨어 → 현대·기아](docs/user/ko/settings.md)에서 설정합니다. 기본은 꺼짐입니다. 일반 CAN 차량 중 카메라 SCC와 Python 가감속 제어 등 조건이 맞을 때 표시만 바꿉니다. |
| 지원 차종과 조향 설정 확인 | [차량별 프로필](opendbc_repo/opendbc/car/drive_profiles.json)에서 차종에 연결된 기능을 확인하세요. EV4의 조향각 한도는 ±175°입니다. |
| 주행 영상과 로그 확인 | [블랙박스와 구간 공유](docs/user/ko/dashcam-log-sharing.md)에서 필요한 구간을 선택합니다. 공유 전 개인정보를 확인하세요. |

## 콤마 모델과 젯슨

**콤마만 쓸 때**는 씩씩웹 **도구 → 모델 변경**에서 다음 부팅에 사용할 모델을 고릅니다. 기본은 Scarab (1.0)입니다. CD210, Cheddar, DTR6, K-model Nav는 [내부 모델 목록](openpilot/common/internal_model_catalog.py)과 기기별 지원 조건을 확인하세요.

**젯슨을 쓸 때**는 [ssikssik-jetson 서버](https://github.com/ssikssik/ssikssik-jetson)를 젯슨에 준비한 뒤 콤마에서 JetLink USB를 켭니다. 모델을 선택하고 엔진 준비가 끝났는지 확인하세요. 콤마의 브랜치를 바꾸는 것만으로 젯슨 서버가 설치되지는 않습니다.

![씩씩웹의 젯슨 서버 0.9.4a에서 0.9.8a로 자동 업데이트 대기 예시](docs/overview/jetlink-update.png)

화살표 왼쪽은 콤마가 마지막으로 확인한 서버 버전, 오른쪽은 받을 버전입니다. 위 화면은 `0.9.4a`에서 `0.9.8a`로 업데이트를 기다리는 예시입니다.

<details>
<summary>JetLink V3 업데이트와 선택 기능</summary>

- [콤마의 자동 업데이트 대상](openpilot/jetlink_update.py)은 **0.9.8a**입니다. JetPack 7.2.1과 7.2.2에 맞는 파일을 선택합니다. 시동을 끄거나, P단에 완전히 정차하고 주행 보조를 해제한 상태에서 진행하세요. [기존 서버 갱신 순서](https://github.com/ssikssik/ssikssik-jetson/blob/main/upgrade.md)
- [Springbok NOO v8](https://github.com/ssikssik/ssikssik-jetson/tree/main/noo-v8)은 호환되는 Orin NX와 서버, 모델 조합이 필요한 실험 기능입니다. 기본은 꺼짐입니다.
- [USB 주차 절전과 복귀](https://github.com/ssikssik/ssikssik-jetson/tree/main/usb-sc7)는 호환 하드웨어, 호스트 설정과 기기별 페어링이 필요합니다. 일반 서버 업데이트만으로 켜지지 않습니다.

</details>

## 더 알아보기

[사용 설명서](docs/user/README.md) · [전체 설정](docs/user/ko/settings.md) · [씩씩웹](docs/user/ko/ssikssik-web.md) · [안드로이드 앱](docs/user/ko/ssikssik-assist.md) · [리모컨과 방향지시등 장치](docs/user/ko/indicator-adapters.md)

<details>
<summary>개발 자료와 변경 이력</summary>

앱 버전은 [1.0-ssikssik](openpilot/common/version.h)입니다. 같은 버전명으로도 변경이 이어지므로 설치 내용을 비교할 때는 브랜치와 커밋을 함께 확인하세요.

- [main 커밋](https://github.com/ssikssik/ssikssik-pilot/commits/main/) · [기반 CarrotPilot](https://github.com/ajouatom/openpilot/tree/carrot-wip) · [기반 프로젝트 변경 기록](CHANGELOG.md)
- [설정 파일](openpilot/selfdrive/ssikssik_settings.json) · [웹 터미널 명령](openpilot/selfdrive/ssikssik/server/terminal_commands/README.md)
- [NAS 업로드 서버](tools/ssikssik_upload_server/) · [영상과 로그 업로드](docs/ssikssik_web_upload.md)

</details>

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
