# 씩씩파일럿 · 초기 버전

![제주 오름과 유채꽃밭을 끼고 휘어지는 도로를 달리는 흰 차](docs/overview/jeju.webp)

`ssikssik/ssikssik-pilot`은 **openpilot 0.11.3 시기의 씩씩파일럿**입니다. EV4 연동, 콤마 4의 Wayon 화면, 차간거리 설정과 처리 속도 개선 이력을 살펴볼 수 있습니다. 처음 설치하거나 현재 기능을 찾는다면 [main](https://github.com/ssikssik/ssikssik-pilot/tree/main)에서 시작하세요.

[차간거리](#차간시간-네-단계) · [콤마 화면](#콤마-4-화면) · [브랜치 비교](https://github.com/ssikssik/ssikssik-pilot/blob/main/docs/branches.md) · [변경 기록](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik/ssikssik-pilot/)

## 차간시간 네 단계

**당근웹 → 주행 제어 → 크루즈·차간 → 차간거리**에서 1~4단계 값을 각각 조절합니다. 화면의 숫자에 0.01초를 곱하면 앞차와의 기본 시간 간격입니다.

![초기 버전의 차간거리 설정에서 TF 1~4단계 기본값이 110, 120, 140, 160으로 각각 표시된 예시](docs/overview/gap.png)

| 차간 단계 | 표시값 | 기본 시간 |
| --- | --- | --- |
| 1단계 | 110 | 1.10초 |
| 2단계 | 120 | 1.20초 |
| 3단계 | 140 | 1.40초 |
| 4단계 | 160 | 1.60초 |

차종에 따라 선택할 수 있는 단계 수가 다릅니다. 속도와 주행 모드, 감속 보정도 실제 목표에 영향을 줍니다. [이 버전의 계산 방법](docs/user/ko/cruise-gap.md#following-gap)

**현재 main**은 배율과 단계별 증가폭으로 여러 단계를 한꺼번에 정합니다. 두 버전의 설정값을 비교하려면 화면 숫자를 그대로 옮기기 전에 [main의 차간시간 표](https://github.com/ssikssik/ssikssik-pilot/blob/main/docs/user/ko/cruise-gap.md#following-gap)를 확인하세요.

## 콤마 4 화면

| 양쪽 사각지대 표시 | 운전자 상태 경고 |
| --- | --- |
| ![양옆 차량이 감지되어 주황색 표시가 켜진 예시](docs/overview/blind-spot.png) | ![왼쪽 위 운전자 아이콘에 주황색 경고가 표시된 예시](docs/overview/driver.png) |

*이 브랜치의 설정 화면과 [Wayon 화면](openpilot/selfdrive/ui/mici/onroad/wayon_hud.py)을 모의 입력으로 표시했습니다. 실제 경고와 표시 범위는 차량 신호와 기기 설정에 따라 달라집니다.*

[운전자 모니터링](docs/user/ko/driver-monitoring.md) · [차로 변경](docs/user/ko/lane-change.md) · [당근웹 화면 안내](docs/user/ko/carrot-web.md)

## 지금 쓰는 버전과 비교하기

| 구분 | 관련 자료 |
| --- | --- |
| `0.11.3-ssikssik`과 콤마 4용 AGNOS 20.8 | [앱 버전](openpilot/common/version.h) · [기기별 OS 선택](launch_env.sh) |
| Springbock (0.11.3), CD210, Cheddar, DTR6 | [내부 모델](openpilot/common/internal_model_catalog.py) · [모델 자료](openpilot/selfdrive/modeld/models/README.md) |
| 당시의 설정과 앞차 처리 | [설정 파일](openpilot/selfdrive/carrot_settings.json) · [주행 정보 처리](openpilot/selfdrive/carrot/carrot_man.py) |
| CAN 처리와 반복 작업을 줄인 변경 | [성능 개선 기록](https://github.com/ssikssik/ssikssik-pilot/commit/97e517e524766c0dfffed6af86cffb378cf18700) |
| 가감속 설정 | [기본 크루즈](docs/user/ko/cruise-gap.md)와 별도로 [AutoSpeed 시험 브랜치](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/autospeed-0.11.3)가 있습니다. |

콤마에서 외부 모델을 쓸 때 연결하는 [젯슨 서버](https://github.com/ssikssik/ssikssik-jetson)는 별도 프로젝트입니다. 이 버전의 모델 구성과 현재 서버의 호환성은 별도로 확인하세요.

[전체 설명서](docs/user/README.md) · [Web guide](docs/user/en/carrot-web.md) · [설정 목록](docs/user/ko/settings.md)

<details>
<summary>기반 프로젝트 안내 · English · 简体中文</summary>

[기존 한국어 안내](https://github.com/ssikssik/ssikssik-pilot/blob/805914c402dff05ae67bde475e60770b2b1b6d5b/README.md#한국어) · [English](https://github.com/ssikssik/ssikssik-pilot/blob/805914c402dff05ae67bde475e60770b2b1b6d5b/README.md#english) · [简体中文](https://github.com/ssikssik/ssikssik-pilot/blob/805914c402dff05ae67bde475e60770b2b1b6d5b/README.md#简体中文)

이전 README의 CarrotPilot 안내에는 다른 배포판의 설치 주소가 포함되어 있습니다. 씩씩파일럿의 초기 설치와 현재 지원 기기는 [main](https://github.com/ssikssik/ssikssik-pilot/tree/main)에서 확인하세요.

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
