# AutoSpeed · 초기판

![벚꽃이 핀 호숫가 도로와 누각을 지나는 흰 차](docs/overview/spring.webp)

`ssikssik/feat-openpilot-autospeed`는 씩씩파일럿에 openpilot 0.11.3의 가감속 판단을 이식하고 당근웹 설정에 연결한 초기 시험판입니다. 정차 직전 처리와 씩씩웹 구성이 궁금하다면 [후속 AutoSpeed 브랜치](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/autospeed-0.11.3)를 함께 보세요.

[설정과 표시](#설정과-표시) · [정차 조건](#정차-직전의-차이) · [브랜치 비교](https://github.com/ssikssik/ssikssik-pilot/blob/main/docs/branches.md) · [변경 기록](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik/feat-openpilot-autospeed/)

> **기본값은 꺼짐입니다.** 오프라인에서 시험한 기능으로 신호를 놓치거나 잘못 출발할 수 있습니다. 정차와 감속을 운전자가 직접 확인해야 합니다. 새 기기의 설치 안내는 [main](https://github.com/ssikssik/ssikssik-pilot/tree/main#설치와-업데이트)에 있습니다.

## 설정과 표시

당근웹 **주행 제어 → 크루즈·차간 → 가속 성향 · 드라이브 모드**에서 `AutoSpeed (openpilot 0.11.3)`를 찾습니다. 변경은 다음 주행을 시작할 때 적용됩니다.

![당근웹의 밝은 테마에서 꺼져 있는 AutoSpeed 설정과 드라이브 모드](docs/overview/autospeed.png)

| 기본 가감속 | 기능 적용 중 |
| --- | --- |
| ![설정속도 아래에 MAX가 보이는 기존 화면](docs/overview/standard.png) | ![설정속도 아래에 MAX와 AutoSpeed가 함께 보이는 적용 화면](docs/overview/active.png) |

*이 브랜치의 콤마 4 Wayon 화면에 같은 모의 입력을 넣었습니다. 설정속도를 표시할 때 `MAX · AutoSpeed` 문구로 실행 여부를 구별합니다.*

## 정차 직전의 차이

속도가 **0.3 m/s 미만**으로 떨어지면 두 버전의 정차 판단을 비교할 수 있습니다. 두 버전 모두 모델의 정차 요청과 소프트홀드를 별도로 반영합니다.

- **이 초기판**은 앞차 계산과 설정속도 계산이 각각 요청하는 가속도 중 작은 값이 0.1 m/s² 미만인지 확인합니다. 강제 감속과 패들 정차 요청은 목표 속도나 감속 범위를 계산할 때 사용합니다.
- [후속판](https://github.com/ssikssik/ssikssik-pilot/blob/ssikssik/autospeed-0.11.3/openpilot/selfdrive/controls/lib/auto_speed.py)은 강제 감속이 걸리거나 패들 정차 중 설정속도가 0인 경우에도 정차 요청을 바로 반영할 수 있습니다.

이 차이는 소프트웨어가 정차를 요청하는 조건입니다. 실제 제동 시점이나 정지 거리를 비교한 결과로 해석할 수 없습니다.

## 적용 범위

- **가감속**은 모델·앞차·설정속도 중 가장 낮은 가속도 요청을 따릅니다. 설정속도의 최댓값은 145 km/h입니다.
- **차간 버튼** 1단은 적극, 2단은 표준, 3단과 4단은 여유 성향입니다.
- **내비게이션**은 기존 vNAVI 안내와 차로 변경을 유지합니다. 유효한 내비 감속 목표가 운전자 설정속도보다 낮으면 반영합니다.
- **순정 가감속, 녹화 전용, 레이 페달 제어, Tesla CAN 신호 정차** 구성에서는 AutoSpeed를 켜도 적용하지 않습니다. [차량별 적용 조건](openpilot/selfdrive/car/auto_speed.py)

## 소스 비교

[앱 버전](openpilot/common/version.h)은 `0.11.3-ssikssik`입니다. [내부 모델 목록](openpilot/common/internal_model_catalog.py)에 Springbock (0.11.3), CD210, Cheddar가 있습니다. 이 브랜치에서 [설정 파일](openpilot/selfdrive/carrot_settings.json)은 `carrot_settings.json`이고 설정 키는 `SsikssikAutoSpeed`입니다.

1. [원본 가감속 플래너](https://github.com/ssikssik/ssikssik-pilot/blob/upstream/0.11.3/openpilot/selfdrive/controls/lib/longitudinal_planner.py)와 [이 브랜치의 구현](openpilot/selfdrive/controls/lib/auto_speed.py)을 대조합니다.
2. [차량 서비스](openpilot/selfdrive/car/card.py)에서 켜짐 여부를 정하고, [앞차 계산](openpilot/selfdrive/controls/lib/auto_speed_mpc.py)과 [화면 표시](openpilot/selfdrive/ui/mici/onroad/wayon_hud.py)에 반영하는 과정을 확인합니다.
3. [AutoSpeed 테스트](openpilot/selfdrive/controls/tests/test_auto_speed.py)에서 입력에 따른 기대 동작을 확인합니다.

[당근웹 사용법](docs/user/ko/carrot-web.md) · [Web guide](docs/user/en/carrot-web.md) · [전체 설명서](docs/user/README.md)

<details>
<summary>기반 프로젝트 안내 · English · 简体中文</summary>

[기존 한국어 안내](https://github.com/ssikssik/ssikssik-pilot/blob/8793cbdc5a5bf99745b63b321697aee0944b0a34/README.md#한국어) · [English](https://github.com/ssikssik/ssikssik-pilot/blob/8793cbdc5a5bf99745b63b321697aee0944b0a34/README.md#english) · [简体中文](https://github.com/ssikssik/ssikssik-pilot/blob/8793cbdc5a5bf99745b63b321697aee0944b0a34/README.md#简体中文)

이전 README의 CarrotPilot 안내에는 다른 배포판의 설치 주소가 포함되어 있습니다. 씩씩파일럿의 초기 설치와 현재 지원 기기는 [main](https://github.com/ssikssik/ssikssik-pilot/tree/main)에서 확인하세요.

</details>

## 사용 전 확인

씩씩파일럿은 개발 중인 운전자 보조 소프트웨어입니다. comma.ai의 공식 지원을 받지 않으며 차량 제어와 운전자 모니터링이 공식 openpilot과 다를 수 있습니다. 운전자는 항상 도로를 살피고 직접 조향·제동할 준비를 해야 합니다.

차량 소프트웨어를 변경하거나 사용할 때는 지역별 법령, 안전기준, 검사와 보험 조건을 확인하세요. 국내에서는 [자동차관리법 제35조](https://www.law.go.kr/법령/자동차관리법/제35조)가 안전 운행에 지장을 줄 수 있는 소프트웨어의 임의 변경·설치·추가·삭제를 제한합니다.

이 프로젝트는 특정 차량에서의 적합성, 법적 적합성이나 안전성을 보증하지 않습니다. 설치·설정·사용에 따른 책임은 사용자에게 있습니다. 이 안내는 법률 자문을 대신하지 않습니다.

## 출처와 라이선스

씩씩파일럿은 [comma.ai와 openpilot 기여자](https://github.com/commaai/openpilot), [ajouatom과 CarrotPilot 기여자](https://github.com/ajouatom/openpilot)의 작업을 기반으로 합니다. 젯슨 연동에는 Zeph Leggett와 zoompilot 기여자의 JetLink를 사용합니다. openpilot과 comma 하드웨어 명칭은 각 권리자에게 속합니다.

[LICENSE](LICENSE)와 개별 구성 요소의 저작권·라이선스 고지를 확인하세요.
