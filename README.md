# 씩씩파일럿 · AutoSpeed

![단풍이 물든 산길과 멀리 솟은 봉우리를 향해 달리는 흰 차](docs/overview/autumn.webp)

`ssikssik/autospeed-0.11.3`은 openpilot 0.11.3의 가감속 판단을 씩씩파일럿에서 시험하는 브랜치입니다. 씩씩웹에서 켤 수 있고 콤마 4의 설정속도 아래에서 실제 적용 여부를 확인할 수 있습니다.

[화면 읽기](#적용-여부-확인) · [초기판과 비교](#초기판과-달라진-점) · [브랜치 비교](https://github.com/ssikssik/ssikssik-pilot/blob/main/docs/branches.md) · [변경 기록](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik/autospeed-0.11.3/)

> **기본은 꺼짐이며 오프라인 시험 단계입니다.** 선택한 모델에 따라 신호를 놓치거나 잘못 출발할 수 있습니다. 목표 속도 도달이나 정지를 보장하지 않습니다. 처음 설치할 기기는 [main 안내](https://github.com/ssikssik/ssikssik-pilot/tree/main#설치와-업데이트)를 확인하세요.

## 적용 여부 확인

**씩씩웹 → 주행 제어 → 크루즈·차간 → 가속 성향 · 드라이브 모드**의 첫 항목을 확인하세요. 변경한 값은 **다음 주행을 시작할 때** 적용됩니다.

![AutoSpeed 스위치가 꺼진 씩씩웹의 드라이브 모드 설정](docs/overview/autospeed.png)

| 기본 가감속 | 기능 적용 중 |
| --- | --- |
| ![설정속도 100 아래에 MAX 표시](docs/overview/standard.png) | ![설정속도 100 아래에 MAX와 AutoSpeed 표시](docs/overview/active.png) |

*콤마 4 Wayon 화면에 같은 모의 입력을 넣어 비교했습니다. 설정속도를 표시할 때 `MAX · AutoSpeed`가 함께 보이면 실제 적용 중입니다.*

스위치를 켜도 차량의 순정 가감속을 쓰거나 녹화 전용인 경우에는 적용되지 않습니다. 레이 페달 제어와 Tesla CAN 신호 정차 기능을 쓰는 구성도 제외합니다. [적용 조건](openpilot/selfdrive/car/auto_speed.py)

## 가감속을 어떻게 정하나요?

1. **운전자가 정한 속도를 상한으로 둡니다.** 설정속도의 최댓값은 145 km/h입니다. 유효한 내비 감속 목표가 운전자가 정한 속도보다 낮으면 해당 목표를 반영합니다.
2. **모델, 앞차, 설정속도**가 각각 요청한 가속도 중 가장 낮은 값을 고릅니다. 예를 들어 모델이 가속을 요청해도 앞차 때문에 감속해야 하면 감속 요청이 우선합니다.
3. **차간 버튼** 1단은 적극, 2단은 표준, 3단과 4단은 여유 성향으로 묶습니다. 기존 vNAVI 안내와 차로 변경은 유지됩니다.

AutoSpeed를 끄면 저장한 기존 가감속 설정을 다시 사용합니다. [크루즈와 차간거리](docs/user/ko/cruise-gap.md) · [차로 변경](docs/user/ko/lane-change.md)

## 초기판과 달라진 점

| 구분 | 이 브랜치 | [초기 이식판](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/feat-openpilot-autospeed) |
| --- | --- | --- |
| 설정 | 씩씩웹 | 당근웹 |
| DTR6 | 내부 모델 목록에 포함 | 내부 모델 목록에서 제외 |
| 정차 | 강제 감속과 패들 정차도 확인 | 기존 가속도 비교 조건 사용 |

정차 직전의 속도가 **0.3 m/s 미만**일 때 차이가 납니다. 강제 감속이 걸렸거나 패들 정차가 활성화되고 설정속도가 0이면, 이 브랜치에서는 추가로 가속도 비교 조건을 기다리지 않고 정차 요청을 반영할 수 있습니다. [판단 코드](openpilot/selfdrive/controls/lib/auto_speed.py) · [회귀 테스트](openpilot/selfdrive/controls/tests/test_auto_speed.py)

<details>
<summary>소스와 버전 확인</summary>

[앱](openpilot/common/version.h)은 `0.11.3-ssikssik`이며 [기본 내부 모델](openpilot/common/internal_model_catalog.py)은 Springbock (0.11.3)입니다. 콤마 4용 [OS 선택](launch_env.sh)은 AGNOS 20.8입니다.

- [설정 파일](openpilot/selfdrive/ssikssik_settings.json)의 `SsikssikAutoSpeed` 값을 [차량 서비스](openpilot/selfdrive/car/card.py)가 주행 시작 시 읽습니다.
- [원본 플래너](https://github.com/ssikssik/ssikssik-pilot/blob/upstream/0.11.3/openpilot/selfdrive/controls/lib/longitudinal_planner.py)와 [이식한 앞차 계산](openpilot/selfdrive/controls/lib/auto_speed_mpc.py)을 대조하세요. 이식판은 씩씩파일럿의 레이더와 차량 인터페이스를 사용합니다.
- [Wayon 표시](openpilot/selfdrive/ui/mici/onroad/wayon_hud.py) · [씩씩웹 안내](docs/user/ko/ssikssik-web.md) · [전체 설명서](docs/user/README.md)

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
