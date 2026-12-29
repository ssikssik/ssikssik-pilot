# 씩씩파일럿 · JetLink

![푸른 바다와 섬을 가로지르는 긴 다리 위를 달리는 흰 차](docs/overview/bridge.webp)

**`ssikssik/ssikssik-jetson`은 콤마 쪽 연동 코드를 담은 브랜치입니다.** 젯슨에 설치할 프로그램은 [ssikssik-jetson 서버](https://github.com/ssikssik/ssikssik-jetson)에서 받습니다. 지금 콤마에 새로 설치한다면 [main 안내](https://github.com/ssikssik/ssikssik-pilot/tree/main#설치와-업데이트)를 먼저 확인하세요.

[버전 비교](#서버-버전-확인) · [모델 선택](#모델-선택과-연결-확인) · [브랜치 비교](https://github.com/ssikssik/ssikssik-pilot/blob/main/docs/branches.md) · [변경 기록](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik/ssikssik-jetson/)

## 어디에 무엇을 준비하나요?

- **콤마**는 카메라 영상을 준비하고 선택한 모델에 맞춰 젯슨과 통신합니다. 이 브랜치에는 [USB 연결 처리](openpilot/jetlink_adapter.py)와 [업데이트 처리](openpilot/jetlink_update.py)가 있습니다.
- **젯슨**은 서버에서 모델 엔진을 준비하고 추론 결과를 콤마로 보냅니다. 보드와 JetPack에 맞는 [서버 설치 안내](https://github.com/ssikssik/ssikssik-jetson)와 [업데이트 순서](https://github.com/ssikssik/ssikssik-jetson/blob/main/upgrade.md)를 확인하세요.

## 서버 버전 확인

![젯슨 서버 버전 0.9.4에서 0.9.4a로 자동 업데이트를 기다리는 모의 화면](docs/overview/server-version.png)

씩씩웹 **도구 → 모델 변경**에 표시되는 버전입니다. 위 예시에서 화살표 왼쪽 **0.9.4**는 콤마가 USB로 마지막으로 확인한 버전이고, 오른쪽 **0.9.4a**는 받을 버전입니다. ‘자동 업데이트 대기’일 때는 아직 갱신이 끝나지 않았습니다.

| 버전 | 의미 |
| --- | --- |
| `0.9.2a` | 이전 웹 안내에 남아 있는 당시의 서버 버전입니다. |
| `0.9.4a` | **이 브랜치**의 [업데이트 코드](openpilot/jetlink_update.py)가 요청하는 버전입니다. 전체 표기는 `0.11.2-ssikssik-0.9.4a`입니다. |
| `0.9.8a` | [main의 업데이트 코드](https://github.com/ssikssik/ssikssik-pilot/blob/main/openpilot/jetlink_update.py)와 [Rust의 버전 기준](https://github.com/ssikssik/ssikssik-pilot/blob/ssikssik-rust/rust/crates/ssikssik/src/jetson_version.rs)이 가리키는 버전입니다. |

연결된 젯슨의 버전이 이 브랜치의 목표보다 높으면 코드에서 `newer`로 구분합니다. 이 브랜치에 맞추려고 서버를 이전 버전으로 내릴 필요는 없습니다.

## 모델 선택과 연결 확인

1. **주차한 상태에서** 호환되는 젯슨 서버와 USB 연결을 준비합니다. 콤마에서 **JetLink USB**를 켭니다.
2. 씩씩웹 **도구 → 모델 변경**에서 젯슨 모델을 선택합니다. 콤마 내부 모델은 다음 부팅용으로 따로 선택합니다.
3. 업데이트 요청, 파일 전송, 엔진 준비는 각각 다른 단계입니다. **실제로 연결된 모델 이름과 준비 상태**를 확인하세요.

![Parallax 고속 차로 중앙 보정과 JetLink V3의 Springbok NOO v8 스위치가 따로 있는 화면](docs/overview/jetlink.png)

*이 브랜치의 씩씩웹 설정 예시입니다. 젯슨을 연결하거나 실제 모델을 실행하지 않고 기본값을 표시했습니다.*

**Springbok NOO v8**은 기본으로 꺼져 있는 실험 기능입니다. V3에서는 Springbok을 선택한 뒤 **크루즈·차간 → 씩씩 크루즈**의 별도 스위치로 요청합니다. 서명된 V2 모델 목록의 같은 이름과 구분하세요. Parallax 보정도 별도 설정입니다. 실제 도로에서 동작을 검증하지 않았습니다.

## 이 브랜치의 구성

- [앱 버전](openpilot/common/version.h)은 `1.0-ssikssik`입니다. [기기별 OS](launch_env.sh)는 콤마 4가 `20.8`, 3X가 `20.8-carrot-bt1`, 3이 `19.8-carrot-bt1`입니다.
- [내부 모델 목록](openpilot/common/big_model_catalog.py)에 Scarab (1.0), CD210, Cheddar, DTR6, K-model Nav가 있습니다. [부팅 시 선택 처리](openpilot/common/internal_model_catalog.py)에서 실제 사용할 모델을 확인합니다.
- 개발자는 [젯슨 갱신 테스트](openpilot/selfdrive/modeld/tests/test_ssikssik_jetlink_update.py)에서 이전 서버와 통신할 때의 처리와 실패 조건을 확인할 수 있습니다.

[씩씩웹 안내](docs/user/ko/ssikssik-web.md) · [모델 자료](openpilot/selfdrive/modeld/models/README.md) · [사용 설명서](docs/user/README.md)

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
