# 씩씩파일럿 · Rust 이식

![설경이 펼쳐진 산길과 얼어붙은 계곡을 내려다보는 흰 차](docs/overview/winter.webp)

**이전 분담 브랜치**인 `ssikssik-rust-sub`에는 콤마 4의 서비스를 하나씩 Rust로 옮기며 비교하던 코드와 시험 기록이 남아 있습니다. **현재 콤마에서 전체 Rust 실행판을 쓰려면 [ssikssik-rust](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust)를 선택하세요.**

[현재 통합판](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust) · [브랜치 비교](https://github.com/ssikssik/ssikssik-pilot/blob/main/docs/branches.md) · [이 브랜치의 이력](https://github.com/ssikssik/ssikssik-pilot/commits/ssikssik-rust-sub/)

## 이 브랜치에서 확인할 수 있는 것

2026년 12월 16일부터 Rust 작업은 `ssikssik-rust`로 통합되었습니다. 여기의 [분담표](rust/TEAM.md)와 [이전 작업 목록](rust/MANDO.md)은 이관 당시의 범위를 확인하는 자료입니다. 진행 중인 작업은 [통합 현황 #10](https://github.com/ssikssik/ssikssik-pilot/issues/10)에서 확인하세요.

| 확인하려는 내용 | 관련 자료 |
| --- | --- |
| 어떤 서비스가 Rust로 시작하는지 | [Python 매니저의 서비스 선택](openpilot/system/manager/rust_runtime.py) |
| 웹 설정과 상태를 어떻게 응답하는지 | [웹 서버 설계와 구현 범위](rust/crates/carrot-server/DESIGN.md) |
| 외부 HUD와 휴대폰 화면이 어떻게 연결되는지 | [화면 구성](rust/crates/cluster/DESIGN.md) · [휴대폰 전송](rust/crates/cluster-phone/src/lib.rs) · [Wi-Fi 연결](rust/crates/cluster-wifi/src/lib.rs) |
| 주행 기록을 서버로 보내는 과정 | [파일 업로드](rust/crates/web-upload/src/lib.rs) |
| 당시 어떤 항목을 검증했는지 | [콤마 4 전환 판단 기록](rust/c4-readiness-20261216.md) · [로그 재생 범위](rust/c4-replay-coverage-20261216.md) |

## 외부 HUD 설정 살펴보기

![웹 설정에서 외부 HUD 화면 모드와 좌우 배치, 카메라 표시를 고르는 화면](docs/overview/hud-layout.png)

*이 브랜치의 웹 화면에 설정 기본값을 넣은 예시입니다.*

**외부 HUD 좌우 배치**는 주행 화면과 정보 영역이 어느 쪽에 놓일지 정합니다. **외부 HUD 연결 시 본체 카메라**는 외부 화면을 연결할 때 콤마 본체에도 영상을 표시할지 정합니다. 해당 장치의 출력과 지원 조건은 [설정 안내](docs/user/ko/settings.md)에서 확인하세요.

## 실행 방식 비교

이 브랜치는 Python 매니저가 기본입니다. `SSIKSSIK_RUST` 값과 운영체제, 설치된 실행 파일의 검증 결과에 따라 일부 서비스를 교체합니다. 저장소에 Rust 코드가 있어도 해당 서비스가 실제로 실행되는지는 별도로 확인해야 합니다.

| 매니저에서 선택한 값 | 확인할 서비스 |
| --- | --- |
| 미설정 | 기본 Python 실행 경로 |
| `1` | 로그·프로세스·통계 수집 |
| `pose` | 위 수집 기능과 센서·위치 추정 |
| `estimators` 또는 `sensors` | 보정, 차량 파라미터와 지연 추정 등으로 범위를 확장합니다. 추가 묶음은 기기와 검증 조건에 따라 달라집니다. |

[앱 버전](openpilot/common/version.h)은 `1.0-ssikssik`입니다. [내부 모델](openpilot/common/internal_model_catalog.py)은 Scarab (1.0), CD210, Cheddar, DTR6입니다. [운영체제 선택](launch_env.sh)과 [젯슨 업데이트 대상](openpilot/jetlink_update.py)은 이 시기의 값입니다. 현재 기기에 맞는 설치 기준은 [main 안내](https://github.com/ssikssik/ssikssik-pilot/tree/main#설치와-업데이트)에서 확인하세요.

[당시 Rust 빌드 문서](rust/README.md) · [씩씩웹](docs/user/ko/ssikssik-web.md) · [설명서](docs/user/README.md)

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
