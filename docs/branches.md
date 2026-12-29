# 씩씩파일럿 브랜치 선택

**처음 설치할 때는 [main](https://github.com/ssikssik/ssikssik-pilot/tree/main)으로 시작하세요.** 젯슨에 설치할 프로그램은 [별도 서버 저장소](https://github.com/ssikssik/ssikssik-jetson)에서 받습니다. 아래 표지나 이름을 누르면 각 브랜치로 이동합니다.

[기본판과 Rust](#기본판과-rust) · [시험판](#기능별-시험판) · [개발용](#개발과-원본-비교) · [전환 순서](#브랜치-바꾸기)

## 기본판과 Rust

| [![한강의 아침을 담은 기본판 표지](overview/seoul.webp)](https://github.com/ssikssik/ssikssik-pilot/tree/main) | [![광안대교의 야경을 담은 Rust 표지](https://raw.githubusercontent.com/ssikssik/ssikssik-pilot/10e8665e5fd2f3359446a8a55d3e6b1a8fd1983c/rust/docs/overview/busan.webp)](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust) |
| :--- | :--- |
| **[main](https://github.com/ssikssik/ssikssik-pilot/tree/main)** · 기본판 | **[ssikssik-rust](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust)** · Rust 통합판 |
| 처음 설치할 때 받는 Python 기반 실행판입니다. | 지원 기기에서 ARM64 Rust 패키지로 실행합니다. |
| 콤마 4 중심으로 개발하며 3X 통합 설치기를 시험 지원합니다. | 콤마 4에서 기본으로 Rust를 실행합니다. 3X는 시험 지원하며 내부 모델에 제한이 있습니다. |
| 씩씩웹에서 변경 내용을 확인하고 업데이트합니다. | 소스와 같은 커밋의 빌드가 준비됐는지도 확인합니다. |

두 브랜치 모두 JetLink V3를 선택할 수 있습니다. **같은 `1.0-ssikssik` 버전명도 서로 다른 변경을 담을 수 있습니다.** 설치된 내용을 확인할 때는 브랜치 이름과 커밋 번호를 함께 보세요.

## 기능별 시험판

### AutoSpeed 두 버전 비교

| [![가을 단풍길을 담은 AutoSpeed 표지](https://raw.githubusercontent.com/ssikssik/ssikssik-pilot/06960cfbd0b8f41a40e0b563771b07c415898302/docs/overview/autumn.webp)](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/autospeed-0.11.3) | [![봄 호숫가를 담은 AutoSpeed 초기판 표지](https://raw.githubusercontent.com/ssikssik/ssikssik-pilot/c38f86b80fac0a7044a73d66bd6a70c38a29c151/docs/overview/spring.webp)](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/feat-openpilot-autospeed) |
| :--- | :--- |
| **[AutoSpeed](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/autospeed-0.11.3)** · 씩씩웹 | **[AutoSpeed 초기판](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/feat-openpilot-autospeed)** · 당근웹 |
| 정차 직전 강제 감속이나 패들 정차 요청도 별도로 확인합니다. | 처음 이식한 가감속 판단과 기존 정차 조건을 확인할 수 있습니다. |

왼쪽은 [ssikssik/autospeed-0.11.3](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/autospeed-0.11.3), 오른쪽은 [ssikssik/feat-openpilot-autospeed](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/feat-openpilot-autospeed)입니다. 두 버전 모두 기본값은 꺼짐입니다.

### 젯슨 연동과 초기 주행 설정

| [![바다 위 다리를 담은 JetLink 표지](https://raw.githubusercontent.com/ssikssik/ssikssik-pilot/b9eacf3da18a6ff2349ac8ead9af0c68ccbfd6d1/docs/overview/bridge.webp)](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-jetson) | [![제주 오름을 담은 초기 버전 표지](https://raw.githubusercontent.com/ssikssik/ssikssik-pilot/cf98948ec784867471151333471dc1018a1e5695/docs/overview/jeju.webp)](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-pilot) |
| :--- | :--- |
| **[JetLink 연동](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-jetson)** · 콤마용 | **[초기 버전](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-pilot)** · EV4 |
| 젯슨 서버 `0.9.4a`를 대상으로 합니다. 현재 main과 Rust의 대상은 `0.9.8a`입니다. | 차간시간 네 단계를 각각 설정하던 방식과 현재 기본판의 배율·증가폭 방식을 비교할 수 있습니다. |

왼쪽은 [ssikssik/ssikssik-jetson](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-jetson), 오른쪽은 [ssikssik/ssikssik-pilot](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-pilot)입니다. 젯슨 서버를 설치할 때는 [서버 안내](https://github.com/ssikssik/ssikssik-jetson)를 따르세요.

## 개발과 원본 비교

<p align="center">
  <a href="https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust-sub"><img src="https://raw.githubusercontent.com/ssikssik/ssikssik-pilot/49d19d786aa3e7ba5aa2710ef0271be21af81804/docs/overview/winter.webp" width="430" alt="눈 덮인 산길을 담은 Rust 이식 기록 표지"></a>
</p>

- [ssikssik-rust-sub](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust-sub)에는 Rust 작업을 나눠 진행하던 시기의 서비스별 구현이 있습니다. 현재 통합 작업은 [ssikssik-rust](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust)와 [진행 현황 #10](https://github.com/ssikssik/ssikssik-pilot/issues/10)에서 확인하세요.
- [aabc88/feat-rust](https://github.com/ssikssik/ssikssik-pilot/tree/aabc88/feat-rust)는 협업자의 Rust 기능 시험 브랜치입니다. 외부 HUD와 USB 연결 등 해당 작업의 변경 내역을 확인할 때 사용합니다.
- [upstream/0.11.3](https://github.com/ssikssik/ssikssik-pilot/tree/upstream/0.11.3)은 공식 openpilot 0.11.3 시점의 소스를 대조하기 위한 기준입니다. 씩씩파일럿 전용 설정과 기기 구성이 필요하면 main으로 돌아가세요.

## 브랜치 바꾸기

1. **주차 후 준비합니다.** 현재 브랜치와 커밋을 기록하고 설정을 백업하세요. 대상 브랜치에서 지원하는 기기·OS·모델과 설정 이름이 같은지 먼저 확인하세요.
2. **씩씩웹 → 도구 → 브랜치**에서 전체 이름을 확인합니다. `ssikssik-rust`와 `ssikssik-rust-sub`은 서로 다른 브랜치입니다.
3. **업데이트 결과를 확인합니다.** Rust는 해당 커밋의 [ARM64 빌드](https://github.com/ssikssik/ssikssik-pilot/actions/workflows/rust-runtime-release.yaml)가 끝나고 패키지 준비가 완료되어야 합니다. 재시작 후 실제 적용된 브랜치와 버전을 다시 확인하세요.

<p align="center">
  <img src="overview/branches.png" width="390" alt="씩씩웹에서 origin을 펼치면 보이는 9개 브랜치의 전체 이름">
</p>

*2026년 12월 29일 원격 목록을 씩씩웹에 넣어 만든 예시입니다. 스크롤 영역을 펼쳐 전체 이름을 담았습니다. 연결한 원격 저장소와 조회 시점에 따라 목록이 달라집니다.*

[씩씩웹 사용법](user/ko/ssikssik-web.md) · [모든 브랜치의 현재 상태](https://github.com/ssikssik/ssikssik-pilot/branches/all) · [처음 설치하기](https://github.com/ssikssik/ssikssik-pilot/tree/main#설치와-업데이트)
