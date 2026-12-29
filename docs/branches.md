# 내게 맞는 씩씩파일럿 브랜치

처음 설치할 때는 [main](https://github.com/ssikssik/ssikssik-pilot/tree/main)으로 시작하세요. 콤마에서 Rust 실행판을 쓰려면 기기와 빌드를 확인한 뒤 [ssikssik-rust](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust)로 전환합니다. 젯슨에 설치할 프로그램은 [별도 서버 저장소](https://github.com/ssikssik/ssikssik-jetson)에서 받습니다.

[기본판과 Rust](#기본판과-rust) · [시험판](#기능별-시험판) · [개발용](#개발과-원본-비교) · [전환 순서](#브랜치-바꾸기)

## 기본판과 Rust

| 구분 | [main](https://github.com/ssikssik/ssikssik-pilot/tree/main) | [ssikssik-rust](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik-rust) |
| --- | --- | --- |
| 용도 | 처음 설치, 공통 기능과 설정 | 콤마용 Rust 실행판 |
| 실행 | Python 기반 서비스 | 지원 기기에서 ARM64 Rust 패키지 |
| 콤마 4 | 주 개발 기기 | 전체 Rust 실행이 기본 |
| 콤마 3X | 통합 설치기 시험 지원 | 시험 지원, 내부 모델 제한 |
| 업데이트 | 씩씩웹에서 변경 기록 확인 | 소스와 같은 커밋의 빌드도 확인 |
| 젯슨 | JetLink V3 선택 가능 | JetLink V3 선택 가능 |

**둘 다 앱 버전이 `1.0-ssikssik`으로 보일 수 있습니다.** 기기에 실제로 적용한 내용을 확인할 때는 브랜치 이름과 커밋 번호를 함께 보세요. 기기별 OS와 실험 기능의 지원 범위는 각 브랜치 첫 페이지에 정리했습니다.

## 기능별 시험판

예전 버전의 동작을 확인하거나 두 구현을 대조할 때 여는 브랜치입니다. 이름을 누르면 해당 버전의 화면과 소스 안내가 열립니다.

### AutoSpeed 두 버전 비교

[ssikssik/autospeed-0.11.3](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/autospeed-0.11.3)에서는 씩씩웹으로 AutoSpeed를 설정합니다. 정차 직전 강제 감속이나 패들 정차 요청을 별도로 확인합니다.

[ssikssik/feat-openpilot-autospeed](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/feat-openpilot-autospeed)에서는 초기 이식 방식과 당근웹 설정 구성을 볼 수 있습니다. 두 브랜치의 설정 이름은 같고 기본값은 꺼짐입니다.

### 젯슨 연동과 초기 주행 설정

[ssikssik/ssikssik-jetson](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-jetson)은 콤마에서 젯슨과 통신하던 코드를 비교할 때 사용합니다. 이 브랜치가 참조하는 서버 버전은 `0.9.4a`입니다. 현재 main과 Rust는 `0.9.8a`를 대상으로 합니다.

[ssikssik/ssikssik-pilot](https://github.com/ssikssik/ssikssik-pilot/tree/ssikssik/ssikssik-pilot)에서는 초기 EV4 연동과 차간시간 네 단계를 각각 설정하던 방식을 볼 수 있습니다. 현재 기본판의 배율·증가폭 방식과 비교할 수 있습니다.

## 개발과 원본 비교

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
