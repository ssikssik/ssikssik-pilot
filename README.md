# ssikssik-pilot

> [!IMPORTANT]
> **씩씩파일럿은 콤마 4(C4)를 기준으로 개발하고 테스트합니다.**
> 콤마 3(C3), 3X(C3X), 3X Lite 등 C3 계열에서는 설치나 부팅에 문제가 생길 수 있습니다. 화면 표시, 블루투스, 젯링크 등 일부 기능도 정상적으로 작동하지 않을 수 있습니다.

## AutoSpeed 시험 브랜치

웹 설정에서 **주행 제어 → 크루즈·차간 → 가속 성향 → 드라이브 모드 → AutoSpeed (openpilot 0.11.3)** 를 켭니다. 기본값은 꺼짐입니다. 변경은 다음 주행을 시작할 때 적용됩니다. 콤마 4 Wayon 화면은 설정속도를 표시할 때 실제 적용 중이면 `MAX · AutoSpeed`를 함께 보여 줍니다.

- **켜짐** — [openpilot 0.11.3 플래너](https://github.com/commaai/openpilot/blob/825e2ae257c71c006870175b6ad510b2e501dfe2/openpilot/selfdrive/controls/lib/longitudinal_planner.py)를 이식했습니다. 모델, 앞차, 설정속도 중 가장 낮은 가속도 요청을 따릅니다. 설정속도는 최대 145 km/h이며, 씩씩의 모델·앞차 기반 자동 증속이나 가감속 튜닝은 적용하지 않습니다. 차간 버튼 1·2·3단은 각각 적극·표준·여유 성향입니다. 4단도 여유 성향으로 처리합니다.
- **vNAVI** — 기존 안내와 차로 변경을 유지합니다. 유효한 내비 감속 정보가 있으면 단속·구간·방지턱·진출로 등의 목표 속도를 설정속도보다 낮은 경우에만 반영합니다. 내비와 패들 정차 요청에는 속도 제어기의 감속 범위를 최대 2.0 m/s²까지 넓혔습니다. 모델과 앞차가 요청하는 더 강한 제동은 그대로 비교합니다. 카메라 영상 기반 커브 감속과 신호 정차·출발은 AutoSpeed가 판단합니다.
- **꺼짐** — 기존 씩씩 가감속 방식과 저장된 튜닝을 사용합니다. 순정 종제어, 레이 페달 제어 및 Tesla CAN 신호 정차 기능을 사용하는 구성에는 AutoSpeed가 적용되지 않습니다. 운전자 페달·버튼 조작, 소프트홀드, EV4 근접 앞차 가속 제한과 차량별 제어 한계는 유지합니다. 차로 변경 직후 커브 속도로 가속을 제한하는 기능은 씩씩 가감속에서만 동작합니다.

이식판은 씩씩파일럿의 레이더 입력과 차량 인터페이스를 사용합니다. 앞차 계산에는 기존 최적화 솔버를 공유해 최대 반복 횟수가 공식 20회에서 10회로 달라집니다. 선택한 주행 모델에 따라 신호를 놓치거나 잘못 출발할 수 있으며, 내비 목표 속도 도달이나 정지를 보장하지 않습니다. 오프라인 시험만 진행했습니다.

## 지원 기기와 버전

`main`의 [앱 버전](openpilot/common/version.h)은 **`0.11.3-ssikssik`**입니다. EV4 조향, 가감속 플래너, vNAVI는 [carrot-ssikssik](https://github.com/ssikssik/openpilot/tree/carrot-ssikssik)을 따릅니다. 기본 주행 모델 Springbock, 운전자 모니터링 모델과 C4용 AGNOS 20.8은 [openpilot 0.11.3 소스](https://github.com/commaai/openpilot/tree/825e2ae257c71c006870175b6ad510b2e501dfe2)에서 가져왔습니다.

| 기기 | 씩씩파일럿이 선택하는 AGNOS | 지원 범위 |
| --- | --- | --- |
| **콤마 4** (C4, `mici`) | [`20.8-ssikssik-bt2` 시험판](https://github.com/ssikssik/ssikssik-pilot/releases/tag/agnos-20.8-ssikssik-bt2) | **권장 기기** · C4 한 대에서 bt1 → bt2 자동 설치, 부팅, 블루투스 검색을 확인했습니다. |
| 콤마 3X (C3X, `tizi`) | [`19.8-carrot-bt1`](openpilot/system/hardware/tici/agnos-carrot.json) | 기존 설치 경로 유지 · 현재 버전의 실기 호환성 미확인 |
| 콤마 3 (C3, `tici`) | [`19.8-carrot-bt1`](openpilot/system/hardware/tici/agnos-tici.json) | C3 전용 부팅 이미지 사용 · 현재 버전의 실기 호환성 미확인 |

[설치 프로그램](launch_env.sh)이 기기에 맞는 이미지를 선택합니다. C3와 C3X는 OS 버전이 같아도 부팅 이미지가 다릅니다. **C4용 bt2는 C3 계열에 설치하지 마세요.** 3X Lite 사용자는 [기기 하드웨어 설정](docs/user/ko/settings.md)에서 `HardwareC3xLite` 항목도 확인하세요.

### 순정 openpilot과 비교

2026년 12월 14일에 확인한 **comma.ai 순정 배포 브랜치** 기준입니다. 기기별 배포 시점에 따라 [씩씩파일럿이 참고한 소스의 AGNOS 버전](https://github.com/commaai/openpilot/blob/825e2ae257c71c006870175b6ad510b2e501dfe2/launch_env.sh)과 다를 수 있습니다.

| 기기 | 순정 배포 브랜치 | openpilot | AGNOS |
| --- | --- | --- | --- |
| 콤마 4 | `release-mici` | [0.11.2](https://github.com/commaai/openpilot/blob/f7db927c728bab57bb1263e05465766a8f28fc9d/openpilot/common/version.h) | [19.9](https://github.com/commaai/openpilot/blob/f7db927c728bab57bb1263e05465766a8f28fc9d/launch_env.sh) |
| 콤마 3X | `release-tizi` | [0.11.3](https://github.com/commaai/openpilot/blob/52b2b626541536a0743d4a0dfc9144d703070eba/openpilot/common/version.h) | [20.6](https://github.com/commaai/openpilot/blob/52b2b626541536a0743d4a0dfc9144d703070eba/launch_env.sh) |
| 콤마 3 | `release-tici` ([장기 지원](https://blog.comma.ai/010release/)) | [0.10.0](https://github.com/commaai/openpilot/blob/551d088497144425feb14299c6d725b63f1b942e/common/version.h) | [12.8](https://github.com/commaai/openpilot/blob/551d088497144425feb14299c6d725b63f1b942e/launch_env.sh) |

## 업데이트와 모델 선택

- **공식 AGNOS 20.8 또는 씩씩파일럿 bt1을 쓰는 콤마 4**에서는 새 앱 실행 후 주차·시동 OFF 조건이 확인되면 차량 케이블을 연결한 채 bt2가 자동으로 설치됩니다. 비활성 슬롯의 이전 OS가 교체되며 다음 재부팅 때 적용됩니다. 리모컨 페어링과 버튼 입력은 아직 실기로 검증하지 않았습니다. [설치 조건과 복귀 방법](tools/agnos/c4_bluetooth/README.md)
- 콤마 내부 모델은 웹 설정의 **도구 → 모델 변경 → 다음 부팅 내부 모델**에서 Springbock, CD210, Cheddar, DTR6 중 하나를 선택합니다. 주차 후 시동을 끄고 콤마를 재부팅하면 적용됩니다. [DTR6 원본과 빌드 방법](openpilot/selfdrive/modeld/models/README.md)
- 젯슨에는 기존 씩씩파일럿의 USB 젯링크를 사용합니다. 콤마 4 개발자 설정 또는 웹 모델 설정에서 USB를 켜고 주행 전에 모델을 선택합니다. 기본 39개에 N16 3종이 포함됩니다. [젯슨 서버 설치와 신규 모델 등록](https://github.com/ssikssik/ssikssik-jetson#콤마에서-신규-모델-받기)을 참고하세요. [이전 저장소](https://github.com/ssikssik/ssikssik-pilot-old)

**젯슨 기존 사용자**는 [서버 버전 확인과 업데이트 방법](https://github.com/ssikssik/ssikssik-jetson/blob/main/upgrade.md)을 먼저 확인하세요. `n16.3` 이하는 서버만 한 번 설치하고, `n16.4`와 `n16.5`는 시동을 끈 뒤 콤마에서 자동으로 업데이트합니다.

## 젯링크 신규 모델

1. 젯슨에 호환 서버를 설치하고 콤마에 인터넷을 연결한 뒤 **Jetlink USB**를 켭니다. 시동을 끄거나 시동이 켜진 상태에서 P단으로 정차하면 처음 목록을 확인하고 이후 6시간마다 갱신합니다. 실패하면 기존 목록을 유지하고 5분 뒤 다시 시도합니다.
2. 콤마에서 **Jetlink 모델 → 신규 모델**을 열거나 웹 설정에서 모델을 선택합니다. 추가된 호환 모델이 있을 때만 신규 그룹이 보입니다. 이미 메뉴를 열어 두었다면 다시 열어 보세요.
3. 젯슨에 모델이 없으면 콤마가 선택한 파일만 받아 SHA-256을 검증하고 USB로 전송합니다. 젯슨이 TensorRT 엔진을 빌드하거나 기존 엔진을 로드합니다. 준비가 끝날 때까지 정차 상태에서 전원과 연결을 유지하세요. P단에서는 차량이 멈추고 제어가 해제된 상태가 0.5초 이상 확인되어야 합니다. 주행 중 웹에서 고르면 다음 주차 시점까지 예약됩니다.
4. P단 작업 중에는 내부 모델이 출력을 유지합니다. P단을 벗어나거나 차량 신호가 끊기면 콤마는 전송을 중단합니다. 젯슨에서 이미 시작한 빌드는 계속될 수 있습니다. 다시 P단에 정차하면 남은 작업을 시도합니다. 시동을 켤 때 Jetlink USB가 꺼져 있었다면 설정과 모델 준비는 P단에서도 가능하고 실제 젯링크 추론은 다음 시동부터 시작합니다.

## 업데이트와 호환성

웹 화면과 내부 모듈은 `ssikssik` 이름을 사용합니다. 기존 설정과 백업은 그대로 읽습니다. 웹 터미널에서 `ssikssik help`로 명령을 확인할 수 있습니다. 기존 `carrot` 명령도 지원합니다.

- 설정 파일은 [ssikssik_settings.json](openpilot/selfdrive/ssikssik_settings.json)입니다. 저장된 설정 키와 `/data/carrot`의 사용자 데이터 경로는 유지합니다.
- 외부 내비와 주행 로그의 메시지 이름, NAS 업로드 형식, 블루투스 기기 식별자, 안드로이드 패키지 이름은 기존 연결을 위해 유지합니다.
- [NAS 수신 서버](tools/ssikssik_upload_server/) · [로그 업로드 안내](docs/ssikssik_web_upload.md) · [웹 터미널 명령](openpilot/selfdrive/ssikssik/server/terminal_commands/README.md)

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

---

[씩씩파일럿 사용 안내](docs/user/README.md) · [기반 프로젝트의 원본 문서](https://github.com/ajouatom/openpilot/tree/carrot-wip)
