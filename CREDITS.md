# ssikssik-pilot 개발자 크레딧

차량 신호를 분석하고, 코드를 작성하고, 화면과 문서를 다듬어 주신 모든 분께 감사드립니다.
아래에는 기반 프로젝트, 씩씩파일럿에 기능을 옮긴 기록, Git에 남은 작성자 이름을 구분해 적었습니다.

[기반 프로젝트](#기반-프로젝트) · [기능별 기여](#기능별-기여) · [전체 작성자 기록](#전체-작성자-기록) · [라이선스와 출처](#라이선스와-출처)

## 기반 프로젝트

| 프로젝트 | 개발자와 기여 내용 | 확인 자료 |
| --- | --- | --- |
| [openpilot](https://github.com/commaai/openpilot) | **comma.ai와 [openpilot 기여자](https://github.com/commaai/openpilot/graphs/contributors)**가 주행 보조 소프트웨어와 콤마 기기의 기반을 만들었습니다. 씩씩파일럿은 0.11.3의 Springbock 주행 모델, 운전자 모니터링 모델과 콤마 4용 AGNOS 20.8을 채택했습니다. | [0.11.3 원본](https://github.com/commaai/openpilot/tree/825e2ae257c71c006870175b6ad510b2e501dfe2) · [edfa51325](https://github.com/ssikssik/ssikssik-pilot/commit/edfa513250e35d15f3c9ce895d3754fed386cd90) |
| [CarrotPilot](https://github.com/ajouatom/openpilot/tree/carrot-wip) | **ajouatom과 CarrotPilot 기여자**가 현대·기아·제네시스 차량 지원, 가감속 계획, 순정 내비 연동, 회전 보조, 계기판과 웹 설정을 발전시켰습니다. | [가감속 플래너](openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py) · [당근 서비스](openpilot/selfdrive/carrot/carrot_serv.py) · [34c677ef6](https://github.com/ssikssik/ssikssik-pilot/commit/34c677ef611f8094adbde07856816091b1d952fd) |
| [carrot-ssikssik](https://github.com/ssikssik/openpilot/tree/carrot-ssikssik) | **ssikssik과 해당 브랜치 기여자**가 EV4 차량 신호, vNAVI와 ATC를 통합했습니다. 이 브랜치의 [1188a6a28](https://github.com/ssikssik/ssikssik-pilot/commit/1188a6a280dcef90aa1e6adfe4d48aab2c223b9f)에서 현재 씩씩파일럿이 출발했습니다. | [동기화 설정](.github/workflows/sync.yml) · [0e991c30a](https://github.com/ssikssik/ssikssik-pilot/commit/0e991c30a07698eee595ce48cb2a2a911d9cf3d3) · [7682c8d83](https://github.com/ssikssik/ssikssik-pilot/commit/7682c8d83598845532355509a3d6901b7077f882) |
| [ssikssik-pilot](https://github.com/ssikssik/ssikssik-pilot) | **ssikssik**이 당근 기반에 공식 모델과 OS, 기존 씩씩파일럿의 USB Jetlink를 결합했습니다. 콤마 4 화면과 젯슨 모델 선택을 이 저장소에서 통합했습니다. | [edfa51325](https://github.com/ssikssik/ssikssik-pilot/commit/edfa513250e35d15f3c9ce895d3754fed386cd90) · [baab2aed7](https://github.com/ssikssik/ssikssik-pilot/commit/baab2aed741eaa93c68fac2fb2fb7f43c6f1af03) · [a906ec701](https://github.com/ssikssik/ssikssik-pilot/commit/a906ec701d16ad83a68c0d6a71aedda3caf8819f) |

## 기능별 기여

### EV4와 순정 내비게이션

- **ssikssik**이 EV4 전방 카메라와 CAN FD 수신 신호를 정리하고 순정 내비게이션과 ATC를 연결했습니다. **ajouatom**이 당근파일럿에 통합한 기록도 남아 있습니다. [차량 신호 PR #606](https://github.com/ajouatom/openpilot/pull/606) · [0502bff33](https://github.com/ssikssik/ssikssik-pilot/commit/0502bff33bffa1a0ab78486848ce733b3d5d2a34) · [내비게이션 PR #610](https://github.com/ajouatom/openpilot/pull/610) · [3cb724322](https://github.com/ssikssik/ssikssik-pilot/commit/3cb7243225c988b164f5a19253d5427dc7eedb16)
- 이후 **ssikssik**이 EV4 분기점 안내 신호와 회전교차로 아이콘 처리를 보완했습니다. **ajouatom**은 가속 페달을 놓은 뒤와 짧은 곡선 구간에서의 감속 계획을 수정했습니다. [2963d8980](https://github.com/ssikssik/ssikssik-pilot/commit/2963d898008d3fdcfb5179eae4959125fec6a2b8) · [fb3e4422f](https://github.com/ssikssik/ssikssik-pilot/commit/fb3e4422f07607e80d0458474eb553edd6b1d41d) · [a5350e34c](https://github.com/ssikssik/ssikssik-pilot/commit/a5350e34cadd2ac5c599178f620c801cc373a731)
- **Joongyu**와 **joongyu01** 이름으로 차량별 설정, 방향지시등 연동과 레이더 처리가 기록돼 있습니다. [ccNC 관련 PR #580](https://github.com/ajouatom/openpilot/pull/580) · [f84481200](https://github.com/ssikssik/ssikssik-pilot/commit/f8448120096094d113129e640e97b09ba16e0e6c) · [42e70f454](https://github.com/ssikssik/ssikssik-pilot/commit/42e70f454a383be69d3a522e98258282258a3c80)
- **robo80**의 과속방지턱 처리와 **aabc88**의 차로 중앙 보정은 이식 기록에 출처가 명시돼 있습니다. [9dcb92538](https://github.com/ssikssik/ssikssik-pilot/commit/9dcb92538db28005d9c141b19cfede6d851ad7ee) · [차로 중앙 보정 이식 문서](docs/lane_center_port_20261120.md) · [48b2bc919](https://github.com/ssikssik/ssikssik-pilot/commit/48b2bc919e612aa3778ff947d07886c23ca05248)

### 제네시스 GV80 코너레이더와 순정 내비

**KINGBEAKSUU**의 [v80 브랜치](https://github.com/KINGBEAKSUU/openpilot/tree/1f2b0d29140cd9e9f65f2e5cb3f0481a8069af37)에서 좌우 15개씩 총 30개 메시지를 정의한 GV80 코너레이더 [DBC 생성기](opendbc_repo/opendbc/dbc/generator/hyundai/hyundai_canfd_corner_radar_241.py)와 [신호 정의](opendbc_repo/opendbc/dbc/hyundai_canfd_corner_radar_241_generated.dbc)를 가져왔습니다. [원본 커밋 adb444eef](https://github.com/KINGBEAKSUU/openpilot/commit/adb444eefb595c637c011e0343a8492c03f71a95)

같은 개발자의 [후측방 접근 감지와 분기 신호 처리](https://github.com/KINGBEAKSUU/openpilot/commit/7769858a635f03f633cccbdab496830e3e858de1)와 [터널 감지](https://github.com/KINGBEAKSUU/openpilot/commit/73e43527a015be41ee639d7d80e071ffa3bdcfb7)를 참고했습니다. 씩씩파일럿은 [코너레이더](opendbc_repo/opendbc/car/hyundai/gv80_radar.py)에서 물체별 수신 시각을 확인하고, [순정 내비](opendbc_repo/opendbc/car/hyundai/carstate.py)의 분기 정보와 실제 회전 안내를 구분합니다.

### 젯슨과 주행 모델

- **comma.ai**의 DTR6(Down to Ride v6)는 **YassineYousfi**가 제출한 [openpilot PR #35982](https://github.com/commaai/openpilot/pull/35982)에서 가져왔습니다. [원본 비전·정책 모델](https://github.com/commaai/openpilot/tree/8deb1bf285b5e7053dfe35c0ef7bc4a492fda364/selfdrive/modeld/models)은 [sunnypilot의 DTRV6 참조 버전](https://github.com/commaai/openpilot/tree/a6cf39c07a67dbc346af03010093fe4788c402d0/selfdrive/modeld/models)과 파일별 SHA-256이 같습니다. 씩씩파일럿에서 [두 모델을 합쳐](tools/modeld/build_dtr6.py) 콤마 내부 실행 경로에 연결했습니다.
- **Zeph Leggett와 zoompilot 기여자**가 [Jetlink](https://github.com/zoompilot/jetlink)를 개발했습니다. 기존 씩씩파일럿의 USB 연동은 [zoompilot 기준 버전](https://github.com/zoompilot/zoompilot/tree/f118ede1d7e1e312bcc5ef0f70908530eaf3a71c)과 [Jetlink 소스](https://github.com/zoompilot/jetlink/tree/d194cb694ab3cb95ef292f64c51272fc666acf77)를 바탕으로 합니다. [패키지 작성자](jetlink_repo/pyproject.toml) · [저작권 고지](jetlink_repo/LICENSE)
- 콤마 쪽은 [Jetlink 0.10.4](jetlink_repo/jetlink/__init__.py)와 [씩씩파일럿 어댑터](openpilot/jetlink_adapter.py)를 사용합니다. 젯슨 쪽은 [서버 원본](https://github.com/zoompilot/jetlink/tree/214c31c81e7d983a3853808d8afd1a1376bf0711)에 [N16](tools/jetlink/n16.patch), [Wi-Fi 공유](tools/jetlink/wifi.patch), [TensorRT 캐시](tools/jetlink/trt-cache.patch) 변경을 더합니다. [서버 빌드 스크립트](tools/jetlink/build-jetson.sh) · [당근에서 이어받은 별도 Jetlink 사본의 출처](third_party/jetlink/UPSTREAM.md)
- **bin9208**이 제출한 [당근 PR #601](https://github.com/ajouatom/openpilot/pull/601)의 N16 지도 설정을 **ssikssik**이 참고했습니다. 씩씩파일럿에서 경로 지도 전송과 다음 주행 모델 예약을 추가했습니다. [6f30649f7](https://github.com/ssikssik/ssikssik-pilot/commit/6f30649f7c0ed37cbb473b41756c48b21bf33bff) · [f16823ee5](https://github.com/ssikssik/ssikssik-pilot/commit/f16823ee5afb76606463d9963abf715b35a939a1) · [a906ec701](https://github.com/ssikssik/ssikssik-pilot/commit/a906ec701d16ad83a68c0d6a71aedda3caf8819f)
- [모델 선택 목록](openpilot/jetlink_models.py)에는 N16 Nav, N16 KR v5, N16 KR v8을 포함한 39개가 있습니다. [comma.ai 모델 배포처](https://huggingface.co/commaai/openpilot_driving_models)와 [zoompilot 모델 색인](https://github.com/zoompilot/jetlink-model-index)은 모델 출처를 확인하는 자료입니다. 모델별 학습 담당자는 이 자료만으로 확인하기 어렵습니다.

### 콤마 4 화면과 블루투스

- **leehyuk1108과 WIP-FR 기여자**의 [WIP-FR](https://github.com/leehyuk1108/carrotpilot/tree/373f5ad49f80973d266c9cfeede4c5dde56253dc)에서 네 가지 주행 화면과 콤마·웹 설정, 내비게이션 화면 배치를 가져왔습니다. 씩씩파일럿의 메뉴는 별도로 구성했습니다. [baab2aed7](https://github.com/ssikssik/ssikssik-pilot/commit/baab2aed741eaa93c68fac2fb2fb7f43c6f1af03) · [8dabf8125](https://github.com/ssikssik/ssikssik-pilot/commit/8dabf81250243b3ef67b45bfa352103de9f82e9a) · [9d6892101](https://github.com/ssikssik/ssikssik-pilot/commit/9d689210111519004f20c11cd80bd335689789a4)
- [Wayon](https://github.com/leehyuk1108/Wayon/tree/b7660d1d403938c464d4f14f842449e3f0e64ebd)의 기여는 [주행 정보 표시](openpilot/selfdrive/ui/mici/onroad/wayon_hud.py), [운전자 미리보기](openpilot/selfdrive/ui/mici/onroad/wayon_driver_preview.py), [경고 문구와 글자 배치](openpilot/selfdrive/selfdrived/alert_presentation.py)에서 확인할 수 있습니다.
- **Haibin Wen, SUNNYPILOT LLC와 [sunnypilot 기여자](https://github.com/sunnypilot/sunnypilot)**의 작업이 Wayon을 거쳐 [사각지대 표시](openpilot/selfdrive/ui/mici/onroad/blind_spot_indicators.py), [운전자 상태 표시](openpilot/selfdrive/ui/mici/onroad/driver_state.py)와 [아이콘](openpilot/selfdrive/assets/icons_mici/onroad/driver_monitoring)에 쓰였습니다. [WIP-FR 원문](https://github.com/leehyuk1108/carrotpilot/blob/373f5ad49f80973d266c9cfeede4c5dde56253dc/docs/third_party/sunnypilot-bsm-license.md) · [저작권 및 사용 조건 전문](docs/third_party/sunnypilot-bsm-license.md)
- **comma.ai**의 순정 빌드 진행 화면을 적용했습니다. 블루투스 리모컨 이미지에는 공식 AGNOS 빌더와 커널, **ajouatom**의 [WCN3990 패치](https://github.com/ajouatom/agnos-builder/tree/f5b3f77e59f1917f95e0752630ca08050463eede), **BlueZ** 5.72를 사용했습니다. [이미지 구성과 원본 버전](tools/agnos/c4_bluetooth/README.md) · [1270f36ac](https://github.com/ssikssik/ssikssik-pilot/commit/1270f36ac245e3a22038be1da6eb4f203ae0f58d) · [90d34387f](https://github.com/ssikssik/ssikssik-pilot/commit/90d34387f3be6d11022af5d047f0bd6541f5c275)

### PR 제출자와 커밋 작성자

당근파일럿의 PR 제출 계정과 Git에 기록된 작성자 이름이 다른 사례입니다. 각 기록의 표기를 유지했습니다.

| 변경 내용 | PR 제출 계정 | Git 작성자 | 반영 기록 |
| --- | --- | --- | --- |
| ccNC 계기판 3D 모델 표시 | [oddysay · #506](https://github.com/ajouatom/openpilot/pull/506) | Eric_op | [24fe4c071](https://github.com/ssikssik/ssikssik-pilot/commit/24fe4c0715b10baab440b35a097e02b2762514bf) |
| 현대·기아 보쉬 전방 레이더 수신 | [heatagain · #540](https://github.com/ajouatom/openpilot/pull/540) | 이동윤 | [5e187ab9d](https://github.com/ssikssik/ssikssik-pilot/commit/5e187ab9da726c524ca51aebacc6120802480415) |
| P단과 R단의 계기판 화면 선택 | [thftgr · #574](https://github.com/ajouatom/openpilot/pull/574) | young | [c8454993d](https://github.com/ssikssik/ssikssik-pilot/commit/c8454993d2dbebe79010dcea0f3bfc5954f37222) |

## 전체 작성자 기록

2026년 12월 12일 `main`의 [03a72681a](https://github.com/ssikssik/ssikssik-pilot/commit/03a72681a99e5320abefa62f0f43eff251db2648)까지 이전 브랜치 이력과 병합 커밋을 포함해 **2,984개 커밋**을 확인했습니다. Git의 작성자 이름은 **38개**, `Co-authored-by`에 나온 이름은 **31개**입니다. 그중 **12개**는 두 곳에 모두 나옵니다.

- 이름은 Git에 적힌 대로 옮겼습니다. 같은 사람이 여러 이름을 쓸 수 있으며 기기와 자동화 계정도 포함됩니다.
- ‘작성’과 ‘공동’은 해당 이름이 그 역할로 기록된 커밋 수입니다. 표의 예시는 당시 작업을 설명합니다. 이후 변경되거나 제외된 기능도 있습니다.
- 여러 커밋이 하나로 합쳐져 들어온 경우 원래 작성자가 이력에 남지 않을 수 있습니다. 기능별 출처에 원본 저장소와 PR을 함께 남겼습니다.

### Git 작성자

| 이름 | 작성 | 공동 | 대표 작업 | 커밋 |
| --- | ---: | ---: | --- | --- |
| `ajouatom` | 2,082 | 6 | 선택 경로와 vNAVI 회전 보조 연동, 현대 CAN FD 조향 신호 처리, 곡선 구간 감속 계획 | [34c677ef6](https://github.com/ssikssik/ssikssik-pilot/commit/34c677ef611f8094adbde07856816091b1d952fd) · [47b1d349c](https://github.com/ssikssik/ssikssik-pilot/commit/47b1d349ca0bb26cfe99b3908d83108c0d200ad3) · [afc25184a](https://github.com/ssikssik/ssikssik-pilot/commit/afc25184a74d5fd6d6706c1d1fb35dbd059614ed) |
| `Joongyu` | 279 | 3 | 차종별 설정 메뉴와 SPAS2 방향지시등 연동 | [2af0215d1](https://github.com/ssikssik/ssikssik-pilot/commit/2af0215d19f6831efddddf96eb362cc5444d4959) · [f84481200](https://github.com/ssikssik/ssikssik-pilot/commit/f8448120096094d113129e640e97b09ba16e0e6c) |
| `ssikssik` | 258 | 2 | EV4 수신 신호·전방 카메라 정의, 현대·기아 순정 내비게이션과 EV4 ATC 이식 | [d020cc804](https://github.com/ssikssik/ssikssik-pilot/commit/d020cc804f4bb32a2bc03a717da8852cfbf91f8a) · [1cf494712](https://github.com/ssikssik/ssikssik-pilot/commit/1cf494712dbf73e631b934dcdaef3b61c982aff7) |
| `jominki354` | 91 | 24 | 웹 내비게이션과 QR 코드 표시 | [4432e1c0a](https://github.com/ssikssik/ssikssik-pilot/commit/4432e1c0a2f72828ee98031025f5922187ccacd7) · [cd5839912](https://github.com/ssikssik/ssikssik-pilot/commit/cd5839912c1491cdb2c10c6c89d6673e1677b9f7) |
| `MinSik Shin` | 64 | — | 당근 기반에 공식 모델·AGNOS·Jetlink 통합, 다음 주행 모델 예약, 콤마 4 화면 이식 | [edfa51325](https://github.com/ssikssik/ssikssik-pilot/commit/edfa513250e35d15f3c9ce895d3754fed386cd90) · [a906ec701](https://github.com/ssikssik/ssikssik-pilot/commit/a906ec701d16ad83a68c0d6a71aedda3caf8819f) · [baab2aed7](https://github.com/ssikssik/ssikssik-pilot/commit/baab2aed741eaa93c68fac2fb2fb7f43c6f1af03) |
| `young` | 27 | 1 | 계기판 기능 복원과 Carrot Navi API 문서 | [aeb42c67d](https://github.com/ssikssik/ssikssik-pilot/commit/aeb42c67d00ba694f1b94640529986dea905a6eb) · [19f145547](https://github.com/ssikssik/ssikssik-pilot/commit/19f1455478d8ac77b290a70e5f708763f9e9f727) |
| `crwusiz` | 20 | — | MPC 빌드의 acados 패키지 전환과 Cabana 업데이트 | [fcc0584f9](https://github.com/ssikssik/ssikssik-pilot/commit/fcc0584f921b041d82187063fd4a2389e7d23a20) · [4f6f30e13](https://github.com/ssikssik/ssikssik-pilot/commit/4f6f30e13606ce83426dc0d9d035505bc0ddc34d) |
| `机械小鸽` | 18 | — | 테슬라 CAN 신호로 기기 깨우기와 P단 상태 처리 | [dc3ad535e](https://github.com/ssikssik/ssikssik-pilot/commit/dc3ad535ec4cb294bc1cdc2454c71ea03226af8e) |
| `carrot` | 15 | 5 | JotPluggler의 기존 DBC 생성 지원 | [b9c1199d6](https://github.com/ssikssik/ssikssik-pilot/commit/b9c1199d6a9183c795d306412ea667e724c64ace) |
| `「 crwusiz 」` | 12 | — | 모델 업데이트와 콤마 4 화면 밝기 조정 | [d7129e8b9](https://github.com/ssikssik/ssikssik-pilot/commit/d7129e8b91b4bbb1e244fe0826f9717d1a70d4d1) |
| `happymaj11r` | 11 | — | 주행 세션별 운전자 모니터링 설정 | [10db8ef34](https://github.com/ssikssik/ssikssik-pilot/commit/10db8ef34ab2d48a6368944acca144d405e487ed) |
| `janpoo6427` | 10 | — | CAN FD 내비 아이콘과 코너 레이더 끼어들기 정보 | [d63a53ab7](https://github.com/ssikssik/ssikssik-pilot/commit/d63a53ab71925f9abbd24159b717eb48ddd8112c) · [bc9d2c4b3](https://github.com/ssikssik/ssikssik-pilot/commit/bc9d2c4b37d92ff03c67afc9ee39022a89bbbb96) |
| `joongyu01` | 10 | — | 레이더 끼어들기 감지 조건과 표시 개선 | [42e70f454](https://github.com/ssikssik/ssikssik-pilot/commit/42e70f454a383be69d3a522e98258282258a3c80) |
| `jixiexiaoge` | 9 | 4 | 당근 웹과 블루투스 창 중국어 번역 | [d0272309b](https://github.com/ssikssik/ssikssik-pilot/commit/d0272309b7d46d3fda1dfbd7a8733c08cb177bd7) |
| `workbuddy` | 9 | — | 계기판에서 좌우 사각지대 카메라 화면 전환 | [7bc13e058](https://github.com/ssikssik/ssikssik-pilot/commit/7bc13e058f3872714c0cc4e2549db2d8dc73c4af) |
| `Navipilot` | 7 | — | 순정 비상제동·회피 조향 시 주행 보조 해제 처리 | [912648740](https://github.com/ssikssik/ssikssik-pilot/commit/912648740e00d1e5412f92abf4d009c4f4ec61ca) |
| `thftgr` | 7 | — | Carrot Cluster 내비게이션 초기 구현과 영상 변환 테스트 | [b6df6feeb](https://github.com/ssikssik/ssikssik-pilot/commit/b6df6feeb2d64e6f57c1b172562c65c4ba67fd8c) · [6852e3fde](https://github.com/ssikssik/ssikssik-pilot/commit/6852e3fded0e96d00b1a9811d59d9437f1e5feea) |
| `sodoii3` | 5 | — | 폭스바겐 MEB용 opendbc 동기화 | [27c94379f](https://github.com/ssikssik/ssikssik-pilot/commit/27c94379f8b1113ae03e69e5f3016547536e92c9) |
| `tjdgus200` | 5 | — | 콤마 USB를 통한 젯슨 업데이트 파일의 SHA-256 검증 | [52a8ffee9](https://github.com/ssikssik/ssikssik-pilot/commit/52a8ffee9fdce860137b512303bc45cee6d53bca) |
| `aabc88` | 4 | — | 기아 K8 앞차 접근 시 부드러운 정차 옵션 | [706eaf03b](https://github.com/ssikssik/ssikssik-pilot/commit/706eaf03b8635bc8cd25c57ff11cc6567ed6da90) |
| `Hoya` | 3 | 3 | 수동 조향 뒤 토크 복구 시간 설정과 한글 글꼴 처리 | [668249e8d](https://github.com/ssikssik/ssikssik-pilot/commit/668249e8df630f906e59b3da26de81931436a107) · [8de665c04](https://github.com/ssikssik/ssikssik-pilot/commit/8de665c04b1f671b80bb7ac671cc42ef78b1116d) |
| `Hoya Jung` | 3 | — | 오프라인 GPS 시각 동기화와 웹 주행 리포트 | [96988e938](https://github.com/ssikssik/ssikssik-pilot/commit/96988e938dfd10810e797f26f8e2be2dd80fd000) · [9f99169a2](https://github.com/ssikssik/ssikssik-pilot/commit/9f99169a264b9e8ce6542a81f7de5379c30ec85d) |
| `Qualified4` | 2 | — | 당근 아이콘에 조향 토크 한계 표시 | [ef114f32d](https://github.com/ssikssik/ssikssik-pilot/commit/ef114f32d4b1f29526fb481025b146d26bf0a8e0) |
| `heatagain` | 2 | — | 보쉬 레이더의 일시적인 불완전 수신 처리 | [3dd1b6058](https://github.com/ssikssik/ssikssik-pilot/commit/3dd1b60580273db633b91c7f98f638e4a6d9eb0f) |
| `kgr` | 2 | — | 제네시스 GV80의 vNAVI 신호 지원 | [add10a592](https://github.com/ssikssik/ssikssik-pilot/commit/add10a59295d68a8f03bf36d371f4e9404802a46) |
| `rinatis12` | 2 | — | 계기판 HUD 실시간 미러링 | [9183feec3](https://github.com/ssikssik/ssikssik-pilot/commit/9183feec3874b7ec1fd0544ef82afbe35b2b3734) |
| `Eric_op` | 1 | — | ccNC 계기판의 3D 대상 모델 매핑과 표시 신호 연동 | [24fe4c071](https://github.com/ssikssik/ssikssik-pilot/commit/24fe4c0715b10baab440b35a097e02b2762514bf) |
| `KINGBEAKSUU` | 1 | 2 | GV80 순정 내비게이션 신호 주소 수정 | [a76e989f2](https://github.com/ssikssik/ssikssik-pilot/commit/a76e989f2e9209382cc3b32278561abf1038bd48) |
| `NanoMetere` | 1 | — | 페달 명령과 변화율 매개변수 조정 | [8821936b1](https://github.com/ssikssik/ssikssik-pilot/commit/8821936b1bed73e96dad9459b0e7f13461949694) |
| `Vehicle Researcher` | 1 | — | 현재 이력의 시작점인 c4-v1 기록 | [ecf4d58ce](https://github.com/ssikssik/ssikssik-pilot/commit/ecf4d58ce5df4d704fed1aeb942dd3454a388f52) |
| `boramee` | 1 | 1 | 계기판 차로 유지 보조 아이콘 표시 | [cf040f581](https://github.com/ssikssik/ssikssik-pilot/commit/cf040f581698f2da62d1008c525cb797f8667c58) |
| `dongho74s` | 1 | — | Mapbox를 활용한 목적지 좌표 검색 | [980f2f941](https://github.com/ssikssik/ssikssik-pilot/commit/980f2f9413d7284a96060ca001f7d3524cdb2828) |
| `newrise0410` | 1 | — | 기아 K7 하이브리드 카메라용 MDPS12 신호 처리 | [0a99089dc](https://github.com/ssikssik/ssikssik-pilot/commit/0a99089dc37e2b415535f493692b0838ac343554) |
| `shake777` | 1 | — | 기아 K7 기어 단수 표시 | [a0d203003](https://github.com/ssikssik/ssikssik-pilot/commit/a0d20300300d213dac2f81a3f93301fe21567957) |
| `이동윤` | 1 | — | 현대차 보쉬 MRRevo14F 레이더 트랙 지원 | [5e187ab9d](https://github.com/ssikssik/ssikssik-pilot/commit/5e187ab9da726c524ca51aebacc6120802480415) |

### 자동화 도구로 기록된 작성자

| 이름 | 작성 | 공동 | 대표 작업 | 커밋 |
| --- | ---: | ---: | --- | --- |
| `Codex` | 13 | — | SPAS 회귀 테스트 동기화 | [d0dd7d57e](https://github.com/ssikssik/ssikssik-pilot/commit/d0dd7d57e1589915d7ff302ae96559e839a79fcc) |
| `github-actions[bot]` | 4 | 1 | carrot-ssikssik 변경을 main에 병합 | [7682c8d83](https://github.com/ssikssik/ssikssik-pilot/commit/7682c8d83598845532355509a3d6901b7077f882) |
| `copilot-swe-agent[bot]` | 1 | 2 | README 중국어 간체 섹션 추가 | [136262542](https://github.com/ssikssik/ssikssik-pilot/commit/136262542a587099487518ee98d65f79d414cd6b) |

### 공동 작성자로만 기록된 이름

| 이름 | 공동 | 함께 참여한 작업 | 커밋 |
| --- | ---: | --- | --- |
| `Mlnege` | 4 | TensorRT 엔진 생성·캐시 오류 복구와 GPS 재시작 처리 | [c14c2cab0](https://github.com/ssikssik/ssikssik-pilot/commit/c14c2cab0311d1d5316802416b07b2c6429ae721) · [2fe2caf60](https://github.com/ssikssik/ssikssik-pilot/commit/2fe2caf608b30c10e47f951534e88c221240b082) |
| `Seb` | 1 | 토요타 ARS510 레이더의 속도와 대상 해석 수정 | [34932eba9](https://github.com/ssikssik/ssikssik-pilot/commit/34932eba99985556bbed2d2c773431d0ee0d05a1) |
| `TiphTech` | 1 | C3XL의 냉각 대기 중 팬 전원 처리 | [f8a857690](https://github.com/ssikssik/ssikssik-pilot/commit/f8a857690fa1e415be45c934b39573d02d3c7c71) |
| `Yong-seok, Jang` | 1 | 콤마 3 QMI LTE 복구 | [76345a830](https://github.com/ssikssik/ssikssik-pilot/commit/76345a830a7cf896c6c9252963742352d953c628) |
| `chant555` | 1 | 반복해서 중단된 빌드의 복구 조건 개선 | [d80033e91](https://github.com/ssikssik/ssikssik-pilot/commit/d80033e917bf5b017d9e9303280efac6a64236f5) |
| `fourmu` | 1 | 테슬라 Gen2 차량 인식과 기존 차량 호환 처리 | [9518ffdc5](https://github.com/ssikssik/ssikssik-pilot/commit/9518ffdc5dff6e0a2c98123a93fffa33ec5b274d) |
| `gomeng-dev` | 1 | 콤마 3 QMI LTE 복구 | [76345a830](https://github.com/ssikssik/ssikssik-pilot/commit/76345a830a7cf896c6c9252963742352d953c628) |

<details>
<summary>공동 작성자에만 등장하는 기기와 자동화 도구 표기</summary>

| 이름 | 공동 | 예시 커밋 |
| --- | ---: | --- |
| `anthropic-code-agent[bot]` | 2 | [aa6aed9ae](https://github.com/ssikssik/ssikssik-pilot/commit/aa6aed9ae4319e2043a5816e5c62acbf8d990643) |
| `Claude` | 2 | [27c94379f](https://github.com/ssikssik/ssikssik-pilot/commit/27c94379f8b1113ae03e69e5f3016547536e92c9) |
| `Claude Fable 5` | 1 | [c26b21a48](https://github.com/ssikssik/ssikssik-pilot/commit/c26b21a48d296c522e106a201e6c51177b17bd27) |
| `Claude Fable 5.1` | 5 | [0e262a282](https://github.com/ssikssik/ssikssik-pilot/commit/0e262a282240ead1f19f9c65b6bf5ba46f888ce6) |
| `Claude Opus 4.6` | 1 | [9e033f549](https://github.com/ssikssik/ssikssik-pilot/commit/9e033f549186b9feea3b34f04d301a3c521eccc2) |
| `Claude Opus 4.6 (1M context)` | 2 | [a0d203003](https://github.com/ssikssik/ssikssik-pilot/commit/a0d20300300d213dac2f81a3f93301fe21567957) |
| `Claude Opus 4.8` | 2 | [96988e938](https://github.com/ssikssik/ssikssik-pilot/commit/96988e938dfd10810e797f26f8e2be2dd80fd000) |
| `Claude Opus 5.5` | 319 | [0116059a7](https://github.com/ssikssik/ssikssik-pilot/commit/0116059a789dd5c126164ed680fc402cef7048f1) |
| `Comma Device` | 3 | [51058773b](https://github.com/ssikssik/ssikssik-pilot/commit/51058773bd871f6c083e1b559f49bbe00ed595a1) |
| `Copilot` | 10 | [8fec13ec3](https://github.com/ssikssik/ssikssik-pilot/commit/8fec13ec3fc1949d2af71a249dbedace5071ef44) |
| `Copilot Autofix powered by AI` | 2 | [e3a54a596](https://github.com/ssikssik/ssikssik-pilot/commit/e3a54a5964d0f8b59008c1f7de516ddb46b219c6) |
| `openai-code-agent[bot]` | 1 | [aa6aed9ae](https://github.com/ssikssik/ssikssik-pilot/commit/aa6aed9ae4319e2043a5816e5c62acbf8d990643) |

</details>

<details>
<summary>같은 기준으로 Git 기록 확인하기</summary>

```sh
base=03a72681a99e5320abefa62f0f43eff251db2648
git rev-list --count "$base"
git log "$base" --format='%an' | LC_ALL=C sort | uniq -c | sort -rn
git log "$base" --format='%(trailers:key=Co-authored-by,valueonly,separator=%x0a)' \
  | sed 's/[[:space:]]*<.*$//; /^[[:space:]]*$/d' | LC_ALL=C sort | uniq -c | sort -rn
```

</details>

## 라이선스와 출처

저장소 루트의 [LICENSE](LICENSE)와 함께 아래 구성 요소에 동봉된 고지를 확인해 주세요. 사각지대와 운전자 상태 표시에는 [Wayon·sunnypilot의 Custom MIT License](docs/third_party/sunnypilot-bsm-license.md)가 포함됩니다.

| 구성 요소 | 원저작자와 자료 |
| --- | --- |
| openpilot과 기반 라이브러리 | **comma.ai와 기여자** · [openpilot](LICENSE) · [opendbc](opendbc_repo/LICENSE) · [panda](panda/LICENSE) · [rednose](rednose_repo/LICENSE) · [teleoprtc](teleoprtc_repo/LICENSE) · [msgq 소개](msgq_repo/README.md) |
| 신경망 연산 | **the tiny corp** · [tinygrad](tinygrad_repo/LICENSE) |
| 토요타 레이더 | **ARS510 radar contributors** · [레이더 코드](opendbc_repo/opendbc/car/toyota/ars510/LICENSE) |
| Jetlink | **Zeph Leggett** · [콤마용 코드](jetlink_repo/LICENSE) · [당근에서 가져온 사본](third_party/jetlink/LICENSE) |
| CANable 2.0 펌웨어 | **normaldotcom/canable2-fw 기여자** · [원본과 변경 내용](tools/jetlink/canable/README.md) · [라이선스 모음](tools/jetlink/canable/LICENSE.md) |
| Wanted Sans | **The Wanted Sans Project Authors** · [기기용 글꼴](openpilot/selfdrive/assets/fonts/wanted/OFL.txt) · [웹 글꼴](openpilot/selfdrive/carrot/web/assets/fonts/WantedSans-OFL.txt) |
| Pretendard | **Kil Hyung-jin** · [글꼴 고지](openpilot/selfdrive/assets/fonts/Pretendard-LICENSE.txt) |
| 웹 로그 압축 해제 | **Arjun Barrett**의 [fzstd](openpilot/selfdrive/carrot/web/js/vendor/fzstd.LICENSE.txt) · **C. Scott Ananian, Eli Skeggs, Kevin Kwok**의 [seek-bzip](openpilot/selfdrive/carrot/web/js/vendor/seek-bzip.LICENSE.txt) |
| 웹 QR 코드와 영상 | **Kazuhiko Arase**의 [QR Code Generator](openpilot/selfdrive/carrot/web/js/vendor/qrcode-generator.js) · **mux.js 기여자**의 [영상 처리 코드](openpilot/selfdrive/carrot/web/js/vendor/mux-mp4.js)와 [Apache 2.0 고지](openpilot/selfdrive/carrot/web/js/vendor/mux-mp4.LICENSE.txt) |

출처가 누락됐거나 이름 표기를 정정할 때는 해당 원본의 커밋, PR 또는 파일 경로를 함께 남겨 주세요. [README로 돌아가기](README.md)
