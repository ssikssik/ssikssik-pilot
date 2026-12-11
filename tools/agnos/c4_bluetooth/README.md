# 콤마 4용 AGNOS 20.8 블루투스 리모컨 이미지

공식 20.8 시스템 이미지에 BlueZ 5.72와 리모컨용 서비스만 추가한다. 부팅 이미지는 공식 20.8 커널에 당근 WCN3990 패치를 적용하고, 직렬 프로필(RFCOMM)을 끈 뒤 공식 빌더 함수로 만든다. 기존 씩씩파일럿 웹 설정과 버튼 매핑을 사용한다.

라디오는 웹 설정에서 사용자가 켜면 동작한다. 부팅 시에는 공식 `boot.service`가 데이터를 마운트한 뒤 `/data/bluetooth/ENABLED`를 확인한다. 현재 부팅 슬롯의 블루투스 펌웨어를 읽기 전용으로 마운트하고, 페어링 정보는 `/data/bluetooth`에 보존한다. 사용자가 이미 라디오를 켜 둔 기기는 재부팅할 때 그 설정을 따른다. GPS는 ttyHS0, 블루투스는 ttyHS1을 사용한다.

공식 앱의 OS 버전 검사에 맞춰 `/VERSION`은 `20.8`이다. 변형 이미지의 식별 정보는 `/etc/ssikssik-bluetooth-release`에 있다. 이후 다른 AGNOS 이미지를 설치하면 그 이미지에 포함된 블루투스 지원 여부가 적용된다.

## 다시 빌드하기

ARM64 Ubuntu 20.04 가상 머신에서 실행한다. 빌드와 이미지 검사는 루프 마운트가 가능한 환경과 임시 디스크 여유 공간 약 30 GB를 사용한다. 공식 커널 빌더와 같은 GCC, make, ccache, bc, flex, bison, Python 2(`python`), Python 3, libssl-dev, libelf-dev 및 openssl을 준비한다. 이미지 작업에는 android-sdk-libsparse-utils, device-tree-compiler, e2fsprogs, util-linux, curl, git, xz-utils가 필요하다.

한 디렉터리에 다음 입력 파일을 둔다.

- 공식 20.8의 `boot`, `system` XZ 파일을 아래 매니페스트에서 받아 각각 `stock-boot.img.xz`, `stock-system.img.xz`로 저장한다. [공식 0.11.3 매니페스트](https://github.com/commaai/openpilot/blob/825e2ae257c71c006870175b6ad510b2e501dfe2/openpilot/common/hardware/comma/agnos.json)
- Ubuntu Noble arm64 저장소에서 `bluez_5.72-0ubuntu5.8_arm64.deb`와 `rfkill_2.39.3-9ubuntu6.7_arm64.deb`를 준비한다. 두 패키지와 입력 이미지의 해시를 빌드 중 검사한다.

```sh
sudo ./build.sh /path/to/inputs /path/to/new-output
```

결과는 서명된 `boot.img.xz`, Android sparse 형식의 `system.img.xz`, 압축 파일의 `SHA256SUMS`이다. 두 이미지는 한 쌍이다. 빌드 스크립트는 로컬 파일을 생성한다. 실제 기기의 부팅과 무선 리모컨 페어링은 별도 하드웨어 검증 항목이다.

## 검증 범위와 출처

- `check-boot.py`는 순정·빌드 이미지의 서명, 부팅 인자, 내장 커널 설정, 콤마 4 기기 트리의 GPS·블루투스 UART를 검사한다.
- 시스템 이미지는 압축을 해제하고 원시 ext4로 복원해 원본 빌드 출력과 바이트 단위로 비교한다. `e2fsck`, ARM64 실행 파일과 라이브러리, systemd 서비스, D-Bus 설정을 확인한다. `test-slots.sh`는 슬롯 누락과 중복을 포함한 펌웨어 선택을 검사한다.
- 별도 ARM64 VM에서 BlueZ의 가상 컨트롤러 두 개(`btvirt -l2`)를 사용해, 씩씩파일럿의 실제 D-Bus 클라이언트가 `comma` 계정으로 검색·페어링·신뢰 등록을 수행하는지도 확인했다.
- [공식 AGNOS 빌더](https://github.com/commaai/agnos-builder/tree/65b6cbf5e23514a2fed1c1ee79687364fda1e150), [공식 SDM845 커널](https://github.com/commaai/agnos-kernel-sdm845/tree/17cbf506c481e84827f309d5f55f7df71a0694f7), [당근 WCN3990 패치와 초기화 코드](https://github.com/ajouatom/agnos-builder/tree/f5b3f77e59f1917f95e0752630ca08050463eede).
