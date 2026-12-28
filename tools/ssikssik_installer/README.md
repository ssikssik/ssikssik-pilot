# 콤마 3X·4용 ssikssik-pilot main 통합 초기 설치기

초기 설정의 **Custom Software**에 `ssikssik.github.io/install/main`을 입력하세요. 두 기기 모두 실기기 첫 부팅 검증 전인 시험판입니다.

AGNOS 20.8 또는 20.8-carrot-bt1에서 기기를 자동으로 구분합니다. 콤마 4용 bt2는 /VERSION에 20.8을 표시합니다. 콤마 3(tici)와 알 수 없는 기기에서는 설치를 시작하지 않습니다.

| 기기 | 설치 화면 | main 첫 실행 시 OS |
| --- | --- | --- |
| 콤마 3X (tizi) | 2160×1080 | 20.8-carrot-bt1이 아니면 OS 업데이트 절차가 시작됩니다. |
| 콤마 4 (mici) | 536×240 | 기존 콤마 4용 OS 업데이트 정책을 따릅니다. |

설치기는 OS를 직접 기록하지 않습니다. 기기에서 직접 실행하거나 기존 설치의 브랜치 전환용으로 사용하지 마세요.

- GitHub의 ssikssik/ssikssik-pilot에서 설치 시점의 main을 새로 받습니다. 이전 캐시와 Rust 런타임은 사용하지 않습니다.
- /data/continue.sh 또는 /data/openpilot.before-ssikssik이 이미 있으면 중단합니다. 초기 설정 중 남아 있는 /data/openpilot은 새 소스 검증 후 /data/openpilot.before-ssikssik으로 보존합니다. 백업은 자동 삭제하지 않습니다.
- 부팅 스크립트를 게시하기 전 일반 오류가 발생하면 이전 폴더 복원을 시도합니다. 전원 차단, 디스크 고장, 첫 부팅 실패까지 자동 복구하지 않습니다. 백업이 남은 경우 내용을 확인하기 전에는 삭제하지 마세요.
- 새 복제본은 b3062732a5 기준 약 1.5 GiB입니다. 첫 빌드, OS 업데이트, 기존 백업을 위한 여유 공간이 더 필요합니다.
- **콤마 4에서만 main 첫 부팅 후 주차·시동 OFF 조건에서 bt2 시험판이 별도 확인 없이 설치될 수 있습니다.** [OS 변경 및 복귀 안내](../agnos/c4_bluetooth/README.md)를 먼저 읽어 주세요.

## 빌드 및 검증

저장소 루트에서 실행합니다. ARM64 Linux용 C 컴파일러와 대상의 glibc 2.38 이상, GLESv2, EGL, gbm, drm 공유 라이브러리가 필요합니다. raylib과 글꼴은 저장소의 파일을 사용합니다.

```sh
python3 -m unittest discover -s tools/ssikssik_installer -v
mkdir -p tools/ssikssik_installer/build
python3 tools/ssikssik_installer/build.py tools/ssikssik_installer/build/ssikssik-pilot-main
```

교차 빌드 시 마지막 명령에 다음 옵션을 추가합니다. 시험 빌드에서는 Zig 0.14.1과 Ubuntu 24.04 arm64 라이브러리를 사용했습니다.

```sh
--cc 'python3 -m ziglang cc -target aarch64-linux-gnu.2.38' --libdir /path/to/usr/lib/aarch64-linux-gnu
```

콤마 3X와 4 각각에서 공유 라이브러리 로딩, 초기 설정 화면, 최초 부팅은 아직 확인하지 않았습니다. 공개할 때는 ELF 원본을 HTTPS로 제공하고 최종 주소에서 다시 받은 파일을 cmp로 비교합니다. install.sh는 빌드에 포함되는 내부 파일입니다.
