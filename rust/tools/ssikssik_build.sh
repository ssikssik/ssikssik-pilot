#!/usr/bin/env bash
# Build on AArch64 Linux. This script never installs an OS, flashes a board,
# changes CPU settings or starts a service. Only runtime stages weights and firmware.
set -euo pipefail
cd "$(dirname "$0")/../.."
root=$PWD
source rust/tools/ssikssik_toolchain.sh
mode=${1:-services}
case "$mode" in
  runtime)
    [[ $# == 2 && ( $2 == cd210 || $2 == cheddar || $2 == dtr6 || $2 == scarab || $2 == k-model ) ]] || { echo "usage: $0 runtime cd210|cheddar|dtr6|scarab|k-model" >&2; exit 2; } ;;
  release-pack)
    shift ;;
  services|support|guidance|offline|offline-test|release-test|obd|ccnc|xiaoge|pose|estimators|sensors|sensor-compare|peripherals|peripherals-test|scarab|modeld|modeld-test|all|replay|test|verify) ;;
  *) echo "usage: $0 [services|support|guidance|offline|offline-test|release-test|obd|ccnc|xiaoge|pose|estimators|sensors|sensor-compare|peripherals|peripherals-test|scarab|modeld|modeld-test|all|replay|test|verify|runtime cd210|runtime cheddar|runtime dtr6|runtime scarab|runtime k-model|release-pack ...]" >&2; exit 2 ;;
esac
[[ $(uname -sm) == "Linux aarch64" ]] || { echo "AArch64 Linux required" >&2; exit 1; }
store=${OPENPILOT_BUILD_STORE:-"$HOME/.cache/ssikssik-rust"}
mkdir -p "$store"
store=$(cd "$store" && pwd -P)
sdk=$store/sdk
base=https://raw.githubusercontent.com/ajouatom/openpilot/dc2179ef31dc07d33ea692b7002702c76799b4b5/device-inputs
if [[ ! -x $sdk/rust/bin/cargo ]]; then
  # Only fetch the two pinned compiler/vendor chunks. Do not replace a
  # different toolchain, extract a camera model or overwrite vehicle files.
  [[ ! -e $sdk ]] || { echo "Incomplete SDK at $sdk" >&2; exit 1; }
  tmp=$(mktemp -d "$store/.sdk.XXXXXXXX")
  trap 'rm -rf -- "$tmp"' EXIT
  for part in sdk.tar.zst.000 sdk.tar.zst.001; do
    if [[ -f device-inputs/$part ]]; then
      cp "device-inputs/$part" "$tmp/"
    else
      ssikssik_fetch 600 "$base/$part" "$tmp/$part"
    fi
  done
  (cd "$tmp" && sha256sum -c - <<'SUM'
f6429c71cceef68e90a35316e5a82e4e08d15a927e7d8ea630fd4acd3c6c0149  sdk.tar.zst.000
675d3568d15749ad4d90a8df2e20eb9957f4c65be34eb9f1b871c781f81976a3  sdk.tar.zst.001
SUM
  )
  mkdir "$tmp/sdk"
  cat "$tmp"/sdk.tar.zst.* | ssikssik_unpack_sdk | tar --no-same-owner -x -C "$tmp/sdk"
  mv -T "$tmp/sdk" "$sdk"
  rm -f -- "$tmp"/sdk.tar.zst.{000,001}
  rmdir "$tmp"
  trap - EXIT
fi
export OPENPILOT_BUILD_STORE="$store" CARGO_HOME="$store/cargo-home"
export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-"$store/target"}
export PATH="$sdk/rust/bin:$sdk/capnp/usr/bin:$PATH"
export CARGO_INCREMENTAL=0 CARGO_PROFILE_RELEASE_LTO=false CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16 CARGO_PROFILE_RELEASE_DEBUG=0
export CC=/usr/bin/gcc CXX="$root/rust/tools/device_cxx.sh" AR=/usr/bin/ar RANLIB=/usr/bin/ranlib
export CXXFLAGS='--param ggc-min-expand=20 --param ggc-min-heapsize=32768'
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=/usr/bin/aarch64-linux-gnu-gcc-13
export LIBCLANG_PATH=/usr/lib/llvm-18/lib OPENPILOT_CAPNP="$sdk/capnp/usr/bin/capnp"
ssikssik_compiler "$mode"
export HOST_CC=$CC HOST_CXX=$CXX HOST_AR=$AR HOST_RANLIB=$RANLIB
export FFMPEG_DIR="$sdk/ffmpeg" STARTUP_UI_RAYLIB_ROOT="$sdk/raylib" OPENPILOT_ORT_ROOT="$sdk/ort"
export ENCODER_LIBYUV_LIB="$sdk/libyuv/lib" LOCATIOND_EIGEN_INCLUDE="$sdk/eigen" PARAMSD_EIGEN_INCLUDE="$sdk/eigen"
export OPENPILOT_OPENCV_ROOT="$sdk/opencv" OPENPILOT_WEBCAM_OPENCV_ROOT="$sdk/opencv"
export RUSTFLAGS=""
for dir in "$sdk/capnp/usr/lib/aarch64-linux-gnu" "$sdk/ffmpeg/lib" "$sdk/opencv/install/lib"; do
  export LD_LIBRARY_PATH="$dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  RUSTFLAGS+=" -C link-arg=-Wl,-rpath-link,$dir"
done
x264_stage=""
cleanup_x264() {
  if [[ -n ${x264_stage:-} ]]; then
    rm -rf -- "$x264_stage"
    x264_stage=""
  fi
}
if [[ $mode == offline || $mode == offline-test || $mode == release-pack || $mode == release-test ]]; then
  x264_required=1
  if [[ $mode == offline && -n ${SSIKSSIK_UPDATE_OUT:-} ]]; then
    if ! ssikssik_offline_needs_x264 "${SSIKSSIK_UPDATE_BINS:-}"; then
      x264_required=0
    fi
  fi
  ssikssik_stage_x264 "$sdk" "$root" "$store" "$x264_required"
  if [[ -n ${SSIKSSIK_X264_STAGE_DIR:-} ]]; then
    x264_stage=$SSIKSSIK_X264_STAGE_DIR
    trap cleanup_x264 EXIT
    export LD_LIBRARY_PATH="$x264_stage${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    RUSTFLAGS+=" -C link-arg=-Wl,-rpath-link,$x264_stage"
  fi
fi
bins=(openpilot-logmessaged openpilot-proclogd-runtime statsd-rs)
peripheral_bins=(--bin ssikssik-bt2 --bin ssikssik-ccnc-lane-type --bin ssikssik-obdd)
assets=()
command=build
case $mode in
  obd)
    bins=(ssikssik-obdd)
    args=(-p openpilot-ssikssik-services --bin "${bins[0]}") ;;
  ccnc|xiaoge)
    command=rustc
    if [[ $mode == ccnc ]]; then
      bins=(ssikssik-ccnc-lane-type)
      args=(-p openpilot-ssikssik-services --features visionipc-ion)
      assets=(openpilot/selfdrive/ssikssik/lane_type/assets/lane_strip_v4.{onnx,json})
    else
      bins=(openpilot-xiaoge)
      args=(-p openpilot-xiaoge --features native-skip-miri,openpilot-msgq/visionipc-ion)
      assets=(openpilot/selfdrive/ssikssik/xiaoge/assets/{lane,v_asm_model}.onnx openpilot/selfdrive/ssikssik/xiaoge/v_asm_web.html)
    fi
    # Use the private OpenCV copies before any inherited SDK library path.
    args+=(--bin "${bins[0]}" -- -C 'link-arg=-Wl,--disable-new-dtags,-rpath,$ORIGIN/lib') ;;
  peripherals)
    args=(-p openpilot-ssikssik-services --bins --features openpilot-ssikssik-services/visionipc-ion) ;;
  peripherals-test)
    # Use shared memory for the simulated camera on the ARM64 build host.
    command=test
    export OPENCV_TEST_LANE_MODEL="$root/openpilot/selfdrive/ssikssik/xiaoge/assets/lane.onnx"
    args=(-p openpilot-ssikssik-services -p openpilot-xiaoge --features openpilot-xiaoge/native-skip-miri --lib --bins --tests) ;;
  scarab)
    args=(-p openpilot-model-runtime --features native-skip-miri --bin ssikssik-scarab) ;;
  modeld|modeld-test)
    args=(-p openpilot-driving-modeld -p openpilot-jetlink -p openpilot-usbgpu -p openpilot-model-runtime
          --features openpilot-driving-modeld/ssikssik,openpilot-driving-modeld/visionipc-ion,openpilot-usbgpu/native-skip-miri)
    if [[ $mode == modeld ]]; then
      args+=(--bin openpilot-driving-modeld --bin jetlinkd-rs --bin offline-qcom-compile --example ssikssik_prediction --example ssikssik_jetlink)
    else
      command=test
      args+=(-p openpilot-modeld -p openpilot-desire -p openpilot-ssikssik --lib --no-fail-fast)
    fi ;;
  guidance)
    bins=(openpilot-navd openpilot-soundd)
    args=(-p openpilot-navd -p openpilot-soundd --features openpilot-navd/native)
    for bin in "${bins[@]}"; do args+=(--bin "$bin"); done ;;
  support)
    bins=(journald-rs openpilot-feedbackd openpilot-micd openpilot-timed openpilot-deleter
          openpilot-cweb-push openpilot-tombstoned openpilot-pigeond openpilot-process-child)
    args=()
    for crate in journald feedbackd micd timed deleter cweb-push tombstoned ublox process-supervision; do
      args+=(-p "openpilot-$crate")
    done
    for bin in "${bins[@]}"; do args+=(--bin "$bin"); done ;;
  services)
    args=(-p openpilot-proclogd -p openpilot-logmessaged -p openpilot-statsd)
    for bin in "${bins[@]}"; do args+=(--bin "$bin"); done ;;
  pose)
    bins+=(openpilot-sensord openpilot-locationd openpilot-process-child)
    args=(-p openpilot-proclogd -p openpilot-logmessaged -p openpilot-statsd
          -p openpilot-sensord -p openpilot-locationd -p openpilot-process-supervision)
    for bin in "${bins[@]}"; do args+=(--bin "$bin"); done
    args+=(--features openpilot-sensord/native,openpilot-locationd/native) ;;
  estimators)
    bins+=(openpilot-sensord openpilot-locationd openpilot-calibrationd openpilot-paramsd openpilot-lagd openpilot-process-child)
    args=(-p openpilot-proclogd -p openpilot-logmessaged -p openpilot-statsd
          -p openpilot-sensord -p openpilot-locationd -p openpilot-process-supervision
          -p openpilot-calibrationd -p openpilot-paramsd -p openpilot-lagd)
    for bin in "${bins[@]}"; do args+=(--bin "$bin"); done
    args+=(--features openpilot-sensord/native,openpilot-locationd/native,openpilot-calibrationd/native-skip-miri,openpilot-paramsd/native) ;;
  sensors)
    bins+=(openpilot-sensord openpilot-locationd openpilot-calibrationd openpilot-paramsd openpilot-lagd
           openpilot-qcomgpsd openpilot-ubloxd openpilot-pigeond openpilot-process-child)
    args=()
    for crate in proclogd logmessaged statsd sensord locationd calibrationd paramsd lagd qcomgpsd ublox process-supervision; do
      args+=(-p "openpilot-$crate")
    done
    for bin in "${bins[@]}"; do args+=(--bin "$bin"); done
    args+=(--features openpilot-sensord/native,openpilot-locationd/native,openpilot-calibrationd/native-skip-miri,openpilot-paramsd/native,openpilot-ublox/native) ;;
  offline-test)
    [[ ! -e /TICI ]] || { echo "Isolated ARM64 host required" >&2; exit 1; }
    command=test
    args=(-p openpilot-bluetooth -p openpilot-ssikssik-navi -p openpilot-loggerd -p openpilot-bridge
          -p openpilot-webcam -p openpilot-webrtc
          --features openpilot-ssikssik-navi/native,openpilot-webcam/native,openpilot-webrtc/native) ;;
  offline)
    [[ ! -e /TICI || -n ${SSIKSSIK_UPDATE_OUT:-} ]] || { echo "Isolated ARM64 host required" >&2; exit 1; }
    # Keep the same native features and SDK as the standalone runtime.
    mapfile -t args < <(python3 -c 'import json; a=json.load(open("rust/ci/runtime/build-args.json")); print(*(a[a.index("-p"):a.index("--bin")] + a[-2:]),sep="\n")')
    mapfile -t bins < <(PYTHONPATH="$root" python3 -B -c 'from openpilot.system.manager.rust_offline import OFFLINE; print(*(b for group in OFFLINE.values() for b in group.services.values()),sep="\n")')
    [[ ${args[0]} == -p && ${#bins[@]} -gt 0 ]]
    for bin in "${bins[@]}"; do args+=(--bin "$bin"); done
    args+=(--example ssikssik_media) ;;
  all|verify|runtime|release-pack)
    mapfile -t args < <(python3 -c 'import json; args=json.load(open("rust/ci/runtime/build-args.json")); print(*args[args.index("-p"):],sep="\n")')
    [[ ${args[0]} == -p ]] ;;
  test)
    command=test
    args=(--lib "${peripheral_bins[@]}" --no-fail-fast)
    for crate in desire ssikssik-services runtime-launcher proclogd logmessaged statsd jetlink driving-modeld card \
                 selfdrived controlsd ssikssik-man ssikssik-navi plannerd radard managed-entry; do
      args+=(-p "openpilot-$crate")
    done
    args+=(--features openpilot-card/native,openpilot-ssikssik-man/native-skip-miri,openpilot-ssikssik-navi/native,openpilot-controlsd/native,openpilot-plannerd/native-skip-miri,openpilot-radard/native-skip-miri
           -- --include-ignored) ;;
  release-test)
    # Gate the published runtime on installer, driving, settings and external HUD tests.
    # Same features as the release build, limited to the packages under test.
    command=test
    args=(--lib --no-fail-fast)
    for crate in blink can card cluster controlsd desire driving-modeld mapsd plannerd runtime-installer ssikssik-man ssikssik-server updated; do
      args+=(-p "openpilot-$crate")
    done
    args+=(--features openpilot-card/native,openpilot-cluster/native-media,openpilot-controlsd/native,openpilot-driving-modeld/visionipc-ion,openpilot-mapsd/native,openpilot-plannerd/native-skip-miri,openpilot-ssikssik-man/native-skip-miri) ;;
  sensor-compare) args=(-p openpilot-ssikssik --example ssikssik_sensors) ;;
  replay) args=(-p openpilot-driving-modeld --example desire_replay) ;;
esac
ssikssik_cargo() {
  local action=$1
  shift
  cargo --config 'source.crates-io.replace-with="device-vendor"' --config "source.device-vendor.directory=\"$sdk/vendor\"" \
    "$action" --manifest-path rust/Cargo.toml --locked --offline --release --target aarch64-unknown-linux-gnu \
    -j "${CARGO_BUILD_JOBS:-4}" "$@"
}
dest="$CARGO_TARGET_DIR/aarch64-unknown-linux-gnu/release"
if [[ $mode == verify || $mode == runtime || $mode == release-pack ]]; then
  # The upstream eGPU package test uses descriptors only, never weights.
  fixtures="$store/egpu-test"
  if [[ -d device-inputs/usbgpu-models ]]; then
    fixtures="$root/device-inputs/usbgpu-models"
  else
    while read -r digest file; do
      [[ $file =~ ^[0-9a-f]{64}/(manifest|model[.]hcq(-meta)?)[.]json$ ]] || exit 1
      if [[ ! -f "$fixtures/$file" ]]; then
        mkdir -p "$(dirname "$fixtures/$file")"
        tmpfile=$(mktemp "$fixtures/$file.XXXXXXXX")
        trap 'rm -f -- "$tmpfile"' EXIT
        ssikssik_fetch 600 "$base/usbgpu-models/$file" "$tmpfile"
        echo "$digest  $tmpfile" | sha256sum -c -
        mv "$tmpfile" "$fixtures/$file"
        trap - EXIT
      fi
    done < rust/ci/runtime/egpu-test.sha256
  fi
  (cd "$fixtures" && sha256sum -c "$root/rust/ci/runtime/egpu-test.sha256")
  export SSIKSSIK_EGPU_FIXTURES="$fixtures"
  if [[ $mode == runtime ]]; then
    ssikssik_cargo build "${args[@]}" --bin offline-qcom-compile -p openpilot-manager-catalog --example ssikssik_plan --example ssikssik_runtime
    export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
    exec python3 rust/tools/ssikssik_runtime.py "$dest" --model "$2" --base "$base"
  fi
  if [[ $mode == release-pack ]]; then
    ssikssik_cargo build "${args[@]}"
    export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
    exec python3 rust/tools/ssikssik_release_pack.py "$dest" --base "$base" "$@"
  fi
  # Test in the build directory. Never replace a selected runtime during verification.
  export OPENCV_TEST_LANE_MODEL="$root/openpilot/selfdrive/ssikssik/xiaoge/assets/lane.onnx"
  mapfile -t packages < <(python3 -c 'import json; a=json.load(open("rust/ci/runtime/build-args.json")); print(*(a[a.index("-p"):a.index("--bin")] + a[-2:]),sep="\n")')
  [[ ${packages[0]} == -p ]]
  packages+=(-p openpilot-ssikssik)
  python3 rust/tools/ssikssik_catalog.py --check
  packages+=(-p openpilot-manager-catalog -p openpilot-desire -p openpilot-managed-entry -p openpilot-ui-core)
  ssikssik_cargo build "${args[@]}" -p openpilot-manager-catalog --example ssikssik_plan --example ssikssik_limits \
    --example ssikssik_curve --example ssikssik_scans
  python3 rust/tools/ssikssik_manager.py "$dest"
  if [[ -n ${SSIKSSIK_EV4_REFERENCE:-} ]]; then
    "$dest/examples/ssikssik_limits" < "$SSIKSSIK_EV4_REFERENCE"
  fi
  if [[ -n ${SSIKSSIK_EV4_OBSERVATIONS:-} ]]; then
    "$dest/examples/ssikssik_curve" < "$SSIKSSIK_EV4_OBSERVATIONS/curve.bin"
    "$dest/examples/ssikssik_scans" < "$SSIKSSIK_EV4_OBSERVATIONS/scans.bin"
  fi
  ssikssik_cargo test "${packages[@]}" --lib "${peripheral_bins[@]}" --bin openpilot-mapsd --no-fail-fast
  ssikssik_cargo test "${packages[@]}" --lib curve_settings -- --ignored
  exit 0
fi
if [[ $mode == offline-test ]]; then
  ssikssik_cargo test "${args[@]}" --lib
  scratch=$(mktemp -d)
  ipc=$(mktemp -d /dev/shm/msgq_rust-probe-video-XXXXXXXX)
  trap 'cleanup_x264; rm -rf -- "$scratch" "$ipc"' EXIT
  export OPENPILOT_PREFIX="${ipc##*/msgq_}" PARAMS_ROOT="$scratch/params" SSIKSSIK_TEST_CLIP="$scratch/camera.mp4"
  "$sdk/ffmpeg/bin/ffmpeg" -loglevel error -f lavfi -i color=c=blue:s=320x240:r=20 -frames:v 5 -c:v libx264 -threads 1 "$SSIKSSIK_TEST_CLIP"
  ssikssik_cargo test "${args[@]}" --test ssikssik_capture -- --ignored
  exit 0
fi
# The pull worker runs a subset of an existing recipe, never its install step.
# Retain the recipe's feature set, including feature unification across packages.
if [[ -n ${SSIKSSIK_UPDATE_OUT:-} ]]; then
  case "$mode" in
    services|support|guidance|pose|estimators|sensors|obd|ccnc|xiaoge|offline) ;;
    *) exit 2 ;;
  esac
  # Stable path strings in Rust panics and native __FILE__ across build hosts.
  export RUSTFLAGS="$RUSTFLAGS --remap-path-prefix=$root=/ssikssik/src --remap-path-prefix=$sdk=/ssikssik/sdk --remap-path-prefix=$CARGO_TARGET_DIR=/ssikssik/target"
  maps="-ffile-prefix-map=$root=/ssikssik/src -ffile-prefix-map=$sdk=/ssikssik/sdk -ffile-prefix-map=$CARGO_TARGET_DIR=/ssikssik/target"
  export CFLAGS="${CFLAGS:-} $maps" CXXFLAGS="$CXXFLAGS $maps"
  out=$SSIKSSIK_UPDATE_OUT
  [[ -d $out && -n ${SSIKSSIK_UPDATE_BINS:-} ]]
  read -r -a selected <<< "$SSIKSSIK_UPDATE_BINS"
  [[ ${#selected[@]} -gt 0 ]]
  filtered=()
  for ((i=0; i<${#args[@]}; i++)); do
    case ${args[i]} in
      --bin|--example) ((i+=1)) ;;
      --) break ;;
      *) filtered+=("${args[i]}") ;;
    esac
  done
  for bin in "${selected[@]}"; do
    [[ $bin =~ ^[a-z0-9_-]+$ && " ${bins[*]} " == *" $bin "* ]] || exit 2
    filtered+=(--bin "$bin")
  done
  if ((i < ${#args[@]})); then filtered+=("${args[@]:i}"); fi
  ssikssik_cargo "$command" "${filtered[@]}"
  for bin in "${selected[@]}"; do
    [[ ! -e "$out/$bin" && ! -L "$out/$bin" ]]
    install -m755 "$dest/$bin" "$out/$bin"
  done
  exit 0
fi
ssikssik_cargo "$command" "${args[@]}"
if [[ $mode == release-test ]]; then
  # Exercise resumable model downloads with loopback HTTP before publishing.
  ssikssik_cargo test "${args[@]}" -p openpilot-jetlink client::model_cache::
fi
if [[ $mode == test || $mode == release-test || $mode == modeld-test || $mode == peripherals-test ]]; then exit 0; fi
if [[ $mode == offline ]]; then
  cleanup_x264
  trap - EXIT
  export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
  exec python3 -B rust/tools/ssikssik_offline.py "$dest"
fi
if [[ $mode == peripherals ]]; then
  printf '%s\n' "$dest/ssikssik-bt2" "$dest/ssikssik-ccnc-lane-type" "$dest/ssikssik-obdd"
  exit 0
fi
if [[ $mode == scarab ]]; then
  echo "$dest/ssikssik-scarab"
  exit 0
fi
if [[ $mode == modeld ]]; then
  printf '%s\n' "$dest/openpilot-driving-modeld" "$dest/jetlinkd-rs" "$dest/examples/ssikssik_prediction" "$dest/offline-qcom-compile" "$dest/examples/ssikssik_jetlink"
  exit 0
fi
if [[ $mode == sensor-compare ]]; then
  echo "$dest/examples/ssikssik_sensors"
  exit 0
fi
if [[ $mode == replay ]]; then
  echo "$dest/examples/desire_replay"
  exit 0
fi
# The extended opt-in bundle lives separately; no mode overwrites another.
directory=rust/bin
case $mode in
  guidance|support|sensors|estimators|pose|obd|ccnc|xiaoge) directory=rust/bin/$mode ;;
esac
mkdir -p "$directory"
rm -f "$directory/ssikssik-services.sha256"
for bin in "${bins[@]}"; do
  install -m755 "$dest/$bin" "$directory/.$bin.new"
  mv "$directory/.$bin.new" "$directory/$bin"
done
if [[ $mode == ccnc || $mode == xiaoge ]]; then
  mkdir -p "$directory/lib"
  for lib in libopencv_{dnn,imgproc,core}.so.413; do
    install -m644 "$sdk/opencv/install/lib/$lib" "$directory/lib/.$lib.new"
    mv "$directory/lib/.$lib.new" "$directory/lib/$lib"
    assets+=("$directory/lib/$lib")
  done
fi
sha256sum "${bins[@]/#/$directory/}" "${assets[@]}" openpilot/cereal/{log,custom,deprecated}.capnp \
  opendbc_repo/opendbc/car/car.capnp openpilot/cereal/services.py > "$directory/.services.tmp"
mv "$directory/.services.tmp" "$directory/ssikssik-services.sha256"
