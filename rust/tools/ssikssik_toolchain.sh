# Private Ubuntu arm64 tools on AGNOS. Never write to the system toolchain.
# Ubuntu 24.04 ARM64 libx264-164 2:0.164.3108+git31e19f9-1 (matches ssikssik_runtime.py:X264_FILES).
SSIKSSIK_X264_SHA256="86f6821f969333395981f782145b102821462f635d9913903b4c7bd27850b491"

ssikssik_unpack_sdk() {
  if command -v zstd >/dev/null; then
    zstd -dc
    return
  fi
  local py
  for py in "${SSIKSSIK_BUILD_PYTHON:-}" python3 /usr/local/venv/bin/python; do
    [[ -n $py ]] || continue
    if command -v "$py" >/dev/null 2>&1 && "$py" -c 'import zstandard' >/dev/null 2>&1; then
      "$py" -c 'import sys, zstandard; zstandard.ZstdDecompressor().copy_stream(sys.stdin.buffer, sys.stdout.buffer)'
      return
    fi
  done
  echo "Neither zstd nor Python zstandard module is available to unpack SDK" >&2
  return 1
}

ssikssik_fetch() {
  local max_time=$1 url=$2 out=$3 rc=0
  curl --proto '=https' --proto-redir '=https' -fLsS --retry 2 --max-time "$max_time" "$url" -o "$out" || rc=$?
  if ((rc != 0)); then
    echo "Transient download failure (curl exit $rc): $url" >&2
    return 69
  fi
}

ssikssik_verify_x264_file() {
  local path=$1 actual
  [[ ! -L $path && -f $path ]] || return 1
  actual=$(sha256sum -- "$path" 2>/dev/null | cut -d' ' -f1) || return 1
  [[ $actual == "$SSIKSSIK_X264_SHA256" ]]
}

ssikssik_offline_needs_x264() {
  local bins=${1:-} bin
  if [[ -z $bins ]]; then
    return 0
  fi
  for bin in $bins; do
    case $bin in
      openpilot-loggerd|openpilot-webcam|openpilot-webrtcd|openpilot-ssikssik-webrtcd) return 0 ;;
    esac
  done
  return 1
}

ssikssik_stage_x264() {
  local sdk_dir=$1 root_dir=$2 store_dir=$3 required=${4:-1}
  local candidate stage_dir target sdk_x264 sys_x264
  local -a candidates=()

  SSIKSSIK_X264_STAGE_DIR=""

  # (a) SDK-bundled copy (already on LD_LIBRARY_PATH and -Wl,-rpath-link).
  sdk_x264="$sdk_dir/ffmpeg/lib/libx264.so.164"
  if [[ -e $sdk_x264 || -L $sdk_x264 ]]; then
    if ssikssik_verify_x264_file "$sdk_x264"; then
      return 0
    fi
    echo "Refusing unverified libx264.so.164 in SDK: $sdk_x264" >&2
    return 1
  fi

  # (b) Pinned toolchain cache dir (if fetched).
  if [[ -n ${SSIKSSIK_TOOLCHAIN_CACHE:-} ]]; then
    candidates+=(
      "$SSIKSSIK_TOOLCHAIN_CACHE/x264/usr/lib/aarch64-linux-gnu/libx264.so.164"
      "$SSIKSSIK_TOOLCHAIN_CACHE/gcc/usr/lib/aarch64-linux-gnu/libx264.so.164"
    )
  fi
  candidates+=("$store_dir/x264/libx264.so.164")

  # (c) Existing on-device installed bundle copies.
  candidates+=(
    "$root_dir/rust/bin/lib/libx264.so.164"
    "$root_dir/rust/.runtime-active/rust/bin/lib/libx264.so.164"
    "$root_dir/rust/bin/recording/lib/libx264.so.164"
    "$root_dir/rust/bin/webcam/lib/libx264.so.164"
    "$root_dir/rust/bin/webrtc/lib/libx264.so.164"
  )

  # Use a deterministic directory name tied to the pinned digest so RUSTFLAGS
  # stays identical across CI/device runs and does not bust Cargo's cache.
  stage_dir="$store_dir/.x264.${SSIKSSIK_X264_SHA256:0:16}"
  rm -rf -- "$stage_dir"
  mkdir -p "$stage_dir"
  target="$stage_dir/libx264.so.164"
  for candidate in "${candidates[@]}"; do
    if [[ -L $candidate ]]; then
      echo "Ignoring symlinked libx264.so.164: $candidate" >&2
      continue
    fi
    [[ -f $candidate ]] || continue
    rm -f -- "$target"
    cp -- "$candidate" "$target" 2>/dev/null || continue
    if ssikssik_verify_x264_file "$target"; then
      chmod 644 "$target" 2>/dev/null || true
      SSIKSSIK_X264_STAGE_DIR="$stage_dir"
      return 0
    fi
    echo "Ignoring unverified libx264.so.164: $candidate" >&2
    rm -f -- "$target"
  done

  # (d) Host system library (Ubuntu 24.04 ARM64 build hosts).
  sys_x264="${SSIKSSIK_SYSTEM_X264:-/usr/lib/aarch64-linux-gnu/libx264.so.164}"
  if [[ -f $sys_x264 ]]; then
    rm -f -- "$target"
    if cp -- "$sys_x264" "$target" 2>/dev/null && ssikssik_verify_x264_file "$target"; then
      chmod 644 "$target" 2>/dev/null || true
      SSIKSSIK_X264_STAGE_DIR="$stage_dir"
      return 0
    fi
    echo "Ignoring unverified system libx264.so.164: $sys_x264" >&2
    rm -f -- "$target"
  fi

  rm -rf -- "$stage_dir"
  if ((required == 0)); then
    return 0
  fi
  echo "Missing SHA-256-verified libx264.so.164 for offline FFmpeg linking" >&2
  return 1
}

ssikssik_compiler() {
  local mode=$1 manifest=rust/ci/runtime/ssikssik-gcc.sha256
  local part file hash directory cache key
  if [[ ! -x /usr/bin/aarch64-linux-gnu-gcc-13 || ! -x /usr/bin/g++ || ${SSIKSSIK_PRIVATE_GCC:-0} == 1 ]]; then
    key=$(sha256sum "$manifest" | cut -d' ' -f1)
    cache="$store/gcc-$key"
    local need_llvm=0
    case "$mode" in
      offline|all|verify|runtime|release-pack|release-test|device) need_llvm=1 ;;
    esac
    for part in gcc llvm; do
      if [[ $part == llvm && $need_llvm == 0 ]]; then continue; fi
      directory="$cache/$part"
      if [[ ! -d $directory ]]; then
        mkdir -p "$cache"
        (
          tmp=$(mktemp -d "$cache/.unpack.XXXXXXXX")
          trap 'rm -rf -- "$tmp"' EXIT
          while read -r hash file; do
            if [[ $file == pool/main/l/llvm-toolchain-* ]]; then
              [[ $part == llvm ]] || continue
            else
              [[ $part == gcc ]] || continue
            fi
            if [[ -f "$store/debs/${file##*/}" ]]; then
              cp "$store/debs/${file##*/}" "$tmp/input.deb"
            else
              ssikssik_fetch 300 "https://ports.ubuntu.com/ubuntu-ports/$file" "$tmp/input.deb"
            fi
            echo "$hash  $tmp/input.deb" | sha256sum -c -
            dpkg-deb -x "$tmp/input.deb" "$tmp/tools"
          done < "$manifest"
          mv -T "$tmp/tools" "$directory"
        )
      fi
      export LD_LIBRARY_PATH="$directory/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    done
    export SSIKSSIK_TOOLCHAIN_CACHE="$cache"
    export PATH="$cache/gcc/usr/bin:$PATH"
    # The AGNOS 20.8 image already supplies libgcc, startup objects and C++ headers.
    export LIBRARY_PATH="/usr/lib/gcc/aarch64-linux-gnu/13${LIBRARY_PATH:+:$LIBRARY_PATH}"
    export C_INCLUDE_PATH="/usr/lib/gcc/aarch64-linux-gnu/13/include${C_INCLUDE_PATH:+:$C_INCLUDE_PATH}"
    export CPLUS_INCLUDE_PATH="/usr/include/c++/13:/usr/include/aarch64-linux-gnu/c++/13:/usr/include/c++/13/backward:$C_INCLUDE_PATH"
    export CC="$cache/gcc/usr/bin/aarch64-linux-gnu-gcc-13"
    export OPENPILOT_DEVICE_CXX="$cache/gcc/usr/bin/aarch64-linux-gnu-g++-13"
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER="$CC"
    if [[ $need_llvm == 1 ]]; then export LIBCLANG_PATH="$cache/llvm/usr/lib/llvm-18/lib"; fi
  fi
}
