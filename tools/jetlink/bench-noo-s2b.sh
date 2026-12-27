#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C

if [[ $# != 2 || $1 != --parked || ! -f $2 ]]; then
  echo "사용법: $0 --parked springbock_noo_v8_S2b.onnx" >&2
  exit 2
fi
if [[ $(uname -sm) != "Linux aarch64" ]]; then
  echo 'Jetson ARM64에서 실행하세요.' >&2
  exit 1
fi
here=$(cd -- "$(dirname -- "$0")" && pwd)
server=$here/../jetlink-server
sha=7bd6da6408e755266b1d326aebbdefec6e7415dd5ca923777cda03cb3c9b16e5
work=$(mktemp -d "${TMPDIR:-/tmp}/ssikssik-noo-s2b.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
cp -- "$2" "$work/model.onnx"
printf '%s  %s\n' "$sha" "$work/model.onnx" | sha256sum -c -

source "$here/idle-gpu.sh"
idle_gpu
timeout --kill-after=10 1500 "$server" build "$work/model.onnx" --backend trt --frame-skip 4 --cache "$work/cache"
idle_gpu
unset SSIKSSIK_NOO_V8_PROBE_DIAGNOSTIC SSIKSSIK_NOO_V8_PROBE_SOCKET
SSIKSSIK_NOO_V8_PROBE=1 timeout --kill-after=10 165 "$server" bench --sha256 "$sha" \
  --cache "$work/cache" --backend trt --frame-skip 4 --seconds 120
