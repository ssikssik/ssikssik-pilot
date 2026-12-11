#!/usr/bin/env bash
# Pinned Jetlink release with N16 and opt-in parked USB Wi-Fi sharing. Build off-device.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=${1:?supply an empty build directory}
rev=214c31c81e7d983a3853808d8afd1a1376bf0711
mkdir -p "$src"
[[ -z $(ls -A "$src") ]] || { echo "Build directory is not empty" >&2; exit 1; }
git -C "$src" init -q
git -C "$src" fetch --depth 1 https://github.com/zoompilot/jetlink.git "$rev"
git -C "$src" checkout -q --detach "$rev"
for patch in n16 wifi trt-cache; do
  git -C "$src" apply --check "$here/$patch.patch"
  git -C "$src" apply "$here/$patch.patch"
done
cp "$here/ssikssik_wifi.py" "$src/"
cd "$src"
export JETLINK_VERSION=0.10.4-ssikssik-n16.2
if [[ ${2:-} == --source-only ]]; then exit 0; fi
scripts/build-linux.sh linux-aarch64 server
(cd dist && sha256sum -c "jetlink-server-$JETLINK_VERSION-linux-aarch64.tar.gz.sha256")
