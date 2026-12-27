#!/usr/bin/env bash
# Pinned Jetlink release with N16 and opt-in parked USB Wi-Fi sharing. Build off-device.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=${1:?supply an empty build directory}
flavor=linux-aarch64
case ${2:-} in
  ""|--source-only) ;;
  --jetpack-7.2.2) flavor=linux-aarch64-trt11 ;;
  *) echo "Usage: $0 BUILD_DIR [--source-only|--jetpack-7.2.2]" >&2; exit 2 ;;
esac
rev=c4261f1b319141aee654194625a6d95c15c33667
mkdir -p "$src"
[[ -z $(ls -A "$src") ]] || { echo "Build directory is not empty" >&2; exit 1; }
git -C "$src" init -q
git -C "$src" fetch --depth 1 https://github.com/zoompilot/jetlink.git "$rev"
git -C "$src" checkout -q --detach "$rev"
for patch in n16 wifi trt-cache update host-ip noo-v8 trt-progress trt-clean clocks; do
  git -C "$src" apply --check "$here/$patch.patch"
  git -C "$src" apply "$here/$patch.patch"
done
cp "$here/NooV8.swift" "$here/JetsonAddresses.swift" "$here/USBUpdate.swift" "$here/TrtSpace.swift" "$src/JetlinkKit/Sources/JetlinkServer/"
cp "$here/NooV8Tests.swift" "$here/JetsonAddressesTests.swift" "$here/TrtSpaceTests.swift" "$src/JetlinkKit/Tests/JetlinkServerTests/"
cp "$here/ssikssik_update.py" "$here/ssikssik_wifi.py" "$here/ssikssik_jetpack.py" "$src/"
cd "$src"
export JETLINK_VERSION=0.11.2-ssikssik-0.9.8a
if [[ ${2:-} == --source-only ]]; then exit 0; fi
if [[ $flavor == linux-aarch64-trt11 ]]; then
  helper_rev=e1a96f9346630850fcd9d409fdeaf99fb37595fe
  installer_rev=$helper_rev
  installer_sha=98451f9006363a7c1b3f37cf8a64a3f99028e72d5d016962caed36170274e942
else
  helper_rev=5299378e46ef3a83dfabfaa26cdcb8958a81c4f3
  installer_rev=2bfc8edc0db6379c7fb0c9f65b3dc57773bf9e78
  installer_sha=4e11e96962b51222c3004da32fe05959bc021e71c2782e708d15d6f63b38220d
fi
curl -fsSL --retry 3 "https://raw.githubusercontent.com/ssikssik/ssikssik-jetson/$installer_rev/install-n16.sh" -o usb-install.sh
printf '%s  usb-install.sh\n' "$installer_sha" | sha256sum -c -
git init -q helper-src
git -C helper-src fetch --depth 1 https://github.com/ssikssik/ssikssik-jetson.git "$helper_rev"
git -C helper-src checkout -q --detach "$helper_rev"
mkdir -m 755 noo-v8
for f in auto-helper.sh auto_helper.py check-inference.sh idle-gpu.sh; do
  install -m 644 "helper-src/noo-v8/$f" "noo-v8/$f"
done
install -m 755 "$here/bench-noo-s2b.sh" noo-v8/bench-noo-s2b.sh
chmod 755 noo-v8/*.sh
scripts/build-linux.sh "$flavor" server
(cd dist && sha256sum -c "jetlink-server-$JETLINK_VERSION-$flavor.tar.gz.sha256")
# One-time bootstrap accepted by the original n16.4 verifier. The executable
# reads VERSION from its own package. Freeze this artifact after publication.
if [[ $JETLINK_VERSION == 0.10.4-ssikssik-0.5 ]]; then
  JETLINK_VERSION=0.10.4-ssikssik-n16.5 scripts/build-linux.sh linux-aarch64 server
  (cd dist && sha256sum -c jetlink-server-0.10.4-ssikssik-n16.5-linux-aarch64.tar.gz.sha256)
fi
