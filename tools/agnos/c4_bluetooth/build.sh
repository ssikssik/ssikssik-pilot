#!/bin/bash
# Build two local images in a disposable native ARM64 Linux environment.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
inputs=$(realpath "${1:?directory with the official images and the two Ubuntu debs}")
out=$(realpath -m "${2:?new output directory}")
[[ $(uname -sm) == 'Linux aarch64' && $EUID == 0 && ! -e "$out" ]]
work=$(mktemp -d)
cd "$work"
mkdir -p sources/agnos-kernel-sdm845 sources/tools root packages
cleanup() {
  cd /
  if mountpoint -q "$work/root"; then umount "$work/root" || return; fi
  rm -rf "$work"
}
trap cleanup EXIT

base=65b6cbf5e23514a2fed1c1ee79687364fda1e150
kernel=17cbf506c481e84827f309d5f55f7df71a0694f7
donor=f5b3f77e59f1917f95e0752630ca08050463eede
fetch() { curl --fail --location --silent --show-error --retry 2 "$1" -o "$2"; }
sum() { printf '%s  %s\n' "$1" "$2" | sha256sum -c -; }
sum f5eec123c2499e336f0d768a94d60ff7309549b5e9509552ee9198a72cbd802d "$inputs/stock-system.img.xz"
bluez="$inputs/bluez_5.72-0ubuntu5.8_arm64.deb"
rfkill="$inputs/rfkill_2.39.3-9ubuntu6.7_arm64.deb"
sum 88fbffa6ef5a816704240d99f4558fb33dd3b3346ed50eb713fab5b7e6c5ab69 "$bluez"
sum 9c4c5f9cbb0b1edbe1dd2c416fe1cb162ea206d868fac53c2e20a77f0ab5bcd2 "$rfkill"
fetch "https://codeload.github.com/commaai/agnos-kernel-sdm845/tar.gz/$kernel" kernel.tar.gz
sum 9dfbf6262c2e32885bb235ceb7ddea94188b4eb20ca70164e4bd92f121c64410 kernel.tar.gz
tar -xzf kernel.tar.gz -C sources/agnos-kernel-sdm845 --strip-components=1
for path in build_kernel.sh tools/mkbootimg vble-qti.key; do
  fetch "https://raw.githubusercontent.com/commaai/agnos-builder/$base/$path" "sources/$path"
done
chmod +x sources/tools/mkbootimg
fetch "https://raw.githubusercontent.com/ajouatom/agnos-builder/$donor/patches/bluetooth-wcn3990.patch" bluetooth.patch
sum 11a56a334f6e1f7847f8cb44355edbf5126a44b0a4f3f2f65b009844258f020d bluetooth.patch
(
  cd sources/agnos-kernel-sdm845
  git apply --check "$work/bluetooth.patch"
  git apply "$work/bluetooth.patch"
  scripts/config --file arch/arm64/configs/tici_defconfig --disable BT_RFCOMM
)
(
  cd sources
  export DIR=$PWD TOOLS=$PWD/tools TMP_DIR=$work/pack-boot OUTPUT_DIR=$work/kernel-output BOOT_IMG=./boot.img DEFCONFIG=tici_defconfig
  export KBUILD_BUILD_TIMESTAMP='Thu Dec 10 00:00:00 UTC 2026' KBUILD_BUILD_USER=ssikssik
  sed -n '/^build_kernel() {$/,/^}$/p' build_kernel.sh > "$work/build-kernel-function.sh"
  source "$work/build-kernel-function.sh"
  build_kernel
)
mkdir "$work/result"
xz -3 -T2 -c kernel-output/boot.img > result/boot.img.xz
openssl pkey -in sources/vble-qti.key -pubout -out boot.pub
python3 "$here/check-boot.py" "$inputs/stock-boot.img.xz" result/boot.img.xz boot.pub

xz -dc "$inputs/stock-system.img.xz" > stock.sparse
simg2img stock.sparse system.raw
sum 51242fd7fc3802fa56777cc442110a13c671015d6bbd5438bcff7d785c74813f system.raw
dpkg-deb -x "$bluez" packages
dpkg-deb -x "$rfkill" packages
mount -o loop,rw system.raw root
"$here/install-overlay.sh" root packages
umount root
e2fsck -fn system.raw
img2simg system.raw system.img
xz -3 -T3 -c system.img > result/system.img.xz
xz -dc result/system.img.xz > restored.sparse
cmp system.img restored.sparse
simg2img restored.sparse restored.raw
cmp system.raw restored.raw
e2fsck -fn restored.raw
mount -o loop,ro,noload restored.raw root
"$here/check-system.sh" root
"$here/test-slots.sh"
umount root
(cd result && sha256sum boot.img.xz system.img.xz > SHA256SUMS)
mkdir -p "$(dirname "$out")"
mv -T result "$out"
