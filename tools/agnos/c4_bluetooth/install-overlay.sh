#!/bin/bash
# Install into a mounted, disposable copy of the official 20.8 ext4 image.
set -euo pipefail
root=$(realpath "${1:?mounted system root}")
pkg=$(realpath "${2:?directory with extracted arm64 debs}")
here=$(cd "$(dirname "$0")" && pwd)
[[ "$root" != / && "$(cat "$root/VERSION")" == 20.8 ]]
mountpoint -q "$root"
for path in usr/libexec/bluetooth/bluetoothd usr/bin/btattach usr/bin/bluetoothctl usr/bin/hciconfig usr/sbin/rfkill; do
  install -D -m 0755 "$pkg/$path" "$root/$path"
done
for path in usr/share/doc/bluez/copyright usr/share/doc/rfkill/copyright; do
  install -D -m 0644 "$pkg/$path" "$root/$path"
done
install -d "$root/usr/lib/firmware/qca"
install -D -m 0755 "$here/payload/bluetooth-radio" "$root/usr/comma/bluetooth-radio"
install -D -m 0644 "$here/payload/main.conf" "$root/etc/bluetooth/main.conf"
install -D -m 0644 "$here/payload/carrot-bluetooth.conf" "$root/usr/share/dbus-1/system.d/carrot-bluetooth.conf"
install -D -m 0644 "$here/payload/release" "$root/etc/ssikssik-bluetooth-release"
for unit in bluetooth.service carrot-bluetooth-radio.service; do
  install -D -m 0644 "$here/payload/$unit" "$root/usr/lib/systemd/system/$unit"
done
ln -sfn /usr/lib/systemd/system/carrot-bluetooth-radio.service "$root/etc/systemd/system/multi-user.target.wants/carrot-bluetooth-radio.service"
