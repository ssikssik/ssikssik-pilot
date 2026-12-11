#!/bin/bash
# Offline tests. Run as root on an arm64 Linux host (no hardware attached).
set -euo pipefail
root=$(realpath "${1:?mounted copy of the system image}")
[[ "$root" != / && "$(cat "$root/VERSION")" == 20.8 ]]
grep -Fxq VARIANT=20.8-ssikssik-bt1 "$root/etc/ssikssik-bluetooth-release"
for bin in /usr/libexec/bluetooth/bluetoothd /usr/bin/btattach /usr/bin/bluetoothctl /usr/bin/hciconfig /usr/sbin/rfkill; do
  [[ -x "$root$bin" ]]
  libs=$(chroot "$root" /usr/bin/ldd "$bin")
  if grep -q 'not found' <<<"$libs"; then echo "$libs" >&2; exit 1; fi
done
chroot "$root" /usr/libexec/bluetooth/bluetoothd --version
chroot "$root" /usr/bin/btattach --version
chroot "$root" /usr/bin/bluetoothctl --version
chroot "$root" /usr/sbin/rfkill --version
chroot "$root" /usr/local/venv/bin/python -B -c 'import jeepney; print("D-Bus client", jeepney.__version__)'
chroot "$root" /usr/bin/python3 -B -c 'import xml.etree.ElementTree as E; E.parse("/usr/share/dbus-1/system.d/carrot-bluetooth.conf")'
chroot "$root" /bin/bash -n /usr/comma/bluetooth-radio
enabled=/etc/systemd/system/multi-user.target.wants
[[ "$(readlink "$root$enabled/carrot-bluetooth-radio.service")" == /usr/lib/systemd/system/carrot-bluetooth-radio.service ]]
[[ ! -e "$root/data/bluetooth/ENABLED" && ! -L "$root$enabled/bluetooth.service" ]]
[[ ! -e "$root/usr/share/dbus-1/system-services/org.bluez.service" ]]
for unit in carrot-bluetooth-radio bluetooth; do
  grep -Fxq 'ConditionPathExists=/data/bluetooth/ENABLED' "$root/usr/lib/systemd/system/$unit.service"
done
# Supply a private /dev/null for the stock units masked to it. Do not expose host devices.
unshare --mount --propagation private bash -eu -c '
  mount -t tmpfs -o nosuid,noexec tmpfs "$1/dev"
  mount -t tmpfs -o mode=1777,nosuid,nodev tmpfs "$1/tmp"
  mount -t tmpfs -o nosuid,nodev tmpfs "$1/run"
  mknod -m 666 "$1/dev/null" c 1 3
  chroot "$1" /usr/bin/systemd-analyze verify bluetooth.service carrot-bluetooth-radio.service
' _ "$root"
echo 'BlueZ executables, systemd units, opt-in flag and D-Bus policy verified.'
