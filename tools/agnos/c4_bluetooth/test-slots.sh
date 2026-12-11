#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
source "$here/payload/bluetooth-radio"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp"/sd{a1,b2,c3}
echo PARTNAME=bluetooth_a > "$tmp/sda1/uevent"
echo PARTNAME=bluetooth_b > "$tmp/sdb2/uevent"
echo PARTNAME=bluetooth_a_backup > "$tmp/sdc3/uevent"
[[ $(firmware_device 'quiet androidboot.slot_suffix=_a' "$tmp") == /dev/sda1 ]]
[[ $(firmware_device 'androidboot.slot_suffix=_b quiet' "$tmp") == /dev/sdb2 ]]
for args in 'quiet' 'androidboot.slot_suffix=' 'androidboot.slot_suffix=_c' 'androidboot.slot_suffix=_a androidboot.slot_suffix=_b'; do
  if firmware_device "$args" "$tmp"; then exit 1; fi
done
echo PARTNAME=bluetooth_a > "$tmp/sdc3/uevent"
if firmware_device 'androidboot.slot_suffix=_a' "$tmp"; then exit 1; fi
if firmware_device 'androidboot.slot_suffix=_b' "$tmp/missing"; then exit 1; fi
echo 'Both valid slots and six invalid or ambiguous cases verified.'
