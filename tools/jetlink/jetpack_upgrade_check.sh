#!/usr/bin/env bash
# CI only: turn a disposable ARM64 Ubuntu 24.04 VM into the package state of a
# JetPack 7.2.1 Jetson and let the real helper upgrade it.
set -euo pipefail
[[ ${GITHUB_ACTIONS:-} == true && $EUID == 0 ]] || { echo 'CI only' >&2; exit 1; }
here=$(cd "$(dirname "$0")" && pwd)
export DEBIAN_FRONTEND=noninteractive NEEDRESTART_SUSPEND=1
curl -fsSL https://repo.download.nvidia.com/jetson/jetson-ota-public.asc -o /etc/apt/trusted.gpg.d/jetson-ota-public.asc
printf 'deb https://repo.download.nvidia.com/jetson/%s r39.2 main\n' common som ffmpeg > /etc/apt/sources.list.d/nvidia-l4t-apt-source.list
# The packages refuse to touch firmware when no Jetson is present.
mkdir -p /opt/nvidia/l4t-packages
touch /opt/nvidia/l4t-packages/.nv-l4t-disable-boot-fw-update-in-preinstall
printf 'TNSPEC 3767-300-0001-M.1-1-1-jetson-orin-nano-devkit-super-nvme0n1p1\nTEGRA_CHIPID 0x23\nTEGRA_OTA_BOOT_DEVICE /dev/mtdblock0\n' > /etc/nv_boot_control.conf
# Pin every NVIDIA package to the version that JetPack 7.2.1 asks for.
for r in common som ffmpeg; do curl -fsSL "https://repo.download.nvidia.com/jetson/$r/dists/r39.2/main/binary-arm64/Packages.gz" | gunzip; echo; done > /tmp/nvidia-packages
python3 - > /etc/apt/preferences.d/jetpack.pref <<'P'
import re
found = {}
for block in open("/tmp/nvidia-packages").read().split("\n\n"):
  field = dict(line.split(": ", 1) for line in block.splitlines() if re.match(r"[\w-]+: ", line))
  if field:
    found[field["Package"], field["Version"]] = field.get("Pre-Depends", "") + ", " + field.get("Depends", "")
todo = [key for key in found if re.search(r"(^|-)(39\.2\.1|7\.2\.1)-", key[1])]
pins = {}
while todo:
  name, version = todo.pop()
  if name not in pins and (name, version) in found:
    pins[name] = version
    todo += re.findall(r"([\w.+-]+) \(= ([^)]+)\)", found[name, version])
for name, version in sorted(pins.items()):
  print(f"Package: {name}\nPin: version {version}\nPin-Priority: 1001\n")
P
apt-get -qq update
packages=(nvidia-l4t-core nvidia-l4t-init nvidia-l4t-init-nvgpu nvidia-l4t-cuda nvidia-l4t-cuda-nvgpu nvidia-l4t-3d-core nvidia-l4t-nvpmodel
          nvidia-l4t-tools nvidia-l4t-configs nvidia-l4t-firmware nvidia-l4t-firmware-nvgpu nvidia-l4t-multimedia-nvgpu nvidia-l4t-nvfancontrol)
packages+=(libnvinfer10 libnvinfer-plugin10 libnvonnxparsers10)
if [[ $1 == full ]]; then
  packages+=(nvidia-l4t-kernel nvidia-l4t-kernel-dtbs nvidia-l4t-kernel-oot-modules nvidia-l4t-kernel-nvgpu nvidia-l4t-display-kernel nvidia-l4t-bootloader nvidia-l4t-initrd
             nvidia-l4t-usb-service nvidia-jetpack-runtime=7.2.1-b49)
fi
apt-get -y --no-install-recommends install "${packages[@]}" > /tmp/seed.log 2>&1 || { tail -60 /tmp/seed.log; exit 1; }
dpkg -l | awk '/nvidia-l4t|nvinfer|nvonnx|cuda|tensorrt/ {print $1, $2, $3}'
[[ $(dpkg-query -W -f='${Version}' nvidia-l4t-core) == 39.2.1-* ]]
apt-get clean
rm /etc/apt/preferences.d/jetpack.pref
# The same preference that nvidia-l4t-apt-source ships. Ubuntu has a newer "nvidia-cudnn".
printf 'Package: *\nPin: origin "*.nvidia.com"\nPin-Priority: 600\n' > /etc/apt/preferences.d/nvidia-repo-pin

# The real helper, without the reboot, the server and the systemd unit.
cat > /tmp/drive.py <<'P'
import select, socket, struct, sys, threading, time
sys.path.insert(0, sys.argv[1])
import ssikssik_jetpack as j
carried = {}

def comma():
  """The comma's part, for a Jetson whose own connection fails."""
  while not (j.RUN_DIR / "usb.sock").exists():
    time.sleep(0.1)
  usb = socket.socket(socket.AF_UNIX)
  usb.connect(str(j.RUN_DIR / "usb.sock"))
  streams = {}
  out = b""
  while True:
    j.touch_lease()
    if j.load().get("phase") == "confirm" and not (j.RUN_DIR / "approved").exists():
      print("CONSENT", j.status(usb=True), flush=True)
      (j.RUN_DIR / "approved").touch()
    usb.sendall(struct.pack(">I", len(out)) + out)
    out = b""
    for stream, kind, data in j.frames(j.read_exact(usb, struct.unpack(">I", j.read_exact(usb, 4))[0])):
      if kind == j.OPEN:
        host, port = data.decode().rsplit(":", 1)
        streams[stream] = (socket.create_connection((host, int(port)), 10), host)
        out += j.FRAME.pack(stream, j.OPENED, 0)
      elif stream in streams and kind == j.DATA:
        streams[stream][0].sendall(data)
      elif stream in streams:
        streams.pop(stream)[0].close()
    ready = select.select([sock for sock, _ in streams.values()], [], [], 0.02)[0]
    for stream, (sock, host) in list(streams.items()):
      if sock in ready and len(out) + j.FRAME.size + j.BLOCK <= j.EXCHANGE:
        try:
          data = sock.recv(j.BLOCK)
        except OSError:
          data = b""
        carried[host] = carried.get(host, 0) + len(data)
        out += j.FRAME.pack(stream, j.DATA if data else j.CLOSE, len(data)) + data
        if not data:
          streams.pop(stream)[0].close()

network = j.Network()
if sys.argv[2] == "full":
  online = network.online
  def offline_first(step, before=None):
    def through(port):
      if port is None:
        raise j.Stop("network")
      return step(port)
    return online(through, before)
  network.online = offline_first
  threading.Thread(target=comma, daemon=True).start()
space = j.needed_space
j.needed_space = lambda text: print("SPACE", space(text) // 10**6, "MB", [line for line in text.splitlines() if line.startswith(("Need", "After"))], flush=True) or space(text)
j.touch_lease()
for step in (lambda: j.check(network), lambda: network.online(j.download, before=j.confirm_data), j.install):
  start = time.monotonic()
  if step is j.install: print("NEEDS", j.subprocess.run(["df", "-h", "/"], capture_output=True, text=True).stdout, flush=True)
  step()
  print("STEP OK", round(time.monotonic() - start), j.status(), "MB through the comma:", {h: n // 10**6 for h, n in carried.items()}, flush=True)
if sys.argv[2] == "full" and carried.get("repo.download.nvidia.com", 0) < 10**9:
  sys.exit("the packages did not come through the comma")
P
LC_ALL=C apt-get -qq update
LC_ALL=C apt-get -s -o APT::Get::Assume-Yes=false dist-upgrade libnvinfer11 libnvinfer-plugin11 libnvonnxparsers11 > /tmp/plan
grep -E '^Remv|upgraded,' /tmp/plan
[[ $(dpkg-query -W -f='${Version}' nvidia-l4t-core) == 39.2.1-* ]]
df -h /
python3 -B /tmp/drive.py "$here" "$1"
dpkg --audit
dpkg -l | awk '/nvidia-l4t|nvinfer|nvonnx|cuda|tensorrt/ {print $1, $2, $3}'
df -h /

# The runner's own updates would change the package list below.
systemctl stop unattended-upgrades.service apt-daily.timer apt-daily-upgrade.timer apt-daily.service apt-daily-upgrade.service packagekit.service || true
# The server's start hook: TensorRT 10 goes only after a TensorRT 11 engine was loaded.
old='libnvinfer10 libnvinfer-plugin10 libnvonnxparsers10'
if [[ $1 == full ]]; then old+=' libnvinfer-vc-plugin10 libnvinfer-dispatch10 libnvinfer-lean10'; fi
installed() { dpkg-query -W -f='${db:Status-Status} ${Package} ${Version}\n' | awk '$1 == "installed"' | sort; }
clean() {
  systemd-run --quiet --collect --wait --pipe --unit=ssikssik-trt-clean --property=Type=exec --property=Nice=19 \
    --property=IOSchedulingClass=idle --property=KillMode=mixed --property=TimeoutStopSec=10min --property=UMask=0022 \
    /usr/bin/python3 -I -B -u "$here/ssikssik_jetpack.py" clean /tmp/cache
}
rm -rf /var/lib/ssikssik-jetpack/state.json /tmp/cache
mkdir -p /tmp/cache/engines
installed > /tmp/before
clean
installed | cmp /tmp/before -
sha=$(printf model | sha256sum | cut -d' ' -f1)
printf '{"sha256":"%s","frame_skip":4,"backend":"trt"}' "$sha" > /tmp/cache/last-loaded.json
touch "/tmp/cache/engines/${sha:0:16}.trt11.4.1.31.Orin-sm87".{plan,json}
# Somebody's own package still needs it: keep everything.
mkdir -p /tmp/user/DEBIAN
printf 'Package: trt10-user\nVersion: 1\nArchitecture: arm64\nMaintainer: ci\nDepends: libnvinfer10\nDescription: ci\n' > /tmp/user/DEBIAN/control
dpkg-deb -b /tmp/user /tmp/user.deb > /dev/null
apt-get -y -o DPkg::Lock::Timeout=300 install /tmp/user.deb > /dev/null
installed > /tmp/with-user
clean
installed | cmp /tmp/with-user -
apt-get -y -o DPkg::Lock::Timeout=300 purge trt10-user > /dev/null
time clean
installed > /tmp/after
[[ $(comm -23 /tmp/before /tmp/after | awk '{print $2}') == "$(printf '%s\n' $old | sort)" ]]
[[ -z $(comm -13 /tmp/before /tmp/after) ]]
[[ -z $(dpkg --audit) ]]
ldconfig -p | grep -F libnvinfer.so.11
! ldconfig -p | grep -F libnvinfer.so.10
clean
installed | cmp /tmp/after -
apt-get check
df -h /
echo 'CLEAN OK'
