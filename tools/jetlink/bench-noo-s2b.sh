#!/usr/bin/env bash
set -euo pipefail
umask 077
export LC_ALL=C

if [[ ( $# != 2 && $# != 3 ) || $1 != --parked || ! -f $2 || ( $# == 3 && $3 != --prepare ) ]]; then
  echo "사용법: $0 --parked springbock_noo_v8_S2b.onnx [--prepare]" >&2
  exit 2
fi
if [[ $(uname -sm) != "Linux aarch64" ]]; then
  echo 'Jetson ARM64에서 실행하세요.' >&2
  exit 1
fi
prepare=${3:-}
if [[ $prepare == --prepare ]]; then
  [[ $EUID == 0 ]] || { echo '서버용 엔진을 준비하려면 sudo로 실행하세요.' >&2; exit 1; }
  exec 9>/run/lock/ssikssik-n16-install.lock
  flock -n 9
  exec 8>/run/ssikssik-noo-v8.lock
  flock -n 8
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
  --cache "$work/cache" --backend trt --frame-skip 4 --seconds 120 | tee "$work/report"
prefix=${sha:0:16}
grep -Eq "^model $prefix, 240[01] frames at 20 Hz over 120 s$" "$work/report"
grep -Fq 'NOO v8 integrated (+166), synthetic route, 4 warmup frames excluded (45 ms total)' "$work/report"

if [[ $prepare == --prepare ]]; then
  idle_gpu
  /usr/bin/python3 -I -B - "$work/cache/engines" "$prefix" <<'PYTHON'
import json
import os
from pathlib import Path
import re
import shutil
import stat
import sys
import tempfile

source = Path(sys.argv[1])
prefix = sys.argv[2]
engines = Path('/mnt/data/jetlink/engines')
receipts = Path('/opt/ssikssik-noo-v8-s2b')

def secure_directory(path):
  attrs = path.lstat()
  if not stat.S_ISDIR(attrs.st_mode) or attrs.st_uid != 0 or attrs.st_mode & 0o022:
    raise ValueError(f'안전하지 않은 엔진 경로 {path}')

for folder in (engines, *engines.parents, receipts.parent):
  secure_directory(folder)
receipts.mkdir(mode=0o755, exist_ok=True)
secure_directory(receipts)
plan, = source.glob(f'{prefix}.trt*.Orin-sm87.plan')
runtime = re.fullmatch(r'[0-9a-f]{16}\.trt(10\.16\.2\.10|11\.4\.1\.31)\.Orin-sm87\.plan', plan.name)
if runtime is None:
  raise ValueError('지원하지 않는 TensorRT 엔진입니다.')
sidecar = plan.with_suffix('.json')
receipt = receipts / ('verified-version-trt11.json' if runtime[1].startswith('11.') else 'verified-version.json')
record = {}
with tempfile.TemporaryDirectory(dir=engines, prefix='.noo-s2b-') as tmp:
  staged = [Path(tmp) / path.name for path in (plan, sidecar)]
  for original, copy in zip((plan, sidecar), staged):
    if not original.is_file() or original.is_symlink() or not original.stat().st_size:
      raise ValueError(f'검증된 엔진 파일이 없습니다. {original}')
    shutil.copyfile(original, copy)
  for copy in staged:
    path = engines / copy.name
    copy.replace(path)
    attrs = path.stat()
    record[path.name] = [attrs.st_dev, attrs.st_ino, attrs.st_size, attrs.st_mtime_ns // 10**9]
with tempfile.NamedTemporaryFile(dir=receipts, mode='w', delete=False) as out:
  temporary = Path(out.name)
  try:
    json.dump(record, out)
    out.flush()
    os.fsync(out.fileno())
    temporary.replace(receipt)
  finally:
    temporary.unlink(missing_ok=True)
print('S2b 검증 엔진을 등록했습니다. 다음 JetLink 연결부터 실험 옵션을 사용할 수 있습니다.')
PYTHON
fi
