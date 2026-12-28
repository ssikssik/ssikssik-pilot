#!/bin/bash
# Embedded by build.py. The launcher sets the working directory to /data.
set -euo pipefail
[[ "$PWD" == /data ]] || exit 10
url=https://github.com/ssikssik/ssikssik-pilot.git
branch=main
backup=openpilot.before-ssikssik
absent() { [[ ! -e "$1" && ! -L "$1" ]]; }

absent continue.sh && absent "$backup" && [[ ! -L openpilot ]] || exit 10
absent openpilot || [[ -d openpilot ]] || exit 10
stage=$(mktemp -d .ssikssik-install.XXXXXXXX)
saved=0
activated=0
cleanup() {
  if absent continue.sh; then
    if (( activated )); then
      mv openpilot "$stage/new" || return
    fi
    if (( saved )); then
      mv "$backup" openpilot || return
    fi
    if [[ -e "$stage/cache" ]]; then
      mv "$stage/cache" .openpilot_cache || return
    fi
  else
    rm -f -- "$stage/cache"
  fi
  # Never recursively remove a saved installation.
  rm -rf -- "$stage/new"
  rm -f -- "$stage/boot"
  rmdir "$stage" || true
}
trap cleanup EXIT
export GIT_TERMINAL_PROMPT=0 LC_ALL=C
git clone --progress --depth=1 --branch "$branch" --recurse-submodules "$url" "$stage/new"
(
  cd "$stage/new"
  [[ "$(git remote get-url origin)" == "$url" ]]
  [[ "$(git symbolic-ref --short HEAD)" == "$branch" ]]
  [[ "$(git rev-parse HEAD)" == "$(git rev-parse "refs/remotes/origin/$branch")" ]]
  [[ -x launch_openpilot.sh && -x launch_chffrplus.sh && -f openpilot/system/manager/manager.py ]]
  bash -n launch_openpilot.sh
  bash -n launch_chffrplus.sh
  git config --replace-all remote.origin.fetch '+refs/heads/*:refs/remotes/origin/*'
)
printf '%s\n' '#!/bin/bash' 'cd /data/openpilot || exit 1' 'exec ./launch_openpilot.sh' > "$stage/boot"
chmod 755 "$stage/boot"
sync
absent continue.sh && absent "$backup" && [[ ! -L openpilot ]] || exit 10
if [[ -d openpilot ]]; then
  mv openpilot "$backup"
  saved=1
fi
mv "$stage/new" openpilot
activated=1
if ! absent .openpilot_cache; then
  [[ -f .openpilot_cache && ! -L .openpilot_cache ]]
  mv .openpilot_cache "$stage/cache"
fi
sync
mv "$stage/boot" continue.sh
sync
