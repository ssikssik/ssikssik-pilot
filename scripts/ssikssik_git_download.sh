#!/usr/bin/env bash
# Invoked under the checkout lock by both web servers for manual updates.
# Never run code, hooks or worktree filters from the new tree.
set -euo pipefail
umask 077
fail() { echo "$1" >&2; exit 1; }

# The caller supervises the entire process group, including retries and backoff.
# Keep raw Git diagnostics (which can contain authenticated URLs) out of jobs.
report() {
  [[ -n "$status_file" ]] || return 0
  printf 'git:%s\n' "$1" > "$status_file" 2>/dev/null || true
}

failure_kind() {
  case "$1" in
    *'No space left'*|*'Disk quota exceeded'*) echo space ;;
    *'Authentication failed'*|*'Permission denied'*|*'could not read Username'*|*'error: 401'*|*'error: 403'*) echo denied ;;
    *'Could not resolve host'*|*'Failed to connect'*|*'Connection reset'*|*'Connection timed out'*|*'Connection refused'*|\
    *'Network is unreachable'*|*'early EOF'*|*'remote end hung up'*|*'unexpected disconnect'*|*'curl 18 '*|*'curl 28 '*|\
    *'curl 52 '*|*'curl 56 '*|*'curl 92 '*|*'error: 50'[0234]*|*'HTTP 50'[0234]*) echo network ;;
    *) echo other ;;
  esac
}

fetch_progress() {
  local chunk line percent phase kind=other reason
  local pattern='^(Receiving objects|Resolving deltas|Unpacking objects): +([0-9]{1,3})%'
  local rate=', ([0-9]+([.][0-9]+)? [KMGT]iB|[0-9]+ bytes) \| ([0-9]+([.][0-9]+)? [KMGT]iB/s|[0-9]+ bytes/s)'
  # Git flushes live samples with CR, not LF. Ignore server-side percentages.
  while IFS= read -r -d $'\r' chunk || [[ -n "$chunk" ]]; do
    if [[ "$chunk" == *$'\n'* || "$chunk" == *fatal:* || "$chunk" == *error:* ]]; then
      reason=$(failure_kind "$chunk")
      [[ "$reason" == other || "$kind" == space || "$kind" == denied ]] || kind=$reason
    fi
    line=${chunk##*$'\n'}
    if [[ "$line" =~ $pattern ]]; then
      phase=receive
      [[ "$line" == Receiving* ]] || phase=unpack
      percent=${BASH_REMATCH[2]}
      if [[ "$phase" == receive && "$line" =~ $rate ]]; then
        report "$phase $percent ${BASH_REMATCH[1]} | ${BASH_REMATCH[3]}"
      else
        report "$phase $percent"
      fi
    fi
  done
  echo "$kind"
}

transfer() {
  local status_file=$1 operation=$2 attempt result reason
  shift 2
  export LC_ALL=C GIT_TERMINAL_PROMPT=0
  for attempt in 1 2 3; do
    if [[ "$operation" == ls-remote ]]; then
      report check
      if result=$(git ls-remote "$@" 2>&1); then
        printf '%s\n' "$result"
        return 0
      fi
      reason=$(failure_kind "$result")
    else
      report connect
      local -a config=(-c http.lowSpeedLimit=1 -c http.lowSpeedTime=60)
      if [[ -n "${GIT_DIR:-}" ]]; then
        config+=(-c core.hooksPath=/dev/null -c gc.auto=0 -c pack.threads=1)
      fi
      if reason=$(git "${config[@]}" fetch --progress "$@" 2>&1 | fetch_progress); then
        return 0
      fi
    fi
    [[ "$reason" == network && "$attempt" -lt 3 ]] || break
    report "retry $attempt"
    sleep "$((attempt * 2))"
  done
  case "$reason" in
    network) fail '통신 오류로 Git 전송에 3회 실패했습니다. 네트워크를 확인해 주세요.' ;;
    space) fail 'Git 다운로드에 필요한 저장 공간이 부족합니다.' ;;
    denied) fail 'Git 저장소 접근이 거부됐습니다. 접근 권한을 확인해 주세요.' ;;
    *) fail 'Git 저장소 또는 브랜치를 확인해 주세요.' ;;
  esac
}

if [[ "$1" == transfer ]]; then
  shift
  transfer "$@"
  exit 0
fi

export GIT_TERMINAL_PROMPT=0 GIT_NO_LAZY_FETCH=1 GIT_OPTIONAL_LOCKS=0 GIT_ALLOW_PROTOCOL=
unset GIT_DIR GIT_WORK_TREE GIT_OBJECT_DIRECTORY GIT_ALTERNATE_OBJECT_DIRECTORIES GIT_INDEX_FILE
git_local() { command git -c core.hooksPath=/dev/null -c gc.auto=0 -c pack.threads=1 "$@"; }

root=$(pwd -P)
cache="$root/../.ssikssik-git-download"
bare="$cache/objects.git"
[[ -d .git && ! -L .git && ! -L "$cache" && ! -L "$bare" ]] || fail 'Unsupported checkout'
branch=$(git_local symbolic-ref --quiet --short HEAD)
base=$(git_local rev-parse --verify HEAD)
remote=$(git_local config --get "branch.$branch.remote")
ref=$(git_local config --get-all "branch.$branch.merge")
[[ "$remote" =~ ^[a-zA-Z0-9_.][a-zA-Z0-9_.-]*$ && "$remote" != . && "$ref" == refs/heads/* ]] || fail 'Check upstream'
git_local check-ref-format "$ref"
url=$(git_local remote get-url "$remote")
case "$url" in
  https://*) protocol=https ;;
  file:///*) protocol=file ;; # Offline mirrors
  *) fail 'Download requires an HTTPS remote' ;;
esac
key=$(printf '%s\0' "$base" "$branch" "$remote" "$url" "$ref" | git_local hash-object --stdin)
cached() { git_local --git-dir="$bare" "$@"; }

read_ready() {
  [[ ! -e "$cache/incomplete" && -f "$cache/ready" && -f "$cache/source" && $(cat "$cache/source") == "$key" ]] || fail 'Download again'
  read -r tip count < "$cache/ready"
  [[ "$tip" =~ ^[0-9a-f]{40}$ && "$count" =~ ^[1-9][0-9]*$ && "$base" != "$tip" ]] || fail 'Download again'
  [[ $(cached rev-parse --verify 'refs/heads/download^{commit}') == "$tip" ]] || fail 'Download again'
  cached merge-base --is-ancestor "$base" "$tip"
}

read_selected() {
  read_ready
  selected=$tip
  if [[ -f rust/runtime-manifest.json && -f rust/bin/openpilot-runtime-install ]]; then
    selected=$(cached rev-parse --verify 'refs/heads/applicable^{commit}')
    cached merge-base --is-ancestor "$base" "$selected"
    cached merge-base --is-ancestor "$selected" "$tip"
  fi
}

case "$1" in
  get)
    # Keep a single private cache. Shallow clones need the same boundary, so
    # negotiation starts from the installed commit instead of the entire fork.
    mkdir -p "$cache"
    [[ -O "$cache" ]] || fail 'Invalid download directory'
    chmod 700 "$cache"
    # An interrupted fetch may leave a lock or a partial pack. Never reuse it.
    if [[ -e "$cache/incomplete" || ! -f "$cache/source" || $(cat "$cache/source") != "$key" ]]; then
      rm -f "$cache/ready" "$cache/source"
      rm -rf -- "$bare"
      git_local init -q --bare --template= "$bare"
      printf '%s\n' "$root/.git/objects" > "$bare/objects/info/alternates"
      if [[ -f .git/shallow ]]; then cp .git/shallow "$bare/shallow"; fi
      cached update-ref refs/heads/base "$base"
      printf '%s\n' "$key" > "$cache/source"
    fi
    [[ $(df -Pk "$cache" | awk 'END {print $4}') -ge 2097152 ]] || fail 'Git 다운로드에는 최소 2 GiB의 여유 공간이 필요합니다.'
    # Fetch into the bare cache only. A repeated click negotiates the cached
    # tip and transfers no pack. Bound each pack and skip all maintenance.
    rm -f "$cache/ready"
    : > "$cache/incomplete"
    cached update-ref -d refs/heads/applicable
    (
      ulimit -f 524288
      GIT_ALLOW_PROTOCOL=$protocol GIT_DIR="$bare" transfer "${2:-}" fetch --no-tags --no-auto-maintenance --no-recurse-submodules \
        --no-write-fetch-head -- "$url" "+$ref:refs/heads/download"
    )
    tip=$(cached rev-parse --verify 'refs/heads/download^{commit}')
    cached merge-base --is-ancestor "$base" "$tip" || fail 'Not a fast-forward'
    count=$(cached rev-list --count "$base..$tip")
    printf '%s %s\n' "$tip" "$count" > "$cache/ready.tmp"
    rm -f "$cache/incomplete"
    mv "$cache/ready.tmp" "$cache/ready"
    cat "$cache/ready"
    ;;
  applicable)
    # Only the Rust resolver can publish an applicable prebuilt revision.
    read_ready
    [[ "$2" == "$tip" && "$3" =~ ^[0-9a-f]{40}$ && "$3" != "$base" ]] || fail 'Download again'
    cached merge-base --is-ancestor "$base" "$3"
    cached merge-base --is-ancestor "$3" "$tip"
    cached update-ref refs/heads/applicable "$3"
    ;;
  status|preview)
    # Read-only. The source key binds the receipt to HEAD, branch, URL and ref.
    [[ "$2" =~ ^[0-9a-f]{40}$ ]] || fail 'Invalid revision'
    read_selected
    if [[ "$1" == preview ]]; then
      [[ "$2" == "$selected" && "$3" =~ ^[0-9]{1,10}$ && "$selected" != "$base" ]] || fail 'Download again'
      selected_count=$count
      if [[ "$selected" != "$tip" ]]; then
        selected_count=$(cached rev-list --count "$base..$selected")
      fi
      printf '%s\n' "$selected_count"
      cached log --no-color --no-show-signature -z --format='%h%x00%cs%x00%s%x00%b' \
        --max-count=30 --skip="$3" "$base..$selected" --
      # Preview can run alongside a status poll or download. Discard output
      # if Apply or a replacement download invalidated this receipt.
      read_selected
      [[ "$2" == "$selected" && $(git_local rev-parse --verify HEAD) == "$base" ]]
      exit
    fi
    # Never count backwards past a staged version or suppress a known rewrite.
    previous=${3:-$base}
    [[ "$previous" =~ ^[0-9a-f]{40}$ && "$selected" != "$previous" ]] || exit 1
    cached merge-base --is-ancestor "$previous" "$selected"
    if [[ "$2" != "$tip" ]] && cached cat-file -e "$2^{commit}" 2>/dev/null; then
      cached merge-base --is-ancestor "$selected" "$2"
    fi
    printf '%s %s\n' "$selected" "$tip"
    ;;
  import)
    # Called after the server checks road state for manual apply or pull.
    # A browser can only identify an exact commit in the completed fast-forward
    # download chain (tip itself, or a prebuilt ancestor behind an unbuilt tip).
    read_ready
    requested=$2
    [[ "$requested" =~ ^[0-9a-f]{40}$ ]] || fail 'Download again'
    [[ "$requested" != "$base" ]] || fail 'Download again'
    cached merge-base --is-ancestor "$requested" "$tip" || fail 'Download again'
    cached merge-base --is-ancestor "$base" "$requested" || fail 'Not a fast-forward'
    if [[ $# == 4 ]]; then
      # Existing offroad repair has just advertised this SHA, remote and ref.
      [[ "$remote" == "$3" && "$ref" == "$4" && "$requested" == "$tip" ]] || fail 'Upstream changed'
    else
      advertised=$(GIT_ALLOW_PROTOCOL=$protocol git_local ls-remote --exit-code --heads -- "$url" "$ref")
      [[ "$advertised" == "$tip"$'\t'"$ref" ]] || fail 'Remote changed. Download again.'
    fi
    tracking="refs/remotes/$remote/${ref#refs/heads/}"
    if [[ "$requested" == "$tip" ]]; then
      import_ref="refs/heads/download"
    else
      cached update-ref refs/heads/import "$requested"
      import_ref="refs/heads/import"
    fi
    GIT_ALLOW_PROTOCOL=file git_local -c fetch.fsckObjects=true fetch -q --no-tags --no-auto-maintenance \
      --no-recurse-submodules --no-write-fetch-head -- "$bare" "+$import_ref:$tracking"
    [[ $(git_local rev-parse --verify "$tracking") == "$requested" ]] || fail 'Import failed'
    ;;
  *) exit 2 ;;
esac
