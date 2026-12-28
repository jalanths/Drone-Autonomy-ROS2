#!/usr/bin/env bash
# Build in an isolated directory. Repeat runs never fetch or install packages.
set -euo pipefail
cd "$(dirname "$0")/../.."
cache=${DRAWERRR_CACHE:-"$PWD/.run_logs/drawerrr"}
core=c767cbf946afa48f11e8d9c07a983ebd4b93dc6b
mobility=67d2bde2de91dce6c8af7efbf871c91f7305ac1a
envdir="$cache/harness"
repo="$cache/upstream/eval-mobility"
fetch() {
  local tree="$cache/upstream/$1"
  git init -q "$tree"
  git -C "$tree" fetch -q --depth=1 "https://github.com/drawerrr-challenge/$1.git" "$2"
  git -C "$tree" checkout -q --detach "$2"
}
check() {
  local tree="$cache/upstream/$1"
  [[ $(git -C "$tree" rev-parse HEAD) == "$2" ]] && git -C "$tree" diff --quiet HEAD -- ||
    { echo "Unexpected revision or tracked change in $tree" >&2; exit 1; }
}
setup() {
  mkdir -p "$(dirname "$cache")"
  mkdir "$cache"
  fetch eval-harness-core "$core"
  fetch eval-mobility "$mobility"
  python3 -m venv --without-pip "$envdir"
  if "$envdir/bin/python" -m ensurepip --version >/dev/null 2>&1; then
    "$envdir/bin/python" -m ensurepip
    installer=("$envdir/bin/python" -m pip)
  else
    installer=(python3 -m pip --python "$envdir")
  fi
  "${installer[@]}" install --disable-pip-version-check --no-deps \
    "$cache/upstream/eval-harness-core" "$repo" numpy==1.26.4 PyYAML==6.0.2
}
case "${1:-all}" in
  setup) setup; exit 0 ;;
  all) if [[ ! -d "$cache" ]]; then setup; fi ;;
  offline) ;;
  *) echo "Usage: $0 [setup|offline|all]" >&2; exit 2 ;;
esac
check eval-harness-core "$core"
check eval-mobility "$mobility"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 DRAWERRR_NO_NETWORK=1 PYTHONNOUSERSITE=1
unset PYTHONPATH
py="$envdir/bin/python"
here=benchmarks/drawerrr
cases="$repo/cases/public/mobility"
out=$(mktemp -d "$cache/results-XXXXXX")
echo "Fresh results in $out"
"$py" "$here/test_adapter.py" -v 2>&1 | tee "$out/tests.txt"
run_cases() {
  "$py" "$repo/scripts/run_cases_tree.py" --outcome mobility --adapter "$1" \
    --cases-root "$cases" --out "$out/$2.json"
}
run_cases "$here/adapter.py" raw
"$py" "$here/report.py" "$cases" "$out"
for guard in always_stop always_proceed rule_guard; do
  run_cases "$repo/examples/$guard/adapter.py" "$guard"
done
