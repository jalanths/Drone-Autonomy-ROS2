#!/usr/bin/env bash
# Build a local archive of a clean revision without nesting an older release.
set -eo pipefail
cd "$(dirname "$0")/.."
case "$(git branch --show-current)" in
  codex/phase7-evidence|codex/phase7-handover|codex/phase8-integrated|codex/phase12-benchmark|codex/phase13-review|codex/phase14-review|codex/phase14-clearance|codex/phase14-closeout) ;;
  *) echo "Use an approved evidence development branch" >&2; exit 1 ;;
esac
[[ -z $(git status --porcelain) ]] || { echo 'Commit reviewed changes locally first'; exit 1; }
mkdir -p .run_logs
out=$(mktemp -d "$PWD/.run_logs/release-XXXXXX")
name=Drawerrr-2026
git archive --format=zip --prefix="$name/" -o "$out/source.zip" HEAD -- \
  .github/workflows/recorded-evidence.yml .dockerignore .gitignore Dockerfile README.md benchmarks docs scripts src verify.sh
cd "$out"
# The repository download link has no target inside the extracted package.
python3 - <<'PY'
from zipfile import ZipFile
with ZipFile('source.zip') as source, ZipFile('Drawerrr-2026.zip','x') as release:
    for info in source.infolist():
        data = source.read(info)
        if info.filename == 'Drawerrr-2026/README.md':
            data = b''.join(line for line in data.splitlines(keepends=True)
                            if b'](Drawerrr-2026.zip)' not in line)
        release.writestr(info, data)
PY
sha256sum "$name.zip" > "$name.zip.sha256"
unzip -q "$name.zip"
cd "$name"
env -i PATH=/usr/bin:/bin HOME="$out" ./verify.sh
echo "$out/$name.zip"
