#!/usr/bin/env bash
# Archive a reviewed, clean local commit and check it outside the ROS workspace.
set -eo pipefail
[[ $(git branch --show-current) == codex/phase7-evidence ]]
[[ -z $(git status --porcelain) ]] || { echo 'Commit reviewed changes locally first'; exit 1; }
mkdir -p .run_logs
out=$(mktemp -d "$PWD/.run_logs/release-XXXXXX")
name=drawerrr-$(git rev-parse --short=12 HEAD)
git archive --prefix="$name/" --format=zip -o "$out/$name.zip" HEAD
cd "$out"
sha256sum "$name.zip" > "$name.zip.sha256"
unzip -q "$name.zip"
cd "$name"
env -i PATH=/usr/bin:/bin HOME="$out" ./verify.sh
echo "$out/$name.zip"
