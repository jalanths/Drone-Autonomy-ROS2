#!/usr/bin/env bash
# Simulation only. Start in the built ROS workspace. Source MAVROS first.
set -eo pipefail
name=${1:?unique campaign name}
[[ $name =~ ^[a-zA-Z0-9_-]+$ ]]
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11387 GAZEBO_IP=127.0.0.1
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
if pgrep -x 'gzserver|gzclient|arducopter|mavros_node|safety_supervis|mission_avoidan'; then exit 2; fi
mkdir -p .run_logs/p22
base=$PWD/.run_logs/p22/$name
mkdir "$base"
find src/drone_autonomy scripts -type f ! -name '*.pyc' ! -path '*/.pytest_cache/*' -print0 | sort -z | xargs -0 sha256sum > "$base/build.sha256"
if [[ -n ${P5_MANIFEST:-} ]]; then
  sha256sum "$P5_MANIFEST" > "$base/revision"
else
  git rev-parse HEAD > "$base/revision"
fi
tar czf "$base/source.tar.gz" src/drone_autonomy scripts
bash scripts/verify_candidate.sh "$base/checks"
unset P22_SCAN_TEST
for trial in mission_avoidance_node safety_supervisor scan mission_avoidance_node_2 mission_avoidance_node_3 pilot silent ack_only recovery; do
  target=${trial%_[23]}
  sha256sum --quiet -c "$base/build.sha256"
  ROS_DOMAIN_ID=86 python3 scripts/sitl_mission_loss.py --target "$target" > "$base/$trial.log" 2>&1 || { echo "Fault test failed: $target"; exit 1; }
  tail -3 "$base/$trial.log"
done
sha256sum --quiet -c "$base/build.sha256"
trials=(corridor1 corridor2 blocked1 original1 fast1 slow1 mirror1 opposite1 outbound1 original2 blocked2)
bash scripts/retrace/matrix.sh "${name}_crossings" "${trials[@]}"
for trial in "${trials[@]}"; do
  python3 scripts/retrace/check.py "${base}_crossings/$trial" >> "$base/checks/encounters.log" 2>&1 || { echo "Review $trial"; failed=1; }
done
sha256sum --quiet -c "$base/build.sha256"
if [[ ${failed:-0} == 1 ]]; then exit 1; fi
bash scripts/city_campaign.sh "${name}_city"
