#!/usr/bin/env bash
# Never synthesize the operator's input.
set -eo pipefail
[[ -t 0 || ${1:-} == check ]] || exit 2
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
sha256sum --quiet -c docs/phase7/candidate.sha256
output=$(mktemp -d .run_logs/operator-XXXXXX)
echo "$output"
output="$PWD/$output"
patch --batch -o "$output/operator_recovery.py" scripts/operator_recovery.py < benchmarks/countdown.patch
sha256sum "$output/operator_recovery.py" > "$output/prompt.sha256"
export PYTHONPATH="$output:$PWD/scripts:${PYTHONPATH:-}"
python3 -c 'import operator_recovery, sys; assert operator_recovery.__file__ == sys.argv[1]' "$output/operator_recovery.py"
if [[ ${1:-} == check ]]; then exit 0; fi
count=${1:-10}
[[ $count =~ ^([1-9]|10)$ ]] || exit 2
for ((n=1; n<=count; n++)); do
  if pgrep -x 'gzserver|arducopter|mavros_node|safety_supervis|mission_avoidan'; then exit 2; fi
  echo "Operator trial $n of $count"
  echo "Enter, then Space for input check. Wait for RED and tap Space again."
  echo "On LOITER tap D once. Wait for Observation complete, then tap L. After disarm tap R."
  python3 -u -m sitl_mission_loss --target keyboard 2>&1 | tee "$output/$n.log"
done
