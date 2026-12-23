#!/usr/bin/env bash
# Never synthesize the operator's input.
set -eo pipefail
[[ -t 0 ]] || exit 2
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=86 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
sha256sum --quiet -c docs/phase7/candidate.sha256
output=$(mktemp -d .run_logs/operator-XXXXXX)
echo "$output"
for n in {1..10}; do
  if pgrep -x 'gzserver|arducopter|mavros_node|safety_supervis|mission_avoidan'; then exit 2; fi
  echo "Operator trial $n of 10"
  echo "Enter, then Space for input check. Wait for RED and tap Space again."
  echo "On LOITER tap D once. Wait five seconds then tap L. After disarm tap R."
  python3 -u scripts/sitl_mission_loss.py --target keyboard 2>&1 | tee "$output/$n.log"
done
