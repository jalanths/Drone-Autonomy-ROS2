#!/usr/bin/env bash
# Source the local ROS/MAVROS and SITL simulation environment first.
set -eo pipefail
prefix=${1:?unique campaign prefix}
[[ $prefix =~ ^[a-zA-Z0-9_-]+$ ]]
sha256sum --quiet -c docs/phase7/candidate.sha256
mkdir -p .run_logs
mkdir ".run_logs/$prefix"
for batch in 1 2 3 4 5; do
  name="${prefix}_$batch"
  if bash scripts/city_campaign.sh "$name" > ".run_logs/$prefix/$batch.log" 2>&1; then
    echo "$name PASS"
  else
    echo "$name FAIL"
    # Stop for review on a launch problem or a failed batch.
    exit 1
  fi
done
