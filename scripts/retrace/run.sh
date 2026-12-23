#!/usr/bin/env bash
# Usage from workspace root: bash scripts/retrace/run.sh PROFILE OUTPUT_ROOT
set -e
export PROFILE="$(realpath -e "${1:?built workspace required}")"
output="$(realpath -m "${2:?new results directory required}")"
mkdir "$output"
source /opt/ros/humble/setup.bash
source "$PROFILE/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11387
export GAZEBO_IP=127.0.0.1 ROS_LOG_DIR="$output/ros"
for trial in 1 2; do
    export DRONE_RUN_DIR="$output/$trial"
    python3 scripts/retrace/experiment.py
done
