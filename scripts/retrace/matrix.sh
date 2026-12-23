#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
export PROFILE="$PWD" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11387 GAZEBO_IP=127.0.0.1
source install/setup.bash
folder="$PWD/.run_logs/p22/${1:?output folder}"
shift
mkdir "$folder"
export ROS_LOG_DIR="$folder/ros"
for trial in "$@"; do
    export ENCOUNTER="${trial%%[0-9]*}" DRONE_RUN_DIR="$folder/$trial"
    python3 scripts/retrace/experiment.py > "$folder/$trial.log" 2>&1 || tail -10 "$folder/$trial.log"
    tail -1 "$folder/$trial.log"
done
