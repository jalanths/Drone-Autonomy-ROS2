#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11387 GAZEBO_IP=127.0.0.1
for name in "$@"; do
  if pgrep -x 'gzserver|arducopter|mavros_node'; then exit 2; fi
  export DRONE_RUN_DIR="$PWD/.run_logs/p22/$name"
  d=$DRONE_RUN_DIR
  mkdir "$d"
  export ROS_LOG_DIR="$d/ros"
  bash scripts/run_mission.sh --no-rviz >"$d/driver.log" 2>&1 &
  driver=$!
  python3 scripts/record_positions.py "$d/positions.csv" >"$d/observer.log" 2>&1 &
  observer=$!
  trap 'kill -TERM "$driver" 2>/dev/null || true; kill -INT "$observer" 2>/dev/null || true' EXIT
  start=$SECONDS
  while kill -0 "$driver" && (( SECONDS-start < 1800 )); do
    if grep -Eq 'MISSION COMPLETE|RELEASED authority|FAULT stale|process has died' "$d/autonomy.log" 2>/dev/null; then sleep 5; break; fi
    sleep 2
  done
  kill -TERM "$driver" 2>/dev/null || true
  wait "$driver" || { tail "$d/driver.log"; exit 1; }
  kill -TERM "$observer" 2>/dev/null || true
  wait "$observer" || true
  trap - EXIT
  python3 scripts/compare_flights.py "$d" | tee "$d/comparison.json"
done
