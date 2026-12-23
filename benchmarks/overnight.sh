#!/usr/bin/env bash
# Simulation-only queue, from a prepared workspace with localhost ROS.
set -eo pipefail
[[ $ROS_LOCALHOST_ONLY == 1 && $GAZEBO_IP == 127.0.0.1 ]]
[[ $(git branch --show-current) == safety-validation-2026 ]]
exec 8>.run_logs/phase7.lock
flock -n 8
if pgrep -x 'gzserver|gzclient|arducopter|mavros_node|safety_supervis|mission_avoidan'; then exit 2; fi
sha256sum --quiet -c docs/phase7/candidate.sha256
for task in city gust random; do
  date -Is
  echo "Starting $task"
  case $task in
    city) bash benchmarks/cities.sh city7c ;;
    gust) python3 -u benchmarks/crossings.py gust7 --gust ;;
    random) python3 -u benchmarks/crossings.py random7 ;;
  esac
  python3 benchmarks/collect.py --city city7c
  python3 benchmarks/report.py
  echo "Completed $task"
done
