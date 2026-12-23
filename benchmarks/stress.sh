#!/usr/bin/env bash
set -eo pipefail
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=84 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PYTHONPATH="$PWD/src/drone_autonomy/test:${PYTHONPATH:-}"
out=".run_logs/${1:?new run ID}"
mkdir "$out"
export ROS_LOG_DIR="$PWD/$out/ros"
python3 -m pytest -o junit_family=legacy -p no:cacheprovider --junitxml="$out/results.xml" -q "${2:-benchmarks/test_stress.py}" > "$out/pytest.log" 2>&1
