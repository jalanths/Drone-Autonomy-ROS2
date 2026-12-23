#!/usr/bin/env bash
set -eo pipefail
out=".run_logs/${1:?fresh directory name}"
mkdir "$out"
export PYTHONPATH="$PWD/scripts:${PYTHONPATH:-}" ROS_LOG_DIR="$PWD/$out/ros"
export ROS_DOMAIN_ID=85 ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
python3 -m pytest -q -s -p no:cacheprovider -o junit_family=legacy --junitxml="$out/results.xml" "${2:-benchmarks/transport.py}" >"$out/transport.log" 2>&1
