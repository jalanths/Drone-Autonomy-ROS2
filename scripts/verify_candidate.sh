#!/usr/bin/env bash
# Run from a built workspace after sourcing its overlays.
set -eo pipefail
out=${1:?new output directory}
mkdir "$out"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85 ROS_LOG_DIR="$(realpath "$out")/ros"
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 src/drone_autonomy/test/test_avoidance.py > "$out/legacy.log" 2>&1
tail -3 "$out/legacy.log"
python3 -m pytest -p no:cacheprovider -q src/drone_autonomy/test/test_{phase1,phase2,supervisor,scan_fusion}.py > "$out/unit.log" 2>&1
tail -3 "$out/unit.log"
python3 -m pytest -p no:cacheprovider -q -s scripts/supervisor_faults.py > "$out/faults.log" 2>&1
tail -3 "$out/faults.log"
