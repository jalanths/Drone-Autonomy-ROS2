#!/usr/bin/env bash
# For a clean, extracted submission on an isolated ROS 2 Humble simulation host.
set -eo pipefail
cd "$(dirname "$0")/../.."
for path in install build log; do
  [[ ! -e "$path" ]] || { echo "Use a fresh extraction without $path" >&2; exit 1; }
done
mkdir -p .run_logs
out=$(mktemp -d "$PWD/.run_logs/ros-repeat-XXXXXX")
echo "Local ROS results in $out"
mkdir "$out/home" "$out/tmp"
exec env -i PATH=/usr/bin:/bin HOME="$out/home" TMPDIR="$out/tmp" LANG=C.UTF-8 \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 \
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_LOG_DIR="$out/ros" ROS_LOCALHOST_ONLY=1 \
  ROS_DOMAIN_ID=85 bash -se "$out" <<'CLEAN'
set -eo pipefail
out=$1
source /opt/ros/humble/setup.bash
colcon build --base-paths src --executor sequential --packages-select drone_autonomy
source install/local_setup.bash
python3 -c 'import drone_autonomy, pathlib, rclpy
assert pathlib.Path(drone_autonomy.__file__).resolve().is_relative_to(pathlib.Path("install").resolve())
print(rclpy.get_rmw_implementation_identifier())'
python3 benchmarks/drawerrr/check_ros.py | tee "$out/geometry.txt"
bash scripts/verify_candidate.sh "$out/suite"
bash benchmarks/transport.sh "$(basename "$out")/repeated"
tail -1 "$out/repeated/transport.log"
CLEAN
