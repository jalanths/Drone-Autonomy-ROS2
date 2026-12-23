#!/usr/bin/env bash
# Read-only inventory. No ROS clients or vehicle connection.
set -eo pipefail
cd "$(dirname "$0")/.."
missing=0
for exe in python3 colcon gzserver ros2; do
  if ! command -v "$exe"; then echo "Missing $exe"; missing=1; fi
done
for path in /opt/ros/humble/setup.bash install/setup.bash \
  "${ARDUPILOT_HOME:?Set simulation root}/build/sitl/bin/arducopter" \
  "${ARDUPILOT_GAZEBO_HOME:?Set Classic plugin root}/build/libArduPilotPlugin.so" \
  "$ARDUPILOT_GAZEBO_HOME/models/iris_with_ardupilot/model.sdf"; do
  if [[ ! -s "$path" ]]; then echo "Missing $path"; missing=1; fi
done
python3 -c 'import rclpy, numpy, pytest, gazebo_msgs, mavros_msgs, drone_autonomy.safety_supervisor'
[[ $ROS_DISTRO == humble && $ROS_LOCALHOST_ONLY == 1 && $GAZEBO_IP == 127.0.0.1 ]]
sha256sum --quiet -c docs/phase7/candidate.sha256
exit "$missing"
