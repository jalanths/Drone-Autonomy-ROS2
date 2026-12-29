#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1
exec nice -n 19 python3 -B "$(dirname "$0")/trials.py" "${1:?new results directory}"
