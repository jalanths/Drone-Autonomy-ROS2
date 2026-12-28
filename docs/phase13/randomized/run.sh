#!/usr/bin/env bash
set -eo pipefail
out=${1:?Pass a new output directory}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
exec nice -n 19 python3 -B "$(dirname "$0")/run.py" "$out"
