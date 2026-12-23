#!/usr/bin/env bash
# Isolated simulated pilot. Start from the restored workspace.
set -eo pipefail
cd "$(dirname "$0")/.."
source .run_logs/env.sh
export ROS_DOMAIN_ID=86
mkdir -p .run_logs/closeout
log=$(mktemp .run_logs/closeout/keyboard.XXXXXX)
echo "PHASE 3  |  SIMULATION ONLY  |  keyboard test"
echo "Keep this window focused. Startup takes about 90 seconds."
echo "Wait for TAKEOVER before pressing SPACE (five second deadline)."
echo "On LOITER tap D once. Wait 5 seconds, then L for landing."
echo "After disarm press R. Ground recovery never resumes the old mission."
echo "Log: $log"
python3 -u scripts/sitl_mission_loss.py --target keyboard 2>&1 | tee "$log"
echo "Trial passed. You may close this window."
