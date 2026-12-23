#!/usr/bin/env bash
# ══════════════════════════════════════════════════════════════════════════
#  run_mission.sh — one-shot bring-up of the full autonomous stack
# ══════════════════════════════════════════════════════════════════════════
#
#      Gazebo Classic 11  <-- FDM (UDP 9002/9003) -->  ArduPilot SITL
#            |                                              |
#         /scan, /clock                              MAVLink (TCP 5760)
#            |                                              |
#            +--------------->  ROS 2  <--------------------+
#                     Nav2 costmap -> mission_avoidance_node -> safety_supervisor
#
#  ORDERING IS NOT OPTIONAL
#  ------------------------
#   1. Gazebo first — the ArduPilot plugin is the SERVER on UDP 9002, so it
#      must be listening before SITL tries to talk to it.
#   2. SITL second.
#   3. MAVROS third — and this one is load-bearing: ArduPilot SITL parks at
#      "Waiting for connection ...." and does NOT run its main loop until a
#      MAVLink client attaches. Until MAVROS connects, SITL sends no servo
#      packets, and Gazebo prints "Broken ArduPilot connection" on a loop.
#      Those warnings before step 3 are EXPECTED, not a fault.
#   4. Autonomy stack last, once /mavros/state reports connected.
#
#  Usage:
#      ./scripts/run_mission.sh              # headless Gazebo + RViz2
#      ./scripts/run_mission.sh --gui        # Gazebo GUI as well
#      ./scripts/run_mission.sh --no-rviz    # no RViz2
#      ./scripts/run_mission.sh --stop       # stop this workspace’s simulation
# ══════════════════════════════════════════════════════════════════════════
# NOTE: deliberately NOT using `set -u`. ROS 2 and Gazebo setup scripts
# dereference unset variables internally (AMENT_TRACE_SETUP_FILES and friends),
# so `set -u` aborts the moment we source them.
set -o pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
AP="${ARDUPILOT_HOME:-$HOME/ardupilot}"
APG="${ARDUPILOT_GAZEBO_HOME:-$HOME/ardupilot_gazebo}"
LOGDIR="${DRONE_RUN_DIR:-$WS/.run_logs}"
RUNDIR="${LOGDIR}/sitl"

GUI=false
RVIZ=true
HOME_LOC="-35.363262,149.165237,584,0"

for a in "$@"; do
  case "$a" in
    --gui)      GUI=true ;;
    --no-rviz)  RVIZ=false ;;
    --stop)
      # Signal only this workspace's owning launcher. Never kill arbitrary
      # MAVROS, Gazebo or safety processes by executable name.
      if read -r owner start 2>/dev/null < "$WS/.run_logs/mission.owner" &&
         [[ "$owner" =~ ^[1-9][0-9]+$ ]] && [[ -r /proc/$owner/stat ]] &&
         [[ "$(awk '{print $22}' "/proc/$owner/stat")" == "$start" ]] &&
         grep -aq 'run_mission.sh' "/proc/$owner/cmdline"; then
        kill -TERM "$owner"
        echo "Shutdown requested."
      else
        echo "No running launcher for this workspace."
      fi
      exit 0 ;;
    -h|--help)  sed -n '2,30p' "$0"; exit 0 ;;
    *) echo "Unknown option: $a"; exit 1 ;;
  esac
done

# ── Preflight ─────────────────────────────────────────────────────────────
[ -x "$AP/build/sitl/bin/arducopter" ] || {
  echo "❌ SITL binary missing: $AP/build/sitl/bin/arducopter"
  echo "   Build it with:  cd $AP && ./waf configure --board sitl && ./waf copter"
  exit 1; }
[ -f "$APG/build/libArduPilotPlugin.so" ] || {
  echo "❌ ArduPilot Gazebo plugin missing: $APG/build/libArduPilotPlugin.so"
  exit 1; }

# The Iris model lives OUTSIDE this repo, so its LiDAR rate can silently drift
# out of step with control_rate_hz. That coupling is not cosmetic: the avoidance
# loop is pinned to the scan rate so it acts on every fresh scan exactly once,
# and threat_persist_ticks is counted in scans. A 10 Hz sensor under a 20 Hz
# loop means half the ticks re-decide on stale data and every dynamic obstacle
# is confirmed twice as slowly as intended.
MODEL_SDF="$APG/models/iris_with_ardupilot/model.sdf"
if [ -f "$MODEL_SDF" ]; then
  LIDAR_HZ=$(grep -A15 '<sensor name="rplidar"' "$MODEL_SDF" \
             | grep -o '<update_rate>[0-9.]*' | grep -o '[0-9.]*$' | head -1)
  LOOP_HZ=$(grep -o 'control_rate_hz: *[0-9.]*' \
            "$WS/src/drone_autonomy/config/mission_params.yaml" \
            | grep -o '[0-9.]*$' | head -1)
  if [ -n "$LIDAR_HZ" ] && [ -n "$LOOP_HZ" ] \
     && [ "${LIDAR_HZ%.*}" != "${LOOP_HZ%.*}" ]; then
    echo "⚠️  LiDAR is ${LIDAR_HZ} Hz but control_rate_hz is ${LOOP_HZ} Hz."
    echo "   Set <update_rate> to ${LOOP_HZ%.*} in $MODEL_SDF"
  fi
fi

mkdir -p "$RUNDIR" "$WS/.run_logs" || exit 1
LOGDIR="$(realpath "$LOGDIR")"
RUNDIR="$LOGDIR/sitl"
exec 9>"$WS/.run_logs/mission.lock"
flock -n 9 || { echo "Mission already running in this workspace."; exit 1; }

# ── Environment ───────────────────────────────────────────────────────────
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export GAZEBO_PLUGIN_PATH="${GAZEBO_PLUGIN_PATH:-}:/opt/ros/humble/lib:$APG/build"
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:-}:$APG/models"
[ -f "$WS/install/setup.bash" ] || { echo "❌ Workspace not built. Run: colcon build"; exit 1; }
source "$WS/install/setup.bash"

echo "════════════════════════════════════════════════════════"
echo "  🚁 Autonomous 6-Waypoint Mission"
echo "  workspace : $WS"
echo "  logs      : $LOGDIR"
echo "════════════════════════════════════════════════════════"

if [ ! -x "$WS/install/drone_autonomy/lib/drone_autonomy/safety_supervisor" ]; then
  echo "Rebuild drone_autonomy to install the safety supervisor."
  exit 1
fi
groups_started=()
cleanup() {
  trap - EXIT
  trap '' INT TERM
  echo "Shutting down this simulation…"
  if [ -n "$tail_pid" ]; then kill -TERM "$tail_pid" 2>/dev/null || true; fi
  # Stop the owned autonomy group while Gazebo and MAVROS still provide
  # live samples. Never suppress the supervisor watchdog to hide teardown.
  if [[ -n ${autonomy_pid:-} ]]; then
    # Only use the lifecycle service on the dedicated localhost test
    # domain and with a manager in this launcher's own process group.
    if [[ ${ROS_LOCALHOST_ONLY:-} == 1 && ${ROS_DOMAIN_ID:-} == 87 ]] &&
       pgrep -g "$autonomy_pid" -x lifecycle_manag >/dev/null; then
      pkill -INT -g "$autonomy_pid" -x 'mission_avoidan|safety_supervis' || true
      timeout -k 1 6 ros2 service call /lifecycle_manager_costmap/manage_nodes \
        nav2_msgs/srv/ManageLifecycleNodes '{command: 1}' || echo "Costmap deactivation incomplete"
    fi
    kill -INT -- "-$autonomy_pid" 2>/dev/null || true
    for ((i=0; i<20; i++)); do
      kill -0 -- "-$autonomy_pid" 2>/dev/null || break
      sleep .1
    done
    if kill -0 -- "-$autonomy_pid" 2>/dev/null; then
      kill -TERM -- "-$autonomy_pid" 2>/dev/null || true
      sleep .5
    fi
  fi
  for pid in "${groups_started[@]}"; do
    kill -INT "$pid" 2>/dev/null || true
  done
  sleep 5
  for pid in "${groups_started[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || true
  done
  sleep 2
  for pid in "${groups_started[@]}"; do
    kill -KILL -- "-$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  : > "$WS/.run_logs/mission.owner"
}
trap cleanup EXIT
trap 'exit 0' INT TERM
echo "$$ $(awk '{print $22}' "/proc/$$/stat")" > "$WS/.run_logs/mission.owner"

# ── 1. Gazebo + MAVROS ────────────────────────────────────────────────────
echo "[1/4] Gazebo (gui=$GUI) + MAVROS…"
setsid ros2 launch drone_autonomy sim_launch.py \
    gui:="$GUI" > "$LOGDIR/sim.log" 2>&1 < /dev/null 9>&- &
sim_pid=$!
groups_started+=("$sim_pid")
sleep 18
for ((retry=0; retry<42; retry++)); do
    pgrep -g "$sim_pid" -x gzserver >/dev/null && break
    kill -0 "$sim_pid" 2>/dev/null || break
    sleep 1
done
pgrep -g "$sim_pid" -x gzserver >/dev/null || { echo "❌ gzserver failed — see $LOGDIR/sim.log"; exit 1; }
echo "      ✅ Gazebo up"

# ── 2. ArduPilot SITL ─────────────────────────────────────────────────────
# Run the binary directly rather than via sim_vehicle.py: MAVProxy needs an
# interactive TTY and exits immediately under nohup/setsid, which would leave
# SITL with no MAVLink client (see header).
echo "[2/4] ArduPilot SITL…"
# --wipe is REQUIRED, not hygiene. `--defaults` only supplies values for
# parameters that are absent from storage, and SITL persists everything to
# eeprom.bin in the working directory. Without a wipe, the SR0_* stream rates
# in sitl_defaults.parm are shadowed by whatever the first-ever boot wrote,
# telemetry stays at HEARTBEAT-only, and /mavros/local_position/pose never
# publishes — which silently starves the odom->base_link TF and the costmap.
( cd "$RUNDIR" && exec setsid "$AP/build/sitl/bin/arducopter" \
    --model gazebo-iris --speedup 1 -I0 --wipe --home "$HOME_LOC" \
    --defaults "$AP/Tools/autotest/default_params/copter.parm,$AP/Tools/autotest/default_params/gazebo-iris.parm,$WS/src/drone_autonomy/config/sitl_defaults.parm" \
    > "$LOGDIR/sitl.log" 2>&1 < /dev/null 9>&- ) &
sitl_pid=$!
groups_started+=("$sitl_pid")
sleep 12
kill -0 "$sitl_pid" >/dev/null || { echo "❌ SITL failed — see $LOGDIR/sitl.log"; exit 1; }
echo "      ✅ SITL up (MAVLink on tcp://127.0.0.1:5760)"

# ── 3. Wait for the FCU link ──────────────────────────────────────────────
echo "[3/4] Waiting for MAVROS <-> FCU heartbeat…"
CONNECTED=false
for i in $(seq 1 40); do
  if timeout 4 ros2 topic echo /mavros/state --once --no-daemon 2>/dev/null | grep -q "connected: true"; then
    CONNECTED=true; break
  fi
  sleep 3
done
$CONNECTED || { echo "❌ No heartbeat. Check $LOGDIR/sim.log and $LOGDIR/sitl.log"; exit 1; }
echo "      ✅ FCU connected"

# ── 4. Autonomy stack ─────────────────────────────────────────────────────
echo "[4/4] Costmap + avoidance brain + RViz2…"
setsid ros2 launch drone_autonomy autonomy_launch.py \
    rviz:="$RVIZ" > "$LOGDIR/autonomy.log" 2>&1 < /dev/null 9>&- &
autonomy_pid=$!
groups_started+=("$autonomy_pid")
sleep 8
echo ""
echo "════════════════════════════════════════════════════════"
echo "  ✅ Stack running. Mission log follows (Ctrl-C to stop)."
echo "════════════════════════════════════════════════════════"
tail -f "$LOGDIR/autonomy.log" &
tail_pid=$!
wait "$tail_pid"
