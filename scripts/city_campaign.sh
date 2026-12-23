#!/usr/bin/env bash
# Run from a built workspace with the MAVROS overlay and SITL paths exported.
set -eo pipefail
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11387 GAZEBO_IP=127.0.0.1
export PROFILE="$PWD"
name=${1:?new campaign name}
[[ $name =~ ^[a-zA-Z0-9_-]+$ ]]
base="$PWD/.run_logs/p22/$name"
mkdir -p "$PWD/.run_logs/p22"
mkdir "$base"
python3 scripts/instrument_city.py "$base/city.world"
export CITY_WORLD="$base/city.world"
sed -e '/^WS=/c WS="$PROFILE"' -e 's/sim_launch.py \\/sim_launch.py world:="$CITY_WORLD" \\/' scripts/run_mission.sh > "$base/start.sh"
grep -q 'world:="$CITY_WORLD"' "$base/start.sh"
if [[ -n ${P5_MANIFEST:-} ]]; then
  sha256sum "$P5_MANIFEST" > "$base/revision"
else
  git rev-parse HEAD > "$base/revision"
fi
find src/drone_autonomy scripts -type f ! -name '*.pyc' ! -path '*/.pytest_cache/*' -print0 | sort -z | xargs -0 sha256sum > "$base/build.sha256"
sha256sum "$base"/{city.world,start.sh} "$ARDUPILOT_HOME/build/sitl/bin/arducopter" "$ARDUPILOT_GAZEBO_HOME"/{build/libArduPilotPlugin.so,models/iris_with_ardupilot/model.sdf} >> "$base/build.sha256"
printf '%s\n' "ROS_DISTRO=$ROS_DISTRO" "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" "GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI" "AP=$ARDUPILOT_HOME" "APG=$ARDUPILOT_GAZEBO_HOME" "seed=simulator default" > "$base/environment"
tar czf "$base/source.tar.gz" src/drone_autonomy scripts
for n in 1 2 3; do
  if pgrep -x 'gzserver|gzclient|arducopter|mavros_node|safety_supervis|mission_avoidan'; then exit 2; fi
  sha256sum --quiet -c "$base/build.sha256"
  d="$base/city$n"
  mkdir "$d"
  export DRONE_RUN_DIR="$d" ROS_LOG_DIR="$d/ros"
  echo "Starting $d"
  date -u +%FT%TZ > "$d/start"
  bash "$base/start.sh" --no-rviz >"$d/driver.log" 2>&1 &
  driver=$!
  python3 scripts/record_positions.py "$d/positions.csv" >"$d/observer.log" 2>&1 &
  observer=$!
  python3 scripts/flight_evidence.py "$d/events.csv" >"$d/evidence.log" 2>&1 &
  evidence=$!
  cleanup() {
    kill -TERM "$driver" "$observer" "$evidence" 2>/dev/null || true
    wait "$driver" || true
    wait "$observer" || true
    wait "$evidence" || true
  }
  trap cleanup EXIT
  start=$SECONDS
  reason=timeout
  while (( SECONDS-start < 1800 )); do
    if ! kill -0 "$driver" 2>/dev/null; then reason=launch_failure; break; fi
    if grep -Eq 'MISSION COMPLETE|RELEASED authority|FAULT |process has died|ABORTED' "$d/autonomy.log" 2>/dev/null; then
      reason=terminal_event
      sleep 5
      break
    fi
    if (( SECONDS-start > 140 )) && ! grep -q 'Accepted cmd/takeoff' "$d/autonomy.log"; then reason=no_takeoff; break; fi
    sleep 2
  done
  echo "$reason $((SECONDS-start))" > "$d/end"
  trap - EXIT
  cleanup
  sha256sum --quiet -c "$base/build.sha256"
  if [[ -s $d/positions.csv && -s $d/autonomy.log ]]; then
    python3 scripts/compare_flights.py "$d" | tee "$d/comparison.json" || echo 'Invalid observer data'
    python3 scripts/encounter_metrics.py "$d" > "$d/encounters.json" || echo 'Invalid encounter data'
    python3 scripts/flight_summary.py "$d" > "$d/summary.json" || echo "Incomplete flight evidence"
  fi
done
python3 scripts/check_city.py "$base"
