# Reproduce the safety checks

## 1. Check the published records offline

Run these commands from the root of the competition branch. The evidence checker uses the Python 3.10 standard library. It does not open a ROS socket.

```bash
python3 docs/phase6/verify.py
sha256sum --quiet -c docs/phase7/candidate.sha256
```

The checker verifies the evidence manifest and recomputes minimum distances from all four motion CSVs. Columns are simulation seconds, vehicle X/Y/Z and cube X/Y/Z in Gazebo metres. Each timestamp uses the distance from the vehicle origin to the nearest point on the axis-aligned cube. For each axis subtract the 1.5 m half-side from the absolute coordinate difference and clip below zero. Take the Euclidean norm, then the minimum across time. Expect earlier gaps near 0.230 and 0.317 m, revised gaps near 2.362 and 2.261 m. Bumper record counts come from each instrumented trial's result JSON. The checker validates the summarized city verdicts and operator timing. It cannot reconstruct raw FCU messages from summaries or certify aircraft safety.

The [command samples](evidence/original1/commands.csv) use local ENU velocity. For these fixtures, Gazebo world +Y corresponds to ENU -X. Do not overlay those coordinate systems directly. The [fixture](../../scripts/retrace/experiment.py) replaces the planner with scripted service calls, heartbeat and proposals. The original case requests zero until 5.4 s, -0.6 m/s ENU X until 10 s, then zero. Its block path comes from [the recorded crossing](../../scripts/retrace/crossing.csv). The experiment isolates a crossing after the original uninstrumented crash and does not replay the complete crash flight.

## 2. Build a comparable simulator

The public branch contains source, configuration, the recorded fixtures and selected results. External simulator binaries, third-party meshes, private logs and site-specific installation files are excluded. No external assets are needed for step 1.

Use Ubuntu 22.04 amd64 with Ubuntu Universe and ROS 2 Humble apt sources configured. The tested stack used Gazebo Classic 11.10.2, ArduCopter 4.8.0-dev revision `c4d2ae6fa5ccb4e25ff4dcb06eaa7e2aefc582c8`, the Classic ArduPilot Gazebo plugin revision `a28cab40f939a42d4845390ed5ace6d36618385c`, and MAVROS 2.15.1 revision `a5979a5299775d9dd9ce1d57f9cfa1542c5259b9`. See the [package list](setup/packages.txt), [versions](setup/versions.tsv) and [external input fingerprints](setup/external.sha256).

Obtain the corresponding [ArduPilot](https://github.com/ArduPilot/ardupilot) SITL build and Classic plugin from their maintainers. Set ARDUPILOT_HOME to the tree containing build/sitl/bin/arducopter and Tools/autotest/default_params. Set ARDUPILOT_GAZEBO_HOME to the Classic tree containing build/libArduPilotPlugin.so and models. The Iris model includes iris_with_standoffs. Add the [laser link and joint](setup/lidar.sdf.inc) inside the iris_with_ardupilot model if absent. Verify the horizontal sensor outputs /scan on laser_link at 20 Hz, with 360 samples, 0.30–30 m range, a 0.25 m vertical offset and 0.01 m Gaussian noise standard deviation. Install the GeographicLib egm96-5 geoid in the default geoid directory. Compare external hashes before claiming exact replication. A different build may produce different checksums and timings.

In a new working copy with the required external inputs, run the following. Verify the compatibility patch applies only at the named MAVROS revision. It disables the FLIX mapping branch for the recorded MAVLink headers.

```bash
sudo apt-get update
xargs -a docs/phase6/setup/packages.txt sudo apt-get install -y
git clone https://github.com/mavlink/mavros.git src/mavros
git -C src/mavros checkout a5979a5299775d9dd9ce1d57f9cfa1542c5259b9
git -C src/mavros apply "$PWD/docs/phase6/setup/mavros-local.patch"
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3
colcon build --base-paths src --executor sequential --packages-up-to mavros mavros_extras drone_autonomy --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

## 3. Run the headless tests

Use an isolated simulation environment with no flight hardware or other simulator attached. The project uses localhost, Gazebo port 11387, SITL TCP 5760, UDP 9002/9003 and ROS domains 85–87. Set the two environment variables described above to your external installation paths first. Use new output names. Each full batch takes well over an hour on the tested laptop.

```bash
: "${ARDUPILOT_HOME:?Set SITL path}" "${ARDUPILOT_GAZEBO_HOME:?Set Classic plugin path}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11387
export GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI="" OPENBLAS_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
mkdir -p .run_logs
bash scripts/verify_candidate.sh .run_logs/review_checks
bash scripts/phase22_campaign.sh review01
python3 scripts/check_city.py .run_logs/p22/review01_city
```

The full campaign includes the checks again. It then runs nine process-loss, sensor-loss and transfer trials, eleven crossing variations and three city missions. It checks source hashes before and after the trials. Review .run_logs/p22/review01/checks and the sibling review01_crossings and review01_city directories. Retain failures and all repeat attempts. The [traceability table](SAFETY.md) gives thresholds and limitations.

Run the optional human trial separately after simulation cleanup. Use an interactive terminal and the same environment.

```bash
ROS_DOMAIN_ID=86 python3 -u scripts/sitl_mission_loss.py --target keyboard
```

Press Enter then Space for the input check. Wait for the red alert. Tap Space again, then D after LOITER confirmation. Wait five seconds and select L. Only after DISARMED press R. A restart is required. Do not use this test console with a physical vehicle.

The two clean builds used existing system packages and prebuilt simulator inputs on one laptop. The external-source installation instructions above describe a comparable setup, not a tested installation from a blank OS. [Recorded campaign data](evidence/benchmark.json) distinguish measured outcomes from replays. In the silence and acknowledgment-only cases, the field late_commands counts continued zero setpoints. Those holds are expected, unlike commands after authority transfer.
