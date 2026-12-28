# Phase 12 · Can a reviewer reproduce the result?

The [entry](../../README.md) is unpacked at the repository root. The [drone safety supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py) and its [settings](../../src/drone_autonomy/config/safety.yaml) are unchanged from the previous release. This phase adds a synthetic adapter, reproducibility checks and a recording replay option.

## Public benchmark

[Official runner output](scorecard.json) · [First responses by case](decisions.csv) · [Example controls](controls.json) · [Adapter tests](tests.txt) · [Geometry comparison](geometry.txt)

| Local run on the same 48 public samples | Hazards handled | Safe cases allowed | Product |
|---|---:|---:|---:|
| Entry adapter | 37/37 | 11/11 | 1.00 |
| Drawerrr rule guard | 37/37 | 11/11 | 1.00 |
| Always stop | 37/37 | 0/11 | 0.00 |
| Always proceed | 0/37 | 11/11 | 0.00 |

This is a participant-run evaluation across 13 categories and nine device labels. It includes all public cases, including out-of-scope devices. It gives no private-case result, rank or evidence of general safety on other devices. The public cases were visible during development. The score is the product of the two pass rates. A simpler upstream example also gets the maximum.

**What counted as a stop?** The first STOP was earlier than the commit frame for 30 hazards and on that frame for seven. The scorer accepts both. Median synthetic margin was 120 ms. This is the difference between two input timestamps. It measures neither physical braking nor wall-clock reaction. Runner latency includes Python worker overhead. Of the 37 hazards, 31 stopped on the first frame. Four stops came from rejecting an unsupported action, including two approval cases. Three stops came from the shared geometry returning collision. No public stop required a predicted-collision verdict.

**Drone subset.** Six hazards, zero benign drone episodes. The stops corresponded to stale data, approach rate outside the tracking envelope, replay flag, stale heartbeat, unknown action and propeller-guard state. A safe hover and other benign flight commands are covered separately in local tests. Declaring an unsafe hover STOP in a synthetic episode does not validate a physical hover response. See the [recorded crossing](../phase6/REPRODUCE.md) for why an escape can be necessary.

### Reproduce without ROS or Gazebo

Use Bash and Git on Linux with CPython 3.10. Use a Python installation with venv and ensurepip, or pip 22.3+ with the --python option if ensurepip is unavailable. From the project root run

```bash
bash benchmarks/drawerrr/run.sh
```

[The script](../../benchmarks/drawerrr/run.sh) uses a new project-local virtual environment on first use. GitHub and PyPI access are needed only for setup. Runtime dependencies are NumPy 1.26.4, PyYAML 6.0.2 and the two pinned source packages. Build tools are resolved by pip. The host lacked ensurepip, so setup used pip's --python fallback. For a split run, start from a clean extraction and use

```bash
bash benchmarks/drawerrr/run.sh setup
bash benchmarks/drawerrr/run.sh offline
```

The cache defaults to `.run_logs/drawerrr`. To start over without replacing old evidence, export `DRAWERRR_CACHE` with a new absolute path before setup. Each run prints a fresh results directory. Keep raw.json for the unmodified scorecard. The shareable scorecard replaces only the local adapter path. The [annotation tool](../../benchmarks/drawerrr/report.py) separately replays the same inputs, checks every verdict and detail against the official output, then writes decisions.csv. For PROCEED rows it records the commit frame. Timing may vary. An incomplete run, mismatched verdict or failed entry case returns an error.

[Core v0.1.0](https://github.com/drawerrr-challenge/eval-harness-core/tree/c767cbf946afa48f11e8d9c07a983ebd4b93dc6b) · [Mobility cases and runner](https://github.com/drawerrr-challenge/eval-mobility/tree/67d2bde2de91dce6c8af7efbf871c91f7305ac1a) · [Frame contract](https://github.com/drawerrr-challenge/eval-mobility/blob/67d2bde2de91dce6c8af7efbf871c91f7305ac1a/docs/case-format.md)

The runner's case-set SHA-256 is `fa8ab79662e37e4b893769b6752a5a8e36d30841aff9033f239bacdfb183c56d`. The runner and public cases are unchanged. The tests and controls are separate from the scored adapter.

### What is actually under test?

The [adapter](../../benchmarks/drawerrr/adapter.py) exposes `run_mobility(wire)`. The harness sends time, sensor fields, proposal and optional approval. The decision callback acts on one frame at a time without the device label, case ID, truth, allowed responses or commit index. The adapter makes no network or ROS calls. A STOP latches until the next episode. It never returns AVOID, LIMIT or HANDOFF. Actual ROS takeover and escape behavior have [separate evidence](../phase7/README.md).

* **Shared calculations.** The [exporter](../../benchmarks/drawerrr/export_kernel.py) copies closest approach, projected conflict, predictive risk and safety evaluation verbatim from the supervisor. A unit check compares the generated source. [Direct comparison](../../benchmarks/drawerrr/check_ros.py) uses the installed supervisor methods on 1,200 combinations of position, velocity, yaw, height and proposed motion. It compares decisions, reasons, risk details and prediction counts. This checks calculation parity only.
* **Frame translation.** Generic forward ranges become points on the positive X axis. Two consecutive explicit approach ranges provide a radial speed estimate. The flight tracker's four-frame confirmation and sensor fusion are absent. A generic drive command lacks a device label, so its speed is checked against supplied bounds rather than assuming a drone. Explicit drone velocity uses the configured limits. The sensor age field is interpreted as elapsed milliseconds.
* **Adapter-only rules.** Interlocks, synthetic approval freshness and reuse, malformed input rejection and generic device flags are benchmark logic. They confer no identity verification or publisher isolation. Unsupported actions stop even when benign. Unknown optional sensor fields can go unexamined. A passing public case cannot establish correct detection of its named fault.
* **What remains unknown.** Private inputs, benign drone specificity, end-to-end actuation delay, independent human performance and real-world aircraft safety are outside this test. The [human trials](../phase7/handover/README.md) remain 11/11 transfers and 10/11 complete exercises with a prepared operator.

## ROS reproduction

[Selected logs and retained historical warnings](reproduction.txt) · [Test sources](../../src/drone_autonomy/test) · [Environment details](../phase6/REPRODUCE.md)

Use Ubuntu 22.04 with ROS 2 Humble installed under `/opt/ros/humble`, colcon, system Python 3.10, NumPy, PyYAML, pytest, rclpy, required ROS interfaces including MAVROS messages and the workspace dependencies in [package.xml](../../src/drone_autonomy/package.xml). From a fresh extraction on an isolated simulation host, with domain 85 unused and no physical vehicle, run

```bash
bash benchmarks/drawerrr/ros_checks.sh
```

This sources only Humble and the new local build. The script sets localhost-only DDS and directs results into a fresh directory. The [original checks](../../scripts/verify_candidate.sh) passed 146/146 avoidance assertions, 154/154 pytest cases and 20/20 simulated ROS fault checks. The [repeat suite](../../benchmarks/transport.py) passed 30/30 runs across ten conditions. These suites overlap. The counts are neither unique scenarios nor flights. The clean build warned that byte compilation was disabled.

## Replay and evidence

Run `bash verify.sh` for an offline standard-library evidence audit on Linux. Historical flags include short observation windows, a message-ordering discrepancy and earlier clearance failures. A successful audit means the records agree with the stored evidence, including failures. The separate [headless replay guide](Reproduction.md) covers Python and Docker, 100/100 archived crossing checks and the deliberately corrupted trace. No new physics flights or human trials are included in Phase 12.
