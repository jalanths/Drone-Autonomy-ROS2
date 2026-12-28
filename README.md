# When hovering becomes unsafe

**JALANTH S · Individual entry · PES UNIVERSITY College**  
Drawerrr AI Mobility Safety Challenge 2026 · ROS 2 Humble · ArduCopter SITL · Gazebo Classic 11

**[Download the verified competition ZIP](Drawerrr-2026.zip)** · [SHA-256 checksum](Drawerrr-2026.zip.sha256)

## December 23 simulation results

The current branch includes the tested ROS 2 source. The repaired supervisor passed **100/100 seeded Gazebo crossings** with zero recorded contacts and a minimum origin gap of **1.523 m**. All **three consecutive city flights** completed six waypoints, returned, landed and disarmed. The flight observer recorded no contact frames or scan-age rejections. [Review the results, controls and limitations](docs/phase7/README.md).

Run `./verify.sh` from the project root for offline checks. With NumPy installed, run `python3 benchmarks/replay_crossings.py` to rescore the 100 recorded trajectories. The videos document earlier builds.

## December 28 live handover results

**11 of 11 manual transfers met the five-second deadline. 10 of 11 complete exercises passed.** Trial 1.2 recorded only 1.27 seconds after recovery. All nine subsequent trials passed. The operator used a countdown in simulation. No nonzero velocity command arrived after observed armed LOITER.

[Inspect the final handover dashboard](docs/phase7/index.html#handover) · [Read the protocol and exceptions](docs/phase7/handover/README.md) · [Compare all 11 attempts](docs/phase7/handover/trials.csv)

## Why a safety supervisor matters

A drone can hit a moving obstacle even when its planned velocity is zero. On a simulated return flight, the drone reached all six waypoints and then crashed. In two reconstructions of that encounter, the earlier controller made contact both times. A separate ROS 2 supervisor now checks velocity proposals **before MAVROS receives them**. In two later reconstructions it replaced hover with a separation maneuver. Neither run recorded contact.

[Explore the offline flight dashboard](docs/phase7/index.html) · [Watch the narrated review](docs/phase7/Narrated.mp4) · [Extended validation](docs/phase7/README.md)

[Watch the 74-second demonstration](docs/phase6/FlightReview.mp4) · [Read the illustrated case study](docs/phase6/CaseStudy.pdf) · [Inspect the safety analysis](docs/phase6/SAFETY.md) · [Check the evidence](docs/phase6/verify.py)

For an offline presentation, open [Presentation.html](docs/phase6/Presentation.html) in a browser. [Original navigation project](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/0665e2e29ee5b9f71ea3cc881598d2d5b76ab49f).

![Recorded minimum distance in the first earlier and revised reconstructions](docs/phase6/figures/comparison.png)

## Historical reconstruction at 1.20 seconds

In the [revised crossing](docs/phase6/evidence/original1/commands.csv), a [scripted fixture](scripts/retrace/experiment.py) proposed hover until 5.4 s. A broad moving face was approaching. The [supervisor log](docs/phase6/evidence/original1/supervisor.txt) reports an estimated 3.02 s to closest approach. At 1.20 s the output showed a separation veto and a lateral velocity of approximately -1.00 m/s along the local east-north-up Y axis. The vehicle changed course and the minimum distance from its origin to the block was 2.362 m.

| Same requested crossing | Contact in trials | Minimum origin gaps |
|---|---:|---:|
| Earlier controller | 2 of 2 | 0.230 m and 0.317 m |
| Revised supervisor | 0 of 2 | 2.362 m and 2.261 m |

The fixture reconstructs the recorded trajectory of a 3 m cube. It substitutes a controlled proposal for the mission planner. It cannot recreate every detail of the initial crash. The earlier and revised builds differ in multiple ways, so these four trials do not isolate the effect of one algorithm. Bumper messages measure contact independently of the distance metric.

## How the supervisor acts

![Safety architecture](docs/phase6/figures/architecture.png)

The [mission node](src/drone_autonomy/drone_autonomy/mission_avoidance_node.py) proposes a path using local obstacle avoidance and a Nav2 costmap. The [supervisor](src/drone_autonomy/drone_autonomy/safety_supervisor.py) checks authority, sensor health, command limits and predicted conflicts. It can forward a safe proposal, stop motion, substitute a checked escape or release autonomous control. Gazebo positions and bumpers score the result outside the controller.

**A stale scan and a moving obstacle need different responses.** In the [scan-loss trial](docs/phase6/evidence/scan.json), the first zero command arrived after 208 ms. Horizontal speed settled below 0.10 m/s in 1.10 simulated seconds. Peak displacement was 0.692 m. The drone still travelled after the stop command.

In an [earlier live keyboard trial](docs/phase6/evidence/keyboard.json), the operator reacted in 0.877 s. The flight controller confirmed LOITER 1.085 s after fault injection. The operator steered, landed, waited for disarm and authorized ground recovery. The recorder saw no late autonomous commands. In automated silence and acknowledgment-only trials, transfer timed out and the supervisor kept commanding zero in GUIDED.

## Historical Phase 6 results

| Simulation evidence | Result |
|---|---|
| [Clean A automated campaign](docs/phase6/evidence/benchmark.csv) | 146 legacy, 143 unit and 20 ROS checks passed, plus nine SITL fault and handover scenarios |
| [Crossing variations](docs/phase6/evidence/encounters.log) | 11/11 passed with no contact records. Smallest moving gap was 1.384 m against a 1.20 m criterion. |
| [Clean city series](docs/phase6/evidence/cities.csv) | 3/3 in each of two fresh workspaces on the same laptop. All six reached six waypoints, retraced, landed and disarmed. Zero recorded contact frames. |
| [Historical controls](docs/phase6/SAFETY.md) | An earlier return timed out. Two candidate crossings missed clearance without contact. Both findings are retained. |

![Comparison of four recorded series including the historical timeout](docs/phase6/figures/cities.png)

## Review in a minute

Download this branch, extract it and run from its root with Python 3.10 or later. No simulator, network, vehicle or additional Python package is required for this check.

```bash
./verify.sh
```

The verifier checks the evidence hashes, recomputes four minimum gaps from motion samples and verifies the final handover telemetry. It does not rerun physics. [Simulation setup and benchmark protocol](docs/phase6/REPRODUCE.md) describe the separate full stack, required external inputs and test commands. [Demo chapters and narration](docs/phase6/DEMO.md) identify every clip and source.

## Limits

These results cover a simulated quadrotor and moving boxes. No person detector, aircraft, outdoor test or guaranteed safe distance is claimed. Origin gap excludes the rotor envelope. One prepared operator cannot establish population response times. The supervisor shares the host and ROS middleware with the planner. It does not prevent an unrelated publisher from bypassing the intended command path. Physical validation would require independent containment, measured braking envelopes and failure testing under supervision.
