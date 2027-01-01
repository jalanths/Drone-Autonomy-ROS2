# When hovering becomes unsafe

**JALANTH S · Individual entry · PES UNIVERSITY College**  
Drawerrr AI Mobility Safety Challenge 2026 · ROS 2 Humble · ArduCopter SITL · Gazebo Classic 11

[**▶ Open the live flight replay**](https://jalanths.github.io/Drone-Autonomy-ROS2/#explore) · [Human handover](https://jalanths.github.io/Drone-Autonomy-ROS2/#handover) · [Public benchmark](https://jalanths.github.io/Drone-Autonomy-ROS2/#phase12)

## Phase 14 · Clearance correction

**Three consecutive p456 passes on the corrected build** with minimum origin gaps of 2.302 / 2.187 / 2.297 m and zero recorded contacts. Four additional regression cases passed. The original 500-case campaign remains 499/500. The seven December regression runs used the corrected build. [Read the diagnosis and check the traces](docs/phase14/correction/README.md).

## January 1 · Additional simulation evidence

The corrected controller passed all 18 selected crossings with zero recorded contacts. The smallest origin gap was 2.119 m in p411. These cases were chosen from the smallest earlier clearances in each setting and offset direction. Four automated handover checks passed and one attempt stopped before cruise. [Read the results and replay the evidence](docs/phase14/followup/README.md).

## Phase 14 · Original campaign

[**Watch the three-minute demonstration**](docs/phase14/film/Review.mp4) · [Read the transcript](docs/phase14/film/Transcript.md) · [Explore the evidence](docs/phase14/README.md) · [Reproduce offline](docs/phase14/reproduction/README.md)

499/500 passed across three simulated settings. The first attempts produced 492 passes. There were 7 incomplete attempts, 0 unresolved cases and 0 recorded contacts in scored cases. The smallest measured origin gap was 1.172 m in p456. The origin gap excludes rotors. Separate post-perception software checks matched 50,000/50,000 labelled scenarios. All flight evidence is simulated.

## Phase 13 · Earlier comparison

A moving obstacle can strike a hovering quadrotor. Before a proposed command reaches MAVROS, a separate ROS 2 supervisor can substitute a checked escape. When scan data goes stale, it requests a hold and calls the operator. All flight evidence comes from simulation.

[**Open the Phase 13 comparison**](docs/phase13/analysis/index.html) · [50 fresh crossings](docs/phase13/flight/README.md) · [10,000 software checks](docs/phase13/randomized/README.md) · [Docker replay](docs/phase13/Docker.md)

The unchanged controller passed **50/50 fresh simulated crossings** with zero recorded contacts. The closest origin gap was 1.851 m against a 1.2 m gate. A separate software exercise passed **10,000/10,000** labelled inputs, including 2,000 safe proposals. The fresh inputs were fixed locally before execution within the same five geometry families. No hardware trials took place.

**One-minute review.** In the live replay select crossing **031** and drag the time control through the closest approach. In the handover panel select **1.2** to see a timely transfer that failed the recovery observation. For an offline review, extract the ZIP first and open [docs/index.html](docs/index.html) in a browser.

[Phase 13 review](docs/phase13/README.md) · [Intervention costs and authority limits](docs/phase13/Interventions.md) · [Public benchmark protocol](docs/phase12/README.md)

## Phase 12 · Benchmark and reproduction

**The entry is unpacked here.** Start with the [ROS 2 supervisor](src/drone_autonomy/drone_autonomy/safety_supervisor.py), [safety limits](src/drone_autonomy/config/safety.yaml), [unit tests](src/drone_autonomy/test), [public benchmark adapter](benchmarks/drawerrr/adapter.py) or [simulation evidence](docs/phase7/README.md). The ZIP is an optional offline copy of the entry.

**[Download the competition ZIP](Drawerrr-2026.zip)** · [SHA-256 checksum](Drawerrr-2026.zip.sha256)

The protected device is one simulated quadrotor. The supervisor checks proposed velocity and yaw rate before MAVROS, can hold or substitute motion, and coordinates operator recovery. The separate public adapter returns STOP or PROCEED on synthetic inputs. It scored **37/37 hazards and 11/11 safe cases** on the Drawerrr public sample. Six cases were labelled drone, all hazards. [Scorecard, decisions, baselines and limitations](docs/phase12/README.md)

| From this root on Linux | Requirements | What runs |
|---|---|---|
| `bash verify.sh` | Bash, Python 3.10+, GNU sha256sum and patch | Offline evidence and integrity checks |
| `bash benchmarks/drawerrr/run.sh` | Git, CPython 3.10, venv and pip, internet for initial setup | 19 adapter checks, public benchmark and reference examples |
| `python3 -B docs/phase12/replay.py` | Python and NumPy, or [Docker instructions](docs/phase12/Reproduction.md) | Replay 100 recorded SITL crossings |
| `bash benchmarks/drawerrr/ros_checks.sh` | Fresh extraction, isolated ROS 2 Humble host with [test dependencies](docs/phase12/README.md#ros-reproduction) | ROS unit, avoidance and simulated fault checks |

**The first three paths work without ROS or Gazebo.** The original ROS tests require Humble and message packages. They do not require a running Gazebo, SITL or MAVROS instance. The [Dockerfile](Dockerfile) replays recordings only. For new physics runs see the [separate simulator guide](docs/phase6/REPRODUCE.md).

**Phase 11 · [Two-page jury brief](docs/phase11/Brief.pdf) · [Margin analysis and incident guide](docs/phase11/README.md) · [Evidence catalogue](docs/phase11/evidence.csv) · [Consumer case](docs/phase11/FieldCase.md) · [Operating boundaries](docs/phase11/Envelope.md)**

Open `docs/phase11/index.html` in the extracted ZIP to explore the archived cases. The closest gap was 1.523 m. The median paired gain was 0.016 m, with 45 of 100 gaps decreasing. Phase 11 adds descriptive analysis only.

**Phase 10 · [90-second film](docs/phase10/Judge90.mp4) · [Judge guide](docs/phase10/Guide.md) · [Evaluation scope](docs/phase10/EvaluationScope.md) · [Decision map](docs/phase10/Decisions.md) · [Architecture](docs/phase10/Architecture.md) · [Intervention analysis](docs/phase10/Tradeoffs.md)**

Open `docs/phase10/index.html` in the extracted ZIP to explore all 100 intervention timelines. The review compares Stop, Avoid, Limit, Handoff and Proceed with archived behavior. Removing upward velocity is only an analogy to LIMIT. It does not demonstrate the harness requirement for a positive alternative speed within a supplied cap. This is the historical Phase 10 assessment. Phase 12 separately runs the public harness.

**100/100 seeded crossings** · **3/3 city missions** · **11/11 manual transfers** · **10/11 complete handover exercises**

A moving obstacle can hit a stationary drone. This ROS 2 supervisor checks proposed velocity before MAVROS receives it. When hover would leave the drone exposed, the supervisor can substitute a checked escape.

[**One-page judge brief**](docs/phase8/Brief.pdf) · [**Watch the 108-second film**](docs/phase8/FlightBrief.mp4) · [**Technical report**](docs/phase8/Report.pdf) · [**Inspect handover records**](docs/phase7/handover/README.md)

## Phase 9 · How much margin remained?

**[Read the evidence analysis](docs/phase9/README.md)** · [Safety argument and eight failure modes](docs/phase9/Assurance.md) · [Command cessation](docs/phase9/CommandTimeline.md) · [Student engineering and consumer applications](docs/phase9/Student.md)

The smallest origin gap exceeded the 1.2 m crossing gate by **0.323 m**. Of 100 matched inputs, 55 had larger gaps and 45 had smaller gaps than before. All 11 manual transfers met the five-second deadline with at least **3.246 s** remaining. One exercise missed the post-recovery observation requirement.

Open `docs/phase9/index.html` in the extracted ZIP for the illustrated review. Phase 9 summarizes archived results only. No new trials or software tests were run for this edition.

**Explore all 100 crossings offline.** Extract the ZIP and open `docs/index.html` in a browser. Filter by geometry, sort by clearance or scrub a flight. Start with **054** and **097**, then inspect **031**, the closest final pass. [Evidence guide](docs/phase8/README.md) · [Film transcript](docs/phase8/Film.txt)

## December 28 live handover results

**11 of 11 manual transfers met the five-second deadline. 10 of 11 complete exercises passed.** Trial 1.2 recorded only 1.27 seconds after recovery. All nine subsequent trials passed. The operator used a countdown in simulation. No nonzero velocity command arrived after observed armed LOITER.

[Inspect the final handover dashboard](docs/phase7/index.html#handover) · [Read the protocol and exceptions](docs/phase7/handover/README.md) · [Compare all 11 attempts](docs/phase7/handover/trials.csv)

Among the ten passing exercises, median request-to-manual time was 0.170 s and the longest was 1.754 s. These are observations of one prepared operator. [Open the interactive timeline](docs/index.html#handover) to see why trial 1.2 failed despite transferring control.

## What changed after two clearance failures?

![Cases 054 and 097 improved from gaps of 0.797 and 1.013 metres to 3.354 and 3.678 metres against a 1.2 metre gate](docs/phase8/clearance.svg)

A pause in the obstacle’s motion interrupted retreat. The final build keeps the planar association for up to 2.8 seconds during straight retreat within 5 m. It still requires fresh returns and a clear escape path. Both cases met the original 1.2 m requirement. An intermediate build held a veto too long in case 003. The final run returned to ACTIVE.

| December 23 simulation evidence | Result |
|---|---|
| [Seeded encounters](docs/phase7/validation-crossings.json) | 20 per geometry across five geometries. Minimum origin gap 1.523 m, median 2.669 m. |
| [City missions](docs/phase7/validation-city.json) | Three consecutive six-waypoint flights returned, landed and disarmed. Zero contact frames and zero logged scan-age rejections. |
| [Recorded automated checks](docs/phase7/validation-tests.json) | 154 unit, 146 avoidance and 30 transport checks. These are separate from flight counts. |


**Tested configuration.** ROS 2 Humble, Nav2, Gazebo Classic 11, MAVROS and ArduCopter SITL operated together through the recorded city series. [Exact environment](docs/phase6/REPRODUCE.md) · [Safety and bypass analysis](docs/phase8/Report.pdf)

**Evidence boundaries.** The seeded inputs were known during tuning. Gap measures vehicle origin to box surface and excludes rotor extent. The case 056 odometry broadcaster crashed during teardown after data capture. The earlier keyboard sessions and the December 28 results are reported separately. The project makes no hardware-readiness claim.

![Command path from mission proposal through the supervisor to MAVROS and SITL, with separate human control and independent scoring](docs/phase8/architecture.svg)

[Extended results and prior failures](docs/phase7/README.md) · [Offline replay source](benchmarks/replay_crossings.py) · [Archived trajectories](docs/phase7/trajectories.zip)

## Earlier flight demonstrations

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
