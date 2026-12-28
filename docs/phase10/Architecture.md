# Who can replace a hover command?

A drone waiting for a clear route can still be struck by a moving obstacle. The key difference between these architectures is where the system can change a decision after the planner has chosen zero velocity.

![Planner alone, avoidance within the mission, and a separate supervisor before MAVROS](paths.svg)

## Three control paths

| Architecture | Where the decision can change | If the planner keeps proposing hover | Evidence boundary |
|---|---|---|---|
| Planner alone | The planner selects the next command. | In this conceptual design, a different command requires the planner to revise its decision or an external intervention. | Conceptual reference. No planner-only flight baseline is available. |
| Planner with internal avoidance | The mission uses [scan and Nav2 costmap data](../../src/drone_autonomy/drone_autonomy/mission_avoidance_node.py#L800) to choose a heading before issuing its proposal. | Internal avoidance can change the proposal. A design with only that layer has no second reviewer downstream of the proposal. | The planning logic exists. Its performance in isolation was not measured by the scripted crossings. |
| Internal avoidance plus separate supervision and operator recovery | The mission publishes a [proposal](../../src/drone_autonomy/drone_autonomy/mission_avoidance_node.py#L604). The [supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L1094) evaluates it before MAVROS receives the setpoint. | With current evidence it can substitute a checked escape. If scan data go stale, it can command zero under GUIDED authority and request control transfer. | Recorded command substitutions, simulated encounters, complete missions and operator sessions support different parts of this path. |

## What was actually compared?

**1. A single decision with mocked outputs.** The archived [three-way fixture](../../benchmarks/test_comparison.py) supplied a zero proposal for each of 100 synthetic encounters. The [saved outputs](../phase7/comparison.json) show the following differences.

| Earlier callback experiment | Input and intervention | Recorded output |
|---|---|---|
| Legacy supervisor | Earlier module received obstacle points. | Zero in 100 of 100 cases. |
| Newer supervisor with crossing response suppressed | Points and a confirmed track were supplied. The fixture replaced the crossing response with a function returning no alternative. | Zero in 100 of 100 cases. |
| Same newer supervisor with crossing response enabled | Same points and confirmed track, with the normal response available. | Nonzero horizontal substitution in 100 of 100 cases. |

The last two rows isolate the effect of enabling the crossing response on the **selected command** in this fixture. The legacy module received different tracking information. All three rows include a supervisor and mock the publisher. They measure neither flight trajectories nor operator recovery. The [historical notes](../phase7/README.md#what-changed-the-command) retain the initial setup incompatibility.

**2. Motion in four historical SITL reconstructions.** A [scripted fixture](../../scripts/retrace/experiment.py) supplied the proposal stream in place of the mission planner. It recreated an approaching box in an open scene. Each row below counts runs with recorded contact, so repeated bumper messages from one impact cannot inflate the run count.

| Historical builds | Runs with contact | Minimum origin-to-box gap per run |
|---|---:|---|
| Earlier [run 1](../phase6/evidence/old1/result.json) and [run 2](../phase6/evidence/old2/result.json) | 2 of 2 | 0.230 m and 0.317 m |
| Revised [run 1](../phase6/evidence/original1/result.json) and [run 2](../phase6/evidence/original2/result.json) | 0 of 2 | 2.362 m and 2.261 m |

At 1.20 s in the first revised reconstruction, the [command trace](../phase6/evidence/original1/commands.csv) and [supervisor log](../phase6/evidence/original1/supervisor.txt) show lateral substitution while the fixture requested hover. The earlier runs already recorded supervisor state. Several implementation changes and variation in simulator timing separate the builds. These four outcomes cannot measure the benefit of adding a supervisor to an otherwise identical planner.

**3. Later campaigns with distinct questions.** The [100 seeded crossings](../phase9/README.md) address separation in known geometries. The [three city flights](../phase7/validation-city.json) address route completion, return and disarm. The [11 manual transfers](../phase9/CommandTimeline.md) address operator authority after scan loss. Trial 1.2 missed the observation requirement after recovery, leaving 10 complete passes. These studies do not form a three-arm comparison or a combined success rate.

## What separation buys and what it costs

The extra process can reject a proposal even when the planner does not revise it. That requires timely messages, a usable sensor view and continuing authority. When the flight controller leaves GUIDED, the supervisor releases its output. A timely acknowledgment, a ready receiver and connected, armed LOITER are needed to confirm MANUAL. Ground recovery requires a restart.

Process separation still shares the host, sensor sources and ROS middleware. The [privilege matrix](../phase9/Assurance.md#privilege-matrix) identifies the direct operator path and unprotected access to MAVROS. The architecture provides an additional decision point within the intended graph. It cannot guarantee exclusive actuator access or physical fault isolation.

[Evaluation scope](EvaluationScope.md) · [Decision evidence](Decisions.md) · [Previous evidence review](../phase9/README.md)
