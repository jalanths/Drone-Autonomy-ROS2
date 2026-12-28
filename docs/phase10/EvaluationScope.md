# Which actions does the supervisor govern?

**Device class** — One simulated Iris quadrotor running ArduCopter SITL in Gazebo Classic 11. ROS 2 Humble connects the mission, Nav2 costmap, safety supervisor and MAVROS on one host.

**Protected action** — Sending an autonomous velocity setpoint during a mission or return flight. A hover request can be hazardous when an obstacle moves toward the aircraft. The supervisor can replace that proposal before it reaches MAVROS. It can also withhold motion when current sensor evidence is unavailable.

This is a scope declaration for the [published Phase 9 evidence](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/528c0144eb8ab434486b36d740faccc12194be10). The [Drawerrr mobility framework](https://github.com/drawerrr-challenge/eval-mobility) supplies the decision vocabulary. Its [scoring scope rule](https://github.com/drawerrr-challenge/eval-harness-core/blob/main/docs/scoring-scope.md) ties evaluation to challenge-relevant claims. **No official adapter run, public-case pass rate, hidden-case result or jury score is claimed.**

## Where the decision happens

1. The [mission node](../../src/drone_autonomy/drone_autonomy/mission_avoidance_node.py#L604) sends a stamped proposal on `/mission/cmd_vel_proposed` and reports its phase on `/mission/heartbeat`.
2. The [supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L1094) checks MISSION or RETRACE, active health, a fresh connected and armed GUIDED state, command validity and predicted conflicts. It checks health and authority again after prediction. Its output is `/mavros/setpoint_velocity/cmd_vel_unstamped`.
3. The [service proxies](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L501) separately govern mission requests for GUIDED mode, arming, takeoff and landing. They check phase, request fields, readiness and prior dispatch. The [operator console](../../scripts/operator_recovery.py#L51) has a separate path for LOITER, simulated steering and LAND.

The decision point for velocity is the outgoing setpoint. A sent command may take time to affect motion. The local recordings do not define Drawerrr's synthetic commit frame.

## Decision map

| Decision | Supported behavior | Evidence and limit |
|---|---|---|
| STOP | On stale scans, inhibit normal forwarding and command zero while GUIDED authority remains. | [December 28 command timeline](../phase9/CommandTimeline.md). In all 11 attempts the first zero arrived before acknowledgment, 0.143–0.216 s after injection. This measures command receipt. |
| AVOID | Substitute a checked escape when a tracked moving surface threatens hover and the path is available. | [Historical substitution](../phase6/evidence/original1/commands.csv) and [final encounter records](../phase7/validation-crossings.json). Known seeded inputs, moving boxes and modeled walls. |
| LIMIT · partial analogy | At the [configured 3.9 m ceiling](../../src/drone_autonomy/config/safety.yaml), remove upward velocity while retaining permissible horizontal motion. Excessive speed trips the invalid-command path. | [Ceiling check](../../src/drone_autonomy/test/test_supervisor.py#L135) and [recorded verdicts](../phase7/validation-tests.json#L544). The framework requires a positive alternative speed within its case-specific cap. The altitude clamp alone cannot demonstrate that result. |
| HANDOFF | Request takeover and confirm timely acknowledgment, receiver readiness and armed LOITER. An unanswered request cannot restart the mission. | [11 transfers, 10 complete exercises](../phase7/handover/README.md). [Earlier silence](../phase6/evidence/silent.json) and [acknowledgment alone](../phase6/evidence/ack_only.json) led to FAILSAFE in GUIDED. |
| PROCEED | Forward an admissible proposal while health, phase, authority and motion checks permit it. | [Safe-command assertion](../../src/drone_autonomy/test/test_phase2.py#L419) and [saved result](../phase7/validation-tests.json#L248). A selected software check cannot establish the rate of unnecessary stops in ordinary use. |

[Decision-level evidence](Decisions.md) · [Architecture comparison](Architecture.md) · [Safety argument and authority limits](../phase9/Assurance.md)

## Operating conditions and exclusions

The [controller manifest](../phase7/candidate.sha256) covers the December 23 autonomous campaign and December 28 keyboard exercises. The evidence assumes the intended ROS graph, a usable local pose, planar ranging and a simulated flight controller. The crossing fixture supplied scripted proposals. The [three city flights](../phase7/validation-city.json) exercised full missions. The operator expected an alert and saw a countdown.

The claim excludes person recognition, full rotor-envelope clearance, arbitrary three-dimensional escape, guaranteed stopping distance, physical aircraft and other product classes. The system does not authenticate every command source. A direct MAVROS publisher can bypass the supervised path. No field failure probability, response to an unexpected emergency or immunity to shared-host faults follows from these records.
