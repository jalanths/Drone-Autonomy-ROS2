# Safety case and requirements

**Scope.** A simulated quadrotor follows a six-waypoint route and returns along recorded breadcrumbs. The protected action is a velocity command in GUIDED mode. The mission process must not directly send a velocity to MAVROS when inputs are stale or a crossing is predicted. The operator must have an independent path to take control. The claim covers the configured ROS graph and tested simulator conditions.

## Architecture and authority

![Logical decision boundary](figures/architecture.png)

The mission node proposes a stamped velocity. A separate process, safety_supervisor, receives the proposal and its own subscriptions. The supervisor checks flight mode, command bounds, timing and projected motion before publishing. In the instrumented city flights the watcher checked that only the supervisor published to the velocity endpoint during mission and retrace. This checks configuration, without enforcing access control against another publisher.

![Selected ROS topics](figures/topics.png)

The diagram shows the principal data paths. The supervisor also consumes /mavros/rc/in and /mavros/local_position/odom. The mission requests /safety/set_mode, /safety/cmd/arming, /safety/cmd/takeoff and /safety/cmd/land through phase-checked service proxies. The manual console separately requests a mode change through MAVROS. Gazebo model positions, contact sensors and post-flight scoring never feed the safety decision.

## Interventions

Tracked LiDAR surfaces and measured motion support a time and distance estimate at closest approach. Near obstacles can veto a proposal without waiting for a mature moving track. When a confirmed broad face threatens a stationary vehicle, the supervisor checks candidate directions against returns and competing tracks. Depending on available space it can move laterally, diagonally or back. Invalid alignment inhibits substitution. It can demand human control if no verified escape exists. Stale sensing does not justify blind sidestepping.

![Selected diagnostic transitions](figures/states.png)

This simplified diagram shows selected diagnostic transitions. The actual output, diagnostic state and operator transfer are different observations. BRAKING can accompany a nonzero separation command. HOLD uses proposal speed and timing, so these labels alone cannot prove physical stopping. Check measured velocity and displacement. The fault latch prevents automatic mission resumption. Disarm and explicit recovery require a restart.

![Recorded human takeover sequence](figures/handover.png)

The operator had five seconds from the request to establish control. The [live trial](evidence/keyboard.json) confirmed the centered receiver, acknowledgment and LOITER. Space alone did not grant control. LAND ended manual LOITER and the supervisor recorded FAILSAFE without reclaiming flight authority. Disarm preceded the recovery request. The response of 0.271 m/s was a measured steering response. The 0.877 s interval starts at the terminal alert and ends at acknowledgment input. It does not include detection latency.

## Hazard analysis and failure mode and effects analysis

Severity is qualitative. Critical means collision or loss of flight control is plausible. Major means loss of availability or missed mission completion is plausible. No field failure probabilities or numerical risk priority numbers are inferred.

| ID and severity | Failure mode and effect | Detection and control | Residual risk and next experiment |
|---|---|---|---|
| H1 Critical | Hover or late retreat allows a block to strike the aircraft | Confirm closing motion, veto hover and check an escape corridor | Incomplete silhouette, rapid acceleration or two simultaneous threats may invalidate prediction. Sweep approach angles and acceleration. |
| H2 Critical | The scan stops, freezes or arrives late while velocity remains nonzero | Independent deadlines, timestamp checks and zero commands with a takeover request | The vehicle coasts. Measure worst braking distance across speed, wind and payload before setting a physical boundary. |
| H3 Critical | Pose jumps, invalid data or a stalled clock corrupt the world frame | Reject invalid pose, bound sudden displacement, monitor wall time and time alignment | Slowly varying bias can remain plausible. Inject correlated drift and common time faults. |
| H4 Critical | The planner or supervisor exits while the autopilot retains a command | Heartbeat and proposal deadlines protect against planner loss. SITL guided timeout covers lost supervisor output. | Common power or host failure can disable both processes. Validate a separate hardware watchdog and pilot link. |
| H5 Critical | Operator acknowledges but never takes control, or the link drops | Require recent centered RC, LOITER confirmation and a five-second deadline. Release on loss of authority. | Zero velocity in GUIDED cannot guarantee safety against an approaching object. Test alternative emergency modes by environment. |
| H6 Critical | A side obstacle blocks the escape maneuver | Check the swept corridor and competing tracks before substitution. Test blocked and mirrored paths. | Origin gap excludes the airframe. Model full rotor sweep, vertical obstacles and uncertainty. |
| H7 Major | Static clutter causes false separation or repeated braking near home | Check sustained motion evidence and use a finite approach corridor. Retain the full range for braking. | A block within 8 m does not prove intervention was needed. Label threats independently and measure false-positive rates. |
| H8 Major | A recorder hangs and prevents the next trial | Log final state and stop the executor outside the signal handler | Synthetic shutdown tests cover only one host. Test abrupt storage and middleware failures. |

## Requirements traceability

| Requirement | Acceptance boundary | Evidence and result |
|---|---|---|
| R1 / H1, H6 | Reproduce contact in the earlier fixture. Revised crossings require no contact, at least 1.20 m moving gap, at least 1 m wall gap when present and 3.5–4.0 m altitude | [Old run 1](evidence/old1/result.json), [old run 2](evidence/old2/result.json), [11 crossing checks](evidence/encounters.log). Earlier 2/2 contact, revised 11/11 pass. |
| R2 / H2 | Scan loss produces a zero command within 600 ms, displacement at most 1.2 m and speed under 0.10 m/s during seconds 4–12 | [Scan stop](evidence/scan.json). 208 ms, 0.692 m and 0.041 m/s. |
| R3 / H2, H3 | Time regression, large pose step, invalid pose, delayed or future scans and 20% invalid beams trigger a stop status in 250 ms. Bounded range noise permits normal motion for one second. | [Transport timings](evidence/transport.txt), [fixture assertions](../../scripts/supervisor_faults.py). Six injected faults reported status in 25–53 ms. The noise test passed. |
| R4 / H4 | Three controller-loss stops satisfy R2. Supervisor loss leaves no late command and at most 1.2 m displacement. | [Repeats](evidence/benchmark.csv), [supervisor loss](evidence/safety_supervisor.json). Controller worst tail speed 0.042 m/s. Supervisor loss displacement 0.909 m. |
| R5 / H5 | Confirm manual control in five seconds, no late autonomous command, steering response over 0.15 m/s and disarmed recovery | [Keyboard events](evidence/keyboard.json). One operator, MANUAL at 1.086 s after injection. [Silence](evidence/silent.json) and [acknowledgment alone](evidence/ack_only.json) produced failsafe without manual transfer. |
| R6 / H7 | Three consecutive six-waypoint flights with retrace and disarm within 1,800 wall seconds each. Peak altitude at most 4 m. Gaps at least 1 m. Zero contact frames, unmatched interventions or entries beyond 8 m. | [All series](evidence/cities.csv). Clean A and B each passed 3/3. All 28 separation entries matched nearby blocks. |
| R7 / H8 | Ten isolated recorder exits retain DONE and finish within five seconds. Three unattended repeat flights complete. | [Recorder log](evidence/recorder.log). 10/10, worst 0.266 s. Clean B ran unattended. |

## Negative results and interpretation

The initial city crash had no contact instrumentation. The two instrumented reconstructions used the recorded block path translated to an open world. The earlier controller produced 3,252 and 365 bumper contact records. A single impact may generate many records. The two later nominal runs produced zero. A [candidate](evidence/earlier-failures.txt) still missed the 1.20 m gate on opposite-wall and outbound tests despite zero contact. The earlier four-flight series includes a 1,800 s timeout before three passes. Neither failure is counted as a success.

Clean A needed manual recorder cleanup after disarm on flights 1 and 3. The controller and safety parameters stayed unchanged for Clean B. The observer change allowed unattended shutdown. Both fresh workspaces used the same laptop and underlying OS. These are small measurements under controlled conditions. They cannot establish a fleet failure rate, human population response time or readiness for real flight.

Before considering hardware, establish a vehicle-specific operating envelope, test communication and power independence, quantify braking and thrust margins, add full-volume sensing and independent termination, and validate operator workload under a reviewed containment plan. No hardware operation is part of this submission.
