# What the safety supervisor can stop

**Simulation only · JALANTH S · PES UNIVERSITY College**

The mission planner can ask the drone to hover while a moving obstacle closes in. The safety supervisor can reject that request before MAVROS receives it and command a checked escape. If the scan goes stale, the supervisor loses the evidence needed to choose an escape. While it still controls the vehicle in GUIDED mode, it commands zero velocity and requests human control.

**The central assumption is that autonomous commands follow the supervised path.** The recorded system checks commands and flight state. A different publisher with access to MAVROS could bypass those checks. The evidence below supports a bounded safety argument for the configured simulation.

[Claim map](#claim-map) · [Eight failure modes](#eight-failure-modes) · [Trust boundaries](#trust-boundaries) · [Privilege matrix](#privilege-matrix) · [Open assurance work](#open-assurance-work)

## Claim map

![Five goals connect the command path to the recorded evidence](claims.svg)

This argument follows the structure of Goal Structuring Notation (GSN). Each goal has a rationale, evidence and an explicit limit. It carries no certification or formal proof.

**G0 — Top claim.** In the recorded ROS 2 Humble, Gazebo Classic 11 and ArduCopter SITL scenarios, the configured path intervened before selected unsafe proposals reached MAVROS, handled specified faults and supported a transfer of authority. The claim excludes universal collision avoidance, guaranteed human response and resistance to a hostile participant.

**S0 — Argument.** Examine each point where a decision could lead to harm. Compare the proposed command with the output, inspect the resulting motion, follow the change of authority, and check how the flight ended. A veto label alone cannot establish physical separation. An acknowledgment alone cannot establish control.

| Context or assumption | Why it matters |
|---|---|
| C1 · Build and dates | [Published revision bb27679](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/bb276793e758470daa61c83d7423b49a0d0f0c64) includes the [controller manifest](../phase7/candidate.sha256). The December 23 autonomous runs and December 28 operator sessions share that controller. Historical demonstrations below belong to earlier builds. |
| A1 · Trusted graph | The intended mission, supervisor, sensor sources, console and MAVROS share a trusted simulation host. Separate processes still share scheduling, middleware and power. |
| A2 · Observable motion | The planar scan and pose must represent the approaching surface and the escape corridor. Gazebo truth and contact reports support scoring outside the decision loop. The reported gap runs from the vehicle origin to the obstacle surface and excludes rotor extent. |
| A3 · Human availability | One prepared operator used a keyboard with a countdown on the same laptop. The five-second transfer deadline measures elapsed time from the request. It says nothing about the time left before a particular impact. |

| Goal | Argument and implementation | Evidence | Limit or counterexample |
|---|---|---|---|
| **G1 · Reject unsafe proposals** | [Command handler](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L1094) checks mode, phase, freshness, frame and bounds. It rechecks health and authority after prediction. A checked separation response can replace a zero proposal. | **E1** · In the [historical command trace](../phase6/evidence/original1/commands.csv) and [supervisor log](../phase6/evidence/original1/supervisor.txt), the fixture proposed hover at 1.20 s and the supervisor substituted lateral motion. [Final checks](../phase7/validation-tests.json) include loss of authority and invalid service requests. | The historical trace illustrates the mechanism. Multiple changes separate builds. A direct MAVROS writer lies outside this argument. |
| **G2 · Detect degraded inputs** | [Scan validation](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L348) checks geometry, usable beams and age. [Health checks](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L466) also use elapsed wall time. | **E2** · [Final transport verdicts](../phase7/validation-tests.json#L620) include repeated loss, delayed and future scans. The [historical physical response in SITL](../phase6/evidence/scan.json) shows a first zero after 208 ms, 1.10 simulated seconds to settle and 0.692 m peak displacement. | A stop command does not instantly stop motion. The historical displacement is one observation. A plausible but biased sensor could pass freshness checks. |
| **G3 · Preserve separation in the seeded encounters** | [Escape selection](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L959) considers both sides and retreat. [Corridor checks](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L870) examine scan returns and competing confirmed tracks. | **E3** · [100 final verdicts](../phase7/validation-crossings.json) and [recorded trajectories](../phase7/trajectories.zip) cover 20 cases per geometry across five geometries. All passed with zero recorded contacts. Case 031 had the smallest moving gap, 1.523 m against 1.20 m. The wall gate was 1.0 m. | The inputs were known during tuning. The results cannot estimate an unseen-case failure rate. The [case 056 teardown crash](../phase8/README.md#evidence-boundary) occurred after capture. |
| **G4 · Establish and release authority** | [Transfer logic](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L409) and [state callback](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L290) require timely acknowledgment, a ready receiver and connected, armed LOITER before MANUAL. The [operator exercise](../../scripts/operator_recovery.py#L51) also requires steering, landing and recovery evidence. | **E4** · [All 11 trials](../phase7/handover/trials.csv) transferred within five seconds. [Event records](../phase7/handover/results.json) and [telemetry](../phase7/handover/telemetry.zip) support 10 complete passes, including the last nine. No nonzero output followed observed armed LOITER. | **Trial 1.2 failed the full exercise.** Only 1.270 s followed ground recovery, below the requirement of more than 1.5 s. The [observer exceptions](../phase7/handover/README.md#exceptions-and-interpretation) include reversed callback order in 2.4 and one zero output each in 1.2 and 2.6. |
| **G5 · Confirm mission termination** | The [landing check](../../src/drone_autonomy/drone_autonomy/mission_avoidance_node.py#L1917) waits for LAND disarm and a newer fresh pose. The [city scorer](../../scripts/check_city.py#L7) separately checks waypoints, retrace, terminal state, contacts, gaps and observed publishers. | **E5** · [Three consecutive final city missions](../phase7/validation-city.json) completed six waypoints, returned, landed and disarmed. All three reported zero contact frames and zero logged scan-age rejections. | The city gate uses 1.0 m for moving and static origin gaps. The archive includes city summaries and source hashes. Full process logs remain local. Three flights cannot rule out intermittent recurrence. |

## Eight failure modes

This qualitative failure mode and effects analysis (FMEA) uses **critical** for a plausible collision, uncontrolled motion or loss of control and **major** for a false abort or incorrect completion decision. Severity describes the possible consequence. The archive cannot justify occurrence probabilities, numerical risk rankings or fleet reliability.

| ID · Failure and consequence | Detection and response | Evidence and residual exposure |
|---|---|---|
| F1 · LiDAR dropout · Critical. The drone could continue moving without current obstacle data. | A [190 ms receipt deadline](../../src/drone_autonomy/config/safety.yaml) detects stale scans. While airborne with GUIDED authority, a latched fault triggers zero output and a takeover request. | E2, E4. The drone can coast and a moving obstacle can still reach it. A missing scan gives no basis for a blind escape. |
| F2 · Invalid scan timestamp · Critical for stale decisions, major for false stops. | During operation the accepted age is −100 through +190 ms inclusive. A non-advancing stamp cannot refresh the [receipt time](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L269). The simulator requests a 100 Hz clock. | E2, E5. An [earlier city run](../phase7/campaign.json) aborted at 760 s. The [clock model](../phase7/clock-model.json) illustrates a possible mechanism. The log lacks signed age, so the cause remains uncertain. |
| F3 · Moving obstacle during hover · Critical. Hover can leave the drone in the impact path. | Track relative motion and reject the proposal when a verified separation maneuver is available. Review output and motion alongside the diagnostic state. | E1, E3. [Earlier](../phase6/evidence/old1/result.json) and [revised](../phase6/evidence/original1/result.json) reconstructions show different outcomes. A rapid direction change can invalidate the prediction. |
| F4 · Blocked escape corridor · Critical. Avoiding one object can cause a second collision. | Check a two-metre swept path and predicted conflicts with other tracks. Consider an alternative direction. With no verified exit the controller can request takeover and withhold motion. | E3. [Earlier and final records](../phase7/README.md#final-simulation-build--december-23-2026) retain misses in 054 and 097 and an intermediate prolonged veto in 003. A confined aircraft can still be struck. |
| F5 · Unauthorized service request · Critical. An invalid mode, arm, takeoff or landing could bypass mission intent. | The supervisor checks phase, readiness, parameters and prior use before forwarding a request through its proxies. | [Four negative unit cases and one-use check](../../src/drone_autonomy/test/test_supervisor.py#L164), [recorded verdicts](../phase7/validation-tests.json#L560). These cover selected invalid requests. A valid-looking request from the wrong caller remains possible. |
| F6 · Missed acknowledgment · Critical. The operator may never gain control. | Waiting expires at five seconds. The supervisor records FAILSAFE and continues zero commands only while it retains GUIDED authority. It releases output on loss of authority. | [Earlier silence](../phase6/evidence/silent.json) and [acknowledgment alone](../phase6/evidence/ack_only.json) ended in GUIDED without manual transfer. These records count later command samples. [Earlier follow-ups](../phase7/followup.json) include two missed acknowledgments. Holding position may still be hazardous. |
| F7 · Unexpected disarm · Critical in flight, major for a false completion. | During landing, require disarm in LAND and a newer fresh finite pose within ±0.5 m of ground before two seconds elapse. Abort on timeout, invalid height or rearming during verification. | E5 and [negative cases](../phase7/validation-tests.json#L92). The [clock candidate](../phase7/clock-flights.json) aborted a run with a 0.548 m local reading. The check protects the completion decision. It cannot arrest a falling aircraft. |
| F8 · Unauthorized ROS publisher · Critical. A competing velocity writer could send an unchecked command. | The [recorder](../../scripts/flight_evidence.py#L54) samples publisher names every two seconds. The [city scorer](../../scripts/check_city.py#L18) expects only the supervisor. This is retrospective detection. | E5 covers the intended configuration. No adversarial exclusion claim follows. A brief writer could escape sampling and a node name does not authenticate its owner. |

## Trust boundaries

The arrows show the intended simulation paths. The dashed lines mark residual access and observation. The application gate covers traffic that passes through it. The shared host and ROS graph form a common trust domain.

```text
    Shared simulation host
    ┌────────────────────────────────────────────────────────────────┐
    │ Mission ── proposal, phase, service requests ─┐                 │
    │ Sensors and FCU reports ──────────────────────┤                 │
    │ Operator ── takeover, acknowledgment, resume ─┘                 │
    │                                              ▼                 │
    │                                  Supervisor application gate   │
    │                                      │ checked output          │
    │                                      ▼                         │
    │ Other ROS participant - - - - - -> MAVROS ──────────► SITL FCU  │
    │ Operator ── LOITER or LAND request ──▲                   ▲      │
    │ Operator ── simulated receiver input over UDP ───────────┘      │
    │ Gazebo truth, contacts and graph samples - - -> Recorder       │
    └────────────────────────────────────────────────────────────────┘
```

The recorder supports review. It has no command veto. The console uses an independent mode path and simulated receiver input, but shares the laptop. Neither a separate process nor a localhost domain establishes an independent physical safety channel.

## Privilege matrix

**Read each row as intended use.** The flight records provide no evidence of identity-based middleware enforcement. The proposed restrictions in the last column describe future work. Rows cover safety-relevant interfaces in this exercise.

| Actor and interface | Current application boundary | Future restriction |
|---|---|---|
| [Mission](../../src/drone_autonomy/drone_autonomy/mission_avoidance_node.py#L604) publishes `/mission/cmd_vel_proposed` and `/mission/heartbeat`. | The supervisor accepts velocity proposals only in MISSION or RETRACE with active health and fresh, connected, armed GUIDED state. It consumes the reported phase. | Permit the mission identity to write these inputs and request the four safety services. Deny it direct MAVROS command access. |
| [Supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L221) writes `/mavros/setpoint_velocity/cmd_vel_unstamped`. | It can forward, limit ascent, substitute separation, command zero or cease output. [Authority loss cases](../../src/drone_autonomy/test/test_supervisor.py#L76) cover mode, disarm, disconnect and stale state. | Reserve velocity publication for the supervisor. Limit consumption to the bridge and authorized observers. Account for alternate setpoint interfaces. |
| Mission calls `/safety/set_mode` or `/safety/cmd/arming`. | In SET_GUIDED, require disarmed state and custom mode GUIDED. In ARM, require disarmed GUIDED state and an arm request. | Only the mission requests these proxies. Only the supervisor serves them and requests autonomous mode changes or arming downstream. |
| Mission calls `/safety/cmd/takeoff` or `/safety/cmd/land`. | Both require GUIDED authority, finite fields and zero latitude and longitude. TAKEOFF requires a prior arm dispatch and a positive altitude up to the [configured 3.9 m ceiling](../../src/drone_autonomy/config/safety.yaml). LAND requires airborne state and zero requested altitude. | Reserve the corresponding downstream MAVROS takeoff and land clients for the supervisor. Keep payload validation in the application. |
| [Operator interface](../../scripts/handover_trial.py#L25) and [recovery harness](../../scripts/operator_recovery.py#L20) use `/safety/acknowledge` and `/safety/resume`. The supervisor also accepts `/safety/request_takeover`. | Acknowledgment must arrive during an active request before the deadline. Resume requires MANUAL or FAILSAFE plus fresh, connected, disarmed state. It requires a restart. The exercise injected scan loss to trigger the request. | Restrict acknowledgments and recovery to the operator identity. Explicitly authorize any additional emergency request source. |
| [Console](../../scripts/operator_recovery.py#L58) requests `/mavros/set_mode` directly and supplies simulated RC by UDP. | The console requests LOITER after acknowledgment and receiver readiness, then LAND from manual control. It bypasses the autonomous mode proxy by design. | Give the console a dedicated mode broker that checks permitted values and state. Protect the simulated receiver path separately from DDS. |
| [Telemetry helper](../../src/drone_autonomy/drone_autonomy/stream_rate_node.py#L87) and [console](../../scripts/operator_recovery.py#L46) access `/mavros/cmd/command`. | A generic command service supports telemetry interval requests. The console uses command 511. Access to this service is broader than that intended purpose. | Separate telemetry setup behind a broker with a narrow payload allowlist. Avoid granting generic command access to routine clients. |
| Sensor, clock and FCU sources supply observations. Recorders and review tools consume evidence. | Message validity and freshness checks assume trustworthy sources. A recorder can observe outcomes without authenticating the source of every input. | Limit writers for each input, restrict service replies and parameter changes, and assign observers read-only access to the required streams. |

**Rules common to all four proxies.** The [proxy handler](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L501) requires READY or ACTIVE health, the expected phase, a ready downstream service and a path not previously dispatched. It marks a path used before awaiting the result. A rejected request returns without a downstream call. A failed downstream call or a [service timeout](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py#L474) latches a fault. Caller identity remains outside this logic.

**When does authority change?** Space sends an acknowledgment. To confirm MANUAL, the supervisor must receive connected, armed LOITER after acknowledgment with fresh centered receiver data before the five-second deadline. The supervisor releases autonomous output on loss of GUIDED authority even if manual control cannot be confirmed. In the recorded operator trials, leaving LOITER after the landing request produced FAILSAFE without an autonomous restart. The [event sequence](../phase7/handover/README.md) distinguishes those transitions from an unanswered alert.

## Open assurance work

1. **Constrain who can send.** A future [ROS 2 Humble SROS2 access policy](https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Advanced/Security/Access-Controls.rst) could assign separate identities and signed DDS permissions to the mission, supervisor, console, bridge and observers. Default-deny grants would need to account for discovery, topic direction, service request and reply endpoints, and management interfaces. Protect each identity's credentials from the other processes.
2. **Constrain what accepted messages can do.** Retain phase, timing and payload checks. A grant to request a service cannot by itself limit the requested mode. Direct MAVLink, simulated RC, host access and compromised credentials require controls outside topic permissions.
3. **Keep the claim bounded.** Until the complete secured graph has its own evidence, leave identity enforcement open. The published results also leave common-host failures, unexpected human responses, unseen geometries and physical braking margins unresolved. This document interprets existing records only.
