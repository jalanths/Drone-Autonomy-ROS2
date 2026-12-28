# When hovering becomes unsafe

**JALANTH S · Individual entry · PES UNIVERSITY College**  
Drawerrr AI Mobility Safety Challenge 2026 · Simulation evidence · December 23 and 28, 2026

A drone can be on course for a collision while asking to hover. The supervisor can withhold that proposal and choose a checked escape. **The smallest recorded gap rose from 0.797 m to 1.523 m.** The trade-off is visible in the same records. Gaps shrank in 45 cases, including 19 of the 20 mirrored encounters. All 100 final cases met the original criteria.

[Safety argument, FMEA and authorization](Assurance.md) · [Command cessation timeline](CommandTimeline.md) · [Recorded flight explorer](../index.html) · [Technical report](../phase8/Report.pdf) · [Student contribution](Student.md)

| Judge’s question | Record | Boundary |
|---|---|---|
| Did the supervisor keep space? | [100 recorded crossings](../phase7/validation-crossings.json) with zero recorded contacts | Known inputs, scripted proposals and a moving cube |
| Could a person take control? | [11 transfers](../phase7/handover/trials.csv) within five seconds, 10 full passes | One prepared operator, visible countdown |
| Did the autonomous missions finish? | [Three consecutive city flights](../phase7/validation-city.json), six waypoints each | One simulation configuration |
| What could still go wrong? | [Failure analysis and trust boundaries](Assurance.md) | Direct actuator access and shared-host failure remain concerns |
| How does this apply to a consumer drone? | [Five application scenarios](Student.md) | Physical use is a proposal, outside the evidence |

## 1. A transfer and a complete exercise measure different outcomes

**All 11 attempts reached MANUAL before the five-second deadline.** The clock starts at the takeover request. It excludes the preceding sensor-failure detection interval. The alert-to-key clock starts at display and ends at the recorded acknowledgment input. The two intervals overlap. Adding them would double count most of the response.

![Transfer time against the five-second deadline, with a separate marker for alert-to-key time](transfer.png)

| Population | Median alert to key | Median request to MANUAL | Longest request to MANUAL |
|---|---:|---:|---:|
| All 11 transfers | 0.144 s | 0.167 s | 1.754 s |
| 10 complete passes | 0.148 s | 0.170 s | 1.754 s |

**Trial 2.9** used 1.754 s and left 3.246 s to the transfer deadline. This margin says nothing about how long remained before a collision. **Trial 1.2** transferred in 0.077 s and ended disarmed. Its recovery confirmation came at 98.733 s. Only 1.270 s of observation followed, about 0.230 s short of the 1.5 s rule. The full exercise failed. The nine subsequent exercises passed.

The observer received the first zero command 0.143–0.216 s after simulated scan loss, before acknowledgment in all 11 recordings. Physical motion can continue after a zero request. No nonzero setpoint arrived after observed armed LOITER. Two trials each recorded one zero output after that event. The subscriber timing in trial 2.4 cannot establish whether the flight controller or supervisor published first. See [command cessation](CommandTimeline.md), [source events](../phase7/handover/results.json) and [all 11 deadline margins](transfer.csv).

| Trial | Alert to key | Request to MANUAL | Time left to 5 s | Post-recovery | Full exercise |
|---|---:|---:|---:|---:|---|
| 1.1 | 0.091 s | 0.139 s | 4.861 s | 1.992 s | Pass |
| 1.2 | 0.054 s | 0.077 s | 4.923 s | 1.270 s | Fail |
| 2.1 | 0.144 s | 0.167 s | 4.833 s | 1.995 s | Pass |
| 2.2 | 0.192 s | 0.223 s | 4.777 s | 2.007 s | Pass |
| 2.3 | 0.252 s | 0.262 s | 4.738 s | 1.988 s | Pass |
| 2.4 | 0.151 s | 0.172 s | 4.828 s | 1.999 s | Pass |
| 2.5 | 0.113 s | 0.127 s | 4.873 s | 1.995 s | Pass |
| 2.6 | 0.138 s | 0.158 s | 4.842 s | 1.995 s | Pass |
| 2.7 | 0.078 s | 0.096 s | 4.904 s | 2.000 s | Pass |
| 2.8 | 0.274 s | 0.324 s | 4.676 s | 1.993 s | Pass |
| 2.9 | 1.715 s | 1.754 s | 3.246 s | 1.998 s | Pass |

The operator expected an alert. These times cannot predict an unprepared person’s response. Earlier sessions, including two missed acknowledgments, remain [separate](../phase7/followup.json).

## 2. Where clearance changed

The crossing fixture uses a prescribed command stream and a 3 m cube. The recorded gap measures the shortest three-dimensional distance from the drone origin to the box surface. The moving-box threshold is 1.2 m. Rotor extent is excluded. The separate wall criterion is 1.0 m.

| Measure | Earlier records | Final records | Change |
|---|---:|---:|---:|
| Passed cases | 98/100 | 100/100 | +2 percentage points |
| Minimum across all cases | 0.797 m (054) | 1.523 m (031) | +0.726 m |
| Median across all cases | 2.533 m | 2.669 m | +0.136 m |
| 054 corridor | 0.797 m | 3.354 m | +2.557 m |
| 097 blocked side | 1.013 m | 3.678 m | +2.665 m |
| 047 largest reduction | 3.732 m | 1.650 m | −2.082 m |
| 031 closest final pass | 2.247 m | 1.523 m | −0.724 m |

![Gap difference for each matched case, with 55 increases and 45 decreases](paired.png)

Cases 054 and 097 previously lost separation during a pause in obstacle movement. A longer association then held an intermediate veto too long in 003. The final controller permits up to 2.8 s of association for straight retreat within 5 m, otherwise 1.6 s. It still needs current planar support and a clear path. Case 003 finished ACTIVE at 3.553 m minimum gap.

The same seed pairs case inputs. It does not control executor timing or make each pair a causal comparison. A larger gap is not automatically a better route. The pattern in mirrored cases warrants caution even though their smallest remaining margin was 0.323 m. No collision-risk reduction percentage can be inferred from these distances.

[Earlier verdicts](../phase7/campaign.json) · [Final verdicts](../phase7/validation-crossings.json) · [All 100 matched rows](crossings.csv)

## 3. The distribution behind the pass count

![Box plots of five geometries with full recorded ranges and individual case minima](geometry.png)

| Geometry | Cases | Minimum | Median | Maximum | Larger / smaller | Median first separation observation |
|---|---:|---:|---:|---:|---:|---:|
| Original | 20 | 1.705 m | 2.192 m | 2.674 m | 6 / 14 | 1.15 s |
| Mirror | 20 | 1.523 m | 2.146 m | 2.322 m | 1 / 19 | 1.10 s |
| Blocked side | 20 | 1.650 m | 3.529 m | 4.378 m | 15 / 5 | 1.10 s |
| Opposite | 20 | 2.000 m | 2.838 m | 4.322 m | 16 / 4 | 1.80 s |
| Corridor | 20 | 2.724 m | 3.729 m | 4.404 m | 17 / 3 | 1.10 s |

![Histogram of 100 case minima using quarter-metre bins](distribution.png)

The [geometry table](geometry.csv) uses inclusive linear quartiles and full-range whiskers. Each dot represents one case minimum. The 100 cases were known during tuning. They cannot estimate an unseen failure probability. The observer recorded zero contacts during the measured crossings. The odometry broadcaster crashed during teardown of 056 after capture. Its passing flight verdict does not cover process cleanup.

## 4. What the command log can tell us

The median time of the first output sample carrying the latest status `VETO separation` was **1.10 s** relative to the crossing fixture’s time origin. Each of the 100 archived command streams contains such a sample. The [recorder](../../scripts/retrace/experiment.py) stores the last status seen by a different callback when each velocity arrives. This timing cannot establish internal decision latency, publication order or continuous intervention duration.

| Case 031 fixture time | Status attached to the received output |
|---:|---|
| 0.00 s | ACTIVE |
| 1.10 s | VETO separation |
| 3.00 s | ACTIVE |
| 4.15 s | VETO separation |
| 6.10 s | VETO predicted_collision_elevated |
| 6.20 s | ACTIVE |

The separation label disappeared and returned. Subtracting the first observation from the last would incorrectly include the gap in between. The [source archive](../phase7/trajectories.zip) contains the full command streams.

## 5. Full missions, separate from the fixture

![Three city mission durations of 19 minutes 42 seconds, 25 minutes 39 seconds and 21 minutes 6 seconds](city.png)

The three final missions total **66 min 27 s** of recorded mission time. All reached six waypoints, returned, landed and disarmed with zero contact frames and zero logged scan-age rejections. Mission 2 took 5 min 57 s longer than mission 1. The summaries alone do not identify why.

An [earlier clock candidate](../phase7/clock-flights.json) passed two of three missions. The controller rejected one completion because it lacked acceptable ground-pose confirmation. The final build requires LAND mode, disarm and a newer fresh pose within 0.5 m of ground within two seconds. Three successful flights cannot exclude future timing faults.

## 6. Provenance

This review summarizes [published revision bb27679](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/bb276793e758470daa61c83d7423b49a0d0f0c64). It adds no simulation, operator or hardware trials. The [candidate manifest](../phase7/candidate.sha256) identifies the controller. The December 28 handover report links its [recorded telemetry](../phase7/handover/telemetry.zip). City summaries retain hashes. Raw city logs stay local.

[Derivation source](describe.py) uses Python’s standard library to join the saved gap fields by case ID, summarize command labels and subtract time to MANUAL from 5 s. Differences use unrounded observations. [Chart source](figures.py) uses Matplotlib. These presentation tools neither execute flight code nor assign new verdicts. The studies have different designs and their denominators must remain separate.
