# Live keyboard handover on the final controller

**28 December 2026 IST · ROS 2 Humble · Gazebo Classic 11 · ArduCopter SITL**

[Interactive review](../index.html#handover) · [All attempts](trials.csv) · [Event times and hashes](results.json) · [Telemetry](telemetry.zip)

A single operator took control in **11 of 11 attempts** after a simulated laser scan outage. **10 of 11 complete exercises passed**, including nine consecutive passes in the second session. The remaining attempt transferred control, landed and disarmed, but the observation after recovery was too short.

The [controller manifest](../candidate.sha256) matches the December 23 build at `9f5bbde`. The operator used a keyboard and a visible countdown on the same laptop in both sessions. Trials used a separate localhost ROS domain. Results from the earlier build are reported [separately](../README.md).

## What the operator did

The test harness stopped relaying scans during cruise. The operator pressed Space at the red alert. The system requested LOITER and monitored the simulated flight controller. The operator tapped D to steer, waited for the five-second observation prompt, pressed L to land and pressed R after disarm to authorize ground recovery. Recovery required a restart. The prompt did not prevent early landing.

| Measure | Observation |
|---|---|
| Request to MANUAL | All 11 under the five-second deadline. Among the 10 complete passes the median was 0.170 s and the maximum was 1.754 s. |
| Alert display to key acknowledgement | Median 0.148 s among complete passes. The countdown allowed anticipation. These intervals cannot predict reactions to unexpected failures. |
| Steering and landing | All 11 exceeded the 0.15 m/s steering threshold and kept at least five seconds between steering and landing. All ended disarmed. |
| Command output | No nonzero velocity setpoints after observed armed LOITER. No outputs more than 100 ms after MANUAL. |
| Post-recovery observation | Ten attempts exceeded the required 1.5 s. Trial 1.2 recorded 1.270 s. |

## Exceptions and interpretation

- **Trial 1.2 failed.** Ground recovery was confirmed 98.733 seconds after fault injection. The 100-second recording ended before the harness could complete its observation. The original failure counts in the denominator.
- Trials 1.2 and 2.6 each recorded one zero command after LOITER. The observer detected no continued motion commands.
- In trial 2.4, the MANUAL callback arrived 0.141 ms before the LOITER callback. Both preceded steering. Separate subscriber timestamps cannot establish publication order.
- The FAILSAFE event in each trace occurred after the landing request, when the flight controller left LOITER. The ground recovery checks include disarm and a restart requirement.

## How to verify the results

From the extracted project root run `./verify.sh` for the complete evidence audit or `python3 benchmarks/verify_handover.py` for these trials alone. No ROS installation is required for the recorded checks.

The verifier checks the manifest, all 11 event records and the CSV summary against 44 files in the telemetry ZIP. Each trial includes flight-controller states, sampled motion, velocity outputs and the original recovery verdict. The verifier aligns monotonic samples with fault-relative times using the first armed, connected LOITER observation. It checks stopping, transfer, steering, landing, command timing and observation duration. The harness completion flag and the operator’s perception cannot be reconstructed from these samples alone. Host logs stay local. Their hashes remain in the JSON for traceability.

To run new trials, follow the [simulation setup](../../phase6/REPRODUCE.md), use the current manifest, then run `bash benchmarks/followup.sh 10` in an interactive terminal with no other simulator running. The harness stops on a failed exercise. Preserve the failed record before starting another session. The recorded trial IDs use session number followed by attempt number.
