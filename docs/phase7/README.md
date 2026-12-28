# When hovering becomes unsafe • extended simulation review

[Flight replay](index.html) · [Narrated review](Narrated.mp4) · [Transcript](Transcript.txt) · [Safety case](../phase6/SAFETY.md)

Open the HTML file locally. The replay uses the published Phase 6 motion samples. Its marker is the model origin. The box is three metres wide. Altitude affects the three-dimensional origin gap. The two pairs are reconstructions using the same scripted request, not matched controller ablations.

## Final simulation build · December 23, 2026

The [source manifest](candidate.sha256) identifies the controller and simulation scripts checked by the final campaign. All results are local SITL observations. They do not establish hardware readiness.

| Evidence | Result | Interpretation |
|---|---|---|
| [100 seeded crossings](validation-crossings.json) | 100 passes, 0 contacts, minimum 1.523 m in case 031 | Five geometries, 20 cases each. The 1.2 m gate measures vehicle origin to box surface. |
| [Three consecutive city flights](validation-city.json) | 1,182 s, 1,539 s and 1,266 s | All completed six waypoints and retrace, landed and disarmed. No contact frames, unmatched encounters or logged scan-age rejections. |
| [Automated checks](validation-tests.json) | 154 unit, 146 avoidance and 30 transport checks passed | Counts cover separate suites. No additional flight trials are implied. |

The earlier supervisor interrupted separation in a corridor. Cases 054 and 097 missed clearance at 0.797 and 1.013 m. A longer straight-retreat association then left case 003 in a separation veto at the scoring deadline. The final controller keeps a closing planar track for up to 2.8 s only during straight retreat within 5 m. Otherwise the original 1.6 s limit applies. Fresh sensor support and a clear escape path remain mandatory. The final gaps in cases 003, 054 and 097 were 3.553, 3.354 and 3.678 m. All returned to ACTIVE.

Gazebo requests a 100 Hz clock. The scan-age thresholds remain unchanged. Landing verification requires LAND mode, disarm and a newer fresh pose within 0.5 m of ground. It aborts on invalid altitude, rearming or a two-second verification timeout. The final flights had 10 ms modal timestamp steps. Three flights cannot rule out intermittent recurrence.

The earlier keyboard trials, gust tests and original city series below remain separate. The seeded inputs were known during tuning, so these tests measure regression performance rather than independent generalization.

## December 28 operator verification on the same build

One operator completed two sessions with a countdown. All **11 manual transfers** met the five-second deadline and **10 full exercises passed**. Trial 1.2 failed the observation requirement after recovery. All nine trials in the second session passed. The median request-to-manual time among passing exercises was 0.170 seconds. No nonzero velocity output arrived after observed armed LOITER.

[Inspect each attempt](index.html#handover) · [Read the protocol and timing exceptions](handover/README.md) · [Download CSV](handover/trials.csv) · [Review event records](handover/results.json) · [Download telemetry](handover/telemetry.zip)

## Reproduce the checks

From the root, run `./verify.sh` with Python 3.10+ and GNU coreutils. Run `python3 benchmarks/replay_crossings.py` with NumPy for the [recorded traces](trajectories.zip). The replay rebuilds the original checker and processes motion, commands, contact summaries and driver logs. Workspace paths in driver logs are redacted. Raw city logs remain local.

For fresh simulations follow the [environment setup](../phase6/REPRODUCE.md), using the current `docs/phase7/candidate.sha256` manifest. Rebuild and source the workspace. Run these commands serially, with unused output names, on the simulation host.

```bash
bash benchmarks/preflight.sh
python3 benchmarks/crossings.py review100
bash scripts/city_campaign.sh reviewCity
```

The strict exporter `benchmarks/recheck_suite.py` compares an original local campaign to the published file hashes. New simulations naturally produce different timestamps and hashes. Use the simulation checkers for new runs.

## Earlier builds and evidence boundaries

| Check | What changed | What it establishes |
|---|---|---|
| [100 callback cases](callbacks.json) | 30 stale receipts, 20 close returns, 30 clear paths with small range noise and 20 transfer sequences | Decision logic with mocked output, timing and state. Ten beam repetitions share each case. |
| [30 transport injections](transport.json) | Ten failure types repeated three times over local DDS, simulated service endpoints | Status latency and downstream behavior after draining in-flight messages. Status latency includes configured timeouts. |
| [Paired decisions](paired.json) | Hold versus supervised output for 100 synthetic confirmed tracks plus 10 reversals and 10 competing movers | Command substitution and route checks only. No physical trajectory inferred. |
| [Crossing plan](plan.json) | Seed 71221, five geometries, speeds from 0.90 to 1.18 times reference | Test inputs only. The same seed fixes inputs but cannot force identical simulator timing. |
| [New campaign](campaign.json) | Full city flights, operator sessions and crossing verdicts | Only completed measurements can support a claim. An empty group has no results. |

The initial paired harness recorded 80 of 120 passes. All 40 failures were retreats at −1 m/s with a lateral residual of 6.123234 × 10⁻¹⁷ m/s. The strict sign test treated those as inward motion. The second run used machine epsilon for direction and independently checked a two-second projection against the 1 m inner-wall limit. It passed 120 of 120. Both runs are retained. No controller code changed.

The first city attempt ended during the leg to waypoint 6 when the command session terminated. Its observer never recorded a terminal result. Treat this attempt as interrupted, separate from the fresh series. The first sandbox run also reported transport initialization errors. Only the clean local loopback run is used for the reference checks.

## Repeat

Run `./verify.sh` from the repository root with Python 3.10+ and GNU coreutils. This verifies files and recorded results offline. The GitHub workflow runs only after publication. For ROS checks first follow the [simulation setup](../phase6/REPRODUCE.md), using a simulation-only host with no aircraft attached. Source the ROS and MAVROS overlays and export the two ArduPilot paths. Use fresh run identifiers and create .run_logs before starting.

```bash
mkdir -p .run_logs
bash benchmarks/stress.sh callbacks01
bash benchmarks/stress.sh pairs02 benchmarks/test_encounters.py
bash benchmarks/transport.sh dds01
bash benchmarks/keyboard.sh
bash benchmarks/cities.sh repeat
python3 benchmarks/crossings.py gustRepeat --gust
python3 benchmarks/crossings.py randomRepeat
```

Use one physics campaign at a time. Each gust case asks Gazebo for a 400 ms lateral force on the simulated base link after 0.8 s. Forces are 0, ±0.5 and ±1 N. Require a successful service response. This models a lateral disturbance, not calibrated aerodynamic wind. The seeded fixture retains the original criteria in scripts/retrace/check.py. Stop for inspection after any incomplete launch or three failed crossing checks. Preserve all attempted runs.

Live trials require genuine operator input. Press Enter and Space for the preflight input check. Tap Space on the red takeover alert, D on LOITER, L after five seconds and R after disarm. Remaining time is relative to the five-second transfer deadline, not predicted time to impact.

## What changed the command?

[Three-way comparison](comparison.json) holds the hover request and geometry fixed across 100 synthetic encounters. The archived Phase 2 supervisor and current supervisor with only the crossing response mocked both produced zero velocity in all 100. The full supervisor substituted a nonzero horizontal command in all 100. The older code consumes points. The newer arms also receive the same confirmed track. The cleanest attribution is between those two newer arms. This experiment does not establish the collision rate that would result from applying those commands.

The [reference](../../benchmarks/reference/legacy.py.txt) matches the archived installed Phase 2 module byte for byte. An initial harness tried to read a newer state field absent from this module and failed during setup. The corrected common fixture mocks the output publisher in every arm. Run `bash benchmarks/stress.sh triplet02 benchmarks/test_comparison.py` after sourcing the simulation environment. No safety switch was added to the flight stack.

Before simulator runs, use `bash benchmarks/preflight.sh` with the local environment sourced. The narrated video uses synthetic speech, recorded simulator footage and slowed telemetry. Times shown are recorded event times. Its one-operator segment describes the earlier single trial. New operator trials are recorded separately, including deviations from the requested steering observation time.

[Scan cadence tests](cadence.json) use isolated ROS transport and simulated sensors. The publisher runs nominally every 25 ms. Half and quarter rate, intermittent three-frame loss and 0–9 ms publisher jitter must keep the noisy clear-path proposal available for one second. A twelve-frame outage must stop the output and remain latched when data returns. The reported frame intervals exclude the leading outage. Run `bash benchmarks/transport.sh cadence01 benchmarks/test_cadence.py` to repeat.

For dashboard generation, export a callback run with `python3 benchmarks/report.py --import-xml .run_logs/callbacks01/results.xml`. Run `node benchmarks/dashboard_test.js` to exercise data bindings. To package a reviewed clean commit run `bash benchmarks/package.sh`. The archive verifier runs without the ROS environment.

An optional CPU contention run uses `bash benchmarks/load.sh loaded7` on Linux. This pins the local DDS fixture and a competing calculation to one allowed logical CPU for at most 180 seconds of competing work. Check the output verdicts against the same transport limits. This exercises scheduling pressure on the test fixture and supervisor, not full vehicle dynamics.

## Earlier build · ten live operator trials

One operator used a countdown and a keyboard across ten new headless SITL trials. All ten met the existing scripted transfer, steering, landing and recovery criteria. The median alert-to-key interval was 0.552 s (range 0.343–1.078 s). The median injection-to-manual interval was 0.771 s (maximum 1.293 s). The smallest remaining margin against the five-second transfer deadline was 3.910 s. The harness counts late outputs starting 100 ms after MANUAL. None were recorded. A separate comparison of the last output timestamp against the first connected and armed LOITER state found the last output arrived 2.47–21.64 ms earlier in these recordings.

Two additional checks limit interpretation.

* **0/10 observed the requested five-second post-steering interval.** The terminal prompted for landing immediately. D-to-L intervals were 0.934–2.922 s. This limits interpretation of sustained manual control and can truncate the response window. It is distinct from the five-second takeover deadline. Follow-up trials should display an explicit countdown after steering.
* **9/10 observed LOITER before MANUAL.** In trial 8 the observer received MANUAL 0.249 ms before its own LOITER callback. The strict ordering audit failed. The production supervisor requires a connected, armed LOITER message and centered receiver before announcing MANUAL. Separate subscriber timestamps cannot prove the source order across topics. The audit reports this as a flag and verifies both events preceded steering. It does not establish a premature transfer or certify causal ordering. Add a shared transition identifier before drawing that conclusion.

The reported times describe one prepared operator responding to a predictable alert. They cannot establish population reaction time or performance under surprise. The automatically recognized transfer verdicts and the two diagnostic checks are reported separately in [campaign records](campaign.json).

## Additional disturbance results

All five [lateral force trials](forces.json) met the fixture gates without recorded contact. The minimum origin gap was 2.168 m in the zero-force control and 2.185–2.354 m across the four nonzero trials. Gazebo accepted each 400 ms request. Each condition ran once. The maximum sampled obstacle tracking error was 1.300 m in each run. The gate uses measured positions. These trials cannot isolate a force effect or prove wind tolerance.

All 30 [CPU contention probes](loaded.txt) passed. The longest time to a fault status was 605 ms for odometry, including its configured freshness timeout. Two city attempts were interrupted before scoring, one by session loss and one before the laptop restarted.

## December 22 validation checkpoint

The original submission build completed 14 of 15 scored city missions. The last 12 passed consecutively. Batch 1 mission 2 aborted on a scan timestamp fault at 760 s after five waypoints. There were zero contact frames and no verified terminal disarm in that trial. Two additional interrupted city attempts are excluded and listed separately.

The [100 seeded physics crossings](physics.json) recorded zero contacts and 98 passes. Two runs fell below the required 1.2 m drone-origin to moving-box gap. Case 054 (corridor) reached 0.797 m and case 097 (blocked side) reached 1.013 m. These gaps do not account for vehicle body size. Case 054 left separation at 2.9 s and resumed it at 5.3 s. Cases 044 and 049 maintained separation continuously through that interval. The cause remains open.

Four incomplete attempts are retained separately. Case 005 was interrupted by restart, 040 and 087 timed out waiting for the costmap, and 074 timed out without observer samples. Each was run to completion in a new directory. The original verdict stream was damaged. With the original local logs, run `python3 benchmarks/physics_review.py` to rescore all completed cases with each frozen checker, then rebuild the dashboard. The export includes hashes for the raw inputs and checker. The ZIP contains summaries, not the full simulator logs.

### Separate clock candidate

[Historical clock patch](clock-candidate.patch) raises the requested Gazebo clock publication rate to 100 Hz and records signed scan age on rejection. The current guard accepts 100 ms ahead through 190 ms behind. A 10 Hz clock can consume the entire forward tolerance in one period. The original logs omit signed age, so this is a timing hypothesis. The candidate passed 146 avoidance checks, 148 unit tests including five threshold tests and 20 transport checks. The 100 randomized crossings used the unchanged build. The current source already includes the clock change. Do not apply the historical patch again. The original source checksums describe the unchanged build.

### Timing sensitivity experiment

[Modeled results](clock-model.json) use the candidate scan callback with synthetic time, a valid scan and mocked fault handling. Run `python3 benchmarks/clock_sweep.py` after building and sourcing the patched workspace. The sweep tests 100 integer millisecond phase offsets at each of five fixed additional clock delays and two publication rates. The effective age is minus the sum of the phase within the clock period and the additional delay. No scan transport delay is modeled.

| Additional clock delay | 10 Hz rejections per 100 | 100 Hz rejections per 100 |
|---|---:|---:|
| 0 ms | 0 | 0 |
| 5 ms | 4 | 0 |
| 20 ms | 19 | 0 |
| 90 ms | 89 | 0 |
| 120 ms | 100 | 100 |

Four additional checks evaluated the two inclusive limits and one nanosecond outside each limit. These synthetic counts demonstrate sensitivity to clock quantization. They are neither observed rates nor evidence that the Gazebo plugin honored the requested rate. Validate measured clock intervals and complete city flights before adopting the patch.


### Clock candidate flight results

[Three instrumented city flights](clock-flights.json) reached six waypoints each, recorded zero contact frames and logged zero scan-age rejections. The most frequent step between distinct observed simulation timestamps was 10 ms in all three. Only flights 2 and 3 passed the full city checker. Flight 1 aborted at disarm. The observer’s latest local altitude was 0.548 m against the 0.5 m limit. Final Gazebo height was approximately zero. The observer cannot establish exactly which pose the controller processed. The three runs confirm the cadence change and leave recurrence risk unresolved. Keep the candidate separate. Recompute from raw records with `python3 benchmarks/clock_flights.py PATH_TO_CLOCK_CAMPAIGN`.

### Follow-up keyboard protocol

In a sourced simulation workspace run `bash benchmarks/followup.sh`. Each trial requires a human at the terminal. Enter starts the input check. Tap Space for that check, then again at the red takeover alert. At LOITER tap D once. Wait for the observation-complete prompt, tap L and then tap R after disarm. Early landing stays available. The harness applies a prompt-only patch to an isolated copy. Keep the follow-up records separate from the original ten.

[Follow-up records](followup.json) preserve all attempts. The first trial landed after 1.63 s of observation. Trials 2–5 completed the five-second interval. Trial 6 recorded no acknowledgement. The supervisor entered FAILSAFE 5.019 s after its request. The last observed FCU state was armed in GUIDED, without verified landing. With no MANUAL event the original harness used zero as the reference and counted all 451 commands as late. That raw count is retained separately. Post-transfer latency is undefined for this attempt. A zero command was observed just after LOITER in trials 1 and 2. The usual late-command gate begins 100 ms after MANUAL. Subscriber arrival times do not establish publication order.

Use an optional trial count from 1 to 10 with the follow-up script. Export session directories in chronological order using `python3 benchmarks/observe_followup.py .run_logs/operator-SESSION`. Review the full record including failed attempts before regenerating the page with `python3 benchmarks/report.py`.

### Earlier build · keyboard follow-up results

Across 13 attempts in three sessions, 11 passed the transfer check and 10 also met the five-second observation requirement. Session 1 had one early landing and one missed acknowledgement. The single attempt in session 2 recorded no acknowledgement and reached FAILSAFE after 5.022 s. The raw count of 457 commands has no MANUAL reference in that attempt. Neither missed acknowledgement establishes a successful landing.

All six trials in session 3 passed consecutively. Median alert-to-key time was 0.315 s (range 0.274–0.367 s). Steering-to-landing intervals were 5.676–13.540 s. No velocity output arrived after the first armed LOITER observation in those six trials. These are repeated observations of one prepared operator in simulation.
