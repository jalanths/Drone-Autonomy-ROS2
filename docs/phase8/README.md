# Competition review materials

[One-page brief](Brief.pdf) · [Technical report](Report.pdf) · [Flight review](FlightBrief.mp4) · [Text alternative](Film.txt)

The student entry by JALANTH S at PES UNIVERSITY College integrates pre-action supervision, predictive separation and operator recovery in an existing ROS 2 drone simulation. The report identifies the open-source dependencies. Original project history and prior contributions remain credited.

## Three ways to review

1. **One minute.** Read the brief. The two repaired encounters are 054 and 097. The closest final pass was 031.
2. **Three minutes.** Watch the 108-second film, extract the project ZIP and open `docs/index.html` in a browser. Select any case to move through recorded positions. The page needs no server. Enable JavaScript for the viewer.
3. **Detailed review.** Use the evidence map below. The paper discusses the command boundary, physical assumptions, operator timing, recovery, failure cases and deployment gaps.

| Question | Where to look |
|---|---|
| Can the controller refuse an unsafe hover? | [Architecture](architecture.svg), [historical intervention](../phase6/evidence/original1/supervisor.txt), [supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py) |
| How did the two failures change? | [Earlier campaign](../phase7/campaign.json), [gap comparison](clearance.svg), [final records](../phase7/validation-crossings.json) |
| Did each city run finish? | [Three city summaries](../phase7/validation-city.json), including event counts, terminal state and hashes |
| How did the final controller handle scan loss? | [11-trial timeline](../index.html#handover), [protocol](../phase7/handover/README.md), [CSV](../phase7/handover/trials.csv) and [telemetry](../phase7/handover/telemetry.zip) |
| What happened in the earlier missed alerts? | [13 earlier attempts](../phase7/followup.json) including two missed acknowledgments |
| Which faults and bypasses have evidence? | [Recorded checks](../phase7/validation-tests.json) and report section 4 |
| Can a reviewer rescore recorded motion? | [Replay source](../../benchmarks/replay_crossings.py), [trajectory archive](../phase7/trajectories.zip) and [setup](../phase6/REPRODUCE.md) |

## Evidence boundary

The [December 23 controller](https://github.com/jalanths/Drone-Autonomy-ROS2/commit/9f5bbde6a4a4f47d4224e4bc1d7654e375784d71) and the [December 28 evidence revision](https://github.com/jalanths/Drone-Autonomy-ROS2/commit/1fa972ee7e6b1e16323c8e859c00a5bad22f5a8d) share the same [controller manifest](../phase7/candidate.sha256). The second revision adds final-build live operator evidence. Phase 8 presents those recordings. No additional flights or hardware tests were performed for the presentation.

One operator used a countdown. All 11 manual transfers took less than five seconds. Ten exercises passed all criteria. Trial 1.2 confirmed recovery 98.733 seconds after injection. Only 1.270 seconds of motion samples followed, below the requirement of more than 1.5 seconds. Trial 2.4 recorded MANUAL before LOITER by 0.141 ms at the observer. No nonzero velocity output followed observed armed LOITER. Interpret the timings as rehearsed responses. Run `./verify.sh` from the extracted root to check the trial records and `python3 benchmarks/replay_crossings.py` with NumPy to rescore the recorded trajectories.

The final runs used known seeded inputs. The case 056 odometry broadcaster exited abnormally during teardown after capture. Raw city process logs remain local.

The case selector reads a bundled display copy of the archived data. It uses zero-padded case IDs and retains one in five position samples plus the last point, rounded to three decimal places. Prior and final gap labels use saved verdicts. The display does not score a run. The film uses earlier footage as listed in [the shot notes](Film.txt). No person detection or real-world safety guarantee is claimed.

For optional GitHub Pages hosting, the site entry point is `/docs/index.html` on the competition branch. The offline version can be viewed without publishing a site.
