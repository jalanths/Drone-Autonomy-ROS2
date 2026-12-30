# Open-corner clearance correction

[Correction](open-corner.patch) · [Frozen regression plan](Protocol.md) · [Flight log](results.csv) · [Trace bundle](traces.zip) · [Validation](validation.txt)

## The original miss

The Phase 14 campaign on the prior controller recorded 499 passes in 500 cases. In footpath p456 the [original trace](../p456.svg) shows 1.172244 m from vehicle origin to box surface at 6.72 s. Seven samples fell below the 1.2 m gate, with no recorded contact. The status changed from separation veto to ACTIVE around 3.85 s, then back to separation veto around 6.15 s. The lateral buffer was still small as the box approached. These asynchronous observations alone cannot identify the internal condition that ended the first response.

A controlled test isolated a decision that spent part of a wide sidestep on rearward motion. With a flat face well ahead, an escape already in progress and both sides independently clear, the former code continued diagonally. The corrected code uses the full bounded lateral component until that open-corner condition ends. The existing near-face diagonal, corridor sweep, competing-track checks, freshness limits and velocity cap remain in effect. It does not change the 1.2 m acceptance gate, the obstacle, the checker or the proposal.

## Corrected build

The simulator used the source frozen in commit 376008f. [Build manifest](build.sha256) and [verdict inputs](results.json) identify the revision. All seven scored simulations below used the same generated checker as the original campaign. The first three replay the same scenario with the corrected controller. The last four cover both offset signs and constrained exits.

| Run | Input | Minimum origin gap | Contacts | Verdict |
|---|---|---:|---:|---|
| 1 | p456 | 2.302 m | 0 | Pass |
| 2 | p456 | 2.187 m | 0 | Pass |
| 3 | p456 | 2.297 m | 0 | Pass |
| 4 | p441 | 2.136 m | 0 | Pass |
| 5 | p198 | 2.117 m | 0 | Pass |
| 6 | p067 | 3.467 m | 0 | Pass |
| 7 | p095 | 3.703 m | 0 | Pass |

**How the trajectory changed.** At 4.8 seconds, the original model origin was 1.021 m beyond the left edge of the moving box. The corrected runs had already opened 1.596–1.742 m laterally. The closest three-dimensional approach shifted from 6.72 seconds to 4.82–4.84 seconds. This descriptive snapshot was selected after the runs and was never an acceptance criterion. [Recalculate](compare.py) · [Four traces compared](compare.csv)

**Limits.** This is a targeted regression against known cases. The 500-case campaign, city flights and human transfers were recorded on the earlier build. The corrected build has no new population estimate. A passing origin gap excludes rotor extent. The [three-minute film](../film/Review.mp4) preserves the original outcomes.

## Reproduction

For a clean offline audit follow [the release guide](../reproduction/README.md). The [history helper](history.py) reverses just the controller patch in an expendable copy, requires the exact historical source digest and checks the old manifest before replay. It never replaces the active controller. Earlier standalone audit instructions requiring the unmodified source should be run against release 8599fbe or through this helper.

```bash
python3 -B docs/phase14/correction/replay.py
python3 -B docs/phase14/correction/history.py all
```

With the isolated Ubuntu 22.04 ROS 2 Humble simulation workspace built and sourced, use the following separate commands to rerun the geometry tests and 50,000 synthetic callbacks. The latter uses a fresh copy with only the controller digest in the input manifest updated. It checks all original labels and compares the full CSV with the original decompressed callback records. These scenarios do not exercise a complete multi-scan flight.

```bash
python3 -B -m pytest -q -p no:cacheprovider src/drone_autonomy/test/test_open_corner.py
python3 -B docs/phase14/correction/software.py .run_logs/corrected-callbacks
```

For new simulator runs, start on a clean isolated host with no physical vehicle, no alternate ROS bridge and no other simulator. Follow [simulator preparation](../../phase6/REPRODUCE.md). Use a fresh extraction, the matching local install and localhost-only domain 87. Set the two ArduPilot directories as documented for the simulator. The [runner](regression.py) stops at the first unsuccessful outcome and refuses an existing results directory.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
python3 -B docs/phase14/correction/regression.py
```

The operator protocol now checks the installed supervisor and pins the corrected hash at enrollment. Do not pool earlier keyboard trials with any future [volunteer trial](../operators/README.md).
