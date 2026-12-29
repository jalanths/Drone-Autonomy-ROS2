# 50 fresh simulated crossings

**50 of 50 passed, zero recorded contacts, no incomplete attempts and no retries.** The closest encounter was case023 at 1.850764 m, 0.650764 m above the 1.2 m moving-box gate. These distances measure from the simulated vehicle origin to the nearest point of the box. Rotor clearance is unknown.

| Geometry | Passed | Minimum gap (m) | Median gap (m) | Closest case |
|---|---:|---:|---:|---|
| Original | 10/10 | 1.948 | 2.226 | 005 |
| Mirror | 10/10 | 2.061 | 2.189 | 046 |
| Blocked | 10/10 | 2.734 | 4.040 | 027 |
| Opposite | 10/10 | 1.851 | 2.468 | 023 |
| Corridor | 10/10 | 3.222 | 4.163 | 009 |
| All | 50/50 | 1.851 | 2.575 | 023 |

The [protocol](Protocol.md), [inputs](plan.json), [launcher](run.py) and [hashes](freeze.sha256) were frozen locally in d1113eff12016a7a481ca210e61d9bb14aecfe39 before the first flight. The campaign ran on 29 December 2026 from 05:14 to 06:46 IST in one serial session using the unchanged 7f9806e supervisor. No failed results were removed. Existing simulation families and acceptance gates were reused with a fresh seed. This is a developer-run holdout within a familiar environment, without outside preregistration or independent hardware validation. The cases differ from the earlier 100. Comparing their minima cannot establish controller improvement.

[Case table](results.csv) · [Verdicts and file hashes](results.json) · [Trace bundle](traces.zip) · [Replay source](replay.py)

For offline review, run `python3 docs/phase13/flight/replay.py` from a full checkout with Python 3.10 and NumPy. This recreates the seeded checker, verifies inputs and file digests, and compares each regenerated verdict and detail string with the recorded result. The replay reproduced 50/50 passes and zero contact records. It does not add trials. Each driver log substitutes a tilde for the local home path. Original log hashes remain in the JSON. Result times are UTC file modification times. The speed column scales the reference timeline and is dimensionless. Cases belong to this campaign only. For live simulator requirements see the [setup guide](../../phase6/REPRODUCE.md).
