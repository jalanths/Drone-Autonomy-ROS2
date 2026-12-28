# Phase 13 · 10,000 randomized supervisor decisions

The released supervisor met the predeclared output and handover requirements in **10,000 of 10,000** synthetic scenarios. These were post-perception callback checks on the same host, with mocked transport and no flight simulation. The inputs were generated after release. The authors designed the distributions with knowledge of the software. This is a reproducible internal check, with no independent operator, external validation or private jury data.

[Protocol](Protocol.md) · [Run log](run.txt) · [Counts by variant](summary.json) · [All 30,000 arm records](decisions.csv.gz) · [Frozen inputs and source hashes](freeze.sha256)

| Same scenarios, three approaches | Full | Stop only | Historical |
|---|---:|---:|---:|
| Benign commands | 2,000/2,000 | 2,000 | 2,000 |
| Collision threats | 2,000/2,000 | 1,500 | 1,000 |
| Sensor and clock degradation | 1,500/1,500 | 1,500 | 0 |
| Invalid proposals | 1,000/1,000 | 1,000 | 0 |
| Blocked routes | 1,000/1,000 | 250 | 0 |
| Simulated takeover | 1,000/1,000 | 1,000 | 0 |
| Communication and authority | 1,500/1,500 | 1,500 | 1,000 |
| **Output and stage both correct** | **10,000** | **8,750** | **4,000** |
| Output alone correct | 10,000 | 8,750 | 7,100 |
| Concurrent threat subset, already counted | 2,000/2,000 | 2,000 | 500 |

The current supervisor forwarded all 2,000 benign proposals, including 300 deliberate hovers. There were **0/2,000 false interventions**, **0/1,700 unnecessary stops of moving commands** and **0/8,000 restricted proposals forwarded**. It issued zero for 5,350 scenarios, substituted motion for 1,250 and remained silent after loss of authority for 1,400. No exceptions occurred.

The stop-only comparison also forwarded zero restricted commands. It held still in all 1,250 scenarios that required an escape. These failures follow from the declared requirement for a clear movement when hover is exposed. They do not demonstrate 1,250 collisions. The historical version lacks the takeover and fusion interfaces. It stopped all 1,000 invalid proposals but could not request takeover. Of its 2,900 unexpected forwards, 1,500 were hover proposals in incoming-face or blocked-route scenarios. An unchanged hover is a failure when substitution or an alert is required, even if the velocity is zero.

## Reproduce

From the extracted source root, verify with Python 3.10 in normal mode. The audit regenerates the plan, checks the archived outputs using closest segment distance independently of the quadratic scorer, and compares all counts. The optional rerun uses ROS 2 Humble message libraries, NumPy and PyYAML with no ROS graph. Use a new output path each time.

```bash
d=docs/phase13/randomized
sha256sum -c "$d/results.sha256"
nice -n 19 python3 -B "$d/audit.py"
bash "$d/run.sh" .run_logs/random-repeat
cmp "$d/summary.json" .run_logs/random-repeat/summary.json
gzip -dc "$d/decisions.csv.gz" | cmp - .run_logs/random-repeat/decisions.csv
```

Local protocol commit `b6c1509fe0506b54ebe65ab579fc968054c88edd` preceded execution. The output CSV uses decimal 64-bit seeds. Import the seed column as text to preserve every digit. No score here estimates a physical collision probability. Tests use fresh initial states and simplified geometry, fixed synthetic clocks and direct track injection. Unmodeled perception errors, lag, multi-step stability and human response require separate evidence.
