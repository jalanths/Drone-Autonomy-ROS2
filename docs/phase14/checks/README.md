# 50,000 additional supervisor checks

The unchanged supervisor matched all 50,000 labelled synthetic inputs at the command boundary. All **15,000 benign inputs** passed unchanged, including 2,500 deliberate hovers. None of the **35,000 restricted commands** was forwarded. These are internal software checks after perception, separate from the earlier 10,000 and from all physics runs.

[Protocol](Protocol.md) · [Counts](summary.json) · [Raw records](records.csv.gz) · [Run log](checks.log) · [Frozen files](freeze.sha256)

| Distinct requirement | Cases matching |
|---|---:|
| Near-clear projection, diverging mover and fresh-stream timing | 15,000 / 15,000 |
| Obstacle just inside the projected boundary or lateral interception | 10,000 / 10,000 |
| Clear substitute with one blocked side and an approaching face | 5,000 / 5,000 |
| Simultaneous stale sensor and heartbeat during approach | 5,000 / 5,000 |
| Disconnect during sensor loss and attempted authority recovery | 5,000 / 5,000 |
| Simulated early and late acknowledgments around five seconds | 5,000 / 5,000 |
| Backward clock and stale heartbeat, followed by fresh streams | 5,000 / 5,000 |

Seed 2436487598808918100. The plan digest and scoring rules were frozen locally at c87090e before execution against b01599a. The archived observations include the command components, cumulative forwarding count, transfer stage and reported status at each sampled instant. The final three groups each sample two instants. Do not count each instant separately. Import the decimal seed as text to avoid rounding. The generator uses Python 3.10 with platform math functions. A changed plan digest must be investigated before comparison.

From the extracted root run the offline audit without ROS. It regenerates labels, checks data hashes and evaluates captured vectors and transfer stages. The escape audit uses circle intersections as a second calculation. For a fresh run use the separate Linux ROS 2 Humble environment with the [earlier mock dependencies](../../phase13/randomized/README.md). No ROS graph, live SITL or aircraft is required.

```bash
d=docs/phase14/checks
nice -n 19 python3 -B "$d/audit.py"
bash "$d/run.sh" .run_logs/new14
cmp "$d/summary.json" .run_logs/new14/summary.json
gzip -dc "$d/records.csv.gz" | cmp - .run_logs/new14/records.csv
```

No claim of independent validation. The design uses known thresholds, simulator-independent synthetic points and preconfirmed tracks. It does not measure dropped messages in a real ROS network, contact, braking distance, continuous behavior between samples or human reaction time. No private challenge tests were used.
