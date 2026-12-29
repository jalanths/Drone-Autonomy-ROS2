# Comparing commands and flights

Open [the interactive comparison](index.html) locally. It reads the bundled data without an internet connection. Select a category and switch between motion alone and the stricter motion-plus-stage rule. Inspect the shortest gaps first, and use the flight buttons to review the original checker output.

- [Frozen randomized results](../randomized/README.md) cover 10,000 software inputs. Strict passes were 10,000 for the current code, 8,750 for the stop-only comparison and 4,000 for the historical supervisor. The historical version met 7,100 motion requirements. No baseline was flown in this fresh series.
- [Six supplementary probes](probes.json) passed. A stale scan overrode a closing face and an invalid command in separate checks. The lost heartbeat overrode a blocked escape. An acknowledged request with stale pose stayed acknowledged. The simulated silent operator reached FAILSAFE. Clock rollback after commanded motion stopped further forwarding. All six produced only zero setpoints after the fault. The [scope](Scope.md) describes the mocked inputs and exclusions.
- [Flight records](../flight/results.csv) and [95% intervals](intervals.json) concern only fresh physics cases. The origin gap is not rotor clearance. With ten samples per geometry, even a clean series leaves substantial uncertainty.
- [Failure catalogue](failures.csv) groups every software miss by arm and variant. Motion and stage misses overlap. Flight failures and unscored inputs appear separately when present. Historical incidents remain in the [earlier review](../../phase11/README.md).

## Reproduce the analysis

From the project root, the following commands check the probe code, derive the displayed counts again and compare all generated files. Python 3.10 and GNU sha256sum suffice.

```bash
d=docs/phase13/analysis
sha256sum -c "$d/probes.sha256"
python3 -B "$d/build.py" --check
```

To repeat only the six deterministic probes on a ROS 2 Humble simulation host, use the same dependencies as the [randomized harness](../randomized/README.md). The probe script never starts a ROS graph.

```bash
source /opt/ros/humble/setup.bash
out=$(mktemp)
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 nice -n 19 python3 -B "$d/probes.py" > "$out" && cmp "$out" "$d/probes.json"
```
