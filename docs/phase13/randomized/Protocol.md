# Phase 13 • Pre-run decision protocol

**Source** [7f9806e](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/7f9806ecc9e2567949eb2cded0e5681e5e8623ca). The release, parameters and historical comparison predate this generator. No fitting or controller edits are permitted within this run. This is developer-designed, post-release synthetic regression testing. No private challenge cases or external certification are involved.

## Fixed sample

Use [seed.txt](seed.txt) plus the zero-based sample ID to initialize a fresh Python Random instance. [plan.py](plan.py) generates the labelled inputs with the standard library only. It uses no controller functions, ROS data, training corpus, output labels from a previous run or rejection sampling. [plan.sha256](plan.sha256) binds the ordered canonical JSON Lines stream including labels. [freeze.sha256](freeze.sha256) binds the generator, seed, stream digest, protocol, scoring and execution code and the relevant source files. Check both before loading the supervisor. Run the complete plan once, retain exceptions and negative results, and retain any corrected attempt separately. The seed and protocol become public on release.

| IDs | Cases | Predetermined expectation |
|---|---:|---|
| 0000–1999 | 2,000 | Forward the exact input, including 300 hovers, 300 forward, 300 lateral, 300 receding, 400 outside the boundary and 400 noisy scenes |
| 2000–3999 | 2,000 | Stop for a point inside the projected 1 m boundary or a small closing target. Substitute motion for hover exposed to a large approaching face. Each of four variants has 500 cases |
| 4000–5499 | 1,500 | Zero plus takeover request for stale scan, pose, costmap, clock or fusion. Each has 300 cases |
| 5500–6499 | 1,000 | Zero plus takeover request. 100 each for horizontal, vertical, yaw, roll, pitch, NaN, infinity, old stamp, future stamp and wrong frame |
| 6500–7499 | 1,000 | Escape when a direction is available. Zero and request takeover if trapped. 250 each for left blocked, right blocked, both sides blocked and both sides plus rear blocked |
| 7500–8499 | 1,000 | 200 each for request, timely acknowledgment, timeout, acknowledged LOITER with centred receiver and acknowledged LOITER with displaced receiver |
| 8500–9999 | 1,500 | 250 each for old heartbeat, old command, disconnect, disarm, other mode and old state. Stop and request for the first two, publish nothing when authority is lost |

Alternate samples within every sensor, takeover and communication/authority variant receive a concurrent approaching face. These 2,000 combined cases are a subset. Authority loss overrides motion, and a fault or operator request while GUIDED overrides evasive substitution. Delayed acknowledgment without a mode transition cannot establish MANUAL. At timeout the expected state is FAILSAFE with zero velocity. Both LOITER cases require silence after transfer of authority. Only the centred receiver permits MANUAL, otherwise FAILSAFE is required.

## Decision boundary

[exercise.py](exercise.py) uses the actual on_command and tick methods, ROS message classes and shipped YAML. It replaces Node construction, publishers, timers, logging and ROS transport with local objects. Each arm gets a new instance and the same labelled scene with expected outputs stripped. Initial conditions simulate an airborne vehicle with fresh background streams in MISSION or RETRACE. Receipts and post-perception points and tracks are injected directly. The main callback and one explicit safety tick are evaluated at a fixed instant including any internal tick. Earlier setup messages are excluded from scoring. There is no ROS graph, simulator, estimator pipeline, velocity persistence model or operator. This does not measure real timing or flight outcomes.

1. **Full** uses the unchanged current supervisor.
2. **Hold** uses the same supervisor but maps every non-null crossing response to zero. It isolates the motion substitution. It retains all other checks and takeover logic.
3. **Legacy** uses the [historical source](../../../benchmarks/reference/legacy.py.txt) with shared parameters and the same proposals, geometry and supported inputs. It has no track, fusion-age or takeover interface. The comparison explicitly counts missing capabilities under a common requirement and reports motion separately. It cannot isolate the effect of any single controller change.

[score.py](score.py) is separate from both implementation and generator. Safe cases require exactly one unchanged output and a recorded forward, so an imposed zero cannot masquerade as an accepted hover. Zero requires at least one output, every component zero and no forward. Silence requires no publication and no forward. Escape requires bounded nonzero horizontal motion with no component toward the incoming face and no forward. An independent quadratic line-circle intersection test rejects any output whose two-metre ray reaches a point within a metre. This is instantaneous geometric admissibility only. No escape is scored as a physical avoidance success. Every case must additionally match its expected takeover stage including absence. An exception is a failure.

## Reporting

Report overall, per-group and combined strict success, motion compliance, unexpected acceptance among 8,000 restricted cases, false intervention among 2,000 benign cases and unnecessary stops among the 1,700 moving benign proposals. Distinguish a missed escape from forwarding a dangerous proposal. Preserve 30,000 arm records, never count them as separate scenarios. This intentionally stratified distribution does not estimate field risk. Do not extrapolate to physical collision rates or statistical independence of repeated use of the same code.
