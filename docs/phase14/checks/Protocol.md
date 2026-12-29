# Frozen Phase 14 callback protocol

Run once from b01599a with the earlier mock transport, shipped settings and unchanged supervisor. Before running, hash the ordered JSON Lines plan (seed plus zero-based id) and freeze the sources, expectations and checks. Retain all errors or mismatches. Do not tune, retry failed cases or combine these with the 10,000 earlier examples.

Exactly 5,000 cases per group in the order below. Heading and yaw vary independently. Epsilon ranges from 0.0001 to about 0.063 in metres or seconds, sampled uniformly on a log scale. The generator uses only Python's standard library. The controller receives scene values with the expectation removed.

| Group | Inputs and predeclared requirement |
|---|---|
| near_clear | Forward a rotated velocity when a static return ends just outside one metre at 0.4 s |
| diverging | Forward while a faster mover travels away laterally and longitudinally |
| fresh_jitter | Forward motion or deliberate hover with both heartbeat and a sensor just inside deadlines |
| near_block | Issue zero just inside the projected one metre boundary |
| intercept | Issue zero when a lateral mover and the proposed velocity meet at the same time and point |
| blocked_side | Substitute a bounded nonzero planar escape for hover facing a rotated incoming plane and one blocked side |
| dual_stale | Hold zero and request takeover with a closing face, a stale sensor and stale heartbeat |
| loss_return | Publish nothing after losing authority with stale sensing, including after apparent GUIDED reconnection |
| ack_boundary | Request takeover and issue zero on a stale sensor. With fresh centred receiver and LOITER, require silence and MANUAL just before 5 s or FAILSAFE just after |
| clock_latch | With simultaneous backward clock jump and old heartbeat, request takeover and hold zero even after clocks and streams recover |

Each case begins airborne with fresh streams in a new offline object. Inputs are post-perception data. The three two-step groups sample two instants only. For each step call the proposal callback and a watchdog tick, including internal callbacks. A forward requires the original six components exactly once. A hold needs at least one publication and every component zero. Silence requires zero publications. Every restriction requires no original forwarding. For escape require speed at most 1 m/s with 1e-6 tolerance, no component toward the face beyond 1e-7, no rotation or climb, and a two-metre segment more than one metre from all supplied points. This tests geometric admissibility only. Stage means the observed takeover stage. Expectations cover the stated command and stage, not fault text, actuator response or event timing between samples.

No simulator, ROS graph, new human observations or hardware. Known distributions and the same host limit generalization. The primary result counts exact matches across 50,000 scenarios. Report false interventions over the first 15,000 benign cases and restricted forwards over the remaining 35,000. This is an internal test designed with knowledge of the code.
