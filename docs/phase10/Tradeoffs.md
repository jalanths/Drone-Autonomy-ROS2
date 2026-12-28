# How often did the supervisor intervene?

Across 100 archived crossings, **18,396 of 32,000 output samples (57.49%)** carried a VETO label. Of these, 17,843 were labelled separation and 553 carried other veto labels. All 100 final samples were ACTIVE. The observer recorded 198 separate sequences of veto labels.

| Geometry (20 each) | Veto samples / 6,400 | Sequences | Median adjacent veto time per case | Median minimum origin gap |
|---|---:|---:|---:|---:|
| Original | 1,761 | 80 | 4.25 s | 2.192 m |
| Mirror | 1,700 | 57 | 4.05 s | 2.146 m |
| Blocked | 4,980 | 21 | 12.075 s | 3.529 m |
| Opposite | 4,911 | 20 | 11.925 s | 2.838 m |
| Corridor | 5,044 | 20 | 12.35 s | 3.729 m |

Original crossings show repeated short sequences. Corridor crossings show one sequence per case on average and much more time between consecutive veto samples. A reviewer concerned about prolonged intervention should start with corridors. For repeated switching, inspect original crossings.

### Did a veto coincide with zero motion commands?

| Latest status | Zero linear output | Nonzero linear output |
|---|---:|---:|
| VETO separation | 107 | 17,736 |
| Other VETO | 478 | 75 |
| ACTIVE | 10,329 | 3,275 |

Only 585 of 18,396 veto-labelled samples had all three recorded linear components equal to zero. The remaining 17,811 carried nonzero velocity. This classification uses exact zero for enu_x, enu_y and enu_z and ignores angular velocity. These asynchronous pairings cannot establish which proposals were suppressed, which commands were substitutions or when the vehicle physically stopped.

**Case 031.** The closest pass had a 1.523 m minimum origin gap against a 1.2 m gate. Veto samples span 1.10–2.95 s and 4.15–6.15 s. ACTIVE appears at 3.00 and 6.20 s. A single interval from first to last veto would swallow the intermediate release. These times describe labels relative to the record start. They do not measure detection latency.

**Cost and margin.** In the [paired analysis](../phase9/README.md), 55 gaps increased and 45 decreased, including 19 of 20 mirrored cases decreasing. The three retained city missions took 19:42, 25:39 and 21:06. Their spread of 5:57 cannot be attributed to the supervisor without a comparable uncontrolled route. No independent labels identify unnecessary interventions, so false-positive rate and avoidable delay remain unknown.

**Why the label matters.** At 1.20 s in the [earlier scripted recording](../phase6/evidence/original1/commands.csv), the same lateral output appears alongside ACTIVE and VETO separation. Status and output arrive independently. See the [decision examples](Decisions.md).

**Method.** The [observer](../../scripts/retrace/experiment.py) associates the latest asynchronous status with each output. [Descriptive extraction](summarize.py) reads commands.csv from each [archived trajectory](../phase7/trajectories.zip) and joins the [recorded gaps](../phase7/validation-crossings.json). Consecutive VETO samples form one sequence even across subtype changes. Adjacent time sums only positive intervals up to 100 ms with veto at both ends. No interval exceeded that cutoff. A single isolated sample contributes zero seconds. These are descriptive proxies, not counts of rejected proposals, continuous control durations or physical stops.

[Per case](observations.csv) · [Sequence boundaries](sequences.csv) · [Group summaries](groups.csv)
