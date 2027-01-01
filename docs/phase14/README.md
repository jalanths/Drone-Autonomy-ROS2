# Phase 14 · When a hover is unsafe

[Watch the three-minute demonstration](film/Review.mp4) · [Transcript](film/Transcript.md) · [Flight outcomes](Results.md) · [Offline reproduction](reproduction/README.md)

## January 1 follow-up

The corrected controller passed all 18 selected crossings with zero recorded contacts. The smallest origin gap was 2.119 m in p411. [Review this additional batch and five scripted handover attempts](followup/README.md).

## Follow-up on the clearance failure

[The corrected build](correction/README.md) passed three p456 repeats and four clearance regressions. The rest of this page and the film describe the original controller.

## What changed in the experiment?

For this original campaign, the supervisor and flight settings were unchanged from Phase 13. Before flight, a local protocol fixed the order and timing of 500 new episodes. The moving box leaves after a delay and pauses in its path. A footpath permits open movement, a courtyard has two walls, and a delivery approach has one wall. The delivery test stops before descent. The box is a proxy, and ground markings are visual only.

499/500 passed across three simulated settings. The first attempts produced 492 passes. There were 7 incomplete attempts, 0 unresolved cases and 0 recorded contacts in scored cases. The smallest measured origin gap was 1.172 m in p456. This measure excludes rotor extent. The 1.2 m moving-box criterion, 1 m barrier criterion, altitude and authority checks remain fixed. The pause between the first capture and the resumed queue is documented separately from the pauses in obstacle motion.

[Flight notes](flight/README.md) · [Prospective protocol](flight/Protocol.md) · [Ledger](flight/results.csv) · [Traces](flight/traces.zip) · [Recorded exceptions](accounting.json)

## Where did clearance fall short?

![p456 clearance near the 1.2 m gate](p456.svg)

Footpath p456 had **no contact** but missed the moving-box gate by 0.0278 m. Seven samples fell below 1.2 m. The minimum was 1.172 m at 6.72 s. The asynchronous status returned to ACTIVE at 3.85 s and changed to VETO separation again at 6.15 s. These timestamps do not establish causation. The controller and threshold remain unchanged, and the failed case remains in the denominator. [Check the plot from the archived trace](clearance.py).

## What did the controller do when signals disagreed?

The [50,000 synthetic cases](checks/README.md) exercised command and state transitions on inputs supplied after perception. All 15,000 benign proposals passed unchanged. None of the 35,000 restricted commands were forwarded. The protocol checks the specific required outcome, including holds, checked movement and loss of output authority. The mocked transport cannot establish response times, sensor detection quality or aircraft motion. These checks and the physics runs have separate denominators.

## What can someone else verify?

* [Replay kit](reproduction/README.md) checks hashes, trajectories, saved decisions and offline dashboard scripts. A repeat on the same host is local evidence only.
* [Volunteer protocol](operators/README.md) separates access modes, instructions and attempt outcomes. The [earlier 11 transfers](../phase7/handover/README.md) involved one prepared operator.
* [Review kit](review/README.md) provides a blank assessment form. The kit does not constitute an independent endorsement.
* [Prior public benchmark](../phase12/README.md) remains a separate adapter exercise on 48 public examples. The [Phase 13 comparison](../phase13/analysis/index.html) retains the earlier 50 crossings and 10,000 software inputs.

These are simulator and software observations. The project assumes trusted ROS publishers. It does not establish physical aircraft safety, operator performance in the general population or protection against another process writing directly to the bridge.
