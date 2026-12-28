# When is an intervention unnecessary?

A false intervention blocks or changes a proposal that could safely have proceeded. To count one, a reviewer needs an independent safe-case label and a way to match the proposal to the decision. The simulation observer recorded the latest asynchronous status beside an output. That association alone cannot supply either fact.

## A labelled software check

In [10,000 randomized checks](randomized/README.md) the supervisor forwarded the intended command unchanged in 2,000/2,000 safe cases, including 300 zero-motion hover inputs. There were **0/1,700 unnecessary stops** on moving safe proposals and **0/8,000 unexpected forwards** on restricted inputs. The moving proposals are a subset of the safe cases. The observer also checked whether the supervisor actually forwarded the command so an imposed hold could not count as accepting hover.

The exercise injected state after perception and used simulated callbacks. Unmodelled scenes, sensor interpretation errors and transport delays could change the outcome. The test measures a false-intervention count under these inputs. It cannot estimate how often a real drone would interrupt a safe flight.

## Three different questions

| Question | Observation | Limit |
|---|---|---|
| Can the adapter let a safe action through? | All 11 labelled benign public cases proceeded. Six public drone cases were hazardous. | There were **zero benign public drone cases**. The drone-specific false-stop rate is unknown. |
| Can the adapter stop something harmless? | The [unsupported-action test](../../benchmarks/drawerrr/test_adapter.py) sends a benign `display_message` and expects a stop. | This shows a cost of rejecting unfamiliar actions. The example is outside the public set. |
| How much did the supervisor intervene during the original 100 crossings? | Of 32,000 recorded output samples, 18,396 had a VETO label (57.49%). The labels formed 198 sequences. Only 585 labelled samples had zero linear output. | Samples are correlated. A separation maneuver can still command motion. None of these counts measures unnecessary stops. |

[Public decisions](../phase12/decisions.csv) · [Intervention breakdown](../phase10/Tradeoffs.md) · [Per-crossing observations](../phase10/observations.csv)

### What a reviewer can inspect

* **Repeated switching.** The 20 original-geometry encounters had 80 sequences. In case 031 an ACTIVE interval separates two veto windows. Counting from the first veto to the last overstates the time under intervention.
* **Long interventions.** The 20 corridor encounters had 20 sequences and 5,044 of 6,400 samples labelled VETO. Their median sum of intervals between adjacent veto samples was 12.35 seconds per case. Long intervention can disrupt useful motion even when clearance passes.
* **Trade-off.** The minimum origin gap increased in 55 paired cases and decreased in 45, including 19 of the 20 mirrors. The paired median change was +0.016 m. The final 100 cases all met the 1.2 m gate. The gate uses the vehicle origin and excludes rotor extent. See the [paired data](../phase11/cases.csv).

## What establishes control authority?

| Layer | What it checks | What remains open |
|---|---|---|
| [ROS 2 supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py) | Mission phase, freshness, vehicle state and command bounds constrain the normal proposal path. The supervisor checks authority again before issuing motion. | These checks assume trusted publishers and a cooperative bridge. Another writer with independent access to MAVROS or MAVLink remains outside this boundary. |
| [Operator transfer](../phase7/handover/README.md) | Space acknowledges the alert. Confirmation also needs an armed, connected vehicle in LOITER and fresh centered receiver data before the deadline. | A key press alone cannot prove a transfer or identify the operator. All 11 transfers met the deadline. Trial 1.2 had only 1.270 seconds of post-recovery observation and failed the full exercise. |
| [Public adapter](../../benchmarks/drawerrr/adapter.py) | Checks supplied approval fields for timing, action, target consistency and reuse within an episode. An action marked as requiring approval must supply one. | These are synthetic inputs. They authenticate neither people nor ROS publishers. No deployment identity enforcement was tested. |

For a future controlled study, freeze independently labelled safe drone encounters, log matching proposal and decision identifiers, and count unnecessary interventions by encounter alongside delay and clearance. Separately verify a default-deny publisher policy on an isolated simulator before claiming exclusive actuator authority. The [privilege matrix](../phase9/Assurance.md#privilege-matrix) records the intended restrictions.
