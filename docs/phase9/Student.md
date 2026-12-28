# Engineering contribution and consumer use

**JALANTH S · Individual entry · PES UNIVERSITY College**  
ROS 2 Humble, Nav2, MAVROS, ArduCopter SITL and Gazebo Classic 11

## The engineering question

A flight planner may ask for zero velocity when an obstacle approaches. That command leaves the aircraft in the path of the obstacle. What evidence should the flight stack require before it overrides hover, and what should it do when the evidence disappears?

The student contribution presented here is the integration of a separate decision process, predictive separation, operator recovery and recorded evaluation into an existing simulation project. The [original navigation project](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/0665e2e29ee5b9f71ea3cc881598d2d5b76ab49f) and its contributor history remain part of the work. The upstream autopilot, bridge, ROS middleware, navigation components and simulator retain their own authorship. This is an individual competition entry. Individual credit does not imply sole authorship of every dependency or historical commit.

## Three failures that changed the design

1. **Hover in the impact path.** Two earlier simulated reconstructions recorded contact. A pre-command check can replace a stationary proposal with an escape along a checked path. Two revised historical reconstructions recorded no contact. The [motion evidence](../phase6/evidence/original1/commands.csv) documents the substituted output. Several changes separate the builds.
2. **Interrupted retreat, then a prolonged veto.** Cases 054 and 097 fell below the clearance gate. Extending association too broadly left case 003 in a veto at the end of an intermediate run. Restricting the extra time to a straight retreat within 5 m retained current scan and escape checks. All three recorded [final cases](../phase7/validation-crossings.json) ended ACTIVE.
3. **Unconfirmed landing.** One [clock-candidate flight](../phase7/clock-flights.json) failed to establish a fresh ground-level pose at disarm. The record does not isolate sample age from altitude error. The controller now waits up to two seconds after LAND disarm for a newer fresh pose within 0.5 m of ground and aborts if its checks fail. The three [final city missions](../phase7/validation-city.json) passed.

**Unresolved observation.** Operator trial 1.2 remains a failed full exercise. Its short recording is distinct from the landing defect. No replacement trial or changed threshold has been used to remove it.

## Three decisions a judge can inspect

| Decision | Engineering trade-off | Implementation and evidence |
|---|---|---|
| Separate proposals from flight commands | A second process can reject a bad proposal. It still shares the host and cannot enforce who else can publish. | [Supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py) and [privilege matrix](Assurance.md#privilege-matrix) |
| Preserve a moving face through a brief pause | Forgetting the surface too quickly interrupted retreat. Retaining it too long kept a veto active after the danger passed. Fresh evidence, a current clear route and a distance-dependent time bound constrain the response. | [Case history](../phase7/README.md), especially 003, 054 and 097 |
| Separate transfer, landing and recovery | An acknowledgment does not establish manual authority. Observing disarm does not establish a complete recovery interval. The record keeps trial 1.2 as a failure despite a timely transfer. | [Handover events](../phase7/handover/results.json) and [landing logic](../../src/drone_autonomy/drone_autonomy/mission_avoidance_node.py) |

A useful result is the difference between an acceptable outcome and a useful margin. The earlier and final median gaps differed by 0.136 m, yet case 047 lost 2.082 m. Reporting that case beside the two repaired failures makes the trade-off visible. Operator trial 2.9 tells a similar story. The longest observed request-to-manual interval used about 35% of its five-second allowance. That allowance is a protocol threshold, not a measured guarantee of time left to avoid impact.

## Five consumer applications

These are proposed uses of the decision logic. The evidence comes from a simulated Iris quadrotor, instrumented boxes and a keyboard. No commercial product or physical application below was evaluated.

| Use case | Potential harm | Evidence that transfers conceptually | What would still have to be established |
|---|---|---|---|
| Camera drone in a courtyard | Hover leaves the drone in the path of a moving gate. | [Reconstructed hover](../phase6/evidence/original1/commands.csv) demonstrates a substituted velocity. | Detection of thin, reflective or swinging features, rotor sweep and safe stand-off. |
| Automatic return to home | The aircraft retraces a route that another object now occupies. | [Three city missions](../phase7/validation-city.json) include autonomous return and landing. | Wind, GNSS loss, map change, radio loss and the availability of an alternate landing area. |
| Indoor inspection | A sidestep from a moving obstacle could strike a nearby wall. | [Blocked and corridor records](crossings.csv) show the benefit and cost of holding retreat. | Ceiling, floor and cable coverage, pose drift, aerodynamic effects and sensor blind spots. |
| Follow-me filming | Motion of the subject or another person changes the approach geometry. | [Predictive supervisor](../../src/drone_autonomy/drone_autonomy/safety_supervisor.py) reasons about tracked surfaces. | Person detection, occlusion, group motion, exclusion distances and an independent emergency stop. No people were modeled by the crossing fixture. |
| Automatic landing | The application announces completion after an unexpected disarm. | [Final landing records](../phase7/validation-city.json) distinguish LAND, disarm and fresh ground pose. | Independent ground contact sensing, sloped surfaces, measurement bias and interrupted landing recovery. |

## What remains open

A camera drone may need to move away from a closing object, yet a blind sidestep could be worse than a hold. The final simulation requires current evidence for the escape path. Loss of that evidence prompts a stop request and handover under the configured conditions. Real braking takes distance. A safe product would need a measured stopping envelope, independent containment and a usable takeover path under field conditions.

The product decision would also depend on false alarms. The seeded crossings purposely present hazards and do not include a representative exposure denominator for ordinary consumer operation. These records cannot establish an intervention rate per flight hour or a probability of safe use.

[Explore the recorded flights](../index.html) · [Review the safety case](Assurance.md) · [Inspect the analysis](README.md)
