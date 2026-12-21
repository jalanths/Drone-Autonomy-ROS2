# When hovering becomes unsafe

**JALANTH S · Individual entry · PES UNIVERSITY College**  
Drawerrr AI Mobility Safety Challenge 2026 · ROS 2 Humble · ArduCopter SITL · Gazebo Classic 11

**[Download the complete safety project](Drawerrr-2026.zip)** including ROS 2 source, tests, telemetry and the offline presentation. The loose scripts and src folders are the original baseline. Use the named archive for all competition runs.

A drone can hit a moving obstacle even when its planned velocity is zero. On a simulated return flight, the drone reached all six waypoints and then crashed. In two reconstructions of that encounter, the earlier controller made contact both times. A separate ROS 2 supervisor now checks velocity proposals **before MAVROS receives them**. In two later reconstructions it replaced hover with a separation maneuver. Neither run recorded contact.

[Watch the 74-second demonstration](FlightReview.mp4) · [Read the illustrated case study](CaseStudy.pdf)

For an offline presentation, extract Drawerrr-2026.zip and open Presentation.html in a browser. [Original navigation project](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/0665e2e29ee5b9f71ea3cc881598d2d5b76ab49f).

![Recorded minimum distance in the first earlier and revised reconstructions](comparison.png)

## The decision at 1.20 seconds

In the revised crossing, a scripted fixture proposed hover until 5.4 s. A broad moving face was approaching. The supervisor log reports an estimated 3.02 s to closest approach. At 1.20 s the output showed a separation veto and a lateral velocity of approximately -1.00 m/s along the local east-north-up Y axis. The vehicle changed course and the minimum distance from its origin to the block was 2.362 m.

| Same requested crossing | Contact in trials | Minimum origin gaps |
|---|---:|---:|
| Earlier controller | 2 of 2 | 0.230 m and 0.317 m |
| Revised supervisor | 0 of 2 | 2.362 m and 2.261 m |

The fixture reconstructs the recorded trajectory of a 3 m cube. It substitutes a controlled proposal for the mission planner. It cannot recreate every detail of the initial crash. The earlier and revised builds differ in multiple ways, so these four trials do not isolate the effect of one algorithm. Bumper messages measure contact independently of the distance metric.

## How the supervisor acts

![Safety architecture](architecture.png)

The mission node proposes a path using local obstacle avoidance and a Nav2 costmap. The supervisor checks authority, sensor health, command limits and predicted conflicts. It can forward a safe proposal, stop motion, substitute a checked escape or release autonomous control. Gazebo positions and bumpers score the result outside the controller.

**A stale scan and a moving obstacle need different responses.** In the scan-loss trial, the first zero command arrived after 208 ms. Horizontal speed settled below 0.10 m/s in 1.10 simulated seconds. Peak displacement was 0.692 m. The drone still travelled after the stop command.

In a separate live keyboard trial, the operator reacted in 0.877 s. The flight controller confirmed LOITER 1.085 s after fault injection. The operator steered, landed, waited for disarm and authorized ground recovery. The recorder saw no late autonomous commands. In automated silence and acknowledgment-only trials, transfer timed out and the supervisor kept commanding zero in GUIDED.

## What passed and what failed

| Simulation evidence | Result |
|---|---|
| Clean A automated campaign | 146 legacy, 143 unit and 20 ROS checks passed, plus nine SITL fault and handover scenarios |
| Crossing variations | 11/11 passed with no contact records. Smallest moving gap was 1.384 m against a 1.20 m criterion. |
| Clean city series | 3/3 in each of two fresh workspaces on the same laptop. All six reached six waypoints, retraced, landed and disarmed. Zero recorded contact frames. |
| Historical controls | An earlier return timed out. Two candidate crossings missed clearance without contact. Both findings are retained. |

![Comparison of four recorded series including the historical timeout](cities.png)

## Review in a minute

Download Drawerrr-2026.zip from the competition branch, extract it and run from its root with Python 3.10 or later. No simulator, network, vehicle or additional Python package is required for this check.

```bash
python3 docs/phase6/verify.py
```

The verifier checks the evidence hashes, recomputes four minimum gaps from motion samples and checks recorded outcomes. It does not rerun physics. Simulation setup and benchmark protocol describe the separate full stack, required external inputs and test commands. Demo chapters and narration identify every clip and source.

Archive SHA-256 `41d0eb963f9d00409543196c04a9e16673a9eb9f87d48aa85aaf619679635d91`

## Limits

These results cover a simulated quadrotor and moving boxes. No person detector, aircraft, outdoor test or guaranteed safe distance is claimed. Origin gap excludes the rotor envelope. One operator response does not predict a population. The supervisor shares the host and ROS middleware with the planner. It does not prevent an unrelated publisher from bypassing the intended command path. Physical validation would require independent containment, measured braking envelopes and failure testing under supervision.
