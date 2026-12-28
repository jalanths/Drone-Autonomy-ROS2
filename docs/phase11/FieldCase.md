# A camera drone pauses at a footpath

**Design study only.** A consumer quadrotor films a cyclist from a stationary position beside a path. A pedestrian steps into its projected space. The pilot is looking at the camera feed. The question is whether the last autonomous setpoint should be sent while the pedestrian approaches. The moving box used in simulation represents an intersecting path. It does not model human anatomy, intent or perception.

## What the operator would experience

1. The mission requests hover. A healthy supervisor checks relative motion and possible escape routes before sending the next velocity. The nearest recorded example is [031](trace031.csv). A sideways command can introduce a second hazard, so the available side and rear space matter.
2. A fence obstructs a route. The supervisor must reject a blocked direction. [097](trace097.csv) illustrates a constrained crossing. Neither the fixed barrier nor the tracked object represents real foliage or crowds.
3. If the scan stops arriving, predicted clearance loses its basis. While authority remains valid, normal proposals are inhibited and the supervisor can request zero velocity and alert the operator. A zero request leaves a hovering vehicle exposed to a moving person. The [scan outage trials](../phase9/CommandTimeline.md) were separate from the crossings. No joint pedestrian-plus-outage trial is claimed.
4. The operator acknowledges. An acknowledgment alone does not transfer authority. The tested path also requires receiver readiness and confirmed armed LOITER. Without confirmation the timeout path must remain in control of recovery. The recorded keyboard trial cannot establish radio reliability or operator awareness.

## Product integration decisions

| Simulation interface | Product requirement | Evidence still missing |
|---|---|---|
| Gazebo scan and pose | Calibrated range and vehicle state with synchronized timestamps | Blind zones, reflections, weather and moving-person sensing |
| ROS supervisor before MAVROS | A flight interface that can actually intercept autonomous setpoints | Independent enforcement, authenticated publishers and bypass resistance |
| Model origin to obstacle box | Body and propeller clearance plus position uncertainty | Measured vehicle envelope, braking response and disturbance effects |
| Keyboard and simulated receiver | Accessible pilot alert and independent takeover channel | Radio loss, workload, accessibility and response without countdown |
| Simulator ground pose | Independent landing and disarm evidence | Uneven surfaces, loss of altitude reference and ground contact |

**Decision for a product team.** The evidence supports studying command arbitration on a controlled simulator. It cannot justify enabling automatic sidesteps around people or treating the simulator threshold as a safe pedestrian distance. No commercial model has been integrated.
