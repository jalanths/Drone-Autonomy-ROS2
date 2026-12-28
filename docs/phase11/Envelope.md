# Scope of the recorded operation

| Quantity | Recorded or configured value | Interpretation |
|---|---|---|
| Vehicle | ROS 2 Humble, MAVROS, ArduCopter SITL, Gazebo Classic 11 | One simulated multirotor environment |
| Crossing inputs | Original, mirror, blocked, opposite and corridor, 20 each | Deliberately balanced groups, not field frequencies |
| Reference time scale | 0.90119–1.17312 times the reference trace | Dimensionless time multiplier. Instantaneous velocity varies along the path. |
| Lateral offset | −0.78917 to +0.78924 m | Planned Gazebo X position. Block centre Z was commanded at 4 m. |
| Recorded crossing rules | Moving box gap ≥1.2 m, barrier gap ≥1 m, altitude 3.5–4 m, no contact | Selected criteria only. See the full [checker](../../scripts/retrace/check.py). |
| Proposal limits | Horizontal 1.0 m/s, vertical 1.5 m/s, yaw 0.4 rad/s, local climb guard 3.9 m | Configured bounds, distinct from achieved motion |
| Receipt deadlines | Scan 190 ms, heartbeat and command 350 ms, pose and clock 500 ms, costmap 2 s, state 3 s | Wall-clock configuration. These are not measured stopping times. |
| Authority | Fresh state, connected and armed GUIDED for mission control | Assumes the supervisor owns the outgoing interface |
| Transfer | Five seconds from request, one prepared operator | One incomplete recovery observation in 11 attempts |

[Configuration](../../src/drone_autonomy/config/safety.yaml) · [Fixture](../../scripts/retrace/experiment.py) · [Plan](../phase7/plan.json) · [Authority limits](../phase9/Assurance.md)

The gap is the shortest 3D distance from the vehicle model origin to the axis-aligned obstacle box with 1.5 m half-extents. A surface or rotor margin would require vehicle dimensions and orientation. No flight-hour reliability, sensor-fault prevalence, outdoor envelope, independent bypass resistance or physical product performance follows from these records.
