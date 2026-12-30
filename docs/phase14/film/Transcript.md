# When hovering becomes unsafe

[Play the three-minute film](Review.mp4) · [Rendering code](render.py)

The film is silent with on-screen text. All flight evidence comes from simulation. The reconstructed plan views use actual recorded positions. Time advances at one recorded second per second of playback. Frames use the nearest available sample. Displayed minimum distances use the complete traces.

| Time | Content |
|---|---|
| 00:00–00:10 | Holding position can leave the quadrotor in a moving obstacle's path. A ROS 2 supervisor checks velocity proposals before MAVROS. |
| 00:10–00:38 | Earlier reconstruction from the [Phase 8 film](../../phase8/FlightBrief.mp4). An earlier controller makes contact. A later build substitutes an escape for a proposed hover. Several changes separate the builds. |
| 00:38–00:52 | An earlier keyboard trial shows a human taking control. This clip predates the final controller observations. |
| 00:52–01:08 | One prepared operator completed 11 transfers within five seconds. The recording for trial 1.2 stopped 1.270 seconds after recovery, short of the required interval. Ten complete exercises passed. |
| 01:08–01:24 | Footpath p000. The incoming cube represents a moving hazard. The open side permits lateral displacement. |
| 01:24–01:40 | Courtyard p001. Two side walls constrain the escape. |
| 01:40–01:56 | Delivery p002. A moving obstruction crosses the approach area before descent. No payload or landing was tested. |
| 01:56–02:12 | [Flight outcomes by setting](../Results.md). Footpath case p456 missed the gate by 2.8 cm with zero contacts. The 1.2 m threshold is measured from the model origin to a moving box. |
| 02:12–02:28 | [50,000 synthetic cases](../checks/README.md) cover ten groups including paired faults, loss of control authority and clock rollback. |
| 02:28–02:44 | The separate adapter passed 37 hazard and 11 benign public examples. The rule guard also passed. All six drone examples were hazards. |
| 02:44–03:00 | The test does not establish rotor clearance, general human response or authenticated access to the bridge. |

The first case in each setting was chosen for the film by index. The public adapter, synthetic callback checks and recorded flights use different evidence and cannot be added together. The film uses the 28 December operator series. Keep any later volunteer observations separate.
