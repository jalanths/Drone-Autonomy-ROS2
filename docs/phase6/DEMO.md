# Demonstration plan and speaker notes

**When hovering becomes unsafe** · 74 seconds · silent, captioned H.264 · [Play or download](FlightReview.mp4)

| Time | What the audience sees | Narration |
|---|---|---|
| 00–08 | Cropped sensor view from the original project recording | A drone holding still can still be hit. How do you reject a dangerous hover before the flight controller receives it? |
| 08–26 | Plan view of two measured trajectories at matched fixture times | The square is a moving block. The dot is the drone origin. On the left the earlier controller makes contact. On the right the supervisor checks an escape and moves aside. |
| 26–36 | Velocity proposal, prediction and output | The fixture requests zero velocity. The supervisor predicts closest approach in about three seconds. At 1.20 seconds it substitutes a lateral command of one metre per second. |
| 36–46 | Scan-loss run, independent of the crossing | When the scan stops, blind escape is unsafe. A zero command arrives in 208 milliseconds. Peak travel is still 69 centimetres. |
| 46–60 | Timestamped events from the live keyboard trial | The operator responds in 0.877 seconds. The system waits for confirmed LOITER, releases autonomy and records steering, landing, disarm and ground recovery. |
| 60–67 | Crossing and city totals | Eleven crossings and six city flights pass. The first batch needs recorder cleanup after disarm. The repeat batch runs unattended. |
| 67–74 | One-command inspection | Run the offline verifier with Python. It reads the measurements and checks the boundaries without a drone. |

The opening uses seconds 140–148 of DynamicObstacleAvoidanceSimulation.mp4, cropped to the simulator sensor pane. It is contextual footage, not a camera recording of a scored run. The plan view redraws recorded world positions from old1 and original1. World Y increases rightward and X downward. The clock stops at 15.9 s. Dot radius is illustrative. The other chapters summarize log entries at editorial speed. No hardware footage or new human trial is implied.

For a live review, start with the two traces in [the project overview](../../README.md), run [the verifier](verify.py), then inspect [the intervention record](evidence/original1/supervisor.txt) and [the keyboard timeline](evidence/keyboard.json). Acknowledgment alone is the negative control. The full software-in-the-loop campaign is too long for a short jury slot.
