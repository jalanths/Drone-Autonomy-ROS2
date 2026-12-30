# Phase 14 • 500 paused crossings in Gazebo and ArduCopter SITL

**499/500 passed (99.8%). One clearance failure, zero recorded contacts in scored encounters.** In footpath p456 the minimum vehicle-origin distance to the moving box was 1.172244 m. This fell 27.76 mm below the required 1.2 m. No retry was made for this scored failure. The distance excludes propeller dimensions.

| Scene | First-attempt passes | Final passes | Closest (m) | Median (m) |
|---|---:|---:|---:|---:|
| Footpath | 164 | 166/167 | 1.172 | 2.201 |
| Courtyard | 163 | 167/167 | 1.429 | 4.027 |
| Delivery before descent | 165 | 166/166 | 1.648 | 4.005 |
| Overall | 492 | 499/500 | 1.172 | 3.492 |

507 attempts from December 29–30, 2026 IST. Seven first attempts were incomplete. p024 and p145 were interrupted during session or host restarts. p064 and p163 reported WAIT costmap at SET_GUIDED. p161, p165 and p352 reported empty state with no pose rows at SET_GUIDED. All seven identical-input retries passed. The initial p000 capture was scored after the user pause. Its timing and the two interrupted end times are approximate, as marked in the JSON. No scored result was replaced.

[Protocol](Protocol.md) and [input list](plan.json) frozen locally at 85669aa52dcf9808416c221552fd7e8f47f32137 before launch. Three abstract scenarios share one simulator, trajectory family and scripted command source. They do not demonstrate pedestrian perception, actual landing clearance or field reliability.

[Attempts](results.csv) · [Hashes and details](results.json) · [Trace archive](traces.zip)

From the complete checkout, use Python 3.10 with NumPy and GNU sha256sum. Run `python3 -B docs/phase14/flight/replay.py` to reconstruct the fixture, verify trace digests and repeat the original verdicts offline. This reproduced all 500 scored verdicts, including p456. Driver logs replace the home directory with a tilde. Original hashes are retained. The CSV uses UTC and a dimensionless trace speed factor. Empty verdicts are incomplete attempts.

For new experiments only, use the [isolated setup](../../phase6/REPRODUCE.md), source the built workspace and set the simulator paths. Run `python3 docs/phase14/flight/campaign.py new14` in the project root using a fresh ID. The existing release archives must be preserved separately. No hardware.
