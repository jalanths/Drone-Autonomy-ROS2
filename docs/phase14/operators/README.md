# Volunteer handover protocol • simulation only

Public scope: **no new volunteer data included**. Observer compilation and temporary parser tests do not establish live operation. [Previous keyboard results](../../phase7/handover/README.md) used one prepared operator with a countdown. Keep those records separate.

Use the [corrected build](../correction/build.sha256) for new sessions. Enrollment and every live attempt require an exact installed source match. Each enrollment saves the controller digest separately. Earlier single-operator results belong to the original build.

## Before booking a session

Use an isolated simulation host with no physical aircraft or hardware bridge. Wait until the entire physics campaign and its cleanup are finished. A process check protects against overlap but cannot establish that a queue has ended. The existing flight harness uses localhost, domain 86, and shared simulator ports. Never run two sessions at once.

Invite three to five willing adults, separately. Participation is voluntary. Explain the keyboard exercise, timing data, simulator-only scope and ability to stop or withdraw without penalty. Use codes V01 through V05, one code per person. Store no names or screen recordings. Keep logs private, remove withdrawn participants' local captures and ask separately before sharing aggregated results. Each operator confirms consent at enrollment.

Use the keyboard at the simulation computer for the primary cohort. If controlling over RustDesk, select the remote option throughout that session. Watching through RustDesk while somebody else types locally counts as local only if the operator also sees the local display. Report remote input separately as combined display, reaction, network and input delay. Never estimate a correction or pool remote timings with local ones. Observers should leave the keyboard to the designated operator.

## One participant

Build and source the [simulation environment](../../phase6/REPRODUCE.md) from the evaluated source. Start at that workspace root in a terminal with the simulator stopped. Check that no physical flight controller is connected. Use the first two commands for non-flight checks. For a remote operator replace both occurrences of local with rustdesk.

```bash
op=docs/phase14/operators
python3 -B "$op/trial.py" check
python3 -B "$op/selfcheck.py"
python3 -B "$op/trial.py" enroll V01 --access local
python3 -B "$op/trial.py" next V01 --access local
```

Run next once per slot. Enrollment freezes eight immediate and two instructed-delay slots in randomized order, followed by one separate silence probe. Random fault delay is 0.65–3.6 seconds after the first qualifying cruise window, subject to continuing eligibility. It is hidden from the prompt. Only the observer timing, capture metadata and displayed instructions change. The flight supervisor stays unchanged. No key is generated for a participant.

1. Read the instruction and confirm the isolated simulator. Press Enter when requested, then Space for the keyboard check.
2. Wait for red. In an immediate slot tap Space promptly. For an instructed delay count about one second first. For the final silence probe send no further input. Do not press a real aircraft control.
3. After LOITER, tap D once. Wait for Observation complete, then L to land. After disarm, tap R for ground recovery. Stop if in doubt. Ctrl+C stops the foreground exercise. Wait for cleanup before the next slot.
4. The last silence slot intentionally fails the normal keyboard recovery gate. Keep that exit and score the timeout separately. Do not count it as a successful transfer. Resuming requires a fresh simulated mission.

## Scoring and reporting

Run `python3 -B docs/phase14/operators/report.py` from the root. It reads private .run_logs/volunteers-corrected folders and linked original captures. Each started slot is consumed, including interruptions. No replacements. A missing file is incomplete. Participants can stop before finishing. Report missing and withdrawn counts with the planned denominator. Manually review raw input timing and any anomaly before publication.

Keep immediate and instructed-delay distributions separate for each participant and access path. The recorded interval starts when the observer emits the prompt and ends at acknowledgment dispatch. It includes processing time. Report observed times, median, missing responses, transfer fraction and complete exercises. A transfer needs confirmed MANUAL within five seconds of the request. The complete gate also requires the original recovery verdict, at least five seconds from steering to landing, response above 0.15 m/s, and a zero setpoint within 0.6 s with no later motion command. This measures a speed response, not directional accuracy.

For silence record FAILSAFE observed 4.8–5.5 s after the request, no acknowledgment or MANUAL, and zero setpoints through that observation. The observation tolerance does not change the supervisor deadline. Inspect any timeout manually. Report this gate separately. Do not infer protection from loss of the entire remote desktop or from physical flight hazards.

## Prompt revision • January 1, 2027

Keep the original observer for reviewing existing captures. The revised observer replaces instructional text only. It repeats the assigned action at the alert, removes the generic Space reminder after the keyboard check, and tells the operator to wait for observation to finish. An early landing is still available. An early landing, missed response, or acknowledgment in a silence slot consumes that slot. Do not repeat or relabel it. A later FAILSAFE notice during landing cannot demonstrate a no-response timeout.

Report observer version, access mode and instruction separately. The revised reporter checks controller and observer digests and marks an unrecognized observer incomplete. A timeout with an acknowledgment is flagged as a response and has no reported silence interval. A scripted silent test cannot replace a participant. Prompt fixtures cover both delay bounds and the five-second observation boundary. Their success does not demonstrate human performance.

Keep the same participant code across local working copies. An empty new directory does not reset a previously attempted schedule. Avoid using display-dependent graphics on a remote desktop for these headless simulations. In the simulation terminal only, unset `DISPLAY` and `WAYLAND_DISPLAY` after sourcing the setup. This still allows interactive terminal input.
