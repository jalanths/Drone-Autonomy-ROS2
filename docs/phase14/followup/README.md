# Corrected controller follow-up

January 1, 2027 · Gazebo Classic 11, ArduCopter SITL and ROS 2 Humble · One development host

[Selection and acceptance rules](Protocol.md) · [Flight ledger](results.csv) · [Flight traces](traces.zip) · [Scripted attempts](scripted.json) · [Scripted traces](scripted.zip)

## Additional close crossings

The corrected controller passed all 18 selected crossings with zero recorded contacts. The smallest origin gap was 2.119 m in p411.

| Setting | Scored | Passes | Contacts | Minimum origin gap |
|---|---:|---:|---:|---:|
| Footpath | 6 | 6 | 0 | 2.119 m |
| Courtyard | 6 | 6 | 0 | 2.550 m |
| Delivery | 6 | 6 | 0 | 2.938 m |

These are known, deliberately difficult cases. The new batch excludes the five distinct cases in the [December regression](../correction/README.md). All 500 original results remain unchanged, including p456 at 1.172 m. The 1.2 m criterion measures distance from the vehicle origin to the moving box and excludes rotor extent. Do not extrapolate this selection to new environments or combine the two controllers into one pass rate.

## What happens without a completed takeover?

Four scripted attempts passed their original checks. One further attempt ended before the injected fault. The intervals below start at the supervisor's takeover request. The first zero setpoint is timed from scan interruption.

| Test | First zero | Time to transition | Observed result |
|---|---:|---:|---|
| Silence 1 | 0.164 s | 5.024 s | FAILSAFE, GUIDED hold |
| Silence 2 | Unavailable | Unavailable | Incomplete before cruise, Gazebo GLX error |
| Silence 3 | 0.186 s | 5.037 s | FAILSAFE, GUIDED hold |
| Acknowledge only | 0.138 s | 4.999 s | FAILSAFE, GUIDED hold |
| Scripted recovery | See trace | 0.711 s | MANUAL, steering, landing, disarm and restart required |

In both completed silence tests and the acknowledgment-only test, FCU mode remained GUIDED and the recorded output stayed zero after the first zero. The observed notifications fall within the existing 4.8–5.3 s window. These timings do not establish a hard real-time bound. Zero setpoints do not measure stopping distance. The scripted recovery observed 0.221 m/s speed response, no late commands and a FAILSAFE notice after the land command. That notice is separate from the no-response timeout.

The second silence attempt logged a Gazebo GLX BadDrawable error before a qualifying cruise window. Its [diagnostic excerpt](scripted.zip) remains in the ledger. The remaining attempts ran with DISPLAY and WAYLAND_DISPLAY unset. No controller code, input thresholds or success criteria changed. Automated input cannot establish human reaction time. No private participant records are in this archive.

## Check the evidence offline

Use the [pinned Python environment](../reproduction/README.md). From the project root run the following commands.

```bash
python3 -B docs/phase14/followup/selection.py
python3 -B docs/phase14/followup/audit.py
python3 -B docs/phase14/operators/trial.py check
python3 -B docs/phase14/operators/selfcheck.py
```

The audit regenerates the case selection, checks the original crossing checker and trace hashes, and compares the recorded verdicts with its replay. For scripted attempts it verifies hashes, recorded event order, output consistency and final vehicle state. The legacy timeout harness saved relative event times. To align with the command clock the offline check uses the recorded zero delay, so it cannot independently recover the fault injection instant. The prompt checks exercise temporary fixtures only.
