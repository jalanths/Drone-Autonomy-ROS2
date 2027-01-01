# Corrected controller follow-up • January 1, 2027

This is simulation only. Keep operator observations, automatic tests and the original campaign separate. Use the unchanged supervisor and acceptance thresholds from release 51e285e. Local development host only.

## Crossings

Use the original 500-case ledger. Exclude the five distinct inputs used for the seven December regression runs. Among passing cases take the three lowest origin gaps per setting and offset sign, resolving ties by name. Cycle through all six groups before advancing rank. [Order](order.txt) and [selection code](selection.py) were saved before these runs. This deliberately selects known difficult inputs. A comparison against earlier gaps would be biased by selection and run-to-run variability.

Use the unmodified [corrected runner](../correction/regression.py), substituting only that ordered list in memory. Run once per case, stop after the first failed or incomplete case. Retain any partial series. Do not pool these with the 500. The original checker, 1.2 m moving-box and 1 m barrier gates remain in effect. Gaps are measured from the vehicle origin, excluding rotors. No real-world performance is inferred.

To repeat, prepare a fresh matching [SITL setup](../correction/README.md) with no aircraft or other simulator. Use loopback and ROS domain 87. Run `python3 -B docs/phase14/followup/selection.py --sitl` from the workspace root. The standard runner requires a new `.run_logs/regression` directory and refuses to overwrite previous evidence.

## Scripted handover

Use the existing [loss harness](../../../scripts/sitl_mission_loss.py) and [pilot checks](../../../scripts/handover_trial.py) on localhost domain 86. A first diagnostic silent run prompted two more silent runs, one acknowledgment without mode change, then one scripted full recovery. Retain all attempts. These are automated simulations. They cannot satisfy any human trial slot. For each case run `python3 -B scripts/sitl_mission_loss.py --target silent`, replacing the target as appropriate with `ack_only` or `recovery`. Wait for cleanup before the next launch.

Silent and acknowledgment-only cases require a transition to FAILSAFE strictly between 4.8 and 5.3 seconds after the request, no MANUAL transfer, GUIDED hold and continued zero setpoints. A zero command is distinct from coming to rest. The recovery case uses the existing [scripted exercise](../../../scripts/operator_recovery.py), with manual transfer, steering, landing, disarm and restart authorization. It has a separate observation rule from the volunteer protocol.

The ordered selection is recorded in local revision cd92231. The first two scripted launches inherited the desktop display. The second logged a GLX error before cruise. All remaining runs, including the crossings, used `unset DISPLAY WAYLAND_DISPLAY` in the simulation shell. The lidar uses a ray sensor. This change does not alter the simulation inputs or checker.
