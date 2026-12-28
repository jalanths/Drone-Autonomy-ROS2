# When did velocity commands stop?

**In all 11 December 28 recordings, the observer received a zero velocity command before the operator acknowledged the alert.** The first zero arrived 0.143 to 0.216 seconds after the simulated scan outage. The recorder saw no subsequent nonzero velocity setpoints. A zero command requests a stop. The vehicle can still move while braking.

One operator used a visible countdown. These recordings describe the tested simulation and give no estimate of an unprepared operator’s reaction time.

## From scan loss to manual control

Times below are **seconds since fault injection**, rounded to four decimals. The five-second takeover deadline starts at the request. The last column is the final recorded velocity setpoint, which was zero. Its time can precede the LOITER callback. The columns identify separate observations.

| Trial | Last nonzero | Request | First zero | Key sent | Armed LOITER | MANUAL | Last zero |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1.1 | 0.1152 | 0.1615 | 0.1618 | 0.2523 | 0.2998 | 0.3008 | 0.2836 |
| 1.2 | 0.1527 | 0.2050 | 0.2059 | 0.2587 | 0.2794 | 0.2820 | 0.2796 |
| 2.1 | 0.1216 | 0.1790 | 0.1792 | 0.3235 | 0.3449 | 0.3462 | 0.3247 |
| 2.2 | 0.1610 | 0.1943 | 0.2156 | 0.3858 | 0.4147 | 0.4173 | 0.3947 |
| 2.3 | 0.1692 | 0.1976 | 0.1978 | 0.4498 | 0.4583 | 0.4595 | 0.4414 |
| 2.4 | 0.1118 | 0.1630 | 0.1631 | 0.3137 | 0.3351 | 0.3349 | 0.3145 |
| 2.5 | 0.1668 | 0.2008 | 0.2009 | 0.3138 | 0.3272 | 0.3282 | 0.3249 |
| 2.6 | 0.1343 | 0.1840 | 0.1844 | 0.3221 | 0.3330 | 0.3415 | 0.3344 |
| 2.7 | 0.1630 | 0.1837 | 0.1840 | 0.2620 | 0.2722 | 0.2799 | 0.2628 |
| 2.8 | 0.1235 | 0.1413 | 0.1429 | 0.4149 | 0.4629 | 0.4658 | 0.4423 |
| 2.9 | 0.1691 | 0.1865 | 0.1870 | 1.9020 | 1.9331 | 1.9409 | 1.9107 |

## What the timing reveals

- **Trial 2.9 had the longest transfer.** The first zero arrived at 0.187 s. The operator acknowledged at 1.902 s and MANUAL appeared at 1.941 s. The request-to-MANUAL interval was 1.754 s, leaving 3.246 s before the deadline. Zero setpoints continued while the system awaited transfer.
- **Trial 1.2 transferred but failed the full exercise.** Transfer took 0.077 s. After landing and disarm, the recorder captured 1.270 s following recovery, short of the required observation of more than 1.5 s.
- **Two zero commands followed observed LOITER.** Trials 1.2 and 2.6 each recorded one, respectively 0.136 ms and 1.467 ms later. Across all attempts the observer recorded no velocity setpoint more than 100 ms after MANUAL.
- **Trial 2.4 illustrates the limit of callback timing.** The observer recorded MANUAL 0.141 ms before LOITER. Separate subscriptions can deliver callbacks in a different order from publication. These timestamps cannot establish the internal switching order.

## How to read the underlying records

The [telemetry archive](../phase7/handover/telemetry.zip) contains one directory per trial. The [recorder](../../scripts/sitl_mission_loss.py) logged host monotonic time, simulation time, three linear velocity components and yaw rate in each `outputs.csv` row. A zero setpoint has all four command components equal to zero. The last nonzero and last zero use the entire recorded stream. The first zero uses only rows at or after injection.

For each trial, subtract the [event record](../phase7/handover/results.json) value `seconds.FCU_LOITER` from the first connected, armed LOITER timestamp in `fcu.json`. This gives the injection time on the observer’s monotonic clock. Subtract that time from column one of `outputs.csv` to align the command samples with the event record. Request, key, LOITER and MANUAL come from `TAKEOVER_REQUESTED`, `ack_sent`, `FCU_LOITER` and `MANUAL`. Intervals use unrounded timestamps, following the [archived timing method](../../benchmarks/verify_handover.py).

[Compare the 11 outcomes](../phase7/handover/trials.csv) · [Read the operator protocol](../phase7/handover/README.md) · [Explore the handover timeline offline](../index.html#handover)
