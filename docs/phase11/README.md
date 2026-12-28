# How much room was left?

[Two-page jury brief](Brief.pdf) · [Interactive review](index.html) · [Consumer scenario](FieldCase.md) · [Operating boundaries](Envelope.md) · [Evidence JSON](evidence.json) · [Evidence CSV](evidence.csv)

Extract the archive and open docs/phase11/index.html locally. The page uses bundled data. GitHub links to source lines require a connection. All measurements come from the [corrected Phase 10 snapshot](https://github.com/jalanths/Drone-Autonomy-ROS2/tree/be29b3c61517438188f51841e941ca7c05705e45). This edition adds descriptive analysis only.

## Reading the distributions

For each of 100 seeded inputs, take its minimum origin gap from the [paired archive](../phase9/crossings.csv). Count unrounded values at or above the selected threshold. At 1.2, 1.5, 1.6, 1.8 and 2.0 m the respective counts are 100, 100, 99, 97 and 95. Only 1.2 m was the recorded moving-box gate. An opposite-side observation of 1.999731 m rounds to 2.000 m but falls below 2 m. No controller was rerun at another setting.

The empirical cumulative curve counts observations at or below each value. The sensitivity tool uses the inclusive opposite comparison, so both include ties. Quantiles interpolate linearly at rank (n−1)p from zero. Each case has equal weight. The paired median change is +0.016 m. Subtracting the two group medians instead gives about +0.136 m because the order of cases changes. The worst gap rose by about 0.726 m across two different cases. 55 increased and 45 decreased. The mirrored group lost margin in 19 of 20 cases.

Veto share divides each case’s veto-labelled output samples by its 320 output samples. The median case share was 74.69% while the pooled share was 57.49%. Sequences of outputs are correlated and labels arrive asynchronously. They cannot count rejected commands or establish false-alarm probability. Shared code, geometry, seeds and prior design adjustments limit generalization. No random population sampling or independent holdout is assumed.

## Incident timing

The [extraction](describe.py) associates each command with the nearest recorded pose by fixture seconds. Earlier pose wins ties. The illustrated gap uses that pose and the finite 3 m box. A case minimum uses the full archived motion, so the closest displayed sample may differ. ENU velocities and Gazebo positions have separate axes. The proposed X value follows the [script](../../scripts/retrace/experiment.py) at nominal time, not an observed proposal receipt. The latest status is asynchronous. The viewer cannot infer a causal pair or decision latency. The separate operator timeline uses [fault injection time](../phase9/CommandTimeline.md) and [recovery records](../phase7/handover/trials.csv).

[Case data](cases.csv) · [Quantiles and ranges](distribution.csv) · [031](trace031.csv) · [054](trace054.csv) · [097](trace097.csv) · [Raw recordings](../phase7/trajectories.zip)
