# Phase 14 • prospective simulation plan

Local freeze before flight on 29 December 2026. Source b01599a8ced9f8ddbfe0403084b133ca7d83ac1a. No external preregistration. No controller changes. Run all 500 inputs once serially in domain 87. Python random seed 14261229, case order p000 to p499. Every scenario uses delayed departure and a pause in the earlier crossing trace. Delay 0.05–0.55 s, pause 0.03–0.52 s beginning 1.4–4.1 s after departure, trace multiplier 0.94–1.15. The geometric and status criteria remain those of scripts/retrace/check.py. The fixture inserts case definitions and adjusts the trajectory time argument for the experiment and the diagnostic lag calculation. No threshold depends on results.

* Footpath (167) • alternating open-side approach, moving box as a pedestrian hazard proxy.
* Courtyard (167) • two side walls at ±1.95 to ±2.65 m and a near-centred crossing.
* Delivery (166) • one wall facing the approach area and an obstruction crossing above a marked pad. Tests the hover before descent, without a payload or a landing.

These are abstract consumer scenarios in Gazebo Classic. Ground markings are visual only. The kinematic 3 m cube is not a biomechanical human model. The scripted command is supplied by the existing retrace fixture, not a perception-to-planner city mission.

Require the existing checker verdict including 1.2 m moving origin gap, 1 m barrier gap, altitude 3.5–4 m, observed contact stream without an Iris contact, separation veto and final armed ACTIVE state. Report all scored failures. No rescoring to replace an outcome. If a run produces no result, log it and permit one retry of the identical input. Preserve both attempts and count first-attempt and eventual outcomes separately. Disclose all missing cases and infrastructure failures. Multiple attempts are not independent trials. If the harness itself breaks, stop and document the repair before resuming. No push, submission or real flight.
