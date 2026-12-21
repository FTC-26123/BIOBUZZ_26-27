# Advanced control experiments

Base: PR #36, turret-test-tune (2d54f1bc4e0a809b128fd8861246554735351416).

## What changed

- Fixed-elevation ballistic interception: bounded search and bisection find a positive flight time using relative position, inherited world-frame pivot velocity, launch elevation, remaining feeder-to-release delay, and gravity. Aim and flywheel speed use the same equivalent distance. Static calibration table corrects the ideal model. The offset pivot's rotational velocity is included; drag, spin, and barrel tangential velocity are not modeled.
- Confidence-weighted target corrections: count, tag-centre spread, frame age and angular rate weight the existing latency-aligned vision observations; large jumps and Hive-motion checks remain. It is a heuristic weight, not a Kalman covariance or probability.
- Bounded feeder-synchronized pulse: extra duty peaks near measured contact delay, expires quickly and stops on overspeed, gate closure, or PID reset. The existing feedback, feed gates and power caps remain.
- Gain scheduling: optional smooth reduction of calibrated turret P gain near the target; does not overwrite tuning values.
- Adaptive autonomous time budget: conservative route and shot duration estimates learned within a run, extra decision reserve for garden/other-cell routes, and a cap on affordable shots from the lowered side. Existing routes, stop deadlines, and parking priority remain.
- Opt-in bounded 20 Hz CSV logger and standalone checks/analysis. The logger stores data in RAM and flushes after outputs stop, to `/sdcard/FIRST/control-logs`. Estimated shot counts are not actual scored balls.

All five experimental algorithms and logging default OFF. The three ablation controls (camera latency compensation, odometry fallback, turret rate feedforward) default ON; turn them OFF only for supervised controlled trials, then restore ON. The legacy fixed-speed lead remains when the intercept has no geometry. When an intercept is requested but has no feasible calibrated speed (including outside the measured table, missing stable tuning, or locked speed), feeding is inhibited. The expected release delay decreases during feeding; the target is expressed relative to chassis heading predicted at actuator latency, not the later ball exit. Existing settings and hardware safety guards are not replaced.

## Before enabling

1. Verify physical zero, saved turret travel limits (the robot's real limits, not the source defaults), gear ratio and run the turret and shooter tuning tools. Confirm feeder and camera orientation.
2. Set the measured launch angle, pivot-to-exit horizontal offset, exit height and ticks/s-per-in/s scale. Make a real shot table at multiple distances. The solver assumes calibrated stationary physics remains approximately valid in motion.
3. Measure feeder opening to wheel contact and ball release from slow-motion video, then set the contact and release delays. Begin with small extra duty (0.03–0.06).
4. Enable CSV log in Robot Settings > Control experiments; enable only one experiment at a time. Clear the test area and never run unverified logic in competition.
5. Run desktop pure-Java checks: `powershell -File tools/control/check-control.ps1` (Java JDK on PATH). Run the existing project-specific checks and Android Gradle build on the team's computer before deploying.

## Matched trials

Keep ball type, floor, starting pose, robot build and battery range comparable. Alternate baseline/improved order to reduce battery and learning bias. Repeat at least 20 trials per non-shot condition, or 50+ independently observed attempts for shooting. Save the baseline and experimental logs separately.

| Test | Baseline | Improvement | Measure |
|---|---|---|---|
| Tracking | turret rate feedforward off | on | angular error, overshoot, settle time |
| Camera motion | latency compensation off | on | tracking error at matched turning rates |
| AprilTag occlusion | odometry fallback off | on | error, reacquisition time |
| Vision geometry | weighting off | on | error under partial visibility and at distance |
| Moving shots | Ballistic intercept off | on | makes/attempts separately at each speed/direction |
| Feed recovery | predictive recovery off | on | recovery time, overspeed and makes |
| Gain schedule | scheduling off | on | settling time / error at several move sizes |
| Autonomous | adaptive budget off | on | score, park rate/time, unfinished volleys |

After the trial copy logs off the Control Hub. Example: `python tools/control/analyze_control.py baseline.csv improved.csv`. Use independent video/observer measurements to record scoring; the script only measures encoder/pose telemetry and estimated shot events. Report sample sizes, errors, failure rates, and any negative results. Logs alone cannot establish an award outcome.

## Scope and limitations

The desktop tests check mathematics and bounded algorithms, not real-world safety, calibration, mechanical design or competition performance. Confidence weighting is not a full state estimator; predictive pulse timing cannot detect the physical contact directly; the auto budget only chooses among existing routes, not unrestricted obstacle avoidance. The new algorithms require tuning and should not all be enabled at once.
