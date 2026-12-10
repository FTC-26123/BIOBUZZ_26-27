package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Locale;

/**
 * Turret auto-tune (pure Java, tested in tools/turret against a simulated turret). Degrees; positive power =
 * positive angle. The caller sends the returned power through the same voltage scaling and limit guard as always.
 *
 * <ol>
 *   <li>kS: power ramps up slowly each way until the turret starts to turn.</li>
 *   <li>kV: four short runs at two powers, alternating directions so it stays near where it started.</li>
 *   <li>kP: 40 degree steps out and back with growing kP; keeps the fastest that settles without overshooting.</li>
 *   <li>kD: tries a 50% higher kP with some damping; keeps it only if it settles faster.</li>
 * </ol>
 * Needs about 60 degrees of room each side of where it starts.
 */
public final class TurretAutoTune {
    public enum Phase { KS_UP, KS_DOWN, KV, KP, KD, DONE, FAILED }

    private static final double RAMP_PER_SEC = 0.2, MOVING_DEG_PER_SEC = 8, MAX_KS_POWER = 0.5, PAUSE_SEC = 0.4;
    private static final double[] KV_POWERS = {0.3, -0.3, 0.45, -0.45};
    private static final double KV_RUN_SEC = 0.6, KV_AVERAGE_FROM_SEC = 0.3;
    private static final double[] KP_TRIES = {0.004, 0.006, 0.009, 0.013, 0.018, 0.025, 0.035, 0.05, 0.07};
    private static final double[] KD_TRIES = {0.0005, 0.001, 0.002, 0.004};
    private static final double STEP_DEG = 40, SETTLE_BAND_DEG = 1, SETTLE_HOLD_SEC = 0.25, STEP_TIMEOUT_SEC = 2.5,
            MAX_OVERSHOOT_DEG = 1.5, NEEDED_ROOM_DEG = 60;

    public double kS = Double.NaN, kV = Double.NaN, kP = Double.NaN, kD = 0;
    private Phase phase = Phase.KS_UP;
    private String message = "Measuring kS (starts turning)...";
    private double phaseStart, lastNow = Double.NaN, startAngle;
    private boolean pausing;
    private double ksUp;
    // kV runs
    private int run;
    private double speedSum, powerSum;
    private int samples;
    private double fitVV, fitVP;
    // step tests
    private final TurretPid pid = new TurretPid();
    private final TurretPid.Gains gains = new TurretPid.Gains();
    private int tryIndex, badInARow, stepIndex;
    private double stepTarget, overshoot, settledSince = Double.NaN, totalSettle;
    private boolean stepFailed;
    private double bestSettle = Double.POSITIVE_INFINITY;

    public Phase phase() { return phase; }

    public String message() { return message; }

    public boolean running() { return phase != Phase.DONE && phase != Phase.FAILED; }

    /** True while the turret is deliberately pushed without moving yet (kS ramp): safety should not count it. */
    public boolean rampingForKs() { return (phase == Phase.KS_UP || phase == Phase.KS_DOWN) && !pausing; }

    /** Call once at the start with the current angle and the limits. */
    public boolean start(double angleDeg, double minDeg, double maxDeg, double now) {
        if (!Double.isFinite(angleDeg) || maxDeg - angleDeg < NEEDED_ROOM_DEG || angleDeg - minDeg < NEEDED_ROOM_DEG) {
            phase = Phase.FAILED;
            message = "Needs 60 deg of room each side: turn the turret near the middle of its travel first";
            return false;
        }
        startAngle = angleDeg;
        phase = Phase.KS_UP;
        phaseStart = now;
        pausing = false;
        return true;
    }

    /** @return power for this loop. */
    public double update(double angleDeg, double speedDegPerSec, double now) {
        double dt = Double.isFinite(lastNow) ? now - lastNow : 0;
        lastNow = now;
        double t = now - phaseStart;
        switch (phase) {
            case KS_UP:
            case KS_DOWN: {
                boolean up = phase == Phase.KS_UP;
                if (pausing) {
                    if (t < PAUSE_SEC) return 0;
                    pausing = false;
                    phaseStart = now;
                    return 0;
                }
                double power = RAMP_PER_SEC * t;
                if (power > MAX_KS_POWER) return fail("Turret did not move even at 0.5 power: check it is free");
                if (Math.abs(speedDegPerSec) > MOVING_DEG_PER_SEC) {
                    if (up) {
                        ksUp = power;
                        next(Phase.KS_DOWN, now);
                    } else {
                        kS = 0.9 * (ksUp + power) / 2;
                        run = 0;
                        beginKvRun(now);
                        phase = Phase.KV;
                        message = String.format(Locale.US, "kS = %.3f. Measuring kV...", kS);
                    }
                    pausing = true;
                    return 0;
                }
                return up ? power : -power;
            }
            case KV: {
                if (pausing) {
                    if (t < PAUSE_SEC) return 0;
                    pausing = false;
                    phaseStart = now;
                    t = 0;
                }
                double power = KV_POWERS[run];
                if (t >= KV_AVERAGE_FROM_SEC) {
                    speedSum += Math.abs(speedDegPerSec);
                    powerSum += Math.abs(power);
                    samples++;
                }
                if (t < KV_RUN_SEC) return power;
                if (samples > 0) {
                    double v = speedSum / samples, p = powerSum / samples - kS;
                    if (v > 5) {
                        fitVV += v * v;
                        fitVP += v * p;
                    }
                }
                run++;
                if (run < KV_POWERS.length) {
                    beginKvRun(now);
                    pausing = true;
                    return 0;
                }
                if (fitVV <= 0 || fitVP <= 0) return fail("Could not measure kV: the turret barely moved");
                kV = fitVP / fitVV;
                tryIndex = 0;
                badInARow = 0;
                bestSettle = Double.POSITIVE_INFINITY;
                kP = Double.NaN;
                phase = Phase.KP;
                beginTrial(now);
                message = String.format(Locale.US, "kV = %.5f. Trying kP values...", kV);
                return 0;
            }
            case KP:
            case KD:
                return stepTest(angleDeg, speedDegPerSec, now, dt);
            default:
                return 0;
        }
    }

    private void next(Phase p, double now) {
        phase = p;
        phaseStart = now;
    }

    private void beginKvRun(double now) {
        phaseStart = now;
        speedSum = powerSum = 0;
        samples = 0;
    }

    private void beginTrial(double now) {
        gains.kS = kS;
        gains.kV = kV;
        gains.kI = 0;
        if (phase == Phase.KP) {
            gains.kP = KP_TRIES[tryIndex];
            gains.kD = 0;
        } else {
            gains.kP = kP * 1.5;
            gains.kD = KD_TRIES[tryIndex];
        }
        gains.toleranceDeg = 0.5;
        pid.reset();
        stepIndex = 0;
        totalSettle = 0;
        stepFailed = false;
        beginStep(now);
    }

    private void beginStep(double now) {
        stepTarget = startAngle + (stepIndex == 0 ? STEP_DEG : 0);
        phaseStart = now;
        overshoot = 0;
        settledSince = Double.NaN;
    }

    private double stepTest(double angleDeg, double speedDegPerSec, double now, double dt) {
        double t = now - phaseStart;
        double error = stepTarget - angleDeg;
        boolean goingUp = stepIndex == 0;
        double past = goingUp ? angleDeg - stepTarget : stepTarget - angleDeg;
        overshoot = Math.max(overshoot, past);
        if (Math.abs(error) <= SETTLE_BAND_DEG) {
            if (Double.isNaN(settledSince)) settledSince = now;
        } else {
            settledSince = Double.NaN;
        }
        boolean settled = !Double.isNaN(settledSince) && now - settledSince >= SETTLE_HOLD_SEC;
        if (settled || t > STEP_TIMEOUT_SEC) {
            if (!settled || overshoot > MAX_OVERSHOOT_DEG) stepFailed = true;
            totalSettle += settled ? settledSince - phaseStart : STEP_TIMEOUT_SEC;
            stepIndex++;
            if (stepIndex < 2) {
                beginStep(now);
            } else {
                judge(now);
            }
            return 0;
        }
        return pid.update(error, speedDegPerSec, 0, dt, gains);
    }

    private void judge(double now) {
        boolean good = !stepFailed;
        double tried = phase == Phase.KP ? gains.kP : gains.kD;
        if (good && totalSettle < bestSettle) {
            bestSettle = totalSettle;
            if (phase == Phase.KP) kP = tried;
            else {
                kP = gains.kP;
                kD = tried;
            }
        }
        if (phase == Phase.KP) {
            badInARow = good ? 0 : (Double.isNaN(kP) ? 0 : badInARow + 1);
            tryIndex++;
            if (tryIndex < KP_TRIES.length && badInARow < 2) {
                beginTrial(now);
                message = String.format(Locale.US, "Trying kP %.3f...", KP_TRIES[tryIndex]);
                return;
            }
            if (Double.isNaN(kP)) {
                fail("No kP settled without overshooting: check for slop or binding in the turret");
                return;
            }
            phase = Phase.KD;
            tryIndex = 0;
            beginTrial(now);
            message = String.format(Locale.US, "kP = %.3f. Trying damping...", kP);
            return;
        }
        tryIndex++;
        if (tryIndex < KD_TRIES.length) {
            beginTrial(now);
            return;
        }
        phase = Phase.DONE;
        message = String.format(Locale.US, "DONE: kS %.3f  kV %.5f  kP %.3f  kD %.4f  (40 deg step settles in %.2f s)",
                kS, kV, kP, kD, bestSettle / 2);
    }

    private double fail(String why) {
        phase = Phase.FAILED;
        message = "FAILED: " + why;
        return 0;
    }
}
