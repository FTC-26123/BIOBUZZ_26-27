package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Locale;

/**
 * Turret auto-tune (pure Java, tested in tools/turret on random simulated turrets with noise, encoder steps, cable
 * pull and uneven loop times). Degrees; positive power = positive angle. The caller sends the returned power through
 * the usual voltage scaling and limit guard. About a minute; needs 100 degrees of room each side.
 *
 * <ol>
 *   <li><b>Breakaway</b> (kS start): power ramps up slowly each way until the turret has really moved 1 degree.</li>
 *   <li><b>Friction while moving + kV</b>: 10 runs at 5 powers, both directions, each until the speed is steady
 *       (measured from the encoder over 0.1 s, not the noisy speed reading). A straight line through
 *       (speed, power) gives kS (where it crosses 0) and kV (its slope).</li>
 *   <li><b>kP</b> (with a default damping, because friction compensation removes the turret's own damping):
 *       big (40 deg) and small (8 deg) steps out and back for each kP on a grid, then two in-between
 *       values around the best. Score = total time to settle within 1 degree; any overshoot past the allowance or a
 *       step that never settles disqualifies it.</li>
 *   <li><b>kD</b>: stronger kP with several amounts of damping; kept only if it scores better.</li>
 *   <li><b>Verify</b>: the chosen gains do the steps again; if they fail, kP and kD are backed off 25% and checked
 *       again (up to 3 times).</li>
 * </ol>
 */
public final class TurretAutoTune {
    public enum Phase { BREAKAWAY, CHARACTERIZE, KP, KD, VERIFY, DONE, FAILED }

    private static final double NEEDED_ROOM_DEG = 100, PAUSE_SEC = 0.35, MAX_TUNE_SEC = 150;
    private double tuneStart;
    // Breakaway
    private static final double RAMP_PER_SEC = 0.1, MOVED_DEG = 1, MAX_BREAKAWAY = 0.6;
    // Characterize
    private static final double[] LEVEL_ABOVE_BREAKAWAY = {0.05, 0.1, 0.16, 0.23, 0.3};
    private static final double WINDOW_SEC = 0.1, MIN_RUN_SEC = 0.25, MAX_RUN_SEC = 1.2, MAX_RUN_DEG = 90,
            STEADY_FRACTION = 0.04, MIN_FIT = 0.95;
    // Step tests
    private static final double[] KP_GRID = {0.003, 0.0045, 0.0065, 0.0095, 0.014, 0.02, 0.029, 0.042, 0.06, 0.087};
    /** kD / kP (seconds). kP is searched with the default; then stronger kP with each ratio is tried. */
    private static final double KD_DEFAULT_RATIO = 0.025;
    private static final double[] KD_RATIO = {0.012, 0.025, 0.05, 0.08};
    private static final double[] STEPS = {40, 0, 8, 0};
    private static final double SETTLE_BAND_DEG = 1, SETTLE_HOLD_SEC = 0.25, STEP_TIMEOUT_SEC = 2.0;

    /** Results. kStatic = breakaway (kS start), kS = friction while moving. */
    public double kStatic = Double.NaN, kS = Double.NaN, kV = Double.NaN, kP = Double.NaN, kD = 0;
    public double fitQuality = Double.NaN, settleSec = Double.NaN;

    private Phase phase = Phase.BREAKAWAY;
    private String message = "Measuring breakaway friction...";
    private double phaseStart, lastNow = Double.NaN, startAngle;
    private boolean pausing;
    private int direction;   // breakaway / characterize: +1 or -1
    private double rampStartAngle, breakawayUp;
    // Characterize
    private int run;
    private double runStartAngle, windowStart, windowAngle, lastWindowSpeed = Double.NaN, steadySpeed;
    private double sumX, sumY, sumXX, sumXY, sumYY;
    private int points;
    // Step tests
    private final TurretPid pid = new TurretPid();
    private final TurretPid.Gains gains = new TurretPid.Gains();
    private double[] candidates = KP_GRID;
    private double[] candidateKd;
    private int tryIndex, badInARow, stepIndex, bestIndex = -1, verifyTries;
    private double stepTarget, stepFrom, overshoot, settledSince = Double.NaN, totalSettle;
    private boolean stepFailed, refined, relaxed;
    private double bestScore = Double.POSITIVE_INFINITY, penalty;
    /** Best gains by penalty even if none passed the strict check (used for a very sticky turret). */
    private double fallbackKp = Double.NaN, fallbackKd, fallbackPenalty = Double.POSITIVE_INFINITY;

    private final StringBuilder log = new StringBuilder();

    /** One line per tried gain set: what happened (shown on the Driver Station after a FAIL). */
    public String trialLog() { return log.toString(); }

    public Phase phase() { return phase; }

    public String message() { return message; }

    public boolean running() { return phase != Phase.DONE && phase != Phase.FAILED; }

    /** True while pushing without moving on purpose (breakaway ramp): the fault check must not count it. */
    public boolean rampingForKs() { return phase == Phase.BREAKAWAY && !pausing; }

    public boolean start(double angleDeg, double minDeg, double maxDeg, double now) {
        if (!Double.isFinite(angleDeg) || maxDeg - angleDeg < NEEDED_ROOM_DEG || angleDeg - minDeg < NEEDED_ROOM_DEG) {
            phase = Phase.FAILED;
            message = "Needs 100 deg of room each side: turn the turret near the middle of its travel first";
            return false;
        }
        startAngle = angleDeg;
        tuneStart = now;
        phase = Phase.BREAKAWAY;
        direction = 1;
        phaseStart = now;
        rampStartAngle = angleDeg;
        pausing = false;
        return true;
    }

    /** Cancel without publishing incomplete gains. The caller stops the motor. */
    public void abort(String reason) { fail(reason); }

    /** @return power for this loop (legacy ideal normalized-voltage simulation). */
    public double update(double angleDeg, double speedDegPerSec, double now) {
        return update(angleDeg, speedDegPerSec, now, Double.NaN, 1.0);
    }

    /**
     * @param deliveredNominal previous applied PWM multiplied by measured battery / 12;
     *                         NaN only for the ideal-power simulation overload
     * @param maxPidPower same normalized power ceiling as the match PID
     * @return requested nominal 12 V power for this loop
     */
    public double update(double angleDeg, double speedDegPerSec, double now,
                         double deliveredNominal, double maxPidPower) {
        double dt = Double.isFinite(lastNow) ? now - lastNow : 0;
        lastNow = now;
        if (!Double.isFinite(angleDeg)) return fail("Lost the turret angle");
        if (now - tuneStart > MAX_TUNE_SEC) return fail("Took too long: the turret never settled (check for wobble)");
        if (pausing) {
            // Wait until the turret is really still (it may coast), then at least PAUSE_SEC.
            if (Math.abs(angleDeg - pauseAngle) > 0.3) {
                pauseAngle = angleDeg;
                phaseStart = now;
            }
            if (now - phaseStart < PAUSE_SEC) return 0;
            pausing = false;
            phaseStart = now;
            rampStartAngle = runStartAngle = windowAngle = angleDeg;
            windowStart = now;
            lastWindowSpeed = Double.NaN;
            stepFrom = angleDeg;
        }
        switch (phase) {
            case BREAKAWAY: return breakaway(angleDeg, now, deliveredNominal);
            case CHARACTERIZE: return characterize(angleDeg, now, deliveredNominal);
            case KP:
            case KD:
            case VERIFY: return TurretMath.clamp(stepTest(angleDeg, speedDegPerSec, now, dt),
                    -Math.abs(maxPidPower), Math.abs(maxPidPower));
            default: return 0;
        }
    }

    private void pause(double now) {
        pausing = true;
        phaseStart = now;
        pauseAngle = Double.NaN;
    }

    private double pauseAngle = Double.NaN;

    // ------------------------------------------------------------------ 1. breakaway
    private double breakaway(double angle, double now, double deliveredNominal) {
        double power = RAMP_PER_SEC * (now - phaseStart);
        if (power > MAX_BREAKAWAY) return fail("Turret did not move even at 0.6 power: check it turns freely");
        if (Math.abs(angle - rampStartAngle) < MOVED_DEG) return direction * power;
        // The previous command caused this encoder motion. Use delivered motor voltage, when available.
        double measured = Double.isFinite(deliveredNominal) ? Math.abs(deliveredNominal) : power;
        if (direction > 0) {
            breakawayUp = measured;
            direction = -1;
        } else {
            kStatic = (breakawayUp + measured) / 2;
            run = 0;
            direction = 1;
            phase = Phase.CHARACTERIZE;
            message = String.format(Locale.US, "Breakaway %.3f. Measuring friction and kV (10 runs)...", kStatic);
        }
        pause(now);
        return 0;
    }

    // ------------------------------------------------------------------ 2. friction while moving + kV
    private double runPower() {
        double level = LEVEL_ABOVE_BREAKAWAY[run / 2];
        double p = Math.min(0.85, kStatic + level);
        return (run % 2 == 0 ? 1 : -1) * p;
    }

    private double characterize(double angle, double now, double deliveredNominal) {
        double power = runPower();
        double t = now - phaseStart;
        boolean steady = false;
        if (now - windowStart >= WINDOW_SEC) {
            double windowSpeed = Math.abs(angle - windowAngle) / (now - windowStart);
            if (t >= MIN_RUN_SEC && Double.isFinite(lastWindowSpeed)
                    && Math.abs(windowSpeed - lastWindowSpeed) <= Math.max(3, STEADY_FRACTION * windowSpeed)) {
                steady = true;
                steadySpeed = (windowSpeed + lastWindowSpeed) / 2;
            }
            lastWindowSpeed = windowSpeed;
            windowStart = now;
            windowAngle = angle;
        }
        boolean outOfRoom = Math.abs(angle - runStartAngle) >= MAX_RUN_DEG;
        if (!steady && !outOfRoom && t < MAX_RUN_SEC) return power;
        // Saturation or a travel guard can reduce the command. Discard materially clipped samples rather
        // than attributing low speed to friction (which would corrupt kS/kV).
        boolean delivered = !Double.isFinite(deliveredNominal) || Math.abs(deliveredNominal - power) <= 0.025;
        if (steady && delivered) {
            double x = steadySpeed, y = Double.isFinite(deliveredNominal) ? Math.abs(deliveredNominal) : Math.abs(power);
            sumX += x;
            sumY += y;
            sumXX += x * x;
            sumXY += x * y;
            sumYY += y * y;
            points++;
        }
        run++;
        if (run < 2 * LEVEL_ABOVE_BREAKAWAY.length) {
            pause(now);
            return 0;
        }
        return finishFit(now);
    }

    private double finishFit(double now) {
        if (points < 4) return fail("Too few steady runs (" + points + "): check the turret turns smoothly");
        double den = points * sumXX - sumX * sumX;
        double spread = points * sumYY - sumY * sumY;
        if (den <= 0 || spread <= 0) return fail("Could not fit friction and kV");
        kV = (points * sumXY - sumX * sumY) / den;
        kS = (sumY - kV * sumX) / points;
        double r = (points * sumXY - sumX * sumY) / Math.sqrt(den * spread);
        fitQuality = r * r;
        if (kV <= 0 || fitQuality < MIN_FIT) {
            return fail(String.format(Locale.US, "Friction is uneven (fit %.2f): check for binding or a rubbing cable",
                    fitQuality));
        }
        kS = Math.max(0, Math.min(kS, kStatic));   // moving friction is never more than breakaway
        phase = Phase.KP;
        candidates = KP_GRID;
        tryIndex = 0;
        badInARow = 0;
        bestIndex = -1;
        bestScore = Double.POSITIVE_INFINITY;
        refined = false;
        message = String.format(Locale.US, "kS %.3f, kV %.5f (fit %.3f). Trying kP...", kS, kV, fitQuality);
        beginTrial(now);
        return 0;
    }

    // ------------------------------------------------------------------ 3-5. step tests
    private void beginTrial(double now) {
        gains.kS = kS;
        gains.kStatic = kStatic;
        gains.kV = kV;
        gains.kI = 0;
        gains.toleranceDeg = 0.5;
        if (phase == Phase.KP) {
            gains.kP = candidates[tryIndex];
            gains.kD = gains.kP * KD_DEFAULT_RATIO;   // friction compensation removes natural damping
        } else if (phase == Phase.KD) {
            gains.kP = candidates[tryIndex];
            gains.kD = candidateKd[tryIndex];
        } else {
            gains.kP = kP;
            gains.kD = kD;
        }
        pid.reset();
        stepIndex = 0;
        totalSettle = 0;
        penalty = 0;
        stepFailed = false;
        beginStep(now);
    }

    private void beginStep(double now) {
        stepTarget = startAngle + STEPS[stepIndex];
        phaseStart = now;
        overshoot = 0;
        settledSince = Double.NaN;
        stepFrom = Double.NaN;
    }

    private double stepTest(double angle, double speed, double now, double dt) {
        if (!Double.isFinite(stepFrom)) stepFrom = angle;
        double t = now - phaseStart;
        double error = stepTarget - angle;
        double size = Math.abs(stepTarget - stepFrom);
        double past = stepTarget >= stepFrom ? angle - stepTarget : stepTarget - angle;
        overshoot = Math.max(overshoot, past);
        if (Math.abs(error) <= SETTLE_BAND_DEG) {
            if (Double.isNaN(settledSince)) settledSince = now;
        } else {
            settledSince = Double.NaN;
        }
        boolean settled = !Double.isNaN(settledSince) && now - settledSince >= SETTLE_HOLD_SEC;
        if (settled || t > STEP_TIMEOUT_SEC) {
            double allowance = Math.max(1.0, 0.04 * size);
            if (!settled || overshoot > allowance) {
                stepFailed = true;
                log.append(String.format(Locale.US, "kP %.4f kD %.5f: %.0f deg step %s%n", gains.kP, gains.kD, size,
                        !settled ? String.format(Locale.US, "never settled (off by %.1f deg)", error)
                                : String.format(Locale.US, "overshot %.1f deg", overshoot)));
            }
            totalSettle += settled ? settledSince - phaseStart : STEP_TIMEOUT_SEC;
            penalty += (settled ? settledSince - phaseStart : STEP_TIMEOUT_SEC)
                    + 0.5 * Math.max(0, overshoot - allowance) + (settled ? 0 : 0.2 * Math.abs(error));
            stepIndex++;
            if (stepIndex < STEPS.length && !stepFailed) {
                beginStep(now);
            } else {
                penalty += (STEPS.length - stepIndex) * STEP_TIMEOUT_SEC;   // steps skipped after a failure
                judge(now);
            }
            return 0;
        }
        return pid.update(error, speed, 0, dt, gains);
    }

    private void judge(double now) {
        boolean good = !stepFailed;
        if (phase == Phase.VERIFY) {
            if (good || relaxed) {
                settleSec = totalSettle / STEPS.length;
                phase = Phase.DONE;
                message = String.format(Locale.US,
                        "DONE: kS %.3f (start %.3f)  kV %.5f  kP %.4f  kD %.5f | settles in %.2f s per step%s",
                        kS, kStatic, kV, kP, kD, settleSec, good ? ""
                                : " | NOTE: sticky turret, it cannot always stop within 1 deg (check for binding)");
                return;
            }
            if (++verifyTries > 3) {
                relaxed = true;   // keep the best it found, with a warning, rather than nothing
                kP = fallbackOr(kP);
                kD = Double.isNaN(fallbackKp) ? kD : fallbackKd;
                beginTrial(now);
                return;
            }
            kP *= 0.75;
            kD *= 0.75;
            message = String.format(Locale.US, "Final check failed: backing off to kP %.4f...", kP);
            beginTrial(now);
            return;
        }
        if (good && totalSettle < bestScore) {
            bestScore = totalSettle;
            kP = gains.kP;
            kD = gains.kD;
            if (phase == Phase.KP) bestIndex = tryIndex;
        }
        if (penalty < fallbackPenalty) {
            fallbackPenalty = penalty;
            fallbackKp = gains.kP;
            fallbackKd = gains.kD;
        }
        tryIndex++;
        if (phase == Phase.KP) {
            badInARow = good ? 0 : (bestIndex < 0 ? 0 : badInARow + 1);
            if (tryIndex < candidates.length && badInARow < 2) {
                beginTrial(now);
                return;
            }
            if (Double.isNaN(kP)) {
                if (Double.isNaN(fallbackKp)) {
                    fail("No kP worked at all: check for slop or binding in the turret");
                    return;
                }
                relaxed = true;   // nothing passed the strict check: carry on with the closest one
                kP = fallbackKp;
                kD = fallbackKd;
                message = String.format(Locale.US, "Sticky turret: best kP %.4f does not always stop within 1 deg", kP);
            }
            if (!refined) {
                refine(now);
                return;
            }
            startKd(now);
            return;
        }
        if (tryIndex < candidates.length) {
            beginTrial(now);
            return;
        }
        phase = Phase.VERIFY;
        verifyTries = 0;
        message = String.format(Locale.US, "Checking kP %.4f kD %.5f...", kP, kD);
        beginTrial(now);
    }

    /** Two in-between kP values around the best one on the grid. */
    private void refine(double now) {
        refined = true;
        double best = kP;
        int i = indexOf(KP_GRID, best);
        double lower = i > 0 ? Math.sqrt(KP_GRID[i - 1] * best) : best * 0.85;
        double upper = i >= 0 && i < KP_GRID.length - 1 ? Math.sqrt(KP_GRID[i + 1] * best) : best * 1.15;
        candidates = new double[] {lower, upper};
        tryIndex = 0;
        badInARow = 0;
        message = String.format(Locale.US, "Best kP so far %.4f. Refining...", best);
        beginTrial(now);
    }

    private void startKd(double now) {
        double base = kP;
        candidates = new double[KD_RATIO.length * 2];
        candidateKd = new double[candidates.length];
        for (int i = 0; i < KD_RATIO.length; i++) {
            candidates[2 * i] = base * 1.3;
            candidateKd[2 * i] = base * 1.3 * KD_RATIO[i];
            candidates[2 * i + 1] = base * 1.7;
            candidateKd[2 * i + 1] = base * 1.7 * KD_RATIO[i];
        }
        tryIndex = 0;
        phase = Phase.KD;
        message = String.format(Locale.US, "kP %.4f. Trying stronger kP with damping...", base);
        beginTrial(now);
    }

    private double fallbackOr(double value) { return Double.isNaN(fallbackKp) ? value : fallbackKp; }

    private static int indexOf(double[] values, double v) {
        for (int i = 0; i < values.length; i++) if (values[i] == v) return i;
        return -1;
    }

    private double fail(String why) {
        phase = Phase.FAILED;
        message = "FAILED: " + why;
        return 0;
    }
}
