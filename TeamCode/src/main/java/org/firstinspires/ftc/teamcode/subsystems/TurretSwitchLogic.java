package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Locale;

/**
 * Homing and calibration with the two optional limit switches (pure Java, tested in tools/turret).
 * Angles in degrees, positive = counter-clockwise; positive power turns counter-clockwise.
 *
 * <p>Each loop: {@link #step} with the angle, speed and switch states. When {@link #busy()} it returns the power to
 * send straight to the motor (it deliberately runs past the software limits to reach a switch; the pressed switch
 * itself blocks further power). It reports a fresh zero through {@link #zeroAtDeg()} and the calibration result
 * through {@link #calibrated()}.
 */
public final class TurretSwitchLogic {
    public enum Job { NONE, HOME_CW, HOME_CCW, CAL_CW, CAL_CCW, CAL_RETURN }

    public static final double SLOW_WITHIN_DEG = 40, PAST_EXPECTED_DEG = 25, HOME_TIMEOUT_SEC = 12,
            CAL_TIMEOUT_SEC = 40, STALL_SEC = 0.5, STALL_DEG_PER_SEC = 2, RETURN_TOLERANCE_DEG = 3,
            LIMIT_SAFETY_DEG = 5;

    private Job job = Job.NONE;
    private double jobStart, stallSince = Double.NaN, timeout;
    private String message = "";
    private double zeroAtDeg = Double.NaN;
    private boolean calibratedNow;
    /** Calibration results (degrees): where each switch clicked, and the limits set from them. */
    public double cwSwitchDeg = Double.NaN, ccwSwitchDeg = Double.NaN, leftLimitDeg = Double.NaN,
            rightLimitDeg = Double.NaN;

    public boolean busy() { return job != Job.NONE; }

    public Job job() { return job; }

    public String message() { return message; }

    /** Degrees the turret is at right now if a switch just gave a zero this step, else NaN. */
    public double zeroAtDeg() { return zeroAtDeg; }

    /** True on the step a calibration finished measuring both switches. */
    public boolean calibrated() { return calibratedNow; }

    public void cancel() { job = Job.NONE; }

    public void setMessage(String text) { message = text; }

    /** Home to the CCW switch when {@code towardCcw}, else the CW one. */
    public void startHoming(boolean towardCcw, double now) {
        start(towardCcw ? Job.HOME_CCW : Job.HOME_CW, HOME_TIMEOUT_SEC, now);
        message = "Homing to the " + (towardCcw ? "counter-clockwise" : "clockwise") + " switch";
    }

    public void startCalibration(double now) {
        start(Job.CAL_CW, CAL_TIMEOUT_SEC, now);
        message = "Calibrating: going to the clockwise switch...";
    }

    private void start(Job next, double timeoutSec, double now) {
        job = next;
        jobStart = now;
        timeout = timeoutSec;
        stallSince = Double.NaN;
    }

    /**
     * @param angleDeg        current angle (the zero may be a rough INIT zero)
     * @param lastPower       power sent last step (for stall detection)
     * @param cwSwitchSetting / ccwSwitchSetting saved switch angles (for homing)
     * @param maxLimitDeg     furthest the calibration may go looking for a switch
     * @return power to send this step (only meaningful while busy)
     */
    public double step(double angleDeg, double speedDegPerSec, boolean cw, boolean ccw, double now, double lastPower,
                       double cwSwitchSetting, double ccwSwitchSetting, double slowPower, double fastPower,
                       double maxLimitDeg) {
        zeroAtDeg = Double.NaN;
        calibratedNow = false;
        if (job == Job.NONE) return 0;

        boolean pushing = job != Job.CAL_RETURN && Math.abs(lastPower) > 0
                && Math.abs(speedDegPerSec) < STALL_DEG_PER_SEC;
        if (!pushing) stallSince = Double.NaN;
        else if (Double.isNaN(stallSince)) stallSince = now;
        boolean stalled = !Double.isNaN(stallSince) && now - stallSince > STALL_SEC && now - jobStart > STALL_SEC;
        if (now - jobStart > timeout || pastExpected(angleDeg, cwSwitchSetting, ccwSwitchSetting, maxLimitDeg)
                || stalled) {
            if (job == Job.CAL_RETURN) {
                message = "Calibrated. Saved limits are just inside both switches.";
            } else if (job == Job.HOME_CW || job == Job.HOME_CCW) {
                message = "Switch not reached (missed, unplugged or turret stalled): stopped, using the INIT zero.";
            } else {
                message = "Switch not reached (missed, unplugged, or stalled: raise Home slow power): "
                        + "calibration stopped.";
            }
            job = Job.NONE;
            return 0;
        }

        switch (job) {
            case HOME_CW:
            case HOME_CCW: {
                boolean toCcw = job == Job.HOME_CCW;
                if (toCcw ? ccw : cw) {
                    zeroAtDeg = toCcw ? ccwSwitchSetting : cwSwitchSetting;
                    job = Job.NONE;
                    message = "Zeroed on the " + (toCcw ? "counter-clockwise" : "clockwise") + " switch";
                    return 0;
                }
                double expected = toCcw ? ccwSwitchSetting : cwSwitchSetting;
                boolean far = Double.isFinite(angleDeg) && Math.abs(expected - angleDeg) > SLOW_WITHIN_DEG;
                double power = far ? fastPower : slowPower;
                return toCcw ? power : -power;
            }
            case CAL_CW:
                if (cw) {
                    cwSwitchDeg = angleDeg;
                    start(Job.CAL_CCW, CAL_TIMEOUT_SEC, now);
                    message = String.format(Locale.US,
                            "Clockwise switch at %.1f deg. Going to the counter-clockwise switch...", angleDeg);
                    return 0;
                }
                return -slowPower;
            case CAL_CCW:
                if (ccw) {
                    ccwSwitchDeg = angleDeg;
                    leftLimitDeg = Math.min(maxLimitDeg, Math.max(5, ccwSwitchDeg - LIMIT_SAFETY_DEG));
                    rightLimitDeg = Math.min(maxLimitDeg, Math.max(5, -cwSwitchDeg - LIMIT_SAFETY_DEG));
                    calibratedNow = true;
                    zeroAtDeg = ccwSwitchDeg;
                    start(Job.CAL_RETURN, HOME_TIMEOUT_SEC, now);
                    message = String.format(Locale.US,
                            "Switches at %.1f / %.1f deg (span %.0f), limits %.0f / %.0f. Coming back to forward...",
                            cwSwitchDeg, ccwSwitchDeg, ccwSwitchDeg - cwSwitchDeg, leftLimitDeg, rightLimitDeg);
                    return 0;
                }
                return slowPower;
            case CAL_RETURN:
                if (Math.abs(angleDeg) <= RETURN_TOLERANCE_DEG) {
                    job = Job.NONE;
                    message = "Calibrated. Saved limits are just inside both switches.";
                    return 0;
                }
                return Math.copySign(Math.max(0.6 * slowPower, Math.min(fastPower, Math.abs(angleDeg) * 0.01)),
                        -angleDeg);
            default:
                return 0;
        }
    }

    /** Homing / calibration run past the software limits: stop well past where the switch should have been. */
    private boolean pastExpected(double angle, double cwSetting, double ccwSetting, double maxLimitDeg) {
        if (!Double.isFinite(angle)) return false;
        switch (job) {
            case HOME_CW: return angle < cwSetting - PAST_EXPECTED_DEG;
            case HOME_CCW: return angle > ccwSetting + PAST_EXPECTED_DEG;
            case CAL_CW: return angle < -(maxLimitDeg + 10);
            case CAL_CCW: return angle > maxLimitDeg + 10;
            default: return false;
        }
    }
}
