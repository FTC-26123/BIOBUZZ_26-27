package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Pure turret travel math: which way round to go, and the power guard that keeps it inside its limits.
 * No FTC SDK code, so tools/turret/TurretChecks.java tests it on a laptop. Angles in radians unless named "Deg".
 */
public final class TurretMath {
    private TurretMath() { }

    /** Rough time to stop from speed with the motor braking: used to brake early before a limit. */
    public static final double STOP_TIME_SEC = 0.12;
    /** Smallest outward power allowed inside the slow zone, so it can still creep up to a limit. */
    public static final double MIN_CREEP_POWER = 0.06;
    /** Once a way round is chosen, the other way must be this much shorter to switch (no flip-flop). */
    public static final double STICKY_RAD = Math.toRadians(30);

    /** A healthy 12 V robot supply; reject missing, implausible or dangerously low readings for tuning. */
    public static boolean validBatteryVoltage(double volts) {
        return Double.isFinite(volts) && volts >= 9.0 && volts <= 14.5;
    }

    public static boolean batteryReadyForTune(double volts) {
        return validBatteryVoltage(volts) && volts >= 10.0;
    }

    /** Nominal 12 V duty to physical PWM duty; clamp to the motor controller's feasible range. */
    public static double voltageCompensatedPower(double nominal, double volts) {
        if (!Double.isFinite(nominal) || !validBatteryVoltage(volts)) return 0;
        return clamp(nominal * 12.0 / volts, -1, 1);
    }

    /** Convert delivered PWM duty back into equivalent 12 V duty for identification. */
    public static double nominalPower(double duty, double volts) {
        return Double.isFinite(duty) && validBatteryVoltage(volts) ? duty * volts / 12.0 : Double.NaN;
    }

    public static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    /**
     * The angle equal to {@code direction} (mod 360 degrees) inside [lo, hi] that is the shortest move from
     * {@code from}. If {@code previous} (the last target, NaN if none) is on the other way round, it is kept unless
     * the new way is clearly shorter, so a target near "directly behind" cannot make the turret swap back and forth.
     * If no matching angle fits (limits narrower than a full turn), the limit nearer to it (going round) is used.
     */
    public static double closestInTravel(double direction, double from, double previous, double lo, double hi) {
        if (!Double.isFinite(direction) || !Double.isFinite(from)) return clamp(from, lo, hi);
        double best = Double.NaN;
        for (int k = -3; k <= 3; k++) {
            double candidate = direction + k * 2 * Math.PI;
            if (candidate < lo || candidate > hi) continue;
            if (Double.isNaN(best) || Math.abs(candidate - from) < Math.abs(best - from)) best = candidate;
        }
        if (Double.isNaN(best)) {
            double toHi = Math.abs(wrap(direction - hi)), toLo = Math.abs(wrap(direction - lo));
            return toHi <= toLo ? hi : lo;
        }
        if (Double.isFinite(previous) && Math.abs(previous - best) > Math.PI) {
            for (int k = -3; k <= 3; k++) {
                double candidate = direction + k * 2 * Math.PI;
                if (candidate < lo || candidate > hi || Math.abs(candidate - previous) > Math.PI / 2) continue;
                if (Math.abs(candidate - from) < Math.abs(best - from) + STICKY_RAD) best = candidate;
            }
        }
        return best;
    }

    /** True if some angle equal to {@code direction} (mod 360) lies inside [lo, hi]; false = in the dead zone. */
    public static boolean reachable(double direction, double lo, double hi) {
        if (!Double.isFinite(direction)) return false;
        for (int k = -3; k <= 3; k++) {
            double candidate = direction + k * 2 * Math.PI;
            if (candidate >= lo && candidate <= hi) return true;
        }
        return false;
    }

    /** A target pushed past a limit becomes the same direction one turn back (290 -> -70 style), kept inside. */
    public static double wrapPastLimit(double angle, double lo, double hi) {
        if (angle > hi) angle -= 2 * Math.PI;
        if (angle < lo) angle += 2 * Math.PI;
        return clamp(angle, lo, hi);
    }

    /**
     * The last check before any power reaches the motor (degrees, positive power = positive angle):
     * no outward power at or past a limit; outward power fades to 0 across the last {@code slowZoneDeg};
     * outward power is cut early when moving outward too fast to stop in the room left.
     * Power back inward is never limited.
     */
    public static double guardPower(double power, double angleDeg, double speedDegPerSec, double minDeg,
                                    double maxDeg, double slowZoneDeg, double maxPower) {
        if (!Double.isFinite(power) || power == 0) return 0;
        if (!Double.isFinite(angleDeg)) return 0;
        double speed = Double.isFinite(speedDegPerSec) ? speedDegPerSec : 0;
        double room = power > 0 ? maxDeg - angleDeg : angleDeg - minDeg;
        double outwardSpeed = power > 0 ? speed : -speed;
        if (room <= 0 || Math.max(0, outwardSpeed) * STOP_TIME_SEC >= room) return 0;
        if (slowZoneDeg > 0 && room < slowZoneDeg) {
            double cap = Math.max(MIN_CREEP_POWER, Math.abs(maxPower) * room / slowZoneDeg);
            return Math.copySign(Math.min(Math.abs(power), cap), power);
        }
        return power;
    }

    /** Limit setting (degrees, either sign) to the range the code accepts. */
    public static double clampLimit(double limitDeg, double maxLimitDeg) {
        return Double.isFinite(limitDeg) ? Math.max(5, Math.min(maxLimitDeg, Math.abs(limitDeg))) : 5;
    }

    public static double clamp(double value, double lo, double hi) {
        return Math.max(lo, Math.min(hi, value));
    }
}
