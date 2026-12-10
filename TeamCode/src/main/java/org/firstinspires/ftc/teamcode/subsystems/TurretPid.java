package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Turret position controller (pure Java, tested in tools/turret). In degrees:
 * <pre>
 * power = kS x sign(error)            (friction, only outside the tolerance; kStatic instead while stopped)
 *       + kV x targetRate             (feedforward: keeps up with a moving target, e.g. the robot turning)
 *       + kP x error
 *       + kI x sum(error)             (only inside the I zone)
 *       + kD x (targetRate - speed)   (damping on the speed error, so a target jump gives no kick)
 * </pre>
 * The caller scales for battery voltage, clamps to max power and applies the limit guard.
 */
public final class TurretPid {
    /** Gains and options, read every update so changes in Robot Settings apply at once. */
    public static final class Gains {
        public double kP, kI, kD, kS, kV, toleranceDeg = 0.5, iZoneDeg = 10, maxIntegral = 200;
        /** Breakaway friction (to start from stopped); 0 = same as kS. */
        public double kStatic;
    }

    /** Slower than this counts as stopped (needs breakaway power to start). */
    public static final double STOPPED_DEG_PER_SEC = 3;
    /** The breakaway kick is full this far from the target and fades to the moving friction at the target. */
    public static final double STATIC_FULL_DEG = 3;

    private double integral;

    public void reset() { integral = 0; }

    /**
     * @param errorDeg          target minus angle
     * @param speedDegPerSec    turret speed
     * @param targetRateDegPerSec how fast the target itself moves (0 for a still target)
     * @param dt                seconds since the last update (0 or invalid = first update)
     */
    public double update(double errorDeg, double speedDegPerSec, double targetRateDegPerSec, double dt, Gains g) {
        if (!Double.isFinite(errorDeg)) return 0;
        double speed = Double.isFinite(speedDegPerSec) ? speedDegPerSec : 0;
        double rate = Double.isFinite(targetRateDegPerSec) ? targetRateDegPerSec : 0;
        boolean validDt = Double.isFinite(dt) && dt > 0 && dt < 0.25;
        if (!validDt || Math.abs(errorDeg) >= g.iZoneDeg) {
            integral = 0;
        } else {
            integral = Math.max(-g.maxIntegral, Math.min(g.maxIntegral, integral + errorDeg * dt));
        }
        double feedforward = g.kV * rate;
        if (Math.abs(errorDeg) <= g.toleranceDeg && g.kI == 0) {
            return feedforward;   // on target: only what it takes to keep up with a moving target (no buzzing)
        }
        double power = feedforward + g.kP * errorDeg + g.kI * integral + g.kD * (rate - speed);
        if (Math.abs(errorDeg) > g.toleranceDeg) {
            boolean stopped = Math.abs(speed) < STOPPED_DEG_PER_SEC;
            // Breakaway kick only when stopped, and softened close to the target so it cannot jump past it
            // (stick-slip hunting). Full kick from STATIC_FULL_DEG away.
            double extra = stopped && g.kStatic > g.kS ? g.kStatic - g.kS : 0;
            double friction = g.kS + extra * Math.min(1, Math.abs(errorDeg) / STATIC_FULL_DEG);
            power += Math.copySign(friction, errorDeg);
        }
        return power;
    }
}
