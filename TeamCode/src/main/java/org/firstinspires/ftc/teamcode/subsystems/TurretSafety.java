package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Watches for the two faults the travel limits cannot protect against, because both make the measured angle lie
 * (pure Java, tested in tools/turret):
 * <ul>
 *   <li><b>No movement:</b> real power for a while but the encoder says it is not turning (encoder unplugged,
 *       turret jammed, or pushing on a hard stop).</li>
 *   <li><b>Wrong way:</b> positive power keeps making it turn the negative way, and faster (motor direction
 *       wrong). Normal braking, where the speed is dropping, never counts.</li>
 * </ul>
 * After a fault the turret gets no power until {@link #clear()} (a new zero or a new OpMode).
 */
public final class TurretSafety {
    /** How long real power may fail to move the turret before it is a fault. */
    public static final double STUCK_SEC = 0.3, STILL_DEG_PER_SEC = 2;
    public static final double WRONG_WAY_POWER = 0.15, WRONG_WAY_SPEED = 15, WRONG_WAY_SEC = 0.3;

    private double stuckSince = Double.NaN, wrongSince = Double.NaN, wrongStartSpeed;
    private String fault;

    public void clear() {
        fault = null;
        stuckSince = wrongSince = Double.NaN;
    }

    /** Null while healthy, otherwise what went wrong. */
    public String fault() { return fault; }

    /**
     * Call every loop with the power sent last loop and the speed measured now.
     *
     * @param exempt     true when not moving is expected (a small error held against friction, the kS ramp)
     * @param stuckPower power that must certainly move the turret
     */
    public String check(double power, double speedDegPerSec, double now, boolean exempt, double stuckPower) {
        if (fault != null) return fault;
        if (!Double.isFinite(power) || !Double.isFinite(speedDegPerSec)) return null;

        boolean pushing = !exempt && Math.abs(power) >= stuckPower && Math.abs(speedDegPerSec) < STILL_DEG_PER_SEC;
        if (!pushing) stuckSince = Double.NaN;
        else if (Double.isNaN(stuckSince)) stuckSince = now;
        else if (now - stuckSince >= STUCK_SEC) {
            fault = "Turret not turning with power: encoder unplugged, turret jammed or on a hard stop";
            return fault;
        }

        boolean wrongWay = Math.abs(power) >= WRONG_WAY_POWER && Math.abs(speedDegPerSec) >= WRONG_WAY_SPEED
                && power * speedDegPerSec < 0;
        if (!wrongWay) {
            wrongSince = Double.NaN;
        } else if (Double.isNaN(wrongSince)) {
            wrongSince = now;
            wrongStartSpeed = Math.abs(speedDegPerSec);
        } else if (now - wrongSince >= WRONG_WAY_SEC) {
            if (Math.abs(speedDegPerSec) >= wrongStartSpeed - 5) {   // not slowing down: really going the wrong way
                fault = "Turret turns the WRONG WAY: flip Motor directions > Turret reversed";
                return fault;
            }
            wrongSince = now;   // it was just braking; look again
            wrongStartSpeed = Math.abs(speedDegPerSec);
        }
        return null;
    }
}
