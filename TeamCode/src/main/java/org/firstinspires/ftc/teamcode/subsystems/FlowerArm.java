package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

/**
 * The flower ramp: a regular (position) servo named {@link #SERVO_NAME} ("flowerArm") that swings the ramp DOWN to
 * let balls out of a flower bed and back UP for normal driving.
 *
 * <ul>
 *   <li>UP and DOWN are servo angles in degrees ({@link #UP_DEG}, {@link #DOWN_DEG}), set one degree at a time in
 *       the "Flower Ramp Tune" OpMode and saved in Robot Settings > Flower ramp.</li>
 *   <li>It moves SLOWLY: the commanded angle steps toward the target at {@link #SPEED_DEG_PER_SEC}, so
 *       {@link #update()} must be called every loop.</li>
 *   <li>A position servo cannot report where it is. Before the first command nothing is sent (the servo stays
 *       limp, no jump at INIT). The first move assumes the ramp starts at the OTHER end (normally UP) and moves
 *       slowly from there; if it was somewhere else it first jumps to that end.</li>
 * </ul>
 */
public class FlowerArm {
    /**
     * OPTIONAL FEATURE, OFF until turned on (Robot Settings > Flower ramp > Enabled). While off the servo is never
     * touched: the TeleOp button does nothing and the turret autonomous only parks.
     */
    public static boolean ENABLED = false;
    public static final String SERVO_NAME = "flowerArm";

    /** Servo angle (degrees) for UP and DOWN. Robot Settings > Flower ramp. */
    public static double UP_DEG = 0, DOWN_DEG = 90;
    /** How far the servo turns from position 0 to 1 (degrees): 300 for most goBILDA servos, 355 for Axon. */
    public static double SERVO_RANGE_DEG = 300;
    /** How fast the ramp moves, degrees per second. Robot Settings > Flower ramp (or Flower Ramp Tune). */
    public static double SPEED_DEG_PER_SEC = 60;
    /** Kept so older code compiles (the servo direction is set by the two angles). */
    public static double DIRECTION = 1;
    /** Longest a move takes, seconds (worked out from the angles and speed, plus a margin). */
    public static double MAX_TRAVEL_SEC = 3;

    public enum State { UNKNOWN, MOVING_UP, UP, MOVING_DOWN, DOWN, STOPPED }

    private Servo servo;
    private String problem = "";
    private State state = State.UNKNOWN;
    private boolean wantDown;
    private double commandedDeg = Double.NaN, targetDeg = Double.NaN;
    private final ElapsedTime clock = new ElapsedTime();
    private double lastUpdate = Double.NaN;

    public void init(HardwareMap hardwareMap) { init(hardwareMap, false); }

    /** Finds the servo (only when the ramp is enabled). Does NOT move it. */
    public void init(HardwareMap hardwareMap, boolean requiredForThisOpMode) {
        RobotSettings.ensureLoaded();
        if (!ENABLED) {
            servo = null;
            problem = "OFF (turn on: Robot Settings > Flower ramp > Enabled)";
        } else {
            servo = hardwareMap.tryGet(Servo.class, SERVO_NAME);
            problem = servo == null ? "servo \"" + SERVO_NAME + "\" not in the configuration" : "";
        }
        state = State.UNKNOWN;
        wantDown = false;
        commandedDeg = targetDeg = Double.NaN;
        lastUpdate = Double.NaN;
        refreshTravelTime();
    }

    public boolean isAvailable() { return servo != null; }

    public void up() { command(false); }

    public void down() { command(true); }

    /** One button: up if it is down (or going down), down otherwise. */
    public void toggle() { command(!wantDown); }

    private void command(boolean down) {
        wantDown = down;
        if (servo == null) return;
        if (!Double.isFinite(commandedDeg)) commandedDeg = down ? UP_DEG : DOWN_DEG;   // assume the other end
        targetDeg = down ? DOWN_DEG : UP_DEG;
        if (commandedDeg == targetDeg) state = down ? State.DOWN : State.UP;   // already there
        else state = down ? State.MOVING_DOWN : State.MOVING_UP;
        lastUpdate = clock.seconds();
    }

    /** Freezes the ramp where it is. */
    public void stop() {
        if (!Double.isFinite(commandedDeg)) return;
        targetDeg = commandedDeg;
        if (state == State.MOVING_UP || state == State.MOVING_DOWN) state = State.STOPPED;
    }

    /** Tune OpMode: the UP or DOWN angle changed; if the ramp is at (or going to) that end, follow it now. */
    public void anglesChanged() {
        refreshTravelTime();
        if (!Double.isFinite(targetDeg) || state == State.STOPPED || state == State.UNKNOWN) return;
        targetDeg = wantDown ? DOWN_DEG : UP_DEG;
        if (state == State.UP || state == State.DOWN) state = wantDown ? State.MOVING_DOWN : State.MOVING_UP;
    }

    /** Call every loop: steps the servo toward its target at {@link #SPEED_DEG_PER_SEC}. */
    public void update() {
        if (servo == null || !Double.isFinite(targetDeg)) return;
        double now = clock.seconds();
        double dt = Double.isFinite(lastUpdate) ? Math.max(0, Math.min(0.1, now - lastUpdate)) : 0;
        lastUpdate = now;
        double step = Math.max(1, SPEED_DEG_PER_SEC) * dt;
        double diff = targetDeg - commandedDeg;
        commandedDeg = Math.abs(diff) <= step ? targetDeg : commandedDeg + Math.signum(diff) * step;
        double range = Math.max(1, SERVO_RANGE_DEG);
        servo.setPosition(Math.max(0, Math.min(1, commandedDeg / range)));
        if (commandedDeg == targetDeg && (state == State.MOVING_UP || state == State.MOVING_DOWN)) {
            state = wantDown ? State.DOWN : State.UP;
        }
    }

    private static void refreshTravelTime() {
        MAX_TRAVEL_SEC = Math.abs(DOWN_DEG - UP_DEG) / Math.max(1, SPEED_DEG_PER_SEC) + 1.0;
    }

    /** At the UP angle (finished moving). */
    public boolean isUp() { return servo != null && state == State.UP; }

    /** At the DOWN angle (finished moving). */
    public boolean isAtDown() { return servo != null && state == State.DOWN; }

    public boolean isOut() { return servo != null && state != State.UP && state != State.UNKNOWN; }

    /** Last command was DOWN. */
    public boolean isDown() { return wantDown; }

    public boolean isMoving() { return state == State.MOVING_UP || state == State.MOVING_DOWN; }

    /** A position servo has no fault detection. */
    public boolean isFaulted() { return false; }

    public State getState() { return state; }

    public double getCommandedDegrees() { return commandedDeg; }

    /** Kept so older code compiles: the servo angle instead of switch states. */
    public String switchText() {
        return Double.isFinite(commandedDeg) ? String.format(Locale.US, "servo at %.0f deg", commandedDeg)
                : "servo not moved yet";
    }

    public String getStatus() {
        if (servo == null) return problem;
        return state + (Double.isFinite(commandedDeg)
                ? String.format(Locale.US, " (%.0f deg, up %.0f / down %.0f)", commandedDeg, UP_DEG, DOWN_DEG) : "");
    }

    public void addTelemetry(Telemetry telemetry, String buttons) {
        telemetry.addData("Flower ramp" + (buttons == null || buttons.isEmpty() ? "" : " (" + buttons + ")"),
                getStatus());
    }
}
