package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Turret on a motor with a Limelight that turns with it. Angles: 0 = straight forward, positive = counter-clockwise
 * seen from above. Pedro positions are in inches.
 *
 * <p>Travel limits are saved settings (Robot Settings > Turret > Left / Right limit deg, set them with the
 * "Turret Test + Tune" OpMode). Every request is turned into the matching angle inside the limits that is closest to
 * where the turret already is: +20 beats -340 unless +20 is past a limit, so it only swings the long way round when
 * the short way is not allowed.
 *
 * <p>It NEVER drives past a limit: targets are clamped inside the limits, and every power command is checked
 * (no outward power at or past a limit, outward power fades to 0 across the last SLOW_ZONE_DEGREES, and it brakes
 * early if it is moving too fast to stop in the room left).
 *
 * <p>LIMIT SWITCHES (optional, OFF until "Use limit switches" is turned on in Robot Settings > Turret): one switch
 * at the clockwise end ("turretCW") and one at the counter-clockwise end ("turretCCW"). When on:
 * <ul>
 *   <li>a pressed switch blocks all power in its direction, always, even before the turret is zeroed;</li>
 *   <li>once the switches are calibrated (Turret Test + Tune, START button), every press re-zeros the turret on
 *       that switch, and at START the turret homes to the nearer switch unless it is already zeroed from one
 *       (the zero is remembered from autonomous into TeleOp until the robot is turned off).</li>
 * </ul>
 * With the setting off, nothing reads the switches and the turret is zeroed at INIT exactly as before.
 *
 * <p>Position control is our own PID (not the motor's RUN_TO_POSITION). The gains below are code defaults only:
 * tune them with the "Turret Test + Tune" OpMode, which saves them to Robot Settings > Turret. Autonomous and every
 * TeleOp read the same saved values.
 */
public final class Turret {
    /**
     * Travel limits, degrees from straight forward. LEFT = counter-clockwise (positive angles), RIGHT = clockwise
     * (negative angles), both written as positive numbers. Saved in Robot Settings > Turret.
     */
    public static double LEFT_LIMIT_DEG = 270, RIGHT_LIMIT_DEG = 270;
    /** Most travel either way the code will ever accept. */
    public static final double MAX_LIMIT_DEG = 350;
    /** Outward power fades to zero over this many degrees before a limit. */
    public static double SLOW_ZONE_DEGREES = 20;
    /** When a limit is set from the test OpMode, it is placed this far inside where the turret was. */
    public static final double LIMIT_SAFETY_DEG = 5;

    /** Most counter-clockwise allowed angle (degrees, positive). */
    public static double maxDegrees() { return clampLimit(LEFT_LIMIT_DEG); }

    /** Most clockwise allowed angle (degrees, negative). */
    public static double minDegrees() { return -clampLimit(RIGHT_LIMIT_DEG); }

    private static double clampLimit(double limit) {
        return Double.isFinite(limit) ? Math.max(5, Math.min(MAX_LIMIT_DEG, Math.abs(limit))) : 5;
    }
    /** 117 RPM Yellow Jacket through the 64T-to-176T turret reduction. */
    public static final double REAL_TURRET_TICKS_PER_REV = 1425.1 * (176.0 / 64.0);
    private static final double SIM_TURRET_TICKS_PER_REV = 1440.0;

    // ---------------------- Saved in Robot Settings > Turret ----------------------
    /** Power per degree of error. 0 = untuned (the test OpMode then drives the turret with plain power). */
    public static double kP = 0;
    /** Power per degree-second of error, only inside I_ZONE_DEGREES. */
    public static double kI = 0;
    /** Power per degree/second of turret speed (damping). */
    public static double kD = 0;
    /** Smallest power that makes the turret move (friction). Added outside the tolerance. */
    public static double kS = 0;
    public static double MAX_POWER = 0.4;
    public static double TOLERANCE_DEGREES = 0.5;
    /** TeleOp fire gate: feed only when the turret is this close to its aim. */
    public static double AIM_FIRE_TOLERANCE_DEGREES = 3.0;
    /** Match TeleOp: feed balls only when the turret is aimed (when it has a target at all). */
    public static boolean FIRE_ONLY_WHEN_AIMED = true;
    public static double I_ZONE_DEGREES = 10;
    /** Joystick speed: full stick moves the target this many degrees per second. */
    public static double MANUAL_DEGREES_PER_SECOND = 90;
    /** Plain-power joystick limit while kP is 0. */
    public static double RAW_MAX_POWER = 0.3;
    /** Inches, turret pivot from the robot centre. The lens position from the pivot is in LimelightMount. */
    public static double PIVOT_FORWARD_IN = 0, PIVOT_LEFT_IN = 0;

    // ---------------------- Limit switches (optional) ----------------------
    /** OFF = switches are ignored (the turret works exactly as without them). */
    public static boolean USE_LIMIT_SWITCHES = false;
    /** Where each switch clicks, degrees from straight forward. Measured by the calibration in Turret Test + Tune. */
    public static double CW_SWITCH_DEG = -280, CCW_SWITCH_DEG = 280;
    /** Set by the calibration. Until then the switches only block power, they do not zero the turret. */
    public static boolean SWITCHES_CALIBRATED = false;
    /** Drive to the nearer switch at START to zero (only when not already zeroed from a switch). */
    public static boolean HOME_AT_START = true;
    /** Only for switches configured as a "Digital Device": true if the input reads LOW when pressed. */
    public static boolean SWITCH_PRESSED_LOW = true;
    /** Homing / calibration power near a switch, and the faster power used while it is still far away. */
    public static double HOME_SLOW_POWER = 0.15, HOME_FAST_POWER = 0.35;
    private static final double HOME_SLOW_WITHIN_DEG = 40, HOME_TIMEOUT_SEC = 6, CAL_TIMEOUT_SEC = 15;
    /** Zero found on a switch, kept between OpModes (autonomous into TeleOp) until the app restarts. */
    private static boolean rememberedValid;
    private static int rememberedZeroTicks;

    private static final double MAX_FRAME_AGE_SEC = 0.18;
    private static final double MAX_TARGET_AGE_SEC = 0.30;
    private static final double FILTER_SEC = 0.075;
    private static final double MAX_TARGET_STEP_IN = 16;
    private static final double LEAD_SEC = 0.08;
    private static final double MAX_INTEGRAL = 200;
    /** Rough time to stop from full speed with the motor braking, used to brake early near a limit. */
    private static final double STOP_TIME_SEC = 0.12;
    /** Smallest outward power allowed inside the slow zone, so it can still creep up to the limit. */
    private static final double MIN_CREEP_POWER = 0.06;

    public static double ticksPerRevolution() {
        return InSimulator.YES ? SIM_TURRET_TICKS_PER_REV : REAL_TURRET_TICKS_PER_REV;
    }

    private final DcMotorEx motor;
    private final double ticksPerRad;
    private final Deque<Sample> history = new ArrayDeque<>();
    private final TargetTracker tracker = new TargetTracker();
    private final HiveMotion hiveMotion = new HiveMotion();

    private boolean homed, travelLimited, lastBlue;
    private int zeroTicks, targetCell = -1;
    private double lastObservation = Double.NEGATIVE_INFINITY;
    private double lastFrame = Double.NaN;
    private double targetX, targetY;
    private double targetDeg = Double.NaN;
    private double lastPower;
    private String status = "Set the physical zero";

    // PID state
    private double integral;
    private double lastPidTime = Double.NaN;

    // Joystick state
    private boolean manualActive;
    private double manualTarget, lastManualTime;

    // Limit switches
    private Switch cwSwitch, ccwSwitch;
    private boolean cwWasPressed, ccwWasPressed, zeroFromSwitch;
    private enum SwitchJob { NONE, HOME_CW, HOME_CCW, CAL_CW, CAL_CCW, CAL_RETURN }
    private SwitchJob job = SwitchJob.NONE;
    private final com.qualcomm.robotcore.util.ElapsedTime jobTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    private final com.qualcomm.robotcore.util.ElapsedTime stallTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    private String switchMessage = "";

    // Lowered-cell detection
    private int loweredCell = -1;
    private double loweredSince = Double.NaN, lastLowered = Double.NEGATIVE_INFINITY;

    /** Motor "turret" and, when "Use limit switches" is on, the switches "turretCW" and "turretCCW". */
    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.get(DcMotorEx.class, "turret"));
        if (USE_LIMIT_SWITCHES) {
            cwSwitch = Switch.find(hardwareMap, "turretCW");
            ccwSwitch = Switch.find(hardwareMap, "turretCCW");
        }
    }

    /** Uses the saved Robot Settings (Motor directions > Turret reversed, Turret > offsets and gains). No switches. */
    public Turret(DcMotorEx motor) {
        RobotSettings.ensureLoaded();
        if (!finite(PIVOT_FORWARD_IN, PIVOT_LEFT_IN)) {
            throw new IllegalArgumentException("Measure the turret pivot offsets first");
        }
        this.motor = motor;
        this.ticksPerRad = ticksPerRevolution() / (2 * Math.PI);
        motor.setPower(0);
        motor.setDirection(MotorDirections.turret());
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // our PID sets the power; the encoder still counts
    }

    /** Call only with the turret physically pointed straight forward. Keeps raw encoder counts intact. */
    public void setForwardZero() {
        stop();
        setZeroTicks(motor.getCurrentPosition());
        zeroFromSwitch = false;
        rememberedValid = false;
        status = "Zero set";
    }

    /**
     * INIT: use the zero remembered from a switch if there is one (switches on and calibrated), otherwise the
     * turret must be pointing straight forward now and this sets the zero here.
     */
    public void initZero() {
        if (switchesReady() && rememberedValid) {
            stop();
            setZeroTicks(rememberedZeroTicks);
            zeroFromSwitch = true;
            status = "Zero remembered from a limit switch";
        } else {
            setForwardZero();
        }
    }

    private void setZeroTicks(int ticks) {
        zeroTicks = ticks;
        homed = true;
        history.clear();
        clearTarget();
        hiveMotion.reset();
        lastFrame = Double.NaN;
    }

    /** START: drive to the nearer switch and zero there (switches on and calibrated, not yet zeroed from one). */
    public void startHoming() {
        if (!switchesReady() || !SWITCHES_CALIBRATED || !HOME_AT_START || zeroFromSwitch) return;
        double estimate = getAngleDegrees();
        boolean toCcw = Double.isFinite(estimate) && estimate >= 0 && ccwSwitch != null || cwSwitch == null;
        startJob(toCcw ? SwitchJob.HOME_CCW : SwitchJob.HOME_CW, HOME_TIMEOUT_SEC);
        switchMessage = "Homing to the " + (toCcw ? "counter-clockwise" : "clockwise") + " switch";
    }

    /**
     * Turret Test + Tune: measure where both switches click. The turret must be zeroed pointing straight forward
     * first. Then it creeps clockwise to its switch, counter-clockwise to the other, sets the limits just inside
     * them and comes back to forward. Save Robot Settings when {@link #isBusy()} turns false.
     */
    public boolean startSwitchCalibration() {
        if (cwSwitch == null || ccwSwitch == null) {
            switchMessage = USE_LIMIT_SWITCHES ? "Calibration needs both switches (turretCW and turretCCW)"
                    : "Turn on Use limit switches first";
            return false;
        }
        if (!homed) {
            switchMessage = "Zero the turret pointing forward first";
            return false;
        }
        SWITCHES_CALIBRATED = false;
        rememberedValid = false;
        startJob(SwitchJob.CAL_CW, CAL_TIMEOUT_SEC);
        switchMessage = "Calibrating: going to the clockwise switch...";
        return true;
    }

    private void startJob(SwitchJob next, double timeoutSec) {
        manualActive = false;
        resetPid();
        job = next;
        jobTimer.reset();
        stallTimer.reset();
        jobTimeoutSec = timeoutSec;
    }

    private double jobTimeoutSec;

    /** True while homing or calibrating (the turret ignores aim and stick commands until it is done). */
    public boolean isBusy() { return job != SwitchJob.NONE; }

    /** Message from the last homing / calibration step (empty if none). */
    public String getSwitchMessage() { return switchMessage; }

    public boolean isZeroedFromSwitch() { return zeroFromSwitch; }

    /** "CW pressed / CCW open" style text, or why the switches are not used. */
    public String switchText() {
        if (!USE_LIMIT_SWITCHES) return "off (Robot Settings > Turret > Use limit switches)";
        return "CW " + (cwSwitch == null ? "MISSING" : cwSwitch.pressed() ? "PRESSED" : "open")
                + " | CCW " + (ccwSwitch == null ? "MISSING" : ccwSwitch.pressed() ? "PRESSED" : "open")
                + (SWITCHES_CALIBRATED ? String.format(java.util.Locale.US, " | at %.0f / %.0f deg",
                CW_SWITCH_DEG, CCW_SWITCH_DEG) : " | NOT calibrated");
    }

    private boolean switchesReady() { return USE_LIMIT_SWITCHES && (cwSwitch != null || ccwSwitch != null); }

    /**
     * Call once per loop when nothing else drives the turret this loop (every control method calls it itself).
     * Reads the switches, re-zeros on a fresh press, runs homing / calibration, and cuts any power that pushes
     * into a pressed switch. @return true if homing or calibration drove the turret this loop.
     */
    public boolean tick() {
        if (!switchesReady()) return false;
        boolean cw = cwSwitch != null && cwSwitch.pressed();
        boolean ccw = ccwSwitch != null && ccwSwitch.pressed();
        boolean cwEdge = cw && !cwWasPressed, ccwEdge = ccw && !ccwWasPressed;
        cwWasPressed = cw;
        ccwWasPressed = ccw;
        boolean calibrating = job == SwitchJob.CAL_CW || job == SwitchJob.CAL_CCW;
        if (SWITCHES_CALIBRATED && !calibrating && (cwEdge || ccwEdge)) {
            zeroOnSwitch(cwEdge ? CW_SWITCH_DEG : CCW_SWITCH_DEG);
        }
        if ((cw && lastPower < 0) || (ccw && lastPower > 0)) applyUnguarded(0);   // never push into a switch
        return runJob(cw, ccw, cwEdge, ccwEdge);
    }

    private void zeroOnSwitch(double switchDeg) {
        int ticks = motor.getCurrentPosition() - (int) Math.round(Math.toRadians(switchDeg) * ticksPerRad);
        boolean wasZeroed = homed;
        zeroTicks = ticks;   // keep the target and history: only the reference moved
        homed = true;
        if (!wasZeroed) setZeroTicks(ticks);
        zeroFromSwitch = true;
        rememberedValid = true;
        rememberedZeroTicks = ticks;
    }

    private boolean runJob(boolean cw, boolean ccw, boolean cwEdge, boolean ccwEdge) {
        if (job == SwitchJob.NONE) return false;
        double angle = getAngleDegrees();
        // Pushing but not moving for half a second = against the hard stop (switch missed or broken).
        boolean pushing = job != SwitchJob.CAL_RETURN && Math.abs(lastPower) > 0
                && Math.abs(getSpeedDegreesPerSecond()) < 2;
        if (!pushing) stallTimer.reset();
        boolean stalled = stallTimer.seconds() > 0.5 && jobTimer.seconds() > 0.5;
        if (jobTimer.seconds() > jobTimeoutSec || pastWhereSwitchShouldBe(angle) || stalled) {
            if (job == SwitchJob.CAL_RETURN) switchMessage = "Calibrated. Saved limits are just inside both switches.";
            else if (job == SwitchJob.HOME_CW || job == SwitchJob.HOME_CCW)
                switchMessage = "Switch not reached (missed, unplugged or turret stalled): stopped, using the INIT zero.";
            else switchMessage = "Switch not reached (missed, unplugged, or stalled: raise Home slow power): calibration stopped.";
            job = SwitchJob.NONE;
            applyUnguarded(0);
            return true;
        }
        switch (job) {
            case HOME_CW:
            case HOME_CCW: {
                boolean toCcw = job == SwitchJob.HOME_CCW;
                if (toCcw ? ccw : cw) {
                    if (!(toCcw ? ccwEdge : cwEdge)) zeroOnSwitch(toCcw ? CCW_SWITCH_DEG : CW_SWITCH_DEG);
                    job = SwitchJob.NONE;
                    applyUnguarded(0);
                    switchMessage = "Zeroed on the " + (toCcw ? "counter-clockwise" : "clockwise") + " switch";
                    return true;
                }
                double expected = toCcw ? CCW_SWITCH_DEG : CW_SWITCH_DEG;
                boolean far = Double.isFinite(angle) && Math.abs(expected - angle) > HOME_SLOW_WITHIN_DEG;
                double power = far ? HOME_FAST_POWER : HOME_SLOW_POWER;
                applyUnguarded(toCcw ? power : -power);
                status = "Homing";
                return true;
            }
            case CAL_CW:
                if (cw) {
                    CW_SWITCH_DEG = angle;
                    startJob(SwitchJob.CAL_CCW, CAL_TIMEOUT_SEC);
                    switchMessage = String.format(java.util.Locale.US,
                            "Clockwise switch at %.1f deg. Going to the counter-clockwise switch...", angle);
                    applyUnguarded(0);
                } else {
                    applyUnguarded(-HOME_SLOW_POWER);
                }
                status = "Calibrating switches";
                return true;
            case CAL_CCW:
                if (ccw) {
                    CCW_SWITCH_DEG = angle;
                    LEFT_LIMIT_DEG = Math.min(MAX_LIMIT_DEG, Math.max(5, CCW_SWITCH_DEG - LIMIT_SAFETY_DEG));
                    RIGHT_LIMIT_DEG = Math.min(MAX_LIMIT_DEG, Math.max(5, -CW_SWITCH_DEG - LIMIT_SAFETY_DEG));
                    SWITCHES_CALIBRATED = true;
                    zeroOnSwitch(CCW_SWITCH_DEG);
                    startJob(SwitchJob.CAL_RETURN, HOME_TIMEOUT_SEC);
                    switchMessage = String.format(java.util.Locale.US,
                            "Switches at %.1f / %.1f deg, limits %.0f / %.0f. Coming back to forward...",
                            CW_SWITCH_DEG, CCW_SWITCH_DEG, LEFT_LIMIT_DEG, RIGHT_LIMIT_DEG);
                    applyUnguarded(0);
                } else {
                    applyUnguarded(HOME_SLOW_POWER);
                }
                status = "Calibrating switches";
                return true;
            case CAL_RETURN:
                if (Math.abs(angle) <= 3) {
                    job = SwitchJob.NONE;
                    applyUnguarded(0);
                    switchMessage = "Calibrated. Saved limits are just inside both switches.";
                } else {
                    double power = Math.max(0.6 * HOME_SLOW_POWER, Math.min(HOME_FAST_POWER, Math.abs(angle) * 0.01));
                    applyPower(Math.copySign(power, -angle));
                    status = "Returning to forward";
                }
                return true;
            default:
                return false;
        }
    }

    /**
     * Safety for homing and calibration, which run past the software limits: stop if the turret has gone well past
     * where the switch should be (a broken or unplugged switch must not drive it into the hard stop).
     */
    private boolean pastWhereSwitchShouldBe(double angle) {
        if (!Double.isFinite(angle)) return false;
        switch (job) {
            case HOME_CW: return angle < CW_SWITCH_DEG - 25;
            case HOME_CCW: return angle > CCW_SWITCH_DEG + 25;
            case CAL_CW: return angle < -(MAX_LIMIT_DEG + 10);
            case CAL_CCW: return angle > MAX_LIMIT_DEG + 10;
            default: return false;
        }
    }

    /** A limit switch wired as a REV touch sensor or as a plain digital input. */
    private static final class Switch {
        private final TouchSensor touch;
        private final DigitalChannel digital;

        private Switch(TouchSensor touch, DigitalChannel digital) {
            this.touch = touch;
            this.digital = digital;
        }

        static Switch find(HardwareMap hardwareMap, String name) {
            TouchSensor touch = hardwareMap.tryGet(TouchSensor.class, name);
            if (touch != null) return new Switch(touch, null);
            DigitalChannel digital = hardwareMap.tryGet(DigitalChannel.class, name);
            if (digital == null) return null;
            digital.setMode(DigitalChannel.Mode.INPUT);
            return new Switch(null, digital);
        }

        boolean pressed() {
            if (touch != null) return touch.isPressed();
            return digital.getState() != SWITCH_PRESSED_LOW;
        }
    }

    public boolean isHomed() { return homed; }

    // =====================================================================
    // Manual control
    // =====================================================================

    /**
     * Joystick control. stick -1..1, positive = counter-clockwise. The target moves at most
     * MANUAL_DEGREES_PER_SECOND; going past a travel limit wraps the target 360 degrees, so the turret swings the
     * other way round to the same direction. Releasing the stick holds the last target.
     */
    public void manual(double stick) {
        if (tick()) return;
        if (!homed || !Double.isFinite(stick)) {
            stop();
            status = homed ? "Manual released" : "Set the physical zero";
            return;
        }
        double now = System.nanoTime() * 1e-9;
        startManual(now);
        double dt = Math.max(0, Math.min(0.1, now - lastManualTime));
        lastManualTime = now;
        if (Math.abs(stick) > 0.05) {
            manualTarget += Math.toRadians(MANUAL_DEGREES_PER_SECOND) * Math.max(-1, Math.min(1, stick)) * dt;
        }
        manualTarget = wrapPastLimit(manualTarget);
        driveTo(manualTarget);
        status = travelLimited ? "Swinging the long way round" : "Manual turret";
    }

    /** Moves the joystick target by this many degrees (step tests). Same wrap rule as {@link #manual}. */
    public void nudgeDegrees(double degrees) {
        if (!homed || !Double.isFinite(degrees)) return;
        startManual(System.nanoTime() * 1e-9);
        manualTarget = wrapPastLimit(manualTarget + Math.toRadians(degrees));
    }

    private void startManual(double now) {
        if (manualActive) return;
        manualTarget = getAngleRadians();
        lastManualTime = now;
        manualActive = true;
    }

    /** Goes to the travel angle matching this direction that is closest to where the turret is now. */
    public void goToDegrees(double degrees) {
        if (tick()) return;
        if (!homed || !Double.isFinite(degrees)) {
            stop();
            return;
        }
        manualActive = false;
        driveTo(closestInTravel(Math.toRadians(degrees), getAngleRadians()));
        status = travelLimited ? "Swinging the long way round" : "Holding angle";
    }

    /** Plain power with the travel limits enforced (no PID). For checking direction before tuning. */
    public void runPower(double power) {
        if (tick()) return;
        manualActive = false;
        resetPid();
        double p = Double.isFinite(power) ? Math.max(-RAW_MAX_POWER, Math.min(RAW_MAX_POWER, power)) : 0;
        double angle = getAngleRadians();
        travelLimited = homed && ((angle >= maxAngle() && p > 0) || (angle <= minAngle() && p < 0));
        if (homed) applyPower(p);
        else applyUnguarded(p);   // not zeroed: the limits mean nothing yet
        targetDeg = Double.NaN;
        status = !homed ? "Plain power (not zeroed: no limits!)" : travelLimited ? "At travel limit" : "Plain power";
    }

    // =====================================================================
    // Tracking
    // =====================================================================

    /** Call after the Pedro and camera updates even while aim is released, to fill the capture history. */
    public void update(Pose pose, Velocity velocity, LLResult frame, boolean blue, boolean aim) {
        update(pose, velocity, frame, blue, aim, Double.NaN, true);
    }

    /** Use an odometry bearing for acquisition. Stable vision can trim the firing bearing. */
    public void update(Pose pose, Velocity velocity, LLResult frame, boolean blue, boolean aim,
                       double fieldBearing, boolean visionTrim) {
        if (velocity == null) {
            update(pose, Double.NaN, Double.NaN, Double.NaN, frame, blue, aim, fieldBearing, visionTrim);
        } else {
            update(pose, velocity.vx, velocity.vy, velocity.omega, frame, blue, aim, fieldBearing, visionTrim);
        }
    }

    /** TeleOp form: robot speed as plain numbers (inches/sec and radians/sec, field frame). */
    public void update(Pose pose, double vx, double vy, double omega, LLResult frame, boolean blue, boolean aim) {
        update(pose, vx, vy, omega, frame, blue, aim, Double.NaN, true);
    }

    private void update(Pose pose, double vx, double vy, double omega, LLResult frame, boolean blue, boolean aim,
                        double fieldBearing, boolean visionTrim) {
        if (tick()) return;
        double now = System.nanoTime() * 1e-9;
        if (!homed || pose == null || !finite(pose.x(), pose.y(), pose.heading(), vx, vy, omega)) {
            stop();
            history.clear();
            clearTarget();
            hiveMotion.reset();
            status = homed ? "Invalid Pedro pose" : "Set the physical zero";
            return;
        }
        if (blue != lastBlue) {
            clearTarget();
            lastFrame = Double.NaN;
            hiveMotion.reset();
            lastBlue = blue;
        }

        double angle = getAngleRadians();
        history.addLast(new Sample(now, pose.x(), pose.y(), pose.heading(), angle));
        while (history.peekFirst().time < now - 0.4) history.removeFirst();
        observe(frame, blue, now);

        boolean visible = now - lastObservation <= MAX_TARGET_AGE_SEC
                && hiveMotion.state(now) == HiveMotion.State.STABLE;
        boolean knownTarget = targetCell >= 0;
        if (!aim || (!knownTarget && !Double.isFinite(fieldBearing))) {
            stop();
            status = aim ? "Waiting for a stable alliance AprilTag" : "Aim released";
            return;
        }
        manualActive = false;

        double heading = pose.heading() + omega * LEAD_SEC;
        double x = pose.x() + vx * LEAD_SEC + PIVOT_FORWARD_IN * Math.cos(heading)
                - PIVOT_LEFT_IN * Math.sin(heading);
        double y = pose.y() + vy * LEAD_SEC + PIVOT_FORWARD_IN * Math.sin(heading)
                + PIVOT_LEFT_IN * Math.cos(heading);
        double visionBearing = Math.atan2(targetY - y, targetX - x);
        double bearing = fieldBearing;
        if (!Double.isFinite(bearing)) {
            bearing = visionBearing;
        } else if (visible && visionTrim) {
            double residual = wrap(visionBearing - bearing);
            double trimLimit = Math.toRadians(2);
            bearing += Math.max(-trimLimit, Math.min(trimLimit, residual * 0.35));
        }
        driveTo(closestInTravel(bearing - heading, angle));
        status = travelLimited ? "Swinging the long way round" : visible && visionTrim
                ? "Limelight + odometry, cell " + targetCell : "Odometry only";
    }

    private void observe(LLResult frame, boolean blue, double now) {
        if (frame == null || frame.getPipelineIndex() != ShotConfig.APRILTAG_PIPELINE) return;
        double stamp = frame.getTimestamp();
        double age = (frame.getStaleness() + frame.getCaptureLatency() + frame.getTargetingLatency()) * 0.001;
        if (!finite(stamp, age) || stamp == lastFrame || age < 0 || age > MAX_FRAME_AGE_SEC) return;

        Sample sample = captureSample(now - age);
        if (sample == null) return;
        lastFrame = stamp;
        tracker.update(frame, blue, now, LimelightMount.FORWARD_METERS, LimelightMount.RIGHT_METERS);
        updateHiveMotion(frame, blue, sample.time);
        if (!tracker.isVisible()) return;
        if (!tracker.isCellUp() || hiveMotion.state(now) != HiveMotion.State.STABLE) {
            clearTarget();
            return;
        }

        double x = sample.x + PIVOT_FORWARD_IN * Math.cos(sample.heading) - PIVOT_LEFT_IN * Math.sin(sample.heading);
        double y = sample.y + PIVOT_FORWARD_IN * Math.sin(sample.heading) + PIVOT_LEFT_IN * Math.cos(sample.heading);
        double cameraHeading = sample.heading + sample.angle;
        double forward = tracker.getAimForwardInches(), right = tracker.getAimRightInches();
        double seenX = x + forward * Math.cos(cameraHeading) + right * Math.sin(cameraHeading);
        double seenY = y + forward * Math.sin(cameraHeading) - right * Math.cos(cameraHeading);
        if (!finite(seenX, seenY) || sample.time <= lastObservation) return;

        int cell = tracker.getBasketFirstTag();
        double dt = sample.time - lastObservation;
        if (cell != targetCell || dt > MAX_TARGET_AGE_SEC) {
            targetX = seenX;
            targetY = seenY;
        } else {
            if (Math.hypot(seenX - targetX, seenY - targetY) > MAX_TARGET_STEP_IN) return;
            double gain = 1 - Math.exp(-dt / FILTER_SEC);
            targetX += gain * (seenX - targetX);
            targetY += gain * (seenY - targetY);
        }
        lastObservation = sample.time;
        targetCell = cell;
    }

    private Sample captureSample(double at) {
        Sample prior = history.peekFirst();
        if (prior == null || at < prior.time) return null;
        for (Sample next : history) {
            if (next.time >= at) {
                if (next.time == prior.time) return next;
                double f = (at - prior.time) / (next.time - prior.time);
                return new Sample(at, prior.x + f * (next.x - prior.x), prior.y + f * (next.y - prior.y),
                        prior.heading + f * wrap(next.heading - prior.heading),
                        prior.angle + f * (next.angle - prior.angle));
            }
            prior = next;
        }
        return null;
    }

    public boolean isFreshLoweredCell(int cell) {
        double now = System.nanoTime() * 1e-9;
        return loweredCell == cell && now - lastLowered < 0.25 && lastLowered - loweredSince >= 0.14;
    }

    private void updateHiveMotion(LLResult frame, boolean blue, double capture) {
        int first = blue ? ShotConfig.BLUE_FIRST_TAG : ShotConfig.RED_FIRST_TAG;
        int count = ShotConfig.TAGS_PER_BASKET * ShotConfig.BASKETS_PER_ALLIANCE;
        int[] ids = new int[count];
        double[] heights = new double[count];
        double pitch = Math.toRadians(LimelightMount.PITCH_DEGREES);
        for (int i = 0; i < count; i++) {
            ids[i] = first + i;
            heights[i] = Double.NaN;
        }
        if (frame.isValid() && frame.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
                int index = tag.getFiducialId() - first;
                if (index < 0 || index >= count) continue;
                Pose3D pose = tag.getTargetPoseCameraSpace();
                if (pose == null || pose.getPosition() == null) continue;
                Position p = pose.getPosition().toUnit(DistanceUnit.METER);
                if (p.z <= 0.05 || !finite(p.x, p.y, p.z)) continue;
                heights[index] = (LimelightMount.HEIGHT_METERS
                        + p.z * Math.sin(pitch) - p.y * Math.cos(pitch)) / 0.0254;
            }
        }
        int cell = -1;
        for (int start = 0; start < count; start += ShotConfig.TAGS_PER_BASKET) {
            int low = 0, seen = 0;
            for (int i = start; i < start + ShotConfig.TAGS_PER_BASKET; i++) {
                if (Double.isFinite(heights[i])) {
                    seen++;
                    if (heights[i] < LimelightMount.BASKET_UP_TAG_HEIGHT_IN - 4) low++;
                }
            }
            if (seen >= 2 && low == seen) {
                cell = first + start;
                break;
            }
        }
        if (cell >= 0) {
            if (cell != loweredCell || capture - lastLowered > 0.25) loweredSince = capture;
            loweredCell = cell;
            lastLowered = capture;
        }
        hiveMotion.accept(capture, tracker.isCellUp() ? tracker.getBasketFirstTag() : -1, ids, heights);
    }

    public boolean isStableCell(int expectedFirstTag) {
        double now = System.nanoTime() * 1e-9;
        return targetCell == expectedFirstTag && now - lastObservation <= MAX_TARGET_AGE_SEC
                && hiveMotion.state(now) == HiveMotion.State.STABLE;
    }

    public HiveMotion.State getHiveState() {
        return hiveMotion.state(System.nanoTime() * 1e-9);
    }

    private void clearTarget() {
        lastObservation = Double.NEGATIVE_INFINITY;
        targetCell = -1;
    }

    // =====================================================================
    // Travel and PID
    // =====================================================================

    private static double minAngle() { return Math.toRadians(minDegrees()); }

    private static double maxAngle() { return Math.toRadians(maxDegrees()); }

    /**
     * The angle equal to {@code direction} (mod 360) inside the limits that is the shortest move from {@code from}.
     * Once a way round is chosen it is kept unless the other way is clearly (30 degrees) shorter, so a target near
     * "directly behind" cannot make the turret flip back and forth. If no matching angle fits (limits narrower than
     * a full turn), the nearest limit is used.
     */
    private double closestInTravel(double direction, double from) {
        double lo = minAngle(), hi = maxAngle();
        double best = Double.NaN;
        for (int k = -3; k <= 3; k++) {
            double candidate = direction + k * 2 * Math.PI;
            if (candidate < lo || candidate > hi) continue;
            if (Double.isNaN(best) || Math.abs(candidate - from) < Math.abs(best - from)) best = candidate;
        }
        if (Double.isNaN(best)) {
            // Unreachable direction: wait at whichever limit is the shorter way round to it.
            double toHi = Math.abs(wrap(direction - hi)), toLo = Math.abs(wrap(direction - lo));
            return toHi <= toLo ? hi : lo;
        }
        double previous = Math.toRadians(targetDeg);
        if (Double.isFinite(previous) && Math.abs(previous - best) > Math.PI) {
            for (int k = -3; k <= 3; k++) {
                double candidate = direction + k * 2 * Math.PI;
                if (candidate < lo || candidate > hi || Math.abs(candidate - previous) > Math.PI / 2) continue;
                if (Math.abs(candidate - from) < Math.abs(best - from) + Math.toRadians(30)) best = candidate;
            }
        }
        return best;
    }

    /** Past a limit: the same direction one turn back (290 -> -70 style). */
    private double wrapPastLimit(double angle) {
        double lo = minAngle(), hi = maxAngle();
        if (angle > hi) angle -= 2 * Math.PI;
        if (angle < lo) angle += 2 * Math.PI;
        return Math.max(lo, Math.min(hi, angle));
    }

    /** One PID step toward {@code target} (radians, already inside the travel). Call every loop. */
    private void driveTo(double target) {
        double angle = getAngleRadians();
        double now = System.nanoTime() * 1e-9;
        double dt = now - lastPidTime;
        if (!Double.isFinite(dt) || dt <= 0 || dt > 0.25) {
            integral = 0;
            dt = 0;
        }
        lastPidTime = now;

        double errorDeg = Math.toDegrees(target - angle);
        if (Math.abs(errorDeg) < I_ZONE_DEGREES) {
            integral = Math.max(-MAX_INTEGRAL, Math.min(MAX_INTEGRAL, integral + errorDeg * dt));
        } else {
            integral = 0;
        }
        double power = kP * errorDeg + kI * integral - kD * getSpeedDegreesPerSecond();
        if (Math.abs(errorDeg) > TOLERANCE_DEGREES) {
            power += Math.copySign(kS, errorDeg);
        } else if (kI == 0) {
            power = 0;   // close enough: no buzzing
        }
        applyPower(Math.max(-MAX_POWER, Math.min(MAX_POWER, power)));
        // A target more than half a turn away means the turret is taking the long way round.
        travelLimited = Math.abs(target - angle) > Math.PI;
        targetDeg = Math.toDegrees(target);
    }

    private void resetPid() {
        integral = 0;
        lastPidTime = Double.NaN;
    }

    /**
     * Every power command goes through here, so the turret can never be driven past a limit:
     * <ul>
     *   <li>at or past a limit: no power outward (power back inward is allowed)</li>
     *   <li>inside the last SLOW_ZONE_DEGREES: outward power fades to 0 at the limit</li>
     *   <li>moving outward too fast to stop in the room left: outward power is cut (the motor brakes)</li>
     * </ul>
     */
    private void applyPower(double power) {
        if (!Double.isFinite(power)) power = 0;
        if (homed && power != 0) {
            double angle = getAngleDegrees();
            double speed = getSpeedDegreesPerSecond();
            double room = power > 0 ? maxDegrees() - angle : angle - minDegrees();   // degrees left that way
            double outwardSpeed = power > 0 ? speed : -speed;
            double stopping = Math.max(0, outwardSpeed) * STOP_TIME_SEC;
            if (room <= 0 || stopping >= room) {
                power = 0;
            } else if (room < SLOW_ZONE_DEGREES) {
                double fade = room / SLOW_ZONE_DEGREES;
                power = Math.copySign(Math.min(Math.abs(power), Math.max(MIN_CREEP_POWER, MAX_POWER * fade)), power);
            }
        }
        applyUnguarded(power);
    }

    /** Last stop before the motor: a pressed limit switch (when used) blocks power in its direction. */
    private void applyUnguarded(double power) {
        if (USE_LIMIT_SWITCHES && power != 0) {
            if (power < 0 && cwSwitch != null && cwSwitch.pressed()) power = 0;
            if (power > 0 && ccwSwitch != null && ccwSwitch.pressed()) power = 0;
        }
        lastPower = power;
        motor.setPower(power);
    }

    /** Distance to the nearer limit, degrees (negative = past it). NaN before the zero is set. */
    public double getRoomToLimitDegrees() {
        if (!homed) return Double.NaN;
        double angle = getAngleDegrees();
        return Math.min(maxDegrees() - angle, angle - minDegrees());
    }

    /** Test OpMode: saves the LEFT (counter-clockwise) limit LIMIT_SAFETY_DEG inside the current angle. */
    public boolean setLeftLimitHere() {
        double angle = getAngleDegrees();
        if (!homed || angle <= LIMIT_SAFETY_DEG + 5) return false;
        LEFT_LIMIT_DEG = Math.min(MAX_LIMIT_DEG, angle - LIMIT_SAFETY_DEG);
        return true;
    }

    /** Test OpMode: saves the RIGHT (clockwise) limit LIMIT_SAFETY_DEG inside the current angle. */
    public boolean setRightLimitHere() {
        double angle = getAngleDegrees();
        if (!homed || angle >= -(LIMIT_SAFETY_DEG + 5)) return false;
        RIGHT_LIMIT_DEG = Math.min(MAX_LIMIT_DEG, -angle - LIMIT_SAFETY_DEG);
        return true;
    }

    // =====================================================================
    // Readouts
    // =====================================================================

    private double getAngleRadians() { return (motor.getCurrentPosition() - zeroTicks) / ticksPerRad; }

    public double getAngleDegrees() { return homed ? Math.toDegrees(getAngleRadians()) : Double.NaN; }

    public double getTargetDegrees() { return targetDeg; }

    public double getPower() { return lastPower; }

    public double getSpeedDegreesPerSecond() { return Math.toDegrees(motor.getVelocity() / ticksPerRad); }

    /** True while the turret is swinging the long way round, or is stopped at a travel limit. */
    public boolean isTravelLimited() { return travelLimited; }

    public String getStatus() { return status; }

    /** True once the camera has found our cell (the turret then keeps aiming at it with odometry). */
    public boolean hasTarget() { return targetCell >= 0; }

    /** Feeding gate: the turret is within AIM_FIRE_TOLERANCE_DEGREES of where it is aiming. */
    public boolean isAimed() {
        return homed && Double.isFinite(targetDeg) && !travelLimited
                && Math.abs(targetDeg - getAngleDegrees()) <= AIM_FIRE_TOLERANCE_DEGREES;
    }

    public void addTelemetry(Telemetry telemetry, boolean showDebug) {
        telemetry.addData("Turret", status);
        if (!showDebug) return;
        telemetry.addData("Turret angle / target", "%.1f / %.1f deg  power %.2f", getAngleDegrees(), targetDeg,
                lastPower);
        telemetry.addData("Hive", getHiveState());
    }

    public void stop() {
        job = SwitchJob.NONE;
        applyPower(0);
        resetPid();
        manualActive = false;
        travelLimited = false;
        targetDeg = Double.NaN;
    }

    private static boolean finite(double... values) {
        for (double value : values) if (!Double.isFinite(value)) return false;
        return true;
    }

    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static final class Sample {
        final double time, x, y, heading, angle;

        Sample(double time, double x, double y, double heading, double angle) {
            this.time = time;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.angle = angle;
        }
    }
}
