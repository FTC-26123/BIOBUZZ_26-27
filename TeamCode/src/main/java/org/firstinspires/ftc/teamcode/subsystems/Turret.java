package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

/**
 * Turret on a motor with a Limelight that turns with it. Angles: 0 = straight forward, positive = counter-clockwise
 * seen from above, degrees in every public method.
 *
 * <p>This class is the hardware wrapper. The logic is in pure-Java classes that tools/turret tests on a laptop:
 * <ul>
 *   <li>{@link TurretMath}: which way round to go, and the limit guard on every power command</li>
 *   <li>{@link TurretPid}: kS + kV feedforward + kP / kI / kD</li>
 *   <li>{@link TurretSafety}: stops the turret if the encoder is dead or it runs the wrong way</li>
 *   <li>{@link TurretSwitchLogic}: optional limit switches (homing, calibration)</li>
 *   <li>{@link TurretAutoTune}: finds kS, kV, kP and kD by itself</li>
 *   <li>{@link TurretTargeting}: where our cell is on the field (Limelight + odometry)</li>
 * </ul>
 *
 * <p>How it moves: to any direction it takes the shortest move that stays inside the limits (+20 beats -340
 * unless +20 crosses a limit) and sticks with the way round it chose. It never drives past a limit: targets are
 * clamped inside them, and every power command goes through the guard (no outward power at a limit, fading over the
 * last SLOW_ZONE_DEGREES, braking early when moving too fast to stop). An optional pressed limit switch blocks
 * power in its direction too.
 *
 * <p>Compensation: battery voltage (power scaled to 12 V), robot turning (feedforward on how fast the aim moves),
 * camera latency (each frame is matched to where the robot was when the picture was taken, plus LEAD_SEC ahead), and
 * a moving shot (aims where the ball will be carried by the robot's speed during its flight).
 *
 * <p>Zero: set at INIT with the turret pointing straight forward, unless a zero is remembered from an earlier OpMode
 * since the robot was turned on (so TeleOp after autonomous does not re-zero wherever the turret stopped), or from a
 * limit switch. Every setting is in Robot Settings > Turret.
 */
public final class Turret {
    // ---------------------- Travel ----------------------
    /** Limits, degrees from forward. LEFT = counter-clockwise (+), RIGHT = clockwise (-), both written positive. */
    public static double LEFT_LIMIT_DEG = 270, RIGHT_LIMIT_DEG = 270;
    public static final double MAX_LIMIT_DEG = 350;
    /** Outward power fades to zero over this many degrees before a limit. */
    public static double SLOW_ZONE_DEGREES = 20;
    /** A limit set from the test OpMode is stored this far inside where the turret was. */
    public static final double LIMIT_SAFETY_DEG = 5;

    // ---------------------- Gearing ----------------------
    /** Encoder counts per motor output turn (117 RPM goBILDA Yellow Jacket: 1425.1). */
    public static double MOTOR_TICKS_PER_REV = 1425.1;
    /** Gear teeth: on the motor, and on the turret ring. */
    public static double MOTOR_GEAR_TEETH = 64, TURRET_GEAR_TEETH = 176;
    private static final double SIM_TURRET_TICKS_PER_REV = 1440.0;

    // ---------------------- Control (Robot Settings > Turret) ----------------------
    public static double kP = 0, kI = 0, kD = 0, kS = 0;
    /** Breakaway friction: power needed to START turning from stopped (0 = same as kS). Found by the auto-tune. */
    public static double kS_START = 0;
    /** Power per degree/second the aim moves (keeps up while the robot turns). Found by the auto-tune. */
    public static double kV = 0;
    public static double MAX_POWER = 0.4;
    public static double TOLERANCE_DEGREES = 0.5;
    public static double I_ZONE_DEGREES = 10;
    /** Scale every turret power by 12 V / battery. */
    public static boolean VOLTAGE_COMPENSATION = true;
    /** Joystick: full stick moves the target this many degrees per second. */
    public static double MANUAL_DEGREES_PER_SECOND = 90;
    /** Stick pushed into a limit for this long swings the turret the other way round to the same direction. */
    public static double SWING_CONFIRM_SEC = 0.5;
    /** Plain-power joystick limit while kP is 0. */
    public static double RAW_MAX_POWER = 0.3;

    // ---------------------- Aiming ----------------------
    /** Feed only within this many degrees of the aim. */
    public static double AIM_FIRE_TOLERANCE_DEGREES = 3.0;
    /** Match TeleOp: balls feed only when the turret is aimed (once it has a target). */
    public static boolean FIRE_ONLY_WHEN_AIMED = true;
    /** Aim ahead by the ball's flight time x robot speed, so shots made while moving still go in. */
    public static boolean MOVING_SHOT_LEAD = true;
    /** Ball speed along the floor, inches per second (flight time = distance / this). */
    public static double BALL_SPEED_IN_PER_SEC = 300;
    /** Match TeleOp: sweep slowly to find our cell when it has not been seen yet. */
    public static boolean SEARCH_WHEN_LOST = true;
    public static double SEARCH_RANGE_DEG = 120;
    /** Search turns this far, then STOPS and looks for SEARCH_LOOK_SEC (the camera cannot read tags while turning). */
    public static double SEARCH_STEP_DEG = 35, SEARCH_LOOK_SEC = 0.7;
    /** Inches, turret pivot from the robot centre. The lens position from the pivot is in LimelightMount. */
    public static double PIVOT_FORWARD_IN = 0, PIVOT_LEFT_IN = 0;
    /** Pose timing: how far ahead the robot pose is projected (control-loop latency). */
    private static final double LEAD_SEC = 0.08;

    // ---------------------- Limit switches (optional, OFF by default) ----------------------
    public static boolean USE_LIMIT_SWITCHES = false;
    public static double CW_SWITCH_DEG = -280, CCW_SWITCH_DEG = 280;
    public static boolean SWITCHES_CALIBRATED = false;
    public static boolean HOME_AT_START = true;
    /** Only for switches configured as a "Digital Device": true if the input reads LOW when pressed. */
    public static boolean SWITCH_PRESSED_LOW = true;
    public static double HOME_SLOW_POWER = 0.15, HOME_FAST_POWER = 0.35;

    // ---------------------- Zero remembered between OpModes (until the app restarts) ----------------------
    private static boolean rememberedValid, rememberedFromSwitch, rememberedReversed;
    private static int rememberedZeroTicks, lastSeenTicks;

    public static double maxDegrees() { return TurretMath.clampLimit(LEFT_LIMIT_DEG, MAX_LIMIT_DEG); }

    public static double minDegrees() { return -TurretMath.clampLimit(RIGHT_LIMIT_DEG, MAX_LIMIT_DEG); }

    /** Encoder counts per full turret turn, from the gearing settings. */
    public static double ticksPerRevolution() {
        if (InSimulator.YES) return SIM_TURRET_TICKS_PER_REV;
        double ratio = MOTOR_GEAR_TEETH > 0 && TURRET_GEAR_TEETH > 0 ? TURRET_GEAR_TEETH / MOTOR_GEAR_TEETH : 1;
        return Math.max(1, MOTOR_TICKS_PER_REV * ratio);
    }

    private final DcMotorEx motor;
    private final VoltageSensor voltageSensor;
    private Switch cwSwitch, ccwSwitch;
    private final TurretPid pid = new TurretPid();
    private final TurretPid.Gains gains = new TurretPid.Gains();
    private final TurretSafety safety = new TurretSafety();
    private final TurretSwitchLogic switches = new TurretSwitchLogic();
    private final TurretTargeting targeting = new TurretTargeting();
    private BallisticIntercept.Solution intercept;
    private double interceptHeight = Double.NaN;
    private boolean interceptRequested;
    private double remainingReleaseDelaySec = Double.NaN;
    /** Set once per loop from Shooter; a standalone turret assumes the full configured delay. */
    public void setRemainingReleaseDelaySec(double seconds) { remainingReleaseDelaySec = seconds; }
    public BallisticIntercept.Solution getIntercept() { return intercept; }
    public double getInterceptHeight() { return interceptHeight; }
    public boolean isInterceptRequested() { return interceptRequested; }
    public double getVisionConfidence() { return targeting.confidence(nowSec()); }
    public boolean isVisionFresh() { return targeting.seesTarget(nowSec()); }
    private TurretAutoTune autoTune;

    private boolean homed, zeroFromSwitch, travelLimited, searchEnabled, cwWasPressed, ccwWasPressed;
    private int zeroTicks;
    private double targetDeg = Double.NaN, lastPower, lastErrorDeg = Double.NaN;
    private double lastPidTime = Double.NaN, lastTargetDeg = Double.NaN, lastTargetTime = Double.NaN, targetRate;
    private double voltage = 12, measuredVoltage = Double.NaN, lastVoltageRead = Double.NEGATIVE_INFINITY;
    private String status = "Set the physical zero";
    // Manual
    private boolean manualActive;
    private double manualTarget, lastManualTime, pastLimitSince = Double.NaN;
    // Search
    private double searchTarget = Double.NaN, searchLookStart = Double.NaN, searchTagsSince = Double.NaN,
            searchStepStart;
    private int searchDirection = 1;

    /** Motor "turret", the battery sensor and, when "Use limit switches" is on, "turretCW" and "turretCCW". */
    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.get(DcMotorEx.class, "turret"), firstVoltageSensor(hardwareMap));
        if (USE_LIMIT_SWITCHES) {
            cwSwitch = Switch.find(hardwareMap, "turretCW");
            ccwSwitch = Switch.find(hardwareMap, "turretCCW");
        }
    }

    /** Motor only (no battery compensation, no switches). */
    public Turret(DcMotorEx motor) {
        this(motor, null);
    }

    private Turret(DcMotorEx motor, VoltageSensor voltageSensor) {
        RobotSettings.ensureLoaded();
        if (!Double.isFinite(PIVOT_FORWARD_IN) || !Double.isFinite(PIVOT_LEFT_IN)) {
            throw new IllegalArgumentException("Measure the turret pivot offsets first");
        }
        this.motor = motor;
        this.voltageSensor = voltageSensor;
        motor.setPower(0);
        motor.setDirection(MotorDirections.turret());
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // our PID sets the power; the encoder still counts
    }

    private static VoltageSensor firstVoltageSensor(HardwareMap hardwareMap) {
        for (VoltageSensor sensor : hardwareMap.voltageSensor) return sensor;
        return null;
    }

    // =====================================================================
    // Zero
    // =====================================================================

    /** Sets zero HERE: call only with the turret pointing straight forward. */
    public void setForwardZero() {
        stop();
        applyZero(motor.getCurrentPosition(), false);
        zeroWasRemembered = false;
        status = "Zero set";
    }

    /**
     * INIT: use a zero remembered since the robot was turned on (from an earlier OpMode or a limit switch), else
     * set it here (the turret must point straight forward). A remembered zero is dropped if the encoder was reset.
     */
    public void initZero() {
        int now = motor.getCurrentPosition();
        boolean encoderReset = now == 0 && Math.abs(lastSeenTicks) > 50;
        // Flipping "Turret reversed" flips the sign of the encoder count, so an old zero no longer fits.
        boolean directionChanged = rememberedReversed != MotorDirections.TURRET_REVERSED;
        if (rememberedValid && !encoderReset && !directionChanged) {
            stop();
            applyZero(rememberedZeroTicks, rememberedFromSwitch);
            zeroWasRemembered = true;
            status = rememberedFromSwitch ? "Zero remembered from a limit switch" : "Zero remembered from earlier";
        } else {
            setForwardZero();
        }
    }

    /** True if INIT re-used an earlier zero (the turret did not need to point forward). */
    public boolean usesRememberedZero() { return zeroWasRemembered; }

    private boolean zeroWasRemembered;

    private void applyZero(int ticks, boolean fromSwitch) {
        rememberedReversed = MotorDirections.TURRET_REVERSED;
        zeroTicks = ticks;
        homed = true;
        zeroFromSwitch = fromSwitch;
        rememberedValid = true;
        rememberedFromSwitch = fromSwitch;
        rememberedZeroTicks = ticks;
        safety.clear();
        targeting.reset();
        pid.reset();
        lastTargetDeg = Double.NaN;
    }

    /** A switch just clicked at a known angle: shift the zero, keep the target (only the reference moved). */
    private void zeroAt(double angleNowDeg) {
        int ticks = motor.getCurrentPosition() - (int) Math.round(Math.toRadians(angleNowDeg) * ticksPerRad());
        boolean wasHomed = homed;
        zeroTicks = ticks;
        homed = true;
        zeroFromSwitch = true;
        rememberedValid = true;
        rememberedFromSwitch = true;
        rememberedZeroTicks = ticks;
        rememberedReversed = MotorDirections.TURRET_REVERSED;
        if (!wasHomed) targeting.reset();
    }

    public boolean isHomed() { return homed; }

    public boolean isZeroedFromSwitch() { return zeroFromSwitch; }

    // =====================================================================
    // Every-loop housekeeping
    // =====================================================================

    /**
     * Runs before every command (and on its own once per loop when nothing else drives the turret): switch reading,
     * re-zero on a switch click, fault checks, homing / calibration / auto-tune. @return true if one of those drove
     * the turret this loop (the caller's command is skipped).
     */
    public boolean tick() {
        double now = nowSec();
        lastSeenTicks = motor.getCurrentPosition();
        // Watchdog: power is only meant to last until the next command. If nothing has commanded the turret for
        // COMMAND_TIMEOUT_SEC (an OpMode that only calls tick() in some phases), stop it rather than let it run on.
        if (lastPower != 0 && now - lastCommandTime > COMMAND_TIMEOUT_SEC) {
            applyUnguarded(0);
            status = "Stopped: no command";
        }
        // Small errors may sit still against friction; the kS ramp pushes without moving on purpose.
        boolean exempt = autoTune != null && autoTune.rampingForKs()
                || Double.isFinite(lastErrorDeg) && Math.abs(lastErrorDeg) < 5;
        double stuckPower = Math.max(0.15, Math.max(1.5 * kS, 0.75 * MAX_POWER));
        if (safety.check(lastPower, getSpeedDegreesPerSecond(), now, exempt, stuckPower) != null) {
            switches.cancel();
            autoTune = null;
            applyUnguarded(0);
            status = "FAULT";
            return true;
        }
        boolean cw = cwSwitch != null && cwSwitch.pressed(), ccw = ccwSwitch != null && ccwSwitch.pressed();
        if (switchesOn()) {
            boolean cwEdge = cw && !cwWasPressed, ccwEdge = ccw && !ccwWasPressed;
            boolean calibrating = switches.job() == TurretSwitchLogic.Job.CAL_CW
                    || switches.job() == TurretSwitchLogic.Job.CAL_CCW;
            if (SWITCHES_CALIBRATED && !calibrating && (cwEdge || ccwEdge)) zeroAt(cwEdge ? CW_SWITCH_DEG : CCW_SWITCH_DEG);
            if ((cw && lastPower < 0) || (ccw && lastPower > 0)) applyUnguarded(0);
        }
        cwWasPressed = cw;
        ccwWasPressed = ccw;

        if (switches.busy()) {
            double power = switches.step(getAngleDegrees(), getSpeedDegreesPerSecond(), cw, ccw, now, lastPower,
                    CW_SWITCH_DEG, CCW_SWITCH_DEG, HOME_SLOW_POWER, HOME_FAST_POWER, MAX_LIMIT_DEG);
            if (switches.calibrated()) {
                CW_SWITCH_DEG = switches.cwSwitchDeg;
                CCW_SWITCH_DEG = switches.ccwSwitchDeg;
                LEFT_LIMIT_DEG = switches.leftLimitDeg;
                RIGHT_LIMIT_DEG = switches.rightLimitDeg;
                SWITCHES_CALIBRATED = true;
            }
            if (Double.isFinite(switches.zeroAtDeg())) zeroAt(switches.zeroAtDeg());
            if (switches.job() == TurretSwitchLogic.Job.CAL_RETURN) applyPower(power, true);
            else applyUnguarded(scaled(power));   // runs past the soft limits on purpose; switches block it
            status = switches.busy() ? "Homing / calibrating" : "Ready";
            return true;
        }
        if (autoTune != null) {
            if (autoTune.running()) {
                double battery = getBatteryVoltage();
                if (!VOLTAGE_COMPENSATION || !TurretMath.batteryReadyForTune(battery)) {
                    autoTune.abort("Voltage compensation requires a valid battery of at least 10.0 V");
                    applyUnguarded(0);
                    status = "Auto-tune stopped: battery";
                    return true;
                }
                // Identify against delivered voltage-equivalent duty, not requested PWM.
                double delivered = TurretMath.nominalPower(lastPower, battery);
                applyPower(autoTune.update(getAngleDegrees(), getSpeedDegreesPerSecond(), now,
                        delivered, MAX_POWER), true);
                status = "Auto-tuning";
                return true;
            }
            if (autoTune.phase() == TurretAutoTune.Phase.DONE) {
                kS = autoTune.kS;
                kS_START = autoTune.kStatic;
                kV = autoTune.kV;
                kP = autoTune.kP;
                kD = autoTune.kD;
                kI = 0;
            }
            finishedTune = autoTune;
            autoTune = null;
            applyUnguarded(0);
        }
        return false;
    }

    private TurretAutoTune finishedTune;

    // =====================================================================
    // Limit switches
    // =====================================================================

    private boolean switchesOn() { return USE_LIMIT_SWITCHES && (cwSwitch != null || ccwSwitch != null); }

    /** START: drive to the nearer switch and zero there (switches on and calibrated, not yet zeroed from one). */
    public void startHoming() {
        if (!switchesOn() || !SWITCHES_CALIBRATED || !HOME_AT_START || zeroFromSwitch) return;
        double estimate = getAngleDegrees();
        boolean toCcw = ccwSwitch != null && (cwSwitch == null || Double.isFinite(estimate) && estimate >= 0);
        switches.startHoming(toCcw, nowSec());
    }

    /** Turret Test + Tune: measure where both switches click (zero it pointing forward first). */
    public boolean startSwitchCalibration() {
        if (cwSwitch == null || ccwSwitch == null) {
            switches.setMessage(USE_LIMIT_SWITCHES ? "Calibration needs both switches (turretCW and turretCCW)"
                    : "Turn on Use limit switches first");
            return false;
        }
        if (!homed) {
            switches.setMessage("Zero the turret pointing forward first");
            return false;
        }
        SWITCHES_CALIBRATED = false;
        manualActive = false;
        switches.startCalibration(nowSec());
        return true;
    }

    /** True while homing, calibrating switches or auto-tuning (commands are ignored until done). */
    public boolean isBusy() { return switches.busy() || autoTune != null; }

    public String getSwitchMessage() { return switches.message(); }

    public String switchText() {
        if (!USE_LIMIT_SWITCHES) return "off (Robot Settings > Turret > Use limit switches)";
        return "CW " + (cwSwitch == null ? "MISSING" : cwSwitch.pressed() ? "PRESSED" : "open")
                + " | CCW " + (ccwSwitch == null ? "MISSING" : ccwSwitch.pressed() ? "PRESSED" : "open")
                + (SWITCHES_CALIBRATED ? String.format(Locale.US, " | at %.0f / %.0f deg", CW_SWITCH_DEG,
                CCW_SWITCH_DEG) : " | NOT calibrated");
    }

    // =====================================================================
    // Auto-tune
    // =====================================================================

    /** Turret Test + Tune: find kS start, kS, kV, kP, kD by itself (needs 100 deg of room each side). */
    public boolean startAutoTune() {
        if (!homed || isFaulted()) return false;
        manualActive = false;
        TurretAutoTune tune = new TurretAutoTune();
        if (!VOLTAGE_COMPENSATION || !TurretMath.batteryReadyForTune(getBatteryVoltage())) {
            tune.abort("Enable Voltage comp and use a valid battery of at least 10.0 V");
            finishedTune = tune;
            applyUnguarded(0);
            return false;
        }
        boolean ok = tune.start(getAngleDegrees(), minDegrees(), maxDegrees(), nowSec());
        autoTune = ok ? tune : null;
        finishedTune = ok ? null : tune;
        return ok;
    }

    /** Progress or result of the last auto-tune ("" if none). */
    public String autoTuneText() {
        TurretAutoTune t = autoTune != null ? autoTune : finishedTune;
        return t == null ? "" : t.message();
    }

    /** What each tried gain set did (last few lines), for when the auto-tune fails or warns. */
    public String autoTuneLog() {
        TurretAutoTune t = autoTune != null ? autoTune : finishedTune;
        if (t == null) return "";
        String[] lines = t.trialLog().split("\n");
        StringBuilder last = new StringBuilder();
        for (int i = Math.max(0, lines.length - 4); i < lines.length; i++) last.append(lines[i]).append('\n');
        return last.toString().trim();
    }

    /** True once, right after an auto-tune finished well (the caller saves Robot Settings). */
    public boolean takeAutoTuneSuccess() {
        boolean ok = finishedTune != null && finishedTune.phase() == TurretAutoTune.Phase.DONE;
        if (ok) finishedTune = null;
        return ok;
    }

    // =====================================================================
    // Manual control
    // =====================================================================

    /**
     * Joystick: stick -1..1, positive = counter-clockwise; the target moves at most MANUAL_DEGREES_PER_SECOND.
     * Held into a limit for SWING_CONFIRM_SEC, the target swings the other way round to the same direction.
     * Releasing the stick holds the last target.
     */
    public void manual(double stick) {
        clearIntercept();
        if (tick()) return;
        if (!homed || !Double.isFinite(stick)) {
            stop();
            status = homed ? "Manual released" : "Set the physical zero";
            return;
        }
        double now = nowSec();
        outOfReach = false;
        startManual(now);
        double dt = Math.max(0, Math.min(0.1, now - lastManualTime));
        lastManualTime = now;
        double rate = 0;
        if (Math.abs(stick) > 0.05) {
            rate = MANUAL_DEGREES_PER_SECOND * Math.max(-1, Math.min(1, stick));
            double next = manualTarget + Math.toRadians(rate) * dt;
            double lo = Math.toRadians(minDegrees()), hi = Math.toRadians(maxDegrees());
            if (next > hi || next < lo) {
                if (Double.isNaN(pastLimitSince)) pastLimitSince = now;
                if (now - pastLimitSince >= SWING_CONFIRM_SEC) {
                    next = TurretMath.wrapPastLimit(next, lo, hi);
                    pastLimitSince = Double.NaN;
                } else {
                    next = TurretMath.clamp(next, lo, hi);
                    rate = 0;
                }
            } else {
                pastLimitSince = Double.NaN;
            }
            manualTarget = next;
        } else {
            pastLimitSince = Double.NaN;
        }
        driveTo(Math.toDegrees(manualTarget), rate);
        status = travelLimited ? "Swinging the long way round" : !Double.isNaN(pastLimitSince)
                ? "At the limit: keep pushing to swing round" : "Manual turret";
    }

    /** Moves the joystick target by this many degrees (step tests), wrapping past a limit. */
    public void nudgeDegrees(double degrees) {
        if (!homed || !Double.isFinite(degrees) || isBusy()) return;
        startManual(nowSec());
        manualTarget = TurretMath.wrapPastLimit(manualTarget + Math.toRadians(degrees),
                Math.toRadians(minDegrees()), Math.toRadians(maxDegrees()));
    }

    private void startManual(double now) {
        if (manualActive) return;
        manualTarget = Math.toRadians(getAngleDegrees());
        lastManualTime = now;
        manualActive = true;
    }

    /** Goes to the matching angle inside the limits that is the shortest move from here. */
    public void goToDegrees(double degrees) {
        if (tick()) return;
        if (!homed || !Double.isFinite(degrees)) {
            stop();
            return;
        }
        manualActive = false;
        outOfReach = !TurretMath.reachable(Math.toRadians(degrees), Math.toRadians(minDegrees()),
                Math.toRadians(maxDegrees()));
        driveTo(shortestLegal(degrees), 0);
        status = travelLimited ? "Swinging the long way round" : "Holding angle";
    }

    /** Plain power with the limits enforced (no PID). For checking direction before tuning. */
    public void runPower(double power) {
        runPower(power, false);
    }

    /** The tuning UI can use voltage-normalized manual power; normal raw-power callers are unchanged. */
    public void runPower(double power, boolean normalizeTo12V) {
        if (tick()) return;
        manualActive = false;
        pid.reset();
        lastErrorDeg = Double.NaN;
        double p = Double.isFinite(power) ? Math.max(-RAW_MAX_POWER, Math.min(RAW_MAX_POWER, power)) : 0;
        if (homed) applyPower(p, normalizeTo12V);
        else applyUnguarded(p);   // not zeroed: the limits mean nothing yet
        targetDeg = Double.NaN;
        double angle = getAngleDegrees();
        travelLimited = homed && ((angle >= maxDegrees() && p > 0) || (angle <= minDegrees() && p < 0));
        status = !homed ? "Plain power (not zeroed: no limits!)" : travelLimited ? "At travel limit" : "Plain power";
    }

    // =====================================================================
    // Tracking
    // =====================================================================

    /** Match TeleOp: sweep to find the cell when there is no target yet (only when SEARCH_WHEN_LOST is on). */
    public void setSearchEnabled(boolean enabled) { searchEnabled = enabled; }

    /** Driver's Hive-side lock: -1 = AUTO (the UP cell), 0 / 1 = only that cell of our alliance. */
    public void setLockedCell(int cell) {
        targeting.setLockedCell(cell);
        visionTracker.setLockedCell(cell);
    }

    public void update(Pose pose, Velocity velocity, LLResult frame, boolean blue, boolean aim) {
        update(pose, velocity, frame, blue, aim, Double.NaN, true);
    }

    /** Autonomous: an odometry bearing for acquisition; stable vision trims it. */
    public void update(Pose pose, Velocity velocity, LLResult frame, boolean blue, boolean aim,
                       double fieldBearing, boolean visionTrim) {
        if (velocity == null) update(pose, Double.NaN, Double.NaN, Double.NaN, frame, blue, aim, fieldBearing, visionTrim);
        else update(pose, velocity.vx, velocity.vy, velocity.omega, frame, blue, aim, fieldBearing, visionTrim);
    }

    /** TeleOp: robot speed as plain numbers (inches/sec and radians/sec, field frame). */
    public void update(Pose pose, double vx, double vy, double omega, LLResult frame, boolean blue, boolean aim) {
        update(pose, vx, vy, omega, frame, blue, aim, Double.NaN, true);
    }

    private void update(Pose pose, double vx, double vy, double omega, LLResult frame, boolean blue, boolean aim,
                        double fieldBearing, boolean visionTrim) {
        update(pose, vx, vy, omega, frame, blue, aim, fieldBearing, visionTrim, Double.NaN, Double.NaN, Double.NaN);
    }

    /** Known field target for autonomous; the old bearing is retained as a legacy fallback. */
    public void updateFieldTarget(Pose pose, Velocity velocity, LLResult frame, boolean blue,
                                  double fieldBearing, boolean visionTrim, double targetX, double targetY, double targetHeight) {
        update(pose, velocity == null ? Double.NaN : velocity.vx, velocity == null ? Double.NaN : velocity.vy,
                velocity == null ? Double.NaN : velocity.omega, frame, blue, true, fieldBearing, visionTrim,
                targetX, targetY, targetHeight);
    }

    private void clearIntercept() { intercept = null; interceptHeight = Double.NaN; interceptRequested = false; }

    private void update(Pose pose, double vx, double vy, double omega, LLResult frame, boolean blue, boolean aim,
                        double fieldBearing, boolean visionTrim, double fieldX, double fieldY, double fieldHeight) {
        clearIntercept();
        if (tick()) return;
        double now = nowSec();
        if (!homed) {
            stop();
            targeting.reset();
            status = "Set the physical zero";
            return;
        }
        if (pose == null || !finite(pose.x(), pose.y(), pose.heading(), vx, vy, omega)) {
            // No odometry (Pinpoint missing or not ready): aim from the Limelight alone.
            targeting.reset();
            if (!Double.isFinite(fieldBearing)) {
                trackLimelightOnly(frame, blue, aim, now);
            } else {
                stop();
                status = "No odometry pose";
            }
            return;
        }
        visionKnown = false;
        targeting.record(now, pose.x(), pose.y(), pose.heading(), Math.toRadians(getAngleDegrees()), blue);
        targeting.observe(frame, blue, now);
        noteTags(targeting.tracker(), blue, now);

        boolean visible = targeting.seesTarget(now);
        boolean known = targeting.hasTarget();
        if (!aim) {
            stop();
            status = "Aim released";
            return;
        }
        if (!ControlExperiments.ODOMETRY_FALLBACK && !visible && !Double.isFinite(fieldBearing)) {
            stop();
            status = "Vision-only experiment: waiting for fresh target";
            return;
        }
        if (!known && !Double.isFinite(fieldBearing)) {
            if (searchEnabled && SEARCH_WHEN_LOST) {
                search(now);
            } else {
                stop();
                status = "Waiting for a stable alliance AprilTag";
            }
            return;
        }
        manualActive = false;
        searchTarget = Double.NaN;

        // Where the turret pivot will be after the loop latency.
        double heading = pose.heading() + omega * LEAD_SEC;
        double x = TurretTargeting.pivotX(pose.x() + vx * LEAD_SEC, heading);
        double y = TurretTargeting.pivotY(pose.y() + vy * LEAD_SEC, heading);
        double aimX = targeting.targetX(), aimY = targeting.targetY();
        if (MOVING_SHOT_LEAD && BALL_SPEED_IN_PER_SEC > 1) {
            // The ball keeps the robot's speed: aim that far back from the target so it is carried onto it.
            double flight = Math.hypot(aimX - x, aimY - y) / BALL_SPEED_IN_PER_SEC;
            aimX -= vx * flight;
            aimY -= vy * flight;
        }
        double visionBearing = Math.atan2(aimY - y, aimX - x);
        double bearing = fieldBearing;
        if (!Double.isFinite(bearing)) {
            bearing = visionBearing;
        } else if (visible && visionTrim && known) {
            double residual = TurretMath.wrap(visionBearing - bearing);
            double trimLimit = Math.toRadians(2);
            double trimWeight = ControlExperiments.WEIGHTED_VISION ? targeting.confidence(now) : 1;
            bearing += Math.max(-trimLimit, Math.min(trimLimit, residual * 0.35 * trimWeight));
        }
        // Use the SAME solved bearing and equivalent distance for aiming and flywheel speed.
        // Only request it with trusted position/height data. Old fixed-speed compensation remains the fallback.
        if (ControlExperiments.BALLISTIC_INTERCEPT && MOVING_SHOT_LEAD && ShotConfig.USE_SHOT_MODEL
                && ShotConfig.AUTO_SPEED_ENABLED) {
            boolean fieldKnown = finite(fieldX, fieldY, fieldHeight);
            double tx = fieldKnown ? fieldX : targeting.targetX();
            double ty = fieldKnown ? fieldY : targeting.targetY();
            double th = fieldKnown ? fieldHeight : targeting.targetHeight();
            if (fieldKnown || (known && Double.isFinite(th))) {
                interceptRequested = true;
                // Latency + fitted feed transit; include the rotational velocity of an offset pivot.
                double feedDelay = Double.isFinite(remainingReleaseDelaySec) ? remainingReleaseDelaySec
                        : ControlExperiments.RELEASE_DELAY_SEC;
                // Predict release geometry at the ball-exit instant, no earlier than the actuator lead.
                // Chassis heading at the actuator lead (not release) is still the aiming reference.
                double delay = Math.max(LEAD_SEC, ControlExperiments.clamp(feedDelay, 0, 0.35));
                double releaseHeading = pose.heading() + omega * delay;
                double rx = TurretTargeting.pivotX(pose.x() + vx * delay, releaseHeading);
                double ry = TurretTargeting.pivotY(pose.y() + vy * delay, releaseHeading);
                double offsetX = rx - (pose.x() + vx * delay);
                double offsetY = ry - (pose.y() + vy * delay);
                if (fieldKnown && known && visible && visionTrim
                        && Math.hypot(targeting.targetX() - tx, targeting.targetY() - ty) <= 12) {
                    // Keep the previously verified field map authoritative; vision can nudge it by at most 2 in.
                    double ex = targeting.targetX() - tx, ey = targeting.targetY() - ty;
                    double adjustment = Math.min(0.35, 2 / Math.max(1e-6, Math.hypot(ex, ey)));
                    tx += ex * adjustment; ty += ey * adjustment;
                }
                intercept = BallisticIntercept.solve(tx - rx, ty - ry, vx - omega * offsetY, vy + omega * offsetX,
                        th - ShotConfig.EXIT_HEIGHT_IN, ShotConfig.EXIT_FORWARD_IN, Math.toRadians(ShotConfig.LAUNCH_ANGLE_DEG));
                if (intercept != null) {
                    interceptHeight = th;
                    bearing = intercept.bearingRad;
                }
            }
        }
        double direction = Math.toDegrees(bearing - heading);
        // Dead zone (limits add up to less than a full turn): it waits at the nearer limit, but is NOT aimed.
        outOfReach = !TurretMath.reachable(Math.toRadians(direction), Math.toRadians(minDegrees()),
                Math.toRadians(maxDegrees()));
        double target = shortestLegal(direction);
        driveTo(target, outOfReach ? 0 : targetRate(target, now));
        status = outOfReach ? "Target in the DEAD ZONE: waiting at the limit" : travelLimited
                ? "Swinging the long way round" : visible && visionTrim
                ? "Limelight + odometry, cell " + targeting.targetCell() : "Odometry only";
    }

    // ---------------------- Limelight-only tracking (no odometry) ----------------------
    // The camera turns with the turret, so the cell's angle in the picture says how far the turret is off. Each
    // frame is matched to the turret angle WHEN THE PICTURE WAS TAKEN (a 0.5 s history), so camera delay does not
    // make it overshoot; the aim point is the per-tag cell centre from TargetTracker; one-frame jumps are ignored
    // and the target is lightly smoothed. It cannot predict the robot moving between frames, so fast spins lag a
    // little more than with odometry.
    private final TargetTracker visionTracker = new TargetTracker();
    private final java.util.ArrayDeque<double[]> angleHistory = new java.util.ArrayDeque<>();   // {time, deg}
    private double visionTargetDeg = Double.NaN, visionSeenAt = Double.NEGATIVE_INFINITY, lastVisionFrame = Double.NaN;
    private boolean visionKnown;
    private static final double VISION_HOLD_SEC = 0.7, VISION_FILTER_SEC = 0.05, VISION_MAX_JUMP_DEG = 25,
            VISION_MAX_FRAME_AGE_SEC = 0.25;

    private void trackLimelightOnly(LLResult frame, boolean blue, boolean aim, double now) {
        double angle = getAngleDegrees();
        angleHistory.addLast(new double[] {now, angle});
        while (angleHistory.size() > 1 && angleHistory.peekFirst()[0] < now - 0.5) angleHistory.removeFirst();

        if (frame != null && frame.getPipelineIndex() == ShotConfig.APRILTAG_PIPELINE) {
            double stamp = frame.getTimestamp();
            double age = (frame.getStaleness() + frame.getCaptureLatency() + frame.getTargetingLatency()) * 0.001;
            if (Double.isFinite(stamp) && Double.isFinite(age) && stamp != lastVisionFrame && age >= 0
                    && age <= VISION_MAX_FRAME_AGE_SEC) {
                lastVisionFrame = stamp;
                visionTracker.update(frame, blue, now, LimelightMount.FORWARD_METERS, LimelightMount.RIGHT_METERS);
                noteTags(visionTracker, blue, now);
                if (visionTracker.isVisible() && visionTracker.isCellUp()) {
                    // Error to the RIGHT means turn clockwise (negative angle), from where it pointed back then.
                    double seen = angleAt(now - age) - visionTracker.getAimErrorDeg();
                    if (Double.isFinite(seen)) {
                        double dt = now - visionSeenAt;
                        if (!Double.isFinite(visionTargetDeg) || dt > VISION_HOLD_SEC) {
                            visionTargetDeg = seen;
                            visionSeenAt = now;
                        } else if (Math.abs(seen - visionTargetDeg) <= VISION_MAX_JUMP_DEG) {
                            visionTargetDeg += (1 - Math.exp(-dt / VISION_FILTER_SEC)) * (seen - visionTargetDeg);
                            visionSeenAt = now;
                        }
                    }
                }
            }
        }
        visionKnown = Double.isFinite(visionTargetDeg) && now - visionSeenAt <= VISION_HOLD_SEC;
        if (!aim) {
            stop();
            status = "Aim released";
            return;
        }
        if (!visionKnown) {
            if (searchEnabled && SEARCH_WHEN_LOST) {
                search(now);
                status = "Limelight only: searching for our cell";
            } else {
                stop();
                status = "Limelight only: waiting for our cell in view";
            }
            return;
        }
        manualActive = false;
        searchTarget = Double.NaN;
        outOfReach = !TurretMath.reachable(Math.toRadians(visionTargetDeg), Math.toRadians(minDegrees()),
                Math.toRadians(maxDegrees()));
        driveTo(shortestLegal(visionTargetDeg), 0);
        status = outOfReach ? "Target in the DEAD ZONE: waiting at the limit" : "Limelight only (no odometry)";
    }

    /** Turret angle at an earlier time, from the history (interpolated). */
    private double angleAt(double time) {
        double[] prior = null;
        for (double[] s : angleHistory) {
            if (s[0] >= time) {
                if (prior == null || s[0] == prior[0]) return s[1];
                double f = (time - prior[0]) / (s[0] - prior[0]);
                return prior[1] + f * (s[1] - prior[1]);
            }
            prior = s;
        }
        return getAngleDegrees();
    }

    /** True while aiming from the Limelight alone (no odometry). */
    public boolean isLimelightOnly() { return visionKnown; }

    // ---------------------- tags seen (search pauses, wrong-alliance hint) ----------------------
    private double ourTagsSeenAt = Double.NEGATIVE_INFINITY, wrongTagsSeenAt = Double.NEGATIVE_INFINITY;
    private boolean lastBlue;

    private TargetTracker lastTracker;

    private void noteTags(TargetTracker tracker, boolean blue, double now) {
        lastBlue = blue;
        lastTracker = tracker;
        if (now - tracker.updatedAt() > 0.3) return;   // no fresh frame
        if (tracker.isVisible()) ourTagsSeenAt = now;
        if (tracker.getWrongAllianceTagCount() > 0) wrongTagsSeenAt = now;
    }

    /** What the camera sees right now, and why that is not a target (for the screen). */
    public String cameraText() {
        TargetTracker t = lastTracker;
        if (t == null || nowSec() - t.updatedAt() > 0.5) {
            return "NO FRESH FRAMES: Limelight not running / unplugged, not on pipeline "
                    + ShotConfig.APRILTAG_PIPELINE + ", or frames too old";
        }
        String ours = lastBlue ? "blue 38-45" : "red 30-37";
        if (t.getFrameTagCount() == 0) return "no tags in view";
        if (t.isVisible()) {
            return t.isCellUp() ? "our cell UP: tracking it" : String.format(java.util.Locale.US,
                    "our tags, but cell DOWN (%.0f in high, needs %.0f) - ignored", t.getTagHeightInches(),
                    LimelightMount.upThreshold(false));
        }
        if (t.getOurTagsNo3dCount() > 0) return "our tags, but NO 3D POSE: turn on Full 3D in the Limelight pipeline";
        return t.getFrameTagCount() + " tag(s), none ours (" + ours + ")";
    }

    /**
     * Shown when the camera sees only the OTHER alliance's tags: probably the wrong TeleOp (or alliance picked in
     * INIT). Empty otherwise.
     */
    public String wrongAllianceWarning() {
        double now = nowSec();
        if (now - wrongTagsSeenAt > 1.0 || now - ourTagsSeenAt < 2.0) return "";
        return lastBlue ? "Seeing only RED tags, but this is BLUE. Wrong TeleOp / alliance?"
                : "Seeing only BLUE tags, but this is RED. Wrong TeleOp / alliance?";
    }

    /**
     * Step-and-look search across +/- SEARCH_RANGE_DEG (inside the limits): it first looks where it is, then turns
     * SEARCH_STEP_DEG, stops and looks again for SEARCH_LOOK_SEC (the camera cannot read tags while turning). While
     * any of our tags are in view it keeps still (up to 3 s) so the cell can be confirmed.
     */
    private void search(double now) {
        outOfReach = false;
        double lo = Math.max(minDegrees(), -SEARCH_RANGE_DEG), hi = Math.min(maxDegrees(), SEARCH_RANGE_DEG);
        double angle = getAngleDegrees();
        if (!Double.isFinite(searchTarget)) {
            searchTarget = TurretMath.clamp(angle, lo, hi);
            searchLookStart = Double.NaN;
            searchStepStart = now;
        }
        // Arrived, or (untuned / sticky turret that never gets within 4 deg) stopped moving after the step.
        boolean still = Math.abs(getSpeedDegreesPerSecond()) < 15;
        boolean arrived = still && (Math.abs(angle - searchTarget) <= 4 || now - searchStepStart > 1.5);
        if (arrived && !Double.isFinite(searchLookStart)) searchLookStart = now;
        boolean ours = now - ourTagsSeenAt < 0.3;
        if (!ours) {
            searchTagsSince = Double.NaN;
        } else if (!Double.isFinite(searchTagsSince)) {
            searchTagsSince = now;
        }
        boolean holdForTags = ours && now - searchTagsSince < 3.0;
        if (Double.isFinite(searchLookStart) && now - searchLookStart >= SEARCH_LOOK_SEC && !holdForTags) {
            double step = Math.max(5, SEARCH_STEP_DEG);
            if (searchDirection > 0 && searchTarget >= hi - 0.5) searchDirection = -1;
            if (searchDirection < 0 && searchTarget <= lo + 0.5) searchDirection = 1;
            searchTarget = TurretMath.clamp(searchTarget + searchDirection * step, lo, hi);
            searchLookStart = Double.NaN;
            searchStepStart = now;
        }
        manualActive = false;
        driveTo(searchTarget, 0);
        lastTargetDeg = Double.NaN;
        status = !arrived ? "Searching: turning to the next spot"
                : ours ? "Searching: our tags in view, checking the cell" : "Searching: stopped, looking";
    }

    /** How fast the aim is moving (deg/s, smoothed): the feedforward for keeping up while the robot turns. */
    private double targetRate(double target, double now) {
        double dt = now - lastTargetTime;
        if (!Double.isFinite(lastTargetDeg) || !(dt > 0) || dt > 0.25 || Math.abs(target - lastTargetDeg) > 30) {
            targetRate = 0;
        } else {
            double raw = (target - lastTargetDeg) / dt;
            double gain = 1 - Math.exp(-dt / 0.08);
            targetRate += gain * (raw - targetRate);
        }
        lastTargetDeg = target;
        lastTargetTime = now;
        return targetRate;
    }

    public boolean hasTarget() { return targeting.hasTarget() || visionKnown; }

    /** Sweeping to find the cell (no target yet). */
    public boolean isSearching() { return Double.isFinite(searchTarget); }

    public boolean isStableCell(int expectedFirstTag) { return targeting.isStableCell(expectedFirstTag, nowSec()); }

    public boolean isFreshLoweredCell(int cell) { return targeting.isFreshLoweredCell(cell, nowSec()); }

    public HiveMotion.State getHiveState() { return targeting.hiveState(nowSec()); }

    /** The target is in the dead zone (out of reach between the limits): never counts as aimed. */
    public boolean isOutOfReach() { return outOfReach; }

    private boolean outOfReach;

    /** Feeding gate: has a target, is on it (not in the dead zone), is settled, and nothing is wrong. */
    public boolean isAimed() {
        return homed && !isFaulted() && !isBusy() && !outOfReach && hasTarget() && Double.isFinite(targetDeg)
                && (ControlExperiments.ODOMETRY_FALLBACK || isVisionFresh() || visionKnown)
                && !travelLimited && Math.abs(targetDeg - getAngleDegrees()) <= AIM_FIRE_TOLERANCE_DEGREES
                && Math.abs(getSpeedDegreesPerSecond() - targetRate) < 60;
    }

    // =====================================================================
    // Control and power
    // =====================================================================

    private double shortestLegal(double directionDeg) {
        double lo = Math.toRadians(minDegrees()), hi = Math.toRadians(maxDegrees());
        double from = Math.toRadians(getAngleDegrees());
        double previous = Double.isFinite(targetDeg) ? Math.toRadians(targetDeg) : Double.NaN;
        return Math.toDegrees(TurretMath.closestInTravel(Math.toRadians(directionDeg), from, previous, lo, hi));
    }

    /** One PID step toward {@code target} degrees (inside the limits), moving at {@code rateDeg} per second. */
    private void driveTo(double target, double rateDeg) {
        double now = nowSec();
        double dt = Double.isFinite(lastPidTime) ? now - lastPidTime : 0;
        lastPidTime = now;
        gains.kP = kP;
        gains.kI = kI;
        gains.kD = kD;
        gains.kS = kS;
        gains.kStatic = kS_START;
        gains.kV = ControlExperiments.TURRET_RATE_FEEDFORWARD ? kV : 0;
        gains.toleranceDeg = TOLERANCE_DEGREES;
        gains.iZoneDeg = I_ZONE_DEGREES;
        double angle = getAngleDegrees();
        double error = target - angle;
        if (ControlExperiments.GAIN_SCHEDULING) gains.kP *= ControlExperiments.gainScale(error, ControlExperiments.NEAR_TARGET_KP_SCALE);
        lastErrorDeg = error;
        double power = pid.update(error, getSpeedDegreesPerSecond(), rateDeg, dt, gains);
        applyPower(Math.max(-MAX_POWER, Math.min(MAX_POWER, power)), true);
        travelLimited = Math.abs(error) > 180;
        targetDeg = target;
    }

    /** Voltage scaling, then (when zeroed) the limit guard, then the switch block. */
    private void applyPower(double power, boolean normalizedTo12V) {
        if (isFaulted()) power = 0;
        double p = normalizedTo12V ? scaled(power) : power;
        if (homed) {
            p = TurretMath.guardPower(p, getAngleDegrees(), getSpeedDegreesPerSecond(), minDegrees(), maxDegrees(),
                    SLOW_ZONE_DEGREES, MAX_POWER);
        }
        applyUnguarded(p);
    }

    /** Read at most 20 Hz. A missing/invalid measurement is visible to tuning and cannot masquerade as 12 V. */
    public double getBatteryVoltage() {
        double now = nowSec();
        if (now - lastVoltageRead >= 0.05) {
            lastVoltageRead = now;
            measuredVoltage = Double.NaN;
            try {
                if (voltageSensor != null) {
                    double v = voltageSensor.getVoltage();
                    if (TurretMath.validBatteryVoltage(v)) {
                        measuredVoltage = v;
                        voltage = v;  // match control retains its last valid estimate if a reading fails
                    }
                }
            } catch (RuntimeException ignored) {
                // Auto-tune stops on the invalid reading; match control retains last valid compensation.
            }
        }
        return measuredVoltage;
    }

    /** Live factor used for 12 V-normalized requests. */
    public double getVoltageCompensationFactor() {
        getBatteryVoltage();
        return VOLTAGE_COMPENSATION ? 12.0 / voltage : 1.0;
    }

    /** 12 V power -> power for the battery right now. */
    private double scaled(double power) {
        if (!VOLTAGE_COMPENSATION || voltageSensor == null) return power;
        getBatteryVoltage();
        return TurretMath.voltageCompensatedPower(power, voltage);
    }

    /** Last stop before the motor: a pressed limit switch (when used) blocks power in its direction. */
    private void applyUnguarded(double power) {
        if (!Double.isFinite(power) || isFaulted()) power = 0;
        if (switchesOn() && power != 0) {
            if (power < 0 && cwSwitch != null && cwSwitch.pressed()) power = 0;
            if (power > 0 && ccwSwitch != null && ccwSwitch.pressed()) power = 0;
        }
        lastPower = power;
        lastCommandTime = nowSec();
        motor.setPower(power);
    }

    private double lastCommandTime = Double.NEGATIVE_INFINITY;
    /** Longest a power may stay on without a new command (see {@link #tick()}). */
    private static final double COMMAND_TIMEOUT_SEC = 0.15;

    // =====================================================================
    // Limits from the test OpMode
    // =====================================================================

    /** Degrees to the nearer limit (negative = past it), NaN before the zero is set. */
    public double getRoomToLimitDegrees() {
        if (!homed) return Double.NaN;
        double angle = getAngleDegrees();
        return Math.min(maxDegrees() - angle, angle - minDegrees());
    }

    public boolean setLeftLimitHere() {
        double angle = getAngleDegrees();
        if (!homed || angle <= LIMIT_SAFETY_DEG + 5) return false;
        LEFT_LIMIT_DEG = Math.min(MAX_LIMIT_DEG, angle - LIMIT_SAFETY_DEG);
        return true;
    }

    public boolean setRightLimitHere() {
        double angle = getAngleDegrees();
        if (!homed || angle >= -(LIMIT_SAFETY_DEG + 5)) return false;
        RIGHT_LIMIT_DEG = Math.min(MAX_LIMIT_DEG, -angle - LIMIT_SAFETY_DEG);
        return true;
    }

    // =====================================================================
    // Readouts
    // =====================================================================

    private static double ticksPerRad() { return ticksPerRevolution() / (2 * Math.PI); }

    public double getAngleDegrees() {
        return homed ? Math.toDegrees((motor.getCurrentPosition() - zeroTicks) / ticksPerRad()) : Double.NaN;
    }

    public double getTargetDegrees() { return targetDeg; }

    public double getPower() { return lastPower; }

    public double getSpeedDegreesPerSecond() { return Math.toDegrees(motor.getVelocity() / ticksPerRad()); }

    /** True while swinging the long way round, or waiting at a limit because the target is in the dead zone. */
    public boolean isTravelLimited() { return travelLimited || outOfReach; }

    public String getStatus() {
        String fault = safety.fault();
        return fault != null ? "FAULT: " + fault : status;
    }

    public boolean isFaulted() { return safety.fault() != null; }

    /** Clears a fault (after fixing the cause). Use with the turret pointing forward: it also re-zeros here. */
    public void clearFaultAndZeroHere() {
        safety.clear();
        setForwardZero();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret", "%s | %.0f deg -> %.0f | %s", getStatus(), getAngleDegrees(), targetDeg,
                isAimed() ? "AIMED" : hasTarget() ? "turning" : "no target");
        if (USE_LIMIT_SWITCHES && !switches.message().isEmpty()) telemetry.addData("Turret switches", switches.message());
        if (searchEnabled || hasTarget()) telemetry.addData("Camera", cameraText());
        String wrong = wrongAllianceWarning();
        if (!wrong.isEmpty()) telemetry.addLine("!! " + wrong + " !!");
    }

    public void stop() {
        clearIntercept();
        switches.cancel();
        autoTune = null;
        applyUnguarded(0);
        pid.reset();
        manualActive = false;
        travelLimited = false;
        targetDeg = Double.NaN;
        lastErrorDeg = Double.NaN;
        lastTargetDeg = Double.NaN;
        searchTarget = Double.NaN;
        outOfReach = false;
    }

    private static double nowSec() { return System.nanoTime() * 1e-9; }

    private static boolean finite(double... values) {
        for (double value : values) if (!Double.isFinite(value)) return false;
        return true;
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
}
