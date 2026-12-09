package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Turret subsystem (Continuous Rotation Servo, no encoder yet) with always-on Limelight auto-tracking
 * and Pinpoint odometry fallback.
 *
 * <p>HOW IT WORKS:
 * <ol>
 *   <li><b>Limelight sees our alliance's Hive tags:</b> The Limelight is mounted ON the turret, so
 *       {@link TargetTracker#getAimErrorDeg()} directly tells the turret how far left or right to turn.
 *       The turret turns to keep that error at 0 deg.</li>
 *   <li><b>Limelight cannot see the tags:</b> Pinpoint odometry + our alliance's Hive position keep the
 *       turret turned toward the Hive as if it were right in front of the robot, even when you spin around.</li>
 *   <li><b>No encoder drift fix:</b> Whenever Limelight sees the Hive and Pinpoint is available, the turret's
 *       estimated angle automatically re-syncs to reality so continuous-servo drift is wiped out.</li>
 * </ol>
 *
 * <p><b>TO TUNE OR CHANGE ANYTHING:</b> edit the variables in the 4 sections at the top of this file.
 */
public class Turret {

    // =========================================================================
    // 1. HARDWARE & DIRECTION  (change these to match your robot wiring)
    // =========================================================================

    /** Name of the Continuous Rotation Servo in the Driver Station Robot Configuration. */
    public static String SERVO_NAME = "turret";

    /**
     * +1.0 or -1.0.
     * Flip this to -1.0 if the turret spins AWAY from the Hive instead of toward it.
     */
    public static double SERVO_DIRECTION = 1.0;

    /** Power sent when stopped. Leave 0.0 unless your servo creeps slightly when stopped. */
    public static double SERVO_STOP_POWER = 0.0;

    // =========================================================================
    // 2. TURRET RANGE & SPEED ESTIMATE  (used because there is no encoder yet)
    // =========================================================================

    /** Turret angle when Play is pressed, in degrees (0 = pointing straight forward). */
    public static double START_ANGLE_DEG = 0.0;

    /**
     * true  = stop before hitting the physical hard stops (safe for wires / cables).
     * false = allow continuous 360-degree rotation (only if you have no physical stops!).
     */
    public static boolean USE_SOFT_LIMITS = true;

    /** Soft stop angles in degrees. Negative = left, Positive = right. (CAD hard stop is +/- 170 deg.) */
    public static double MAX_LEFT_DEG = -165.0;
    public static double MAX_RIGHT_DEG = 165.0;

    /** Wait this many degrees past the limit before unwinding all the way around through 0 deg. */
    public static double UNWRAP_MARGIN_DEG = 8.0;

    /**
     * Estimated turret rotation speed at power = 1.0 (degrees per second).
     * Used to track turret angle between camera sightings.
     * TO MEASURE: time how long a 90-deg turn takes at power 0.5 -> speed = (90 / seconds) * 2.
     */
    public static double MAX_SPEED_DEG_PER_SEC = 180.0;

    /** Turret pivot offset from the robot center, in inches (CAD: -63.5 mm = -2.5 in back, 0 in right). */
    public static double OFFSET_FORWARD_IN = -2.5;
    public static double OFFSET_RIGHT_IN = 0.0;

    // =========================================================================
    // 3. LIMELIGHT AUTO-TRACKING  (used whenever Limelight sees our Hive tags)
    // =========================================================================

    /** Turn power per degree of Limelight error. Raise if too slow; lower if it wobbles. */
    public static double LIMELIGHT_KP = 0.025;

    /** Damping (stops overshoot). Raise in tiny steps (0.0005) if it swings past; 0 = off. */
    public static double LIMELIGHT_KD = 0.001;

    /** Stop moving the turret once Limelight error is inside this many degrees. */
    public static double LIMELIGHT_TOLERANCE_DEG = 1.5;

    /** Turret counts as "AIMED" (green LEDs / fire gate) inside this many degrees. */
    public static double AIM_FIRE_TOLERANCE_DEG = 3.0;

    /** Smallest servo power used outside tolerance (helps overcome friction). Set 0.0 to turn off. */
    public static double MIN_POWER = 0.06;

    /** Fastest servo power allowed (0.0 to 1.0). Lower this if the turret whips too fast. */
    public static double MAX_POWER = 0.80;

    /** Wait this many seconds after losing tags before switching to odometry (ignores single dropped frames). */
    public static double TARGET_LOST_GRACE_SEC = 0.20;

    // =========================================================================
    // 4. ODOMETRY FALLBACK & ALLIANCE HIVE  (used when tags are NOT visible)
    // =========================================================================

    /** true = use Pinpoint odometry to keep aiming at the Hive when tags are out of view. */
    public static boolean USE_ODOMETRY_FALLBACK = true;

    /** Turn power per degree of odometry error when tags are not visible. */
    public static double ODOMETRY_KP = 0.020;

    /** Stop moving in odometry mode when within this many degrees of the target angle. */
    public static double ODOMETRY_TOLERANCE_DEG = 3.0;

    /**
     * true (recommended) = the first time Limelight sees our alliance's Hive, automatically save where
     * the Hive is in Pinpoint's coordinate frame. Works even if you start TeleOp without running Auton first!
     */
    public static boolean AUTO_LEARN_HIVE_FROM_LIMELIGHT = true;

    /**
     * Before Limelight sees the Hive for the first time (when USE_FIXED_FIELD_HIVE_COORDS is false),
     * assume the Hive starts this many inches straight in front of the robot.
     */
    public static double DEFAULT_HIVE_IN_FRONT_DIST_IN = 60.0;

    /**
     * false = use Pinpoint from wherever TeleOp started (auto-learns Hive from Limelight, assumes in front at first).
     * true  = Pinpoint is already in field-centered inches (from Auton), so use the fixed field coords below.
     */
    public static boolean USE_FIXED_FIELD_HIVE_COORDS = false;

    /** Field-centered coordinates (inches) of each alliance's Hive center (from SideRoute / AutoPaths). */
    public static double BLUE_HIVE_X_IN = 12.75;
    public static double BLUE_HIVE_Y_IN = 0.0;
    public static double RED_HIVE_X_IN = -12.75;
    public static double RED_HIVE_Y_IN = 0.0;

    // =========================================================================
    // Internal state
    // =========================================================================

    private CRServo servo;
    private boolean available = false;
    private String problem = "";

    private boolean blueAlliance = true;
    private double hiveX = BLUE_HIVE_X_IN;
    private double hiveY = BLUE_HIVE_Y_IN;
    private boolean hivePositionKnown = false;
    private boolean hiveLearnedFromVision = false;

    /** Estimated turret angle relative to robot front (+ = right/CW, - = left/CCW), degrees. */
    private double estimatedAngleDeg = START_ANGLE_DEG;
    private double targetAngleDeg = START_ANGLE_DEG;
    private double lastErrorDeg = 0.0;
    private double lastMotionPower = 0.0;

    private double lastUpdateSec = Double.NaN;
    private double lastVisionSeenSec = Double.NEGATIVE_INFINITY;
    private boolean wasVisionTracking = false;
    private double lastVisionErrorDeg = 0.0;

    private boolean trackingVision = false;
    private boolean trackingOdometry = false;
    private String modeText = "Off";

    /**
     * Initializes the turret CRServo safely (never crashes the OpMode if the servo is unplugged or unnamed).
     */
    public boolean init(HardwareMap hwMap, boolean blueAlliance) {
        this.blueAlliance = blueAlliance;
        servo = null;
        available = false;
        problem = "";
        try {
            servo = hwMap.get(CRServo.class, SERVO_NAME);
            servo.setPower(SERVO_STOP_POWER);
            available = true;
        } catch (RuntimeException e) {
            servo = null;
            available = false;
            problem = "Turret servo \"" + SERVO_NAME + "\" not found in config";
        }
        reset(blueAlliance);
        return available;
    }

    /** Updates alliance color (call during init_loop if alliance can still change). */
    public void setAlliance(boolean blueAlliance) {
        if (this.blueAlliance != blueAlliance) {
            this.blueAlliance = blueAlliance;
            resetHiveGuess();
        }
    }

    /** Resets turret angle estimate and tracking state (call at start of TeleOp). */
    public void reset(boolean blueAlliance) {
        this.blueAlliance = blueAlliance;
        estimatedAngleDeg = START_ANGLE_DEG;
        targetAngleDeg = START_ANGLE_DEG;
        lastErrorDeg = 0.0;
        lastMotionPower = 0.0;
        lastUpdateSec = Double.NaN;
        lastVisionSeenSec = Double.NEGATIVE_INFINITY;
        wasVisionTracking = false;
        lastVisionErrorDeg = 0.0;
        trackingVision = false;
        trackingOdometry = false;
        modeText = available ? "Ready" : problem;
        resetHiveGuess();
    }

    private void resetHiveGuess() {
        hiveLearnedFromVision = false;
        if (USE_FIXED_FIELD_HIVE_COORDS) {
            hiveX = blueAlliance ? BLUE_HIVE_X_IN : RED_HIVE_X_IN;
            hiveY = blueAlliance ? BLUE_HIVE_Y_IN : RED_HIVE_Y_IN;
            hivePositionKnown = true;
        } else {
            hivePositionKnown = false;
        }
    }

    /**
     * Call once per loop. Always auto-tracks our alliance's Hive:
     * uses Limelight when tags are visible, and Pinpoint odometry when tags are not visible.
     *
     * @param tracker   TargetTracker already updated for this alliance (may be null)
     * @param robotPose latest Pinpoint pose in inches/radians (may be null if Pinpoint is unavailable)
     * @param nowSec    current OpMode clock in seconds
     */
    public void update(TargetTracker tracker, Pose robotPose, double nowSec) {
        // 1) Update elapsed time and integrate our no-encoder angle estimate from last loop's power.
        double dt = 0.0;
        if (!Double.isNaN(lastUpdateSec)) {
            double rawDt = nowSec - lastUpdateSec;
            if (rawDt > 0.0 && rawDt <= 0.25) {
                dt = rawDt;
            }
        }
        lastUpdateSec = nowSec;

        estimatedAngleDeg += lastMotionPower * MAX_SPEED_DEG_PER_SEC * dt;
        if (USE_SOFT_LIMITS) {
            estimatedAngleDeg = clamp(estimatedAngleDeg, MAX_LEFT_DEG, MAX_RIGHT_DEG);
        }

        // 2) If we don't have a fixed field Hive yet, place the initial guess straight in front of start pose.
        if (!hivePositionKnown && robotPose != null) {
            hiveX = robotPose.x() + DEFAULT_HIVE_IN_FRONT_DIST_IN * Math.cos(robotPose.heading());
            hiveY = robotPose.y() + DEFAULT_HIVE_IN_FRONT_DIST_IN * Math.sin(robotPose.heading());
            hivePositionKnown = true;
        }

        // 3) Compute turret pivot position and where the Hive is relative to the robot's front.
        double hiveFromRobotFrontDeg = Double.NaN;
        double pivotX = 0.0, pivotY = 0.0;
        double h = 0.0;
        if (robotPose != null) {
            h = robotPose.heading();
            pivotX = robotPose.x() + OFFSET_FORWARD_IN * Math.cos(h) + OFFSET_RIGHT_IN * Math.sin(h);
            pivotY = robotPose.y() + OFFSET_FORWARD_IN * Math.sin(h) - OFFSET_RIGHT_IN * Math.cos(h);
            if (hivePositionKnown) {
                hiveFromRobotFrontDeg = wrapDeg(Math.toDegrees(h - Math.atan2(hiveY - pivotY, hiveX - pivotX)));
            }
        }

        // 4) Choose tracking source: Limelight first, then Odometry fallback.
        trackingVision = false;
        trackingOdometry = false;
        double motionPower = 0.0;

        if (tracker != null && tracker.isVisible()) {
            // --- LIMELIGHT TRACKING ---
            trackingVision = true;
            lastVisionSeenSec = nowSec;
            double errorDeg = tracker.getAimErrorDeg(); // + = target is to the RIGHT of turret
            lastErrorDeg = errorDeg;

            double derivative = 0.0;
            if (wasVisionTracking && dt > 1e-4) {
                derivative = (errorDeg - lastVisionErrorDeg) / dt;
            }
            lastVisionErrorDeg = errorDeg;
            wasVisionTracking = true;

            if (Math.abs(errorDeg) > LIMELIGHT_TOLERANCE_DEG) {
                motionPower = applyPowerLimits(LIMELIGHT_KP * errorDeg + LIMELIGHT_KD * derivative);
            }

            // Learn Hive location in Pinpoint's frame (once), and re-sync estimated turret angle to wipe out drift.
            if (robotPose != null) {
                if (AUTO_LEARN_HIVE_FROM_LIMELIGHT && !USE_FIXED_FIELD_HIVE_COORDS
                        && !hiveLearnedFromVision && tracker.hasDistance()) {
                    double distIn = tracker.getDistanceInches();
                    double worldAngleToHive = h - Math.toRadians(estimatedAngleDeg + errorDeg);
                    hiveX = pivotX + distIn * Math.cos(worldAngleToHive);
                    hiveY = pivotY + distIn * Math.sin(worldAngleToHive);
                    hivePositionKnown = true;
                    hiveLearnedFromVision = true;
                    hiveFromRobotFrontDeg = wrapDeg(Math.toDegrees(h - Math.atan2(hiveY - pivotY, hiveX - pivotX)));
                }
                if (!Double.isNaN(hiveFromRobotFrontDeg)) {
                    double synced = wrapDeg(hiveFromRobotFrontDeg - errorDeg);
                    if (!USE_SOFT_LIMITS || (synced >= MAX_LEFT_DEG - 10.0 && synced <= MAX_RIGHT_DEG + 10.0)) {
                        estimatedAngleDeg = USE_SOFT_LIMITS ? clamp(synced, MAX_LEFT_DEG, MAX_RIGHT_DEG) : synced;
                    }
                    targetAngleDeg = chooseReachableAngle(hiveFromRobotFrontDeg);
                }
            }
            modeText = Math.abs(errorDeg) <= AIM_FIRE_TOLERANCE_DEG ? "Limelight (AIMED)" : "Limelight tracking";

        } else {
            wasVisionTracking = false;
            boolean inGrace = (nowSec - lastVisionSeenSec) < TARGET_LOST_GRACE_SEC;

            if (inGrace) {
                // Brief camera flicker: hold steady instead of twitching.
                motionPower = 0.0;
                modeText = "Hold (camera flicker)";
            } else if (USE_ODOMETRY_FALLBACK && !Double.isNaN(hiveFromRobotFrontDeg)) {
                // --- ODOMETRY FALLBACK TRACKING ---
                trackingOdometry = true;
                targetAngleDeg = chooseReachableAngle(hiveFromRobotFrontDeg);
                double odoError = USE_SOFT_LIMITS
                        ? (targetAngleDeg - estimatedAngleDeg)
                        : wrapDeg(targetAngleDeg - estimatedAngleDeg);
                lastErrorDeg = odoError;

                if (Math.abs(odoError) > ODOMETRY_TOLERANCE_DEG) {
                    motionPower = applyPowerLimits(ODOMETRY_KP * odoError);
                }
                modeText = "Odometry tracking";
            } else {
                lastErrorDeg = 0.0;
                motionPower = 0.0;
                modeText = robotPose == null ? "No tags & no Pinpoint" : "No target";
            }
        }

        // 5) Soft-limit guard so we don't drive into physical cable/hard stops.
        if (USE_SOFT_LIMITS) {
            if (estimatedAngleDeg >= MAX_RIGHT_DEG && motionPower > 0) motionPower = 0.0;
            if (estimatedAngleDeg <= MAX_LEFT_DEG && motionPower < 0) motionPower = 0.0;
        }

        // 6) Command the CRServo.
        writeServo(motionPower);
    }

    /** Stops the turret servo immediately. */
    public void stop() {
        writeServo(0.0);
        trackingVision = false;
        trackingOdometry = false;
        modeText = "Stopped";
    }

    private void writeServo(double motionPower) {
        lastMotionPower = motionPower;
        if (servo == null) return;
        double cmd = (motionPower == 0.0) ? SERVO_STOP_POWER : clamp(motionPower * SERVO_DIRECTION * (MotorDirections.TURRET_REVERSED ? -1.0 : 1.0), -1.0, 1.0);
        servo.setPower(cmd);
    }

    private double applyPowerLimits(double rawPower) {
        double p = clamp(rawPower, -MAX_POWER, MAX_POWER);
        if (MIN_POWER > 0 && Math.abs(p) < MIN_POWER) {
            p = MIN_POWER * Math.signum(p);
        }
        return clamp(p, -MAX_POWER, MAX_POWER);
    }

    /**
     * Picks the reachable turret angle closest to {@code desiredDeg}, staying inside [MAX_LEFT_DEG, MAX_RIGHT_DEG]
     * without chattering across the +/- 180 deg back deadzone.
     */
    private double chooseReachableAngle(double desiredDeg) {
        if (!USE_SOFT_LIMITS) return desiredDeg;

        // If target is behind the robot in the deadzone, hold whichever stop side we are already near.
        if (desiredDeg > MAX_RIGHT_DEG || desiredDeg < MAX_LEFT_DEG) {
            return estimatedAngleDeg >= 0 ? MAX_RIGHT_DEG : MAX_LEFT_DEG;
        }
        // Prevent chattering at the stop edge: wait UNWRAP_MARGIN_DEG past the stop before swinging 330 deg around.
        if (estimatedAngleDeg > MAX_RIGHT_DEG - 25.0 && desiredDeg < MAX_LEFT_DEG + UNWRAP_MARGIN_DEG) {
            return MAX_RIGHT_DEG;
        }
        if (estimatedAngleDeg < MAX_LEFT_DEG + 25.0 && desiredDeg > MAX_RIGHT_DEG - UNWRAP_MARGIN_DEG) {
            return MAX_LEFT_DEG;
        }
        return desiredDeg;
    }

    // =========================================================================
    // Getters & Telemetry
    // =========================================================================

    /** @return true when Limelight sees our Hive and turret error is inside {@link #AIM_FIRE_TOLERANCE_DEG}. */
    public boolean isAimed() {
        return trackingVision && Math.abs(lastErrorDeg) <= AIM_FIRE_TOLERANCE_DEG;
    }

    public boolean isAvailable() { return available; }
    public boolean isTrackingVision() { return trackingVision; }
    public boolean isTrackingOdometry() { return trackingOdometry; }
    public double getEstimatedAngleDeg() { return estimatedAngleDeg; }
    public double getTargetAngleDeg() { return targetAngleDeg; }
    public double getErrorDeg() { return lastErrorDeg; }
    public double getLastMotionPower() { return lastMotionPower; }
    public String getModeText() { return available ? modeText : problem; }

    /** Adds concise turret status lines to Driver Station telemetry. */
    public void addTelemetry(Telemetry telemetry, boolean showDebug) {
        if (!available) {
            telemetry.addData("Turret", problem);
            return;
        }
        telemetry.addData("Turret", "%s  err %+.1f deg  est %+.0f deg",
                modeText, lastErrorDeg, estimatedAngleDeg);
        if (showDebug) {
            telemetry.addData("Turret debug", "target %+.0f deg  pwr %+.2f  hive (%.1f, %.1f)%s",
                    targetAngleDeg, lastMotionPower, hiveX, hiveY,
                    hiveLearnedFromVision ? " [vision]" : " [guess]");
        }
    }

    private static double wrapDeg(double deg) {
        double d = (deg + 180.0) % 360.0;
        if (d < 0) d += 360.0;
        return d - 180.0;
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}
