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
    // 5. DEADZONE & MANUAL OVERRIDE
    // =========================================================================

    /**
     * Once the Hive is behind the cable limits the turret parks at the nearest limit and reports "in deadzone"
     * (red strobe LEDs). It leaves the deadzone once the target is this many degrees back inside the limits.
     */
    public static double DEADZONE_HYSTERESIS_DEG = 3.0;

    /** Driver 2 right stick: ignore stick values smaller than this. */
    public static double MANUAL_DEADBAND = 0.12;

    /** Driver 2 right stick: servo power at full stick. */
    public static double MANUAL_MAX_POWER = 0.6;

    // =========================================================================
    // 6. SHOOT WHILE MOVING
    // =========================================================================

    /**
     * true = lead the shot while driving. A ball keeps the robot's sideways/forward speed after it leaves, so the
     * turret aims at a "virtual Hive" = real Hive minus (robot velocity x ball flight time), and the flywheel
     * speed is picked for the distance to that virtual Hive.
     */
    public static boolean SHOOT_WHILE_MOVING = true;

    /**
     * TUNE: 1.0 = pure physics. Balls land BEHIND the direction you drive (they trail) = raise it (1.1, 1.2);
     * balls land AHEAD of it = lower it.
     */
    public static double MOVING_LEAD_SCALE = 1.0;

    /** Extra time (s) from "fire" until the ball leaves the shooter (feed travel). Added to the flight time. */
    public static double MOVING_RELEASE_DELAY_SEC = 0.10;

    /** Below this robot speed (in/s) no lead is used, so odometry noise never wiggles a standing shot. */
    public static double MOVING_MIN_SPEED_IN_PER_SEC = 4.0;

    /** Largest lead the turret may add (degrees), a safety cap. */
    public static double MOVING_MAX_LEAD_DEG = 25.0;

    /** Smoothing of the measured robot velocity (0..1, 1 = none). */
    public static double VELOCITY_FILTER = 0.35;

    // =========================================================================
    // Internal state
    // =========================================================================

    private static final int CELLS = 2;

    private CRServo servo;
    private boolean available = false;
    private String problem = "";

    private boolean blueAlliance = true;
    /** Learned / fixed position of each CELL (Hive side) in Pinpoint's frame. */
    private final double[] cellX = new double[CELLS];
    private final double[] cellY = new double[CELLS];
    private final boolean[] cellKnown = new boolean[CELLS];
    private final boolean[] cellLearned = new boolean[CELLS];
    /** Cell the odometry fallback aims at: the driver's locked side, else the last cell Limelight tracked. */
    private int lockedCell = -1;
    private int lastSeenCell = 0;
    private double hiveX = BLUE_HIVE_X_IN;
    private double hiveY = BLUE_HIVE_Y_IN;
    private boolean hivePositionKnown = false;
    private double odoDistanceIn = Double.NaN;

    // Shoot while moving
    private double velX = 0.0, velY = 0.0;          // filtered robot field velocity, in/s
    private double prevPoseX = Double.NaN, prevPoseY = Double.NaN;
    private double lastAimHeightIn = Double.NaN;    // the Hive does not move up or down
    private double leadDeg = 0.0;                   // added turret angle (+ = right) for the moving shot
    private double shotDistanceIn = Double.NaN;     // distance to the virtual Hive while leading, else NaN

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
    private boolean inDeadzone = false;
    /** true while the turret has something to aim at (vision, odometry, or the short camera-flicker hold). */
    private boolean haveTarget = false;
    private boolean manual = false;
    private double manualInput = 0.0;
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
        velX = velY = 0.0;
        prevPoseX = prevPoseY = Double.NaN;
        leadDeg = 0.0;
        shotDistanceIn = Double.NaN;
        lastUpdateSec = Double.NaN;
        lastVisionSeenSec = Double.NEGATIVE_INFINITY;
        wasVisionTracking = false;
        lastVisionErrorDeg = 0.0;
        trackingVision = false;
        trackingOdometry = false;
        inDeadzone = false;
        manual = false;
        manualInput = 0.0;
        modeText = available ? "Ready" : problem;
        resetHiveGuess();
    }

    private void resetHiveGuess() {
        hivePositionKnown = false;
        odoDistanceIn = Double.NaN;
        for (int c = 0; c < CELLS; c++) {
            cellLearned[c] = false;
            if (USE_FIXED_FIELD_HIVE_COORDS) {
                cellX[c] = blueAlliance ? BLUE_HIVE_X_IN : RED_HIVE_X_IN;
                cellY[c] = blueAlliance ? BLUE_HIVE_Y_IN : RED_HIVE_Y_IN;
                cellKnown[c] = true;
            } else {
                cellKnown[c] = false;
            }
        }
    }

    /**
     * Autonomous: the exact position of one Hive cell in the odometry's frame (inches), known from the field map
     * because the robot starts on a known spot. Counts as learned: odometry aim and distance work from the first
     * loop, and the Limelight does not overwrite it (it still re-syncs the turret angle). Call after {@link #reset}.
     */
    public void setKnownCell(int cell, double xIn, double yIn) {
        if (cell != 0 && cell != 1 || !Double.isFinite(xIn) || !Double.isFinite(yIn)) return;
        cellX[cell] = xIn;
        cellY[cell] = yIn;
        cellKnown[cell] = true;
        cellLearned[cell] = true;
    }

    /** Which Hive side odometry should aim at when tags are out of view: -1 = AUTO, 0 / 1 = that cell. */
    public void setLockedCell(int cell) {
        lockedCell = (cell == 0 || cell == 1) ? cell : -1;
    }

    /**
     * Driver 2 manual turret input (-1..1, + = turn right). While outside {@link #MANUAL_DEADBAND} the stick drives
     * the turret (still inside the cable limits); releasing it goes straight back to automatic tracking.
     */
    public void setManualInput(double stick) {
        manualInput = Double.isNaN(stick) ? 0.0 : clamp(stick, -1.0, 1.0);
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

        boolean visible = tracker != null && tracker.isVisible();
        int seenCell = visible ? tracker.getTrackedCell() : -1;
        if (seenCell >= 0) lastSeenCell = seenCell;
        int cell = visible && seenCell >= 0 ? seenCell : (lockedCell >= 0 ? lockedCell : lastSeenCell);

        // 2) If no cell position is known yet, place the initial guess straight in front of the start pose.
        if (!cellKnown[0] && !cellKnown[1] && robotPose != null) {
            for (int c = 0; c < CELLS; c++) {
                cellX[c] = robotPose.x() + DEFAULT_HIVE_IN_FRONT_DIST_IN * Math.cos(robotPose.heading());
                cellY[c] = robotPose.y() + DEFAULT_HIVE_IN_FRONT_DIST_IN * Math.sin(robotPose.heading());
                cellKnown[c] = true;
            }
        }
        selectHive(cell);

        // 3) Compute turret pivot position and where the Hive is relative to the robot's front.
        double hiveFromRobotFrontDeg = Double.NaN;
        double pivotX = 0.0, pivotY = 0.0;
        double h = 0.0;
        odoDistanceIn = Double.NaN;
        if (robotPose != null && dt > 1e-4 && !Double.isNaN(prevPoseX)) {
            double a = clamp(VELOCITY_FILTER, 0.0, 1.0);
            velX += a * ((robotPose.x() - prevPoseX) / dt - velX);
            velY += a * ((robotPose.y() - prevPoseY) / dt - velY);
        } else if (robotPose == null) {
            velX = velY = 0.0;
        }
        prevPoseX = robotPose != null ? robotPose.x() : Double.NaN;
        prevPoseY = robotPose != null ? robotPose.y() : Double.NaN;
        if (visible && !Double.isNaN(tracker.getAimHeightInches())) lastAimHeightIn = tracker.getAimHeightInches();
        leadDeg = 0.0;
        shotDistanceIn = Double.NaN;

        if (robotPose != null) {
            h = robotPose.heading();
            pivotX = robotPose.x() + OFFSET_FORWARD_IN * Math.cos(h) + OFFSET_RIGHT_IN * Math.sin(h);
            pivotY = robotPose.y() + OFFSET_FORWARD_IN * Math.sin(h) - OFFSET_RIGHT_IN * Math.cos(h);
            if (hivePositionKnown) {
                hiveFromRobotFrontDeg = wrapDeg(Math.toDegrees(h - Math.atan2(hiveY - pivotY, hiveX - pivotX)));
                if (cellLearned[cell] || USE_FIXED_FIELD_HIVE_COORDS) {
                    odoDistanceIn = Math.hypot(hiveX - pivotX, hiveY - pivotY);
                }
            }
        }

        // 4) Choose tracking source: Limelight first, then Odometry fallback.
        trackingVision = false;
        trackingOdometry = false;
        double motionPower = 0.0;
        double desiredDeg = Double.NaN;   // turret angle (robot frame) that would point at the Hive

        if (visible) {
            // --- LIMELIGHT TRACKING ---
            trackingVision = true;
            lastVisionSeenSec = nowSec;
            double rawErrorDeg = tracker.getAimErrorDeg(); // + = target is to the RIGHT of turret
            if (robotPose != null) {
                double d = tracker.hasDistance() ? tracker.getDistanceInches() : odoDistanceIn;
                computeLead(pivotX, pivotY, h - Math.toRadians(estimatedAngleDeg + rawErrorDeg), d);
            }
            double errorDeg = rawErrorDeg + leadDeg;   // aim at the virtual Hive while moving
            lastErrorDeg = errorDeg;

            double derivative = 0.0;
            if (wasVisionTracking && dt > 1e-4) {
                derivative = (errorDeg - lastVisionErrorDeg) / dt;
            }
            lastVisionErrorDeg = errorDeg;
            wasVisionTracking = true;

            desiredDeg = wrapDeg(estimatedAngleDeg + errorDeg);   // includes the moving-shot lead

            // Learn this cell's location in Pinpoint's frame (once), and re-sync the turret angle to wipe out drift.
            if (robotPose != null) {
                if (AUTO_LEARN_HIVE_FROM_LIMELIGHT && !USE_FIXED_FIELD_HIVE_COORDS
                        && !cellLearned[cell] && tracker.hasDistance()) {
                    double distIn = tracker.getDistanceInches();
                    double worldAngleToHive = h - Math.toRadians(estimatedAngleDeg + rawErrorDeg);
                    cellX[cell] = pivotX + distIn * Math.cos(worldAngleToHive);
                    cellY[cell] = pivotY + distIn * Math.sin(worldAngleToHive);
                    cellKnown[cell] = true;
                    cellLearned[cell] = true;
                    // The other side of the same Hive is only inches away: use it as a guess until it is seen.
                    int other = 1 - cell;
                    if (!cellLearned[other]) {
                        cellX[other] = cellX[cell];
                        cellY[other] = cellY[cell];
                        cellKnown[other] = true;
                    }
                    selectHive(cell);
                    hiveFromRobotFrontDeg = wrapDeg(Math.toDegrees(h - Math.atan2(hiveY - pivotY, hiveX - pivotX)));
                    odoDistanceIn = distIn;
                }
                if (!Double.isNaN(hiveFromRobotFrontDeg)) {
                    double synced = wrapDeg(hiveFromRobotFrontDeg - rawErrorDeg);
                    if (!USE_SOFT_LIMITS || (synced >= MAX_LEFT_DEG - 10.0 && synced <= MAX_RIGHT_DEG + 10.0)) {
                        estimatedAngleDeg = USE_SOFT_LIMITS ? clamp(synced, MAX_LEFT_DEG, MAX_RIGHT_DEG) : synced;
                    }
                    desiredDeg = wrapDeg(hiveFromRobotFrontDeg + leadDeg);
                }
            }

            updateDeadzone(desiredDeg);
            targetAngleDeg = chooseReachableAngle(desiredDeg);
            if (inDeadzone) {
                // Target is behind the cable limits: park at the limit instead of chasing the camera error.
                motionPower = driveToAngle(targetAngleDeg, ODOMETRY_KP, ODOMETRY_TOLERANCE_DEG);
                modeText = "DEADZONE (Hive behind cable limit)";
            } else {
                if (Math.abs(errorDeg) > LIMELIGHT_TOLERANCE_DEG) {
                    motionPower = applyPowerLimits(LIMELIGHT_KP * errorDeg + LIMELIGHT_KD * derivative);
                }
                modeText = Math.abs(errorDeg) <= AIM_FIRE_TOLERANCE_DEG ? "Limelight (AIMED)" : "Limelight tracking";
            }

        } else {
            wasVisionTracking = false;
            boolean inGrace = (nowSec - lastVisionSeenSec) < TARGET_LOST_GRACE_SEC;

            if (inGrace) {
                // Brief camera flicker (e.g. a ball crossing the lens mid-volley): hold steady instead of twitching.
                motionPower = 0.0;
                modeText = inDeadzone ? "DEADZONE (hold)" : "Hold (camera flicker)";
            } else if (USE_ODOMETRY_FALLBACK && !Double.isNaN(hiveFromRobotFrontDeg)) {
                // --- ODOMETRY FALLBACK TRACKING ---
                trackingOdometry = true;
                computeLead(pivotX, pivotY, Math.atan2(hiveY - pivotY, hiveX - pivotX), odoDistanceIn);
                desiredDeg = wrapDeg(hiveFromRobotFrontDeg + leadDeg);
                updateDeadzone(desiredDeg);
                targetAngleDeg = chooseReachableAngle(desiredDeg);
                lastErrorDeg = USE_SOFT_LIMITS
                        ? (targetAngleDeg - estimatedAngleDeg)
                        : wrapDeg(targetAngleDeg - estimatedAngleDeg);
                motionPower = driveToAngle(targetAngleDeg, ODOMETRY_KP, ODOMETRY_TOLERANCE_DEG);
                modeText = inDeadzone ? "DEADZONE (Hive behind cable limit)" : "Odometry tracking";
            } else {
                inDeadzone = false;
                lastErrorDeg = 0.0;
                motionPower = 0.0;
                modeText = robotPose == null ? "No tags & no Pinpoint" : "No target";
            }
        }

        haveTarget = trackingVision || trackingOdometry
                || (!visible && (nowSec - lastVisionSeenSec) < TARGET_LOST_GRACE_SEC);

        // 5) Driver 2 manual override (right stick). Releasing it hands control straight back to auto.
        manual = Math.abs(manualInput) > MANUAL_DEADBAND;
        if (manual) {
            double scaled = (Math.abs(manualInput) - MANUAL_DEADBAND) / (1.0 - MANUAL_DEADBAND);
            motionPower = Math.signum(manualInput) * scaled * MANUAL_MAX_POWER;
            modeText = "MANUAL (G2 right stick)";
        }

        // 6) Soft-limit guard so we NEVER drive into the physical cable/hard stops.
        if (USE_SOFT_LIMITS) {
            if (estimatedAngleDeg >= MAX_RIGHT_DEG && motionPower > 0) motionPower = 0.0;
            if (estimatedAngleDeg <= MAX_LEFT_DEG && motionPower < 0) motionPower = 0.0;
        }

        // 7) Command the CRServo.
        writeServo(motionPower);
    }

    /**
     * Shoot while moving. The ball keeps the robot's velocity, so relative to the robot the Hive seems to move by
     * -velocity x time. Aim at that "virtual Hive": V = Hive - v * (release delay + flight time), where the flight
     * time comes from the shot model at V's own distance (3 rounds, it settles fast). Sets {@link #leadDeg}
     * (extra turret angle, + = right) and {@link #shotDistanceIn} (distance to V for the flywheel).
     *
     * @param worldAngleRad field angle from the turret pivot to the real Hive (Pedro frame, CCW +)
     * @param distIn        distance from the turret pivot to the real Hive (NaN = unknown, no lead)
     */
    private void computeLead(double pivotX, double pivotY, double worldAngleRad, double distIn) {
        leadDeg = 0.0;
        shotDistanceIn = Double.NaN;
        if (!SHOOT_WHILE_MOVING || Double.isNaN(distIn) || distIn <= 1.0 || Double.isNaN(lastAimHeightIn)) return;
        double vx = velX * MOVING_LEAD_SCALE, vy = velY * MOVING_LEAD_SCALE;
        if (Math.hypot(velX, velY) < MOVING_MIN_SPEED_IN_PER_SEC) return;

        double tx = distIn * Math.cos(worldAngleRad), ty = distIn * Math.sin(worldAngleRad);   // Hive from pivot
        double cosA = Math.cos(Math.toRadians(ShotConfig.LAUNCH_ANGLE_DEG));
        double vxT = tx, vyT = ty, d = distIn;
        for (int i = 0; i < 3; i++) {
            double ballSpeed = ShotModel.ballSpeed(d, lastAimHeightIn);
            if (Double.isNaN(ballSpeed) || ballSpeed <= 1.0 || cosA <= 1e-3) return;   // no answer: no lead
            double flight = Math.max(0.0, d - ShotConfig.EXIT_FORWARD_IN) / (ballSpeed * cosA);
            double t = MOVING_RELEASE_DELAY_SEC + flight;
            vxT = tx - vx * t;
            vyT = ty - vy * t;
            d = Math.hypot(vxT, vyT);
        }
        double virtualAngle = Math.atan2(vyT, vxT);
        // Turret angles are + to the RIGHT (clockwise) while field angles are + counter-clockwise.
        double lead = wrapDeg(Math.toDegrees(worldAngleRad - virtualAngle));
        leadDeg = clamp(lead, -MOVING_MAX_LEAD_DEG, MOVING_MAX_LEAD_DEG);
        shotDistanceIn = d;
    }

    /** Copies the chosen cell's position into hiveX/hiveY. */
    private void selectHive(int cell) {
        int c = (cell == 0 || cell == 1) ? cell : 0;
        if (!cellKnown[c] && cellKnown[1 - c]) c = 1 - c;
        hivePositionKnown = cellKnown[c];
        hiveX = cellX[c];
        hiveY = cellY[c];
    }

    /** Sets {@link #inDeadzone} from the turret angle that would point at the Hive (with hysteresis). */
    private void updateDeadzone(double desiredDeg) {
        if (!USE_SOFT_LIMITS || Double.isNaN(desiredDeg)) {
            inDeadzone = false;
            return;
        }
        if (inDeadzone) {
            inDeadzone = desiredDeg > MAX_RIGHT_DEG - DEADZONE_HYSTERESIS_DEG
                    || desiredDeg < MAX_LEFT_DEG + DEADZONE_HYSTERESIS_DEG;
        } else {
            inDeadzone = desiredDeg > MAX_RIGHT_DEG || desiredDeg < MAX_LEFT_DEG;
        }
    }

    /** P-control of the estimated turret angle toward {@code angleDeg}. */
    private double driveToAngle(double angleDeg, double kp, double toleranceDeg) {
        double err = USE_SOFT_LIMITS ? (angleDeg - estimatedAngleDeg) : wrapDeg(angleDeg - estimatedAngleDeg);
        return Math.abs(err) > toleranceDeg ? applyPowerLimits(kp * err) : 0.0;
    }

    /** Stops the turret servo immediately. */
    public void stop() {
        writeServo(0.0);
        trackingVision = false;
        trackingOdometry = false;
        inDeadzone = false;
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
        return trackingVision && !inDeadzone && !manual && Math.abs(lastErrorDeg) <= AIM_FIRE_TOLERANCE_DEG;
    }

    /**
     * Feed gate for shooting: true when the turret is pointed at the Hive (Limelight, odometry, or holding through a
     * short camera flicker) within {@link #AIM_FIRE_TOLERANCE_DEG}, never in the deadzone. While Driver 2 steers
     * by hand it is always true (the driver decides).
     */
    public boolean isOnTargetForFeed() { return isOnTargetForFeed(1.0); }

    /** Same, with {@code scale} x the aim tolerance (autonomous widens it when the turret cannot settle). */
    public boolean isOnTargetForFeed(double scale) {
        if (!available) return true;   // no turret servo: never block shooting
        if (manual) return true;
        return haveTarget && !inDeadzone && Math.abs(lastErrorDeg) <= AIM_FIRE_TOLERANCE_DEG * scale;
    }

    /** @return true when the Hive is behind the cable limits, so the turret cannot point at it (red LEDs). */
    public boolean isInDeadzone() { return inDeadzone; }

    /** @return true while Driver 2 is steering the turret by hand. */
    public boolean isManual() { return manual; }

    /**
     * Floor distance (inches) from the turret to the tracked Hive cell from Pinpoint + the learned cell position,
     * or NaN until Limelight has located that Hive at least once. Used for flywheel speed when tags are out of view.
     */
    public double getOdometryDistanceIn() { return odoDistanceIn; }

    /**
     * Distance (inches) the flywheel should be set for while shooting on the move (to the virtual Hive), or NaN
     * when standing still / no lead (then the normal camera distance is used).
     */
    public double getMovingShotDistanceIn() { return shotDistanceIn; }

    /** Extra turret angle used for the moving shot (degrees, + = right). 0 when standing still. */
    public double getLeadDeg() { return leadDeg; }

    /** Robot speed over the field from odometry (in/s, filtered). */
    public double getRobotSpeedInPerSec() { return Math.hypot(velX, velY); }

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
        if (leadDeg != 0.0) {
            telemetry.addData("Moving shot", "speed %.0f in/s  lead %+.1f deg  shot dist %.0f in",
                    getRobotSpeedInPerSec(), leadDeg, shotDistanceIn);
        }
        if (showDebug) {
            telemetry.addData("Turret debug", "target %+.0f deg  pwr %+.2f  hive (%.1f, %.1f)%s",
                    targetAngleDeg, lastMotionPower, hiveX, hiveY,
                    cellLearned[0] || cellLearned[1] ? " [vision]" : " [guess]");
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
