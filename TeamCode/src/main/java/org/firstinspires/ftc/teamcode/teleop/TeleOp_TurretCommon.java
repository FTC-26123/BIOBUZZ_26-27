package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagAlignment;
import org.firstinspires.ftc.teamcode.subsystems.AutoShot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MatchTime;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Shared base for the new Turret TeleOps (both Two-Controller and One-Controller).
 *
 * <p><b>WHERE TO CHANGE THINGS EASILY:</b>
 * <ul>
 *   <li><b>Turret speed, direction, PID, limits, Hive positions:</b> edit variables at the top of {@link Turret}.</li>
 *   <li><b>Shared TeleOp switches (auto speed, aim gate, match timer, drive speed):</b> edit variables right below.</li>
 *   <li><b>Controller buttons:</b> edit the 1-line button methods at the top of
 *       {@link TeleOp_TurretBaseCode} (2 drivers) or {@link TeleOp_TurretOneController} (1 driver).</li>
 * </ul>
 */
public abstract class TeleOp_TurretCommon extends OpMode {

    // =========================================================================
    // EASY TELEOP SETTINGS  (change any of these booleans/numbers directly!)
    // =========================================================================

    /** true = turn on Limelight auto-tracking for the turret. */
    public static boolean USE_LIMELIGHT = true;

    /** true = automatically set flywheel speed from Limelight distance when tags are visible. */
    public static boolean USE_AUTO_FLYWHEEL_SPEED = true;

    /**
     * false = holding fire shoots right away whenever flywheel is at speed.
     * true  = hold fire until the turret is aimed at our Hive (within Turret.AIM_FIRE_TOLERANCE_DEG).
     */
    public static boolean ONLY_FEED_WHEN_AIMED = false;

    /** true = lock robot position on the field when driver sticks are idle. */
    public static boolean USE_POSITION_HOLD = true;

    /** true = auto-stop OpMode after 120 s (MatchTime.TELEOP_SEC). Set false for endless practice. */
    public static boolean USE_MATCH_TIMER = true;

    /** Starting drive speed: 0 = 25%, 1 = 50%, 2 = 75%, 3 = 100%. */
    public static int STARTING_DRIVE_SPEED_INDEX = 1;

    /** How far a trigger (RT / LT) must be pulled (0.0 to 1.0) to count as pressed. */
    public static double TRIGGER_THRESHOLD = 0.5;

    /** true = show extra turret / odometry numbers on the Driver Station screen. */
    public static boolean SHOW_DEBUG_TELEMETRY = true;

    // =========================================================================
    // Subsystems
    // =========================================================================

    /** true = Blue alliance, false = Red alliance (set by TeleOp_Blue_* / TeleOp_Red_*). */
    protected abstract boolean blueAlliance();

    /** Subclasses handle their controller layout (driving, intake, shooting, presets) here. */
    protected abstract void handleDriverControls();

    /** Subclasses add their button-hint telemetry lines here. */
    protected abstract void addControlTelemetry();

    public final Shooter shooter = new Shooter();
    public final Intake intake = new Intake();
    public final MecanumDrive driveTrain = new MecanumDrive();
    public final Limelight limelight = new Limelight();
    public final AprilTagAlignment aprilTagAlignment = new AprilTagAlignment();
    public final AutoShot autoShot = new AutoShot();
    public final Turret turret = new Turret();
    public final Leds leds = new Leds();
    public final ElapsedTime TeleOpRuntime = new ElapsedTime();

    private PinpointLocalizer fallbackLocalizer;
    private boolean savedAutoShotEnabled;
    private boolean savedAutoSpeedEnabled;

    @Override
    public void init() {
        savedAutoShotEnabled = ShotConfig.AUTO_SHOT_ENABLED;
        savedAutoSpeedEnabled = ShotConfig.AUTO_SPEED_ENABLED;
        ShotConfig.AUTO_SHOT_ENABLED = USE_LIMELIGHT;
        ShotConfig.AUTO_SPEED_ENABLED = USE_AUTO_FLYWHEEL_SPEED;

        aprilTagAlignment.init(limelight, TeleOpRuntime);
        autoShot.init(hardwareMap, limelight, aprilTagAlignment, shooter, TeleOpRuntime);
        autoShot.lockAlliance(blueAlliance());

        // Drivetrain is initialized WITHOUT aprilTagAlignment so the driver always controls chassis rotation.
        driveTrain.init(hardwareMap);
        driveTrain.setSpeedIndex(STARTING_DRIVE_SPEED_INDEX);
        if (USE_POSITION_HOLD) {
            driveTrain.enablePositionHold(hardwareMap);
        }
        if (driveTrain.getPositionHold() == null) {
            initFallbackOdometry(hardwareMap);
        }

        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        turret.init(hardwareMap, blueAlliance());
        leds.init(hardwareMap);
    }

    private void initFallbackOdometry(HardwareMap hwMap) {
        try {
            fallbackLocalizer = new PinpointLocalizer(hwMap, Constants.localizerConfig);
        } catch (RuntimeException e) {
            fallbackLocalizer = null;
        }
    }

    @Override
    public void init_loop() {
        turret.setAlliance(blueAlliance());
        autoShot.selectAlliance(gamepad1, telemetry);
        telemetry.addData("Turret", turret.getModeText());
        leds.showInit(autoShot, TeleOpRuntime.seconds());
        leds.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        TeleOpRuntime.reset();
        autoShot.start();
        turret.reset(blueAlliance());
    }

    @Override
    public void loop() {
        if (USE_MATCH_TIMER && MatchTime.over(TeleOpRuntime.seconds(), MatchTime.TELEOP_SEC)) {
            stop();
            requestOpModeStop();
            return;
        }

        // 1) Update Limelight + distance-based auto speed (no drivetrain auto-rotate).
        ShotConfig.AUTO_SPEED_ENABLED = USE_AUTO_FLYWHEEL_SPEED;
        autoShot.update(USE_AUTO_FLYWHEEL_SPEED);

        // 2) Read live robot pose from Pinpoint odometry, then always auto-track with the turret.
        Pose pose = readRobotPose();
        turret.update(autoShot.getTracker(), pose, TeleOpRuntime.seconds());

        // 3) Optional aim fire gate (only blocks feeding if ONLY_FEED_WHEN_AIMED is true).
        boolean canFeed = !ONLY_FEED_WHEN_AIMED || turret.isAimed();
        shooter.setFeedPermit(canFeed);

        // 4) Run driver controls (driving, intake, shooter, presets).
        handleDriverControls();

        // 5) Update shooter PIDF/feed and status LEDs.
        shooter.update();
        leds.showTeleOp(autoShot, shooter, intake, true, TeleOpRuntime.seconds());

        // 6) Telemetry.
        addControlTelemetry();
        turret.addTelemetry(telemetry, SHOW_DEBUG_TELEMETRY);
        if (SHOW_DEBUG_TELEMETRY && pose != null) {
            telemetry.addData("Odo Pose", "x=%.1f  y=%.1f  hdg=%.0f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        telemetry.addData("Flywheel", "%.0f of %.0f ticks/s  %s", shooter.getLastSpeed(),
                shooter.getTargetLaunchPower(), shooter.isReady() ? "READY" : shooter.isRunning() ? "..." : "off");
        if (intake.isJammed()) telemetry.addLine("!! FEED JAMMED - eject, then fire again !!");
        autoShot.addTelemetry(telemetry);
        telemetry.addData("Runtime", "%.1f s", TeleOpRuntime.seconds());
        telemetry.setMsTransmissionInterval(30);
        telemetry.update();
    }

    @Override
    public void stop() {
        driveTrain.stop();
        turret.stop();
        shooter.stop();
        intake.stop();
        autoShot.stop();
        ShotConfig.AUTO_SHOT_ENABLED = savedAutoShotEnabled;
        ShotConfig.AUTO_SPEED_ENABLED = savedAutoSpeedEnabled;
    }

    protected void driveRobot(double forwardY, double strafeX, double turnRx, boolean bypassHold) {
        if (USE_POSITION_HOLD) {
            driveTrain.driveWithPositionHold(forwardY, strafeX, turnRx, bypassHold);
        } else {
            driveTrain.drive(forwardY, strafeX, turnRx);
        }
    }

    protected void runIntakeControls(boolean in, boolean out, boolean stop) {
        if (in) {
            intake.start();
        } else if (out) {
            intake.out();
        } else if (stop) {
            intake.stop();
        }
    }

    protected void runShooterControls(boolean fire, boolean spinUp, boolean off,
                                      boolean nextPreset, boolean prevPreset,
                                      boolean trimUp, boolean trimDown, boolean clearTrim) {
        if (off) {
            shooter.stop();
        } else if (fire) {
            shooter.start();
        } else {
            shooter.holdFire();
        }
        if (spinUp) shooter.spinUp();

        if (nextPreset) shooter.switchSpeed();
        if (prevPreset) shooter.previousSpeed();
        if (trimUp)     shooter.increaseTargetSpeed(Shooter.TRIM_STEP);
        if (trimDown)   shooter.decreaseTargetSpeed(Shooter.TRIM_STEP);
        if (clearTrim)  shooter.resetTrim();
    }

    private Pose readRobotPose() {
        Pose pose = driveTrain.readPose();
        if (pose != null) return pose;
        if (fallbackLocalizer == null) return null;
        try {
            fallbackLocalizer.update();
            Pose p = fallbackLocalizer.pose();
            return (p != null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading()))
                    ? p : null;
        } catch (RuntimeException e) {
            return null;
        }
    }
}
