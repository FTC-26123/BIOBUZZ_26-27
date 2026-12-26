package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.subsystems.BulkReads;
import org.firstinspires.ftc.teamcode.subsystems.ControlLog;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.AprilTagAlignment;
import org.firstinspires.ftc.teamcode.subsystems.AutoShot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.MatchTime;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

/**
 * Standard dual-controller TeleOp OpMode for competition driving.
 * Driver 1 controls Mecanum driving, speed multiplier switching, and AprilTag auto-rotation.
 * Driver 2 controls intake, shooting and the turret: RT fire, Y spin up, RB flywheel off, LT/Back/LB intake,
 * A = switch Hive side, B = Hive side AUTO, right stick = turret by hand. Flywheel speed is always automatic.
 *
 * <p>TURRET: point it STRAIGHT FORWARD before INIT. It then tracks our cell by itself the whole match (Limelight
 * to find it, odometry to stay on it while driving). G2 right stick left/right turns it by hand while pushed (stick right = clockwise). With "Fire only when aimed" on
 * (Robot Settings), balls feed only when the turret is on target.
 *
 * <p>Shared code only: run the Blue or Red version (TeleOp_Blue_* / TeleOp_Red_*), which fixes the alliance.
 */
public abstract class TeleOp_BaseCode extends OpMode {

    /** true = blue alliance, false = red. Set by the Blue / Red TeleOp files. */
    protected abstract boolean blueAlliance();

    // ---------------------- Subsystems & Hardware Objects ----------------------
    public Shooter shooter = new Shooter();
    private BulkReads.FrameCache bulkFrame;
    public Intake intake = new Intake();
    public MecanumDrive driveTrain = new MecanumDrive();
    public ElapsedTime TeleOpRuntime = new ElapsedTime();
    public Limelight limelight = new Limelight();
    public AprilTagAlignment aprilTagAlignment = new AprilTagAlignment();
    /** Camera aiming + distance-based shot speed. Does nothing until ShotConfig.AUTO_SHOT_ENABLED is true. */
    public AutoShot autoShot = new AutoShot();
    /** Blinkin status lights ("led"). Colour meanings are listed in Leds.java. */
    public Leds leds = new Leds();
    /** Turret auto-aim (does nothing if no "turret" motor is configured). */
    public TurretAim turretAim = new TurretAim();
    private final ControlLog controlLog = new ControlLog();

    /**
     * Initializes hardware mapping and subsystem dependencies.
     */
    @Override
    public void init() {
        aprilTagAlignment.init(limelight, TeleOpRuntime);
        autoShot.init(hardwareMap, limelight, aprilTagAlignment, shooter, TeleOpRuntime);
        autoShot.lockAlliance(blueAlliance());
        autoShot.setAlwaysAutoSpeed(true);   // flywheel speed always from the distance (no presets / trims)
        driveTrain.init(hardwareMap, aprilTagAlignment);
        intake.init(hardwareMap);
        leds.init(hardwareMap);        // does nothing if the Blinkin is missing
        shooter.init(hardwareMap, intake);
        driveTrain.enablePositionHold(hardwareMap);
        turretAim.init(hardwareMap);   // the turret must point straight forward now
        bulkFrame = BulkReads.manual(hardwareMap);
    }

    /**
     * While waiting for Play: pick the alliance for camera aiming (gamepad 1 X = blue, B = red).
     */
    @Override
    public void init_loop() {
        if (bulkFrame != null) bulkFrame.beginFrame();
        autoShot.selectAlliance(gamepad1, telemetry);
        // GREEN = everything found, RED = something missing (camera switched on but not found, no turret).
        boolean allFound = (!org.firstinspires.ftc.teamcode.subsystems.ShotConfig.AUTO_SHOT_ENABLED
                || autoShot.isActive()) && !turretAim.hardwareMissing();
        leds.show(allFound ? Leds.Signal.READY : Leds.Signal.PROBLEM);
        leds.addTelemetry(telemetry);
        telemetry.addData("Turret", turretAim.initText());
        telemetry.update();
    }

    /**
     * Resets runtime timer and starts Limelight vision processing upon pressing Play.
     */
    @Override
    public void start() {
        TeleOpRuntime.reset();
        autoShot.start();
        turretAim.start();
        controlLog.start((blueAlliance() ? "blue" : "red") + "-teleop");
        lockedHiveCell = -1;
    }

    /**
     * Main TeleOp frame loop handling driver controls, subsystem updates, and status telemetry.
     */
    @Override
    public void loop() {
        if (bulkFrame != null) bulkFrame.beginFrame();
        // AUTO END: TeleOp is over at MatchTime.TELEOP_SEC (120 s) - stop everything and end the program.
        if (MatchTime.over(TeleOpRuntime.seconds(), MatchTime.TELEOP_SEC)) {
            stop();
            requestOpModeStop();
            return;
        }
        // Limelight vision & AprilTag alignment updates
        boolean aim = aimButton();
        // Driver 2: A = switch Hive side, B = back to AUTO (the UP cell).
        if (gamepad2.aWasPressed()) switchHiveSide();
        if (gamepad2.bWasPressed()) lockedHiveCell = -1;
        applyHiveSide();
        autoShot.update(aim);
        Pose controlPose = driveTrain.readPose();
        Velocity controlVelocity = driveTrain.readVelocity();
        turretAim.setRemainingReleaseDelaySec(shooter.getRemainingReleaseDelaySec());
        turretAim.update(controlPose, controlVelocity, limelight.getLastResult(), blueAlliance(), -gamepad2.right_stick_x,
                TeleOpRuntime.seconds());
        boolean interceptValid = turretAim.applyIntercept(autoShot);
        if (!interceptValid || !turretAim.feedAllowed()) shooter.setFeedPermit(false);
        aprilTagAlignment.update();
        handleAutoRotation(aim);
        // handleAutoStrafe(gamepad1);

        // Driver 1 Drivetrain Control
        handleDrivetrainDpadSpeedSwitching(gamepad1);
        driveTrain.driveWithPositionHold(gamepad1.left_stick_y, gamepad1.left_stick_x,
                gamepad1.right_stick_x, gamepad1.right_stick_button, aim);

        // Driver 2 Intake Control
        handleManualIntakeControl(gamepad2);

        // Driver 2 Shooter Flywheel Control
        handleManualShootingControl(gamepad2);
        shooter.update();
        controlLog.sample(TeleOpRuntime.seconds(), controlPose, controlVelocity, turretAim.getTurret(), shooter);
        if (!interceptValid) telemetry.addLine("Intercept unavailable: feed held");
        // LEDs: RED problem (turret fault / dead zone, jam), GREEN ready to shoot, YELLOW getting there.
        boolean ledProblem = intake.isJammed() || turretAim.problem();
        boolean ledReady = shooter.isRunning() && (Shooter.isUntuned() || shooter.isReady())
                && turretAim.feedAllowed() && shooter.feedWaitReason().isEmpty();
        boolean ledWorking = shooter.isRunning() || turretAim.working();
        leds.show(Leds.pick(ledProblem, ledReady, ledWorking), TeleOpRuntime.seconds(), MatchTime.TELEOP_SEC);

        // ---------------- Telemetry Status Output ----------------
        telemetry.addData("Robot Speed Multiplier G1 Dpad Right", driveTrain.getSpeedMultiplier());

        telemetry.addLine("---------------- Statuses ---------------");
        telemetry.addData("Shooter (G2 hold RT fire / Y spin up / RB off)", shooter.getShooterStatus());
        telemetry.addData("Intake Status (G2 LT/Back/LB)", intake.getIntakeStatus());
        telemetry.addData("Hive side (G2 A switch / B auto)", hiveSideText());
        telemetry.addData("Flywheel", "%.0f of %.0f ticks/s  %s", shooter.getLastSpeed(),
                shooter.getTargetLaunchPower(), Shooter.isUntuned() ? "NOT TUNED (fires anyway)"
                        : shooter.isReady() ? "READY" : shooter.isRunning() ? "..." : "off");
        if (intake.isJammed()) telemetry.addLine("!! FEED JAMMED - eject with Back, then fire again !!");
        autoShot.addTelemetry(telemetry);
        turretAim.addTelemetry(telemetry);
        String waiting = shooter.feedWaitReason();
        if (!waiting.isEmpty()) {
            if (!turretAim.feedAllowed()) waiting += " [turret not aimed yet]";
            telemetry.addData("Feed waiting for", waiting);
        }

        telemetry.addData("Runtime:", TeleOpRuntime.seconds());
        telemetry.setMsTransmissionInterval(30);
        telemetry.addData("Position hold (hold G1 right stick button to bypass)", driveTrain.getPositionHoldStatus());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (bulkFrame != null) {
            BulkReads.enable(hardwareMap);
            bulkFrame = null;
        }
        driveTrain.stop();
        turretAim.stop();
        autoShot.stop();
        shooter.stop();
        intake.stop();
        controlLog.close();
    }


    // ---------------------- Hive side ----------------------
    /** Hive side the turret locks on: -1 = AUTO (whichever of our cells is UP), 0 / 1 = that cell. */
    private int lockedHiveCell = -1;

    /**
     * Switch side: from AUTO it locks the side OPPOSITE the one being tracked now (press it when the Hive flips);
     * after that every press flips between the two sides.
     */
    private void switchHiveSide() {
        if (lockedHiveCell < 0) {
            int seen = autoShot.getTracker().getTrackedCell();
            lockedHiveCell = seen >= 0 ? 1 - seen : 0;
        } else {
            lockedHiveCell = 1 - lockedHiveCell;
        }
    }

    private final org.firstinspires.ftc.teamcode.subsystems.HiveTipFollower tipFollower =
            new org.firstinspires.ftc.teamcode.subsystems.HiveTipFollower();

    private void applyHiveSide() {
        // A locked side seen lowered for a moment = the Hive tipped: lock the other (UP) side by itself.
        lockedHiveCell = tipFollower.follow(lockedHiveCell, autoShot.getTracker(), TeleOpRuntime.seconds());
        autoShot.getTracker().setLockedCell(lockedHiveCell);
        turretAim.setLockedCell(lockedHiveCell);
    }

    private String hiveSideText() {
        if (lockedHiveCell < 0) return "AUTO (UP cell)";
        int first = (blueAlliance() ? org.firstinspires.ftc.teamcode.subsystems.ShotConfig.BLUE_FIRST_TAG
                : org.firstinspires.ftc.teamcode.subsystems.ShotConfig.RED_FIRST_TAG)
                + lockedHiveCell * org.firstinspires.ftc.teamcode.subsystems.ShotConfig.TAGS_PER_BASKET;
        return String.format(java.util.Locale.US, "SIDE %d (tags %d-%d)", lockedHiveCell + 1, first, first + 3);
    }

    // ---------------------- Driver Input Handlers ----------------------

    /**
     * Shooter: HOLD the right trigger to fire (balls feed one at a time, each only when the flywheel is at
     * speed). Releasing it stops feeding but keeps the flywheel spinning for the next volley. Y spins the
     * flywheel up without feeding. Right bumper turns the flywheel off.
     */
    private void handleManualShootingControl(Gamepad gamepad2) {
        if (gamepad2.right_bumper) {
            shooter.stop();
        } else if (gamepad2.right_trigger > 0.5) {
            shooter.start();
        } else {
            shooter.holdFire();   // does nothing unless the shooter was firing
        }
        if (gamepad2.yWasPressed()) {
            shooter.spinUp();
        }
    }

    private void handleManualIntakeControl(Gamepad gamepad2) {
        if (gamepad2.left_trigger > 0.5) {
            intake.start();
        } else if (gamepad2.back) {
            intake.out();
        } else if (gamepad2.left_bumper) {
            intake.stop();
        }
    }

    private void handleDrivetrainDpadSpeedSwitching(Gamepad gamepad1) {
        if (gamepad1.dpadRightWasPressed()) {
            driveTrain.switchSpeed();
        }
    }

    /**
     * AIM BUTTON. Hold it to turn the robot toward our basket and set the shot speed from the distance.
     * It also bypasses the position hold so the robot is free to turn.
     *
     * TO CHANGE THE BUTTON: edit the one line below. Examples:
     *   gamepad1.left_trigger > 0.3     (current: driver's left trigger)
     *   gamepad1.left_stick_button      (click the left stick)
     *   gamepad2.left_stick_button      (let the operator aim instead)
     * Then update the "AIM" label in the telemetry line if you want the screen to match.
     */
    private boolean aimButton() {
        return gamepad1.left_trigger > 0.3;
    }

    private void handleAutoRotation(boolean aim) {
        if (aim && !turretAim.isAvailable()) {   // with a turret, the turret aims and the robot does not turn
            aprilTagAlignment.autoRotate();
        } else {
            aprilTagAlignment.setManualRotation();
        }
    }

    private void handleAutoStrafe(Gamepad gamepad1) {
        if (gamepad1.left_bumper) {
            aprilTagAlignment.autoStrafe();
        } else {
            aprilTagAlignment.setManualStrafing();
        }
    }
}
