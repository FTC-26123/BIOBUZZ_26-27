package org.firstinspires.ftc.teamcode.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShotCalibration;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

import java.util.Locale;

/**
 * SHOT TABLE (auto speed). Builds the list "distance -> flywheel speed" that the match TeleOps use to set the
 * shooter speed by themselves from the Limelight distance. GAMEPAD 1. Point the turret forward at INIT.
 *
 * <pre>
 *   Left stick / right stick   drive / turn (slow)          turret tracks our cell by itself
 *   RT (hold)                  fire                         LT intake on, LB intake off
 *   D-pad up/down              speed +/- 25                 D-pad right/left  speed +/- 5
 *   Y                          speed = what the table says now (start from it)
 *   A                          SAVE this distance + speed as a table row
 *   X                          delete the row nearest this distance
 *   hold BACK 2 s              delete the whole table
 * </pre>
 * How: stand at a distance, fire, change the speed until the balls go in every time, press A. Do it at 4-6
 * distances from close to far. Everything saves at once. In the match TeleOp the speed follows the table while
 * driver 1 holds AIM (needs Robot Settings > Camera: Camera enabled and Auto speed ON).
 */
@TeleOp(name = "Shot Table (auto speed)", group = "Setup")
public class TeleOp_ShotTable extends OpMode {
    private final Shooter shooter = new Shooter();
    private final Intake intake = new Intake();
    private final MecanumDrive drive = new MecanumDrive();
    private final Limelight limelight = new Limelight();
    private final TargetTracker tracker = new TargetTracker();
    private final TurretAim turretAim = new TurretAim();
    private final Leds leds = new Leds();
    private final ElapsedTime clock = new ElapsedTime(), backHold = new ElapsedTime();
    private boolean cameraReady, blue = ShotConfig.DEFAULT_ALLIANCE_BLUE, backDone, backWas;
    private double speed;
    private String message = "";

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        org.firstinspires.ftc.teamcode.subsystems.LimelightMount.teleOpVision = true;   // UP-cell margin on (the turret auto turns it off)
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        drive.init(hardwareMap);
        drive.enablePositionHold(hardwareMap);
        cameraReady = limelight.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
        turretAim.init(hardwareMap);
        leds.init(hardwareMap);
        speed = Shooter.LAUNCHING_POWERS[0];
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) blue = true;
        if (gamepad1.bWasPressed()) blue = false;
        telemetry.addLine("X = blue, B = red. Turret pointing forward. Then START.");
        telemetry.addData("Alliance", blue ? "BLUE" : "RED");
        telemetry.addData("Turret", turretAim.initText());
        leds.show(cameraReady ? Leds.Signal.READY : Leds.Signal.PROBLEM);
    }

    @Override
    public void start() {
        if (cameraReady) limelight.start();
        turretAim.start();
        clock.reset();
    }

    @Override
    public void loop() {
        // Drive slowly; the turret keeps the camera on our cell.
        drive.driveWithPositionHold(0.5 * gamepad1.left_stick_y, 0.5 * gamepad1.left_stick_x,
                0.4 * gamepad1.right_stick_x, false);
        if (cameraReady) limelight.update();
        tracker.update(cameraReady ? limelight.getLastResult() : null, blue, clock.seconds());
        turretAim.update(drive.readPose(), drive.readVelocity(), cameraReady ? limelight.getLastResult() : null,
                blue, 0, clock.seconds());

        double distance = tracker.hasDistance() ? tracker.getDistanceInches() : Double.NaN;
        ShotCalibration table = new ShotCalibration(ShotConfig.SHOT_TABLE);
        double suggested = Double.isFinite(distance) ? table.speedFor(distance, tracker.getAimHeightInches())
                : Double.NaN;

        // Speed.
        if (gamepad1.dpadUpWasPressed()) speed += 25;
        if (gamepad1.dpadDownWasPressed()) speed -= 25;
        if (gamepad1.dpadRightWasPressed()) speed += 5;
        if (gamepad1.dpadLeftWasPressed()) speed -= 5;
        if (gamepad1.yWasPressed()) {
            if (Double.isFinite(suggested)) {
                speed = Math.round(suggested / 5) * 5;
                message = "Speed set from the table";
            } else {
                message = "No table speed here yet (needs our cell in view and 2+ rows, or the shot model)";
            }
        }
        speed = Math.max(300, Math.min(2400, speed));
        shooter.setAutoTarget(speed);

        // Shooting and intake.
        if (gamepad1.right_trigger > 0.5) shooter.start();
        else shooter.holdFire();
        if (gamepad1.left_trigger > 0.5) intake.start();
        else if (gamepad1.left_bumper) intake.stop();
        if (!turretAim.feedAllowed()) shooter.setFeedPermit(false);
        else shooter.setFeedPermit(true);

        // Table rows.
        if (gamepad1.aWasPressed()) {
            if (!Double.isFinite(distance) || !tracker.isCellUp()) {
                message = "Cannot save: our raised cell must be in view (camera distance needed)";
            } else {
                message = RobotSettings.addShotRow(distance, speed)
                        ? String.format(Locale.US, "SAVED: %.1f in -> %.0f", distance, speed)
                        : "NOT saved: " + RobotSettings.problem();
            }
        }
        if (gamepad1.xWasPressed()) {
            double[] removed = RobotSettings.removeNearestShotRow(distance);
            message = removed == null ? "Table is empty"
                    : String.format(Locale.US, "Deleted row %.1f in -> %.0f", removed[0], removed[1]);
        }
        boolean back = gamepad1.back;
        if (back && !backWas) {
            backHold.reset();
            backDone = false;
        }
        backWas = back;
        if (back && !backDone && backHold.seconds() >= 2) {
            RobotSettings.clearShotTable();
            backDone = true;
            message = "Whole table deleted";
        }

        shooter.update();

        // LEDs: RED no camera, GREEN cell in view and flywheel at speed (good moment to test), YELLOW otherwise.
        boolean atSpeed = Shooter.isUntuned() || shooter.isReady();
        leds.show(Leds.pick(!cameraReady, Double.isFinite(distance) && tracker.isCellUp() && atSpeed, true));

        telemetry.addLine("RT fire | D-pad speed | Y table speed | A SAVE row | X delete nearest | hold BACK clear");
        telemetry.addData("Distance", Double.isFinite(distance)
                ? String.format(Locale.US, "%.1f in %s", distance, tracker.isCellUp() ? "(cell UP)" : "(cell DOWN)")
                : "our cell not in view");
        telemetry.addData("Speed", "%.0f   (table says %s)", speed,
                Double.isFinite(suggested) ? String.format(Locale.US, "%.0f", suggested) : "-");
        telemetry.addData("Flywheel", "%.0f  %s", shooter.getLastSpeed(),
                Shooter.isUntuned() ? "NOT TUNED (fires anyway)" : shooter.isReady() ? "READY" : "...");
        String waiting = shooter.feedWaitReason();
        if (!waiting.isEmpty()) telemetry.addData("Feed waiting for", waiting);
        turretAim.addTelemetry(telemetry);
        telemetry.addLine("Table (" + ShotConfig.SHOT_TABLE.length + " rows): " + RobotSettings.tableText(ShotConfig.SHOT_TABLE));
        if (!ShotConfig.AUTO_SHOT_ENABLED || !ShotConfig.AUTO_SPEED_ENABLED) {
            telemetry.addLine("NOTE: the match TeleOp only uses the table with Robot Settings > Camera: "
                    + "Camera enabled ON and Auto speed ON.");
        }
        if (!message.isEmpty()) telemetry.addLine(message);
    }

    @Override
    public void stop() {
        shooter.stop();
        intake.stop();
        drive.stop();
        turretAim.stop();
        if (cameraReady) limelight.stop();
    }
}
