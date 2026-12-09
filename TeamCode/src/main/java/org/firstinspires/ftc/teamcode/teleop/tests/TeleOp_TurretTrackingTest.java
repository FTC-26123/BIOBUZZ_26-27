package org.firstinspires.ftc.teamcode.teleop.tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Turret Tracking Test", group = "Tests")
public final class TeleOp_TurretTrackingTest extends OpMode {
    // Direction, offsets and PID come from Robot Settings > Turret (set them with Turret Test + Tune).

    private final Limelight camera = new Limelight();
    private Follower follower;
    private Turret turret;
    private boolean blue = ShotConfig.DEFAULT_ALLIANCE_BLUE, previousY;
    private boolean cameraReady;
    private String setupError;

    @Override
    public void init() {
        try {
            turret = new Turret(hardwareMap.get(DcMotorEx.class, "turret"));
            follower = Constants.create(hardwareMap);
            cameraReady = camera.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
        } catch (RuntimeException error) {
            setupError = error.getMessage() == null ? error.getClass().getSimpleName() : error.getMessage();
        }
    }

    @Override
    public void init_loop() {
        selectAlliance();
        checkZero();
        showStatus();
    }

    @Override
    public void start() {
        if (cameraReady) camera.start();
    }

    @Override
    public void loop() {
        if (setupError == null) {
            selectAlliance();
            follower.manual(-0.25 * gamepad1.left_stick_y, -0.25 * gamepad1.left_stick_x,
                    -0.25 * gamepad1.right_stick_x);
            follower.update();
            if (cameraReady) camera.update();
            int jog = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
            if (jog != 0) {
                turret.manual(0.5 * jog);
            } else {
                turret.update(follower.pose(), follower.velocity(),
                        cameraReady ? camera.getLastResult() : null, blue, gamepad1.left_bumper);
            }
        }
        showStatus();
    }

    private void selectAlliance() {
        if (gamepad1.x) blue = true;
        if (gamepad1.b) blue = false;
    }

    private void checkZero() {
        if (turret != null && gamepad1.y && !previousY && !gamepad1.left_bumper) turret.setForwardZero();
        previousY = gamepad1.y;
    }

    private void showStatus() {
        telemetry.addLine("X: blue | B: red | INIT Y: forward zero | Hold LB: track");
        telemetry.addLine("D-pad left/right: manual turret");
        telemetry.addData("Limelight", cameraReady ? "Ready" : "Unavailable");
        telemetry.addData("Alliance", blue ? "Blue" : "Red");
        if (setupError != null) {
            telemetry.addData("Setup", setupError);
        } else if (turret != null) {
            telemetry.addData("Turret", turret.getStatus());
            telemetry.addData("Hive", turret.getHiveState());
            telemetry.addData("Current / target angle", "%.1f / %.1f", turret.getAngleDegrees(),
                    turret.getTargetDegrees());
            telemetry.addData("Travel limited", turret.isTravelLimited());
        }
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (cameraReady) camera.stop();
        if (follower != null) {
            follower.stop();
            follower.update();
        }
    }
}
