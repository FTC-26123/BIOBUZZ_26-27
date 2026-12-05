package org.firstinspires.ftc.teamcode.teleop.tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Turret Tracking Test", group = "Tests")
public final class TeleOp_TurretTrackingTest extends OpMode {
    // Measure on the actual turret. Positive ticks and positive angles must both be CCW.
    private static final double MIN_DEG = -160, MAX_DEG = 160;
    private static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    // Inches. Pivot is measured from Pedro's chassis origin. Lens is measured from the turret pivot.
    private static final double PIVOT_FORWARD = 0, PIVOT_LEFT = 0;
    private static final double LENS_FORWARD = 0, LENS_RIGHT = 0;

    private final Limelight camera = new Limelight();
    private Follower follower;
    private Turret turret;
    private boolean blue = ShotConfig.DEFAULT_ALLIANCE_BLUE, previousY;
    private boolean cameraReady;
    private String setupError;

    @Override
    public void init() {
        try {
            turret = new Turret(hardwareMap.get(DcMotorEx.class, "turret"),
                    hardwareMap.tryGet(TouchSensor.class, "turretLeftLimit"),
                    hardwareMap.tryGet(TouchSensor.class, "turretRightLimit"),
                    DIRECTION, Turret.ticksPerRevolution(), MIN_DEG, MAX_DEG,
                    PIVOT_FORWARD, PIVOT_LEFT, LENS_FORWARD, LENS_RIGHT);
            follower = Constants.create(hardwareMap);
            cameraReady = camera.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
            if (!cameraReady) setupError = "Configure the Limelight and APRILTAG_PIPELINE";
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
            checkZero();
            follower.manual(-0.25 * gamepad1.left_stick_y, -0.25 * gamepad1.left_stick_x,
                    -0.25 * gamepad1.right_stick_x);
            follower.update();
            camera.update();
            turret.update(follower.pose(), follower.velocity(), camera.getLastResult(), blue,
                    gamepad1.left_bumper && !gamepad1.y);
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
        telemetry.addLine("X: blue | B: red | Y: confirm physical forward | Hold LB: track");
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
