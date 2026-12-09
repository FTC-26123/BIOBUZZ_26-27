package org.firstinspires.ftc.teamcode.teleop;

/**
 * TWO-CONTROLLER Turret TeleOp (shared by Blue and Red).
 *
 * <p>The turret ALWAYS auto-tracks our alliance's Hive using the Limelight (and Pinpoint odometry when tags
 * are out of view). No aim button is needed.
 *
 * <p><b>HOW TO CHANGE THINGS EASILY:</b>
 * <ul>
 *   <li><b>Any button or stick below:</b> edit the 1-line methods in {@code EASY BUTTON & STICK MAPPING}.</li>
 *   <li><b>Auto speed, aim fire gate, position hold, match timer:</b> edit variables at the top of {@link TeleOp_TurretCommon}.</li>
 *   <li><b>Turret speed, direction, PID, limits, Hive coords:</b> edit variables at the top of {@link org.firstinspires.ftc.teamcode.subsystems.Turret}.</li>
 * </ul>
 */
public abstract class TeleOp_TurretBaseCode extends TeleOp_TurretCommon {

    // =========================================================================
    // EASY BUTTON & STICK MAPPING  (change any control in one line!)
    // =========================================================================

    // --- Driver 1 (Driving) ---
    private double driveForwardInput()     { return gamepad1.left_stick_y; }
    private double driveStrafeInput()      { return gamepad1.left_stick_x; }
    private double driveTurnInput()        { return gamepad1.right_stick_x; }
    private boolean driveSpeedJustPressed(){ return gamepad1.dpadRightWasPressed(); }
    private boolean holdBypassPressed()    { return gamepad1.right_stick_button; }

    // --- Driver 2 (Shooter & Intake) ---
    private boolean firePressed()          { return gamepad2.right_trigger > TRIGGER_THRESHOLD; }
    private boolean spinUpJustPressed()    { return gamepad2.yWasPressed(); }
    private boolean flywheelOffPressed()   { return gamepad2.right_bumper; }

    private boolean intakeInPressed()      { return gamepad2.left_trigger > TRIGGER_THRESHOLD; }
    private boolean intakeOutPressed()     { return gamepad2.back; }
    private boolean intakeStopPressed()    { return gamepad2.left_bumper; }

    private boolean nextPresetPressed()    { return gamepad2.dpadUpWasPressed(); }
    private boolean prevPresetPressed()    { return gamepad2.dpadDownWasPressed(); }
    private boolean trimUpPressed()        { return gamepad2.dpadRightWasPressed(); }
    private boolean trimDownPressed()      { return gamepad2.dpadLeftWasPressed(); }
    private boolean clearTrimPressed()     { return gamepad2.xWasPressed(); }

    // =========================================================================
    // Control loop logic
    // =========================================================================

    @Override
    protected void handleDriverControls() {
        if (driveSpeedJustPressed()) {
            driveTrain.switchSpeed();
        }
        driveRobot(driveForwardInput(), driveStrafeInput(), driveTurnInput(), holdBypassPressed());
        runIntakeControls(intakeInPressed(), intakeOutPressed(), intakeStopPressed());
        runShooterControls(firePressed(), spinUpJustPressed(), flywheelOffPressed(),
                nextPresetPressed(), prevPresetPressed(), trimUpPressed(), trimDownPressed(), clearTrimPressed());
    }

    @Override
    protected void addControlTelemetry() {
        telemetry.addData("Drive Speed (G1 Dpad Right)", "%.0f%%", driveTrain.getSpeedMultiplier() * 100);
        telemetry.addData("Shooter (G2 RT fire / Y spin / RB off)", shooter.getShooterStatus());
        telemetry.addData("Intake (G2 LT in / Back out / LB off)", intake.getIntakeStatus());
        telemetry.addData("Preset (G2 Dpad U/D, L/R trim, X clear)", shooter.getPresetText());
    }
}
