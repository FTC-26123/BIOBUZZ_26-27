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
    protected double driveForwardInput()     { return gamepad1.left_stick_y; }
    protected double driveStrafeInput()      { return gamepad1.left_stick_x; }
    protected double driveTurnInput()        { return gamepad1.right_stick_x; }
    protected boolean driveSpeedJustPressed(){ return gamepad1.dpadRightWasPressed(); }
    protected boolean holdBypassPressed()    { return gamepad1.right_stick_button; }

    // --- Driver 2 (Shooter & Intake) ---
    protected boolean firePressed()          { return gamepad2.right_trigger > TRIGGER_THRESHOLD; }
    protected boolean spinUpJustPressed()    { return gamepad2.yWasPressed(); }
    protected boolean flywheelOffPressed()   { return gamepad2.right_bumper; }

    protected boolean intakeInPressed()      { return gamepad2.left_trigger > TRIGGER_THRESHOLD; }
    protected boolean intakeOutPressed()     { return gamepad2.back; }
    protected boolean intakeStopPressed()    { return gamepad2.left_bumper; }

    // Flywheel speed is fully automatic (distance -> speed), so there are no preset or trim buttons.
    // (The Turret Shot Table Builder turns them back on for tuning.)
    protected boolean nextPresetPressed()    { return false; }
    protected boolean prevPresetPressed()    { return false; }
    protected boolean trimUpPressed()        { return false; }
    protected boolean trimDownPressed()      { return false; }
    protected boolean clearTrimPressed()     { return false; }

    // --- Driver 2 (Turret) ---
    /** Right stick left/right = turn the turret by hand. Let go = automatic tracking again. */
    @Override protected double turretManualInput()      { return gamepad2.right_stick_x; }
    /** A = switch which side of the Hive the turret locks on to (press when the Hive flips). */
    @Override protected boolean hiveSideSwitchPressed() { return gamepad2.aWasPressed(); }
    /** B = back to AUTO (lock on whichever of our cells is UP). */
    @Override protected boolean hiveSideAutoPressed()   { return gamepad2.bWasPressed(); }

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
        telemetry.addData("Flywheel target (auto from distance)", "%.0f ticks/s", shooter.getTargetLaunchPower());
        telemetry.addData("Hive side (G2 A switch / B auto)", hiveSideText());
        telemetry.addData("Turret (G2 right stick = manual)", turret.isManual() ? "MANUAL" : "auto");
    }
}
