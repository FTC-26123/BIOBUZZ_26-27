package org.firstinspires.ftc.teamcode.teleop;

/**
 * ONE-CONTROLLER Turret TeleOp (shared by Blue and Red).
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
public abstract class TeleOp_TurretOneController extends TeleOp_TurretCommon {

    // =========================================================================
    // EASY BUTTON & STICK MAPPING  (change any control in one line!)
    // =========================================================================

    // --- Driving (Gamepad 1) ---
    private double driveForwardInput()     { return gamepad1.left_stick_y; }
    private double driveStrafeInput()      { return gamepad1.left_stick_x; }
    private double driveTurnInput()        { return gamepad1.right_stick_x; }
    private boolean driveSpeedJustPressed(){ return gamepad1.dpadRightWasPressed(); }
    private boolean holdBypassPressed()    { return gamepad1.right_stick_button; }

    // --- Shooter & Intake (Gamepad 1) ---
    private boolean firePressed()          { return gamepad1.right_trigger > TRIGGER_THRESHOLD; }
    private boolean spinUpJustPressed()    { return gamepad1.yWasPressed(); }
    private boolean flywheelOffPressed()   { return gamepad1.right_bumper; }

    private boolean intakeInPressed()      { return gamepad1.left_trigger > TRIGGER_THRESHOLD; }
    private boolean intakeOutPressed()     { return gamepad1.back; }
    private boolean intakeStopPressed()    { return gamepad1.left_bumper; }

    // Flywheel speed is fully automatic (distance -> speed), so there are no preset or trim buttons.
    private boolean nextPresetPressed()    { return false; }
    private boolean prevPresetPressed()    { return false; }
    private boolean trimUpPressed()        { return false; }
    private boolean trimDownPressed()      { return false; }
    private boolean clearTrimPressed()     { return false; }

    // --- Turret Hive side (Gamepad 1) ---
    /** Dpad Left = switch which side of the Hive the turret locks on to (press when the Hive flips). */
    @Override protected boolean hiveSideSwitchPressed() { return gamepad1.dpadLeftWasPressed(); }
    /** Left stick click = back to AUTO (lock on whichever of our cells is UP). */
    @Override protected boolean hiveSideAutoPressed()   { return gamepad1.leftStickButtonWasPressed(); }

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
        telemetry.addData("Drive Speed (Dpad Right)", "%.0f%%", driveTrain.getSpeedMultiplier() * 100);
        telemetry.addData("Shooter (RT fire / Y spin / RB off)", shooter.getShooterStatus());
        telemetry.addData("Intake (LT in / Back out / LB off)", intake.getIntakeStatus());
        telemetry.addData("Flywheel target (auto from distance)", "%.0f ticks/s", shooter.getTargetLaunchPower());
        telemetry.addData("Hive side (Dpad Left switch / LS click auto)", hiveSideText());
    }
}
