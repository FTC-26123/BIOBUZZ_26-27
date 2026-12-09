package org.firstinspires.ftc.teamcode.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.MotorDirections;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * TURRET TEST + TUNE. Everything is on GAMEPAD 2. Point the turret straight forward before INIT (that is zero).
 *
 * <pre>
 * Right stick left/right  turn the turret (slow)
 * A                       switch PLAIN POWER (no PID) / PID
 * B                       set zero here (turret pointing straight forward)
 * Y / X                   step test: +90 / -90 degrees (PID mode)
 * D-pad up/down           pick a setting
 * D-pad right/left        raise / lower it   (hold LB = 10x bigger steps, RB = 10x smaller)
 * </pre>
 *
 * Every change is saved to Robot Settings > Turret at once, so autonomous and TeleOp use it too.
 *
 * <p>Tuning order:
 * <ol>
 *   <li>PLAIN POWER: push the stick right. The turret must turn clockwise and the angle must go DOWN.
 *       If not, change "Turret reversed", point it forward again and press B.</li>
 *   <li>PID: raise kP until the step test (Y/X) gets there quickly and overshoots a little.</li>
 *   <li>Raise kD until the overshoot is gone.</li>
 *   <li>If it stops a few degrees short, raise kS until it just reaches the target.</li>
 * </ol>
 *
 * <p>Travel is +/-270 degrees. Going past a limit sends the turret the long way round to the same direction.
 */
@TeleOp(name = "Turret Test + Tune", group = "Tests")
public final class TeleOp_TurretTestTune extends OpMode {
    private static final String GROUP = "Turret";
    private static final String[] TUNABLE = {
            "kP", "kD", "kS", "kI", "Max power", "Tolerance deg", "Stick deg per s", "Turret reversed"
    };

    private Turret turret;
    private String setupError;
    private boolean pidMode;
    private int selected;
    private String message = "";

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        buildTurret();
        pidMode = Turret.kP > 0;
    }

    private void buildTurret() {
        try {
            if (turret != null) turret.stop();
            turret = new Turret(hardwareMap.get(DcMotorEx.class, "turret"));
            turret.setForwardZero();   // the turret points forward at INIT
            setupError = null;
        } catch (RuntimeException error) {
            turret = null;
            setupError = error.getMessage() == null ? error.getClass().getSimpleName() : error.getMessage();
        }
    }

    @Override
    public void init_loop() {
        editSettings();
        showStatus();
    }

    @Override
    public void loop() {
        editSettings();
        if (turret != null) {
            if (gamepad2.aWasPressed()) {
                pidMode = !pidMode;
                turret.stop();
            }
            if (gamepad2.bWasPressed()) {
                turret.setForwardZero();
                message = "Zero set here";
            }
            // Stick right = clockwise = negative angle.
            double stick = -gamepad2.right_stick_x;
            if (pidMode) {
                if (gamepad2.yWasPressed()) turret.nudgeDegrees(90);
                if (gamepad2.xWasPressed()) turret.nudgeDegrees(-90);
                turret.manual(stick);
            } else {
                turret.runPower(stick * Turret.RAW_MAX_POWER);
            }
        }
        showStatus();
    }

    /** D-pad picks and changes one Robot Settings > Turret value, then saves. */
    private void editSettings() {
        if (gamepad2.dpadUpWasPressed()) selected = (selected + TUNABLE.length - 1) % TUNABLE.length;
        if (gamepad2.dpadDownWasPressed()) selected = (selected + 1) % TUNABLE.length;
        int direction = (gamepad2.dpadRightWasPressed() ? 1 : 0) - (gamepad2.dpadLeftWasPressed() ? 1 : 0);
        if (direction == 0) return;

        RobotSettings.Setting setting = find(selected);
        if (setting == null) return;
        double step = setting.step;
        if (setting.kind == RobotSettings.Kind.NUMBER) {
            if (gamepad2.left_bumper) step *= 10;
            if (gamepad2.right_bumper) step /= 10;
        }
        boolean wasReversed = MotorDirections.TURRET_REVERSED;
        setting.set(setting.get() + direction * step);
        message = RobotSettings.save() ? setting.label + " = " + setting.text() + " (saved)" : RobotSettings.problem();
        if (MotorDirections.TURRET_REVERSED != wasReversed) {
            buildTurret();
            message += " - point the turret forward and press B";
        }
    }

    private void showStatus() {
        telemetry.addLine("GAMEPAD 2 | Stick: turn | A: plain/PID | B: zero | Y/X: +90/-90");
        telemetry.addLine("D-pad up/down: pick | right/left: change (LB x10, RB /10)");
        if (setupError != null) {
            telemetry.addData("Setup", setupError);
            return;
        }
        telemetry.addData("Mode", pidMode ? "PID" : "PLAIN POWER (no PID)");
        if (pidMode && Turret.kP == 0) telemetry.addLine(">> kP is 0: the turret will not move. Raise kP. <<");
        telemetry.addData("Status", turret.getStatus());
        double angle = turret.getAngleDegrees(), target = turret.getTargetDegrees();
        telemetry.addData("Angle / target", "%.1f / %.1f deg", angle, target);
        telemetry.addData("Error", "%.1f deg", Double.isFinite(target) ? target - angle : 0);
        telemetry.addData("Speed", "%.0f deg/s", turret.getSpeedDegreesPerSecond());
        telemetry.addData("Power", "%.3f", turret.getPower());
        telemetry.addData("Travel", "%.0f to %.0f deg", Turret.MIN_DEGREES, Turret.MAX_DEGREES);
        telemetry.addLine();
        for (int i = 0; i < TUNABLE.length; i++) {
            RobotSettings.Setting s = find(i);
            if (s != null) telemetry.addData((i == selected ? ">> " : "   ") + s.label, s.text());
        }
        if (!message.isEmpty()) telemetry.addLine(message);
        RobotSettings.Setting current = find(selected);
        if (current != null) telemetry.addLine(current.help);
    }

    /** "Turret reversed" lives in Motor directions with every other motor; the rest are in Turret. */
    private static RobotSettings.Setting find(int index) {
        String label = TUNABLE[index];
        return RobotSettings.find(label.equals("Turret reversed") ? "Motor directions" : GROUP, label);
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
