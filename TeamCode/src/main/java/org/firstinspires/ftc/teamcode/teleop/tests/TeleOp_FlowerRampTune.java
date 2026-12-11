package org.firstinspires.ftc.teamcode.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FlowerArm;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;

import java.util.Locale;

/**
 * FLOWER RAMP TUNE. Gamepad 1. Press START first (the servo may not move during INIT).
 * The ramp is an optional feature: it must be turned on first (Robot Settings > Flower ramp > Enabled).
 *
 * <pre>
 *   A                  switch the ramp UP / DOWN (slowly, at the saved speed)
 *   D-pad up/down      pick: Up angle, Down angle, Speed
 *   D-pad right/left   +1 / -1 degree (speed: +/-5 deg/s); hold to keep changing
 * </pre>
 * Changing the Up angle moves the ramp UP and shows it at once; the same for Down. Every change is saved straight
 * away (Robot Settings > Flower ramp), so the match TeleOps (G2 A, or G1 d-pad left on one controller) and
 * autonomous use it.
 */
@TeleOp(name = "Flower Ramp Tune", group = "Setup")
public class TeleOp_FlowerRampTune extends OpMode {
    private static final String[] LABELS = {"Up deg", "Down deg", "Speed deg per s"};
    private static final String[] NAMES = {"Up angle (deg)", "Down angle (deg)", "Speed (deg/s)"};
    private static final double REPEAT_DELAY = 0.4, REPEAT_EVERY = 0.06;

    private final FlowerArm ramp = new FlowerArm();
    private final Leds leds = new Leds();
    private int selected;
    private String message = "";
    private final ElapsedTime repeat = new ElapsedTime();
    private int heldDirection;
    private boolean repeating;

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        ramp.init(hardwareMap);
        leds.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Press START. Then A switches the ramp; d-pad edits and saves the angles.");
        show();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) ramp.toggle();
        int before = selected;
        if (gamepad1.dpadUpWasPressed()) selected = (selected + LABELS.length - 1) % LABELS.length;
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % LABELS.length;
        if (selected != before) {
            heldDirection = gamepad1.dpad_right ? 1 : gamepad1.dpad_left ? -1 : 0;   // needs a fresh press
            repeating = false;
            repeat.reset();
        }
        int dir = change();
        if (dir != 0) {
            RobotSettings.Setting s = RobotSettings.find("Flower ramp", LABELS[selected]);
            if (s != null) {
                s.set(s.get() + dir * s.step);
                if (selected == 0) ramp.up();     // show the new UP angle
                if (selected == 1) ramp.down();   // show the new DOWN angle
                ramp.anglesChanged();
                message = NAMES[selected] + " = " + s.text()
                        + (RobotSettings.save() ? "  (saved)" : "  NOT saved: " + RobotSettings.problem());
            }
        }
        ramp.update();
        show();
    }

    /** +1 / -1 on a press, then repeating while held. */
    private int change() {
        int dir = gamepad1.dpad_right ? 1 : gamepad1.dpad_left ? -1 : 0;
        if (dir != heldDirection) {
            heldDirection = dir;
            repeating = false;
            repeat.reset();
            return dir;
        }
        if (dir != 0 && repeat.seconds() >= (repeating ? REPEAT_EVERY : REPEAT_DELAY)) {
            repeating = true;
            repeat.reset();
            return dir;
        }
        return 0;
    }

    private void show() {
        // LEDs: RED no servo, YELLOW moving, GREEN at UP or DOWN.
        boolean settled = ramp.getState() == FlowerArm.State.UP || ramp.getState() == FlowerArm.State.DOWN;
        leds.show(Leds.pick(!ramp.isAvailable(), settled, ramp.isMoving()));
        telemetry.addLine("A: switch UP/DOWN | D-pad up/down: pick | right/left: +/-1 (hold = keep going)");
        if (!ramp.isAvailable()) {
            telemetry.addData("Ramp", ramp.getStatus());
            return;
        }
        telemetry.addData("Ramp", ramp.getStatus());
        double[] values = {FlowerArm.UP_DEG, FlowerArm.DOWN_DEG, FlowerArm.SPEED_DEG_PER_SEC};
        for (int i = 0; i < LABELS.length; i++) {
            telemetry.addLine(String.format(Locale.US, "%s %s: %.0f", i == selected ? ">>" : "   ", NAMES[i], values[i]));
        }
        telemetry.addData("Servo range", "%.0f deg (Robot Settings, all settings, Flower ramp)", FlowerArm.SERVO_RANGE_DEG);
        if (!message.isEmpty()) telemetry.addLine(message);
    }

    @Override
    public void stop() {
        ramp.stop();
    }
}
