package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings.Setting;
import org.firstinspires.ftc.teamcode.subsystems.SettingsMenu;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * ROBOT SETTINGS. Nothing moves. Works in INIT (no need to press Play). Gamepad 1.
 *
 * <p>Opens on a SHORT list of the settings you actually change at practice and competition. Every change is
 * written to a file on the Control Hub the moment you make it, so it is kept after STOP, after restarting the
 * app and after turning the robot off. The next OpMode you run uses it. No code change, no re-upload.
 *
 * <pre>
 *   D-pad up/down       pick a setting
 *   D-pad right/left    change it (hold to keep changing; hold LB for big steps)
 *   X                   put this one back to the code default
 *   Y                   show EVERY setting (advanced) / back to the short list
 * </pre>
 * Shooter, turret and Limelight numbers are easier to set with their own OpModes (Shooter Tune, Turret Test + Tune,
 * Limelight Check), which save to the same file.
 */
@TeleOp(name = "Robot Settings", group = "Setup")
public class TeleOp_RobotSettings extends OpMode {

    /** The short list: {group, label, friendly name}. A null group starts a section. */
    private static final String[][] QUICK = {
            {null, "SHOOTER", null},
            {"Shooter speeds", "Preset 1", "Speed 1 (ticks/s)"},
            {"Shooter speeds", "Preset 2", "Speed 2 (ticks/s)"},
            {"Shooter speeds", "Preset 3", "Speed 3 (ticks/s)"},
            {"Shooter speeds", "Preset 4", "Speed 4 (ticks/s)"},
            {"Shooter gate", "Wait between balls s", "Wait between balls (s)"},
            {null, "TURRET", null},
            {"Turret", "Left limit deg", "Left limit (deg)"},
            {"Turret", "Right limit deg", "Right limit (deg)"},
            {"Turret", "Fire only when aimed", "Fire only when aimed"},
            {"Turret", "Use limit switches", "Use limit switches"},
            {null, "FLOWER RAMP", null},
            {"Flower ramp", "Enabled", "Flower ramp ON"},
            {"Flower ramp", "Up deg", "Up angle (deg)"},
            {"Flower ramp", "Down deg", "Down angle (deg)"},
            {"Flower ramp", "Speed deg per s", "Ramp speed (deg/s)"},
            {null, "LIMELIGHT", null},
            {"Camera", "Pitch deg", "Tilt up (deg)"},
            {"Camera", "Height in", "Lens height (in)"},
            {"Camera", "Forward in", "Lens forward of turret pivot (in)"},
            {null, "MOTOR DIRECTIONS (ON = reversed)", null},
            {"Motor directions", "Front left reversed", "Front left wheel"},
            {"Motor directions", "Front right reversed", "Front right wheel"},
            {"Motor directions", "Back left reversed", "Back left wheel"},
            {"Motor directions", "Back right reversed", "Back right wheel"},
            {"Motor directions", "Intake reversed", "Intake"},
            {"Motor directions", "Transfer reversed", "Transfer"},
            {"Motor directions", "Windmill reversed", "Windmill (servo)"},
            {"Motor directions", "Shooter reversed", "Shooter"},
            {"Motor directions", "Turret reversed", "Turret"},
    };
    private static final int ROWS = 10;
    private static final double REPEAT_DELAY = 0.4, REPEAT_EVERY = 0.08;

    private final List<Setting> settings = new ArrayList<>();
    private final Leds leds = new Leds();
    private final List<String> names = new ArrayList<>();
    private final List<String> sections = new ArrayList<>();
    private int selected;
    private boolean showAll;
    private SettingsMenu allMenu;
    private String message = "";
    private final ElapsedTime repeat = new ElapsedTime();
    private int heldDirection;
    private boolean repeating;

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        String section = "";
        for (String[] row : QUICK) {
            if (row[0] == null) {
                section = row[1];
                continue;
            }
            Setting s = RobotSettings.find(row[0], row[1]);
            if (s == null) continue;
            settings.add(s);
            names.add(row[2]);
            sections.add(section);
        }
        allMenu = new SettingsMenu(9);
        leds.init(hardwareMap);
        message = RobotSettings.problem();
    }

    @Override
    public void init_loop() { run(); }

    @Override
    public void loop() { run(); }

    private void run() {
        // LEDs: RED if the last save failed, otherwise GREEN.
        leds.show(message.startsWith("NOT saved") || !RobotSettings.problem().isEmpty()
                ? Leds.Signal.PROBLEM : Leds.Signal.READY);
        if (gamepad1.yWasPressed()) showAll = !showAll;
        if (showAll) {
            // SettingsMenu reads the raw buttons: use up these presses here so they do not act on the short list.
            gamepad1.xWasPressed();
            gamepad1.dpadUpWasPressed();
            gamepad1.dpadDownWasPressed();
            allMenu.handle(gamepad1);
            telemetry.addLine("ALL SETTINGS (advanced). Y = back to the short list.");
            telemetry.addLine("LB/RB group | D-pad pick/change | A x10, B /10 | X default");
            allMenu.show(telemetry);
            telemetry.addLine(allMenu.message());
            return;
        }
        if (settings.isEmpty()) {
            telemetry.addLine("No settings found.");
            return;
        }
        int before = selected;
        if (gamepad1.dpadUpWasPressed()) selected = (selected + settings.size() - 1) % settings.size();
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % settings.size();
        if (selected != before) {
            // A new row only changes on a fresh press, not because right/left was still held.
            heldDirection = gamepad1.dpad_right ? 1 : gamepad1.dpad_left ? -1 : 0;
            repeating = false;
            repeat.reset();
        }
        Setting s = settings.get(selected);

        if (changeRequested() != 0) {
            int dir = heldDirection;
            if (s.kind == RobotSettings.Kind.BOOL) s.set(s.get() >= 0.5 ? 0 : 1);
            else s.set(s.get() + dir * s.step * (gamepad1.left_bumper ? 10 : 1));
            save(names.get(selected) + " = " + s.text());
        }
        if (gamepad1.xWasPressed()) {
            s.set(s.codeDefault());
            save(names.get(selected) + " back to default " + s.text());
        }

        telemetry.addLine("D-pad: pick / change (LB = big steps) | X: default | Y: all settings");
        telemetry.addLine("Saved on the Control Hub at once: kept after STOP and power-off.");
        int first = Math.max(0, Math.min(selected - ROWS / 2, settings.size() - ROWS));
        String lastSection = null;
        for (int i = first; i < Math.min(settings.size(), first + ROWS); i++) {
            if (!sections.get(i).equals(lastSection)) {
                lastSection = sections.get(i);
                telemetry.addLine("-- " + lastSection + " --");
            }
            Setting row = settings.get(i);
            telemetry.addLine(String.format(Locale.US, "%s %s: %s%s", i == selected ? ">>" : "   ", names.get(i),
                    row.text(), row.isDefault() ? "" : "  *"));
        }
        telemetry.addLine("* = changed from the code default");
        telemetry.addLine(s.help);
        if (!message.isEmpty()) telemetry.addLine(message);
    }

    /** +1 / -1 when the value should change this loop: on the press, then repeating while held (not ON/OFF). */
    private int changeRequested() {
        int dir = gamepad1.dpad_right ? 1 : gamepad1.dpad_left ? -1 : 0;
        if (dir != heldDirection) {
            heldDirection = dir;
            repeating = false;
            repeat.reset();
            return dir;
        }
        if (dir == 0 || settings.get(selected).kind == RobotSettings.Kind.BOOL) return 0;
        if (repeat.seconds() >= (repeating ? REPEAT_EVERY : REPEAT_DELAY)) {
            repeating = true;
            repeat.reset();
            return dir;
        }
        return 0;
    }

    private void save(String what) {
        message = RobotSettings.save() ? what + "  (saved)" : "NOT saved: " + RobotSettings.problem();
    }
}
