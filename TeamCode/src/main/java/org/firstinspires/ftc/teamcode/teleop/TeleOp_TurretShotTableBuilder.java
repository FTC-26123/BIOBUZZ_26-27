package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShotModel;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;

import java.util.Locale;

/**
 * SHOT TUNING for the turret robot - one OpMode for the whole job. Everything is saved on the robot and used by
 * every TeleOp and autonomous straight away.
 *
 * <p><b>STEP 1 - SETUP (during INIT, before pressing Play), Gamepad 1:</b>
 * Dpad Up/Down = pick a line, Dpad Left/Right = change it. Measure and enter:
 * launch angle (60 deg), exit height (floor to where the ball leaves), exit forward (how far the exit point is in
 * front of the robot centre, negative = behind). X = blue, B = red.
 *
 * <p><b>AFTER EVERY BALL, Gamepad 2 says what it did</b> (the flywheel speed is nudged for you):
 * <ul>
 *   <li>X = went in CLEAN (no change)</li>
 *   <li>Dpad Right = went in but hit the BOTTOM lip (too low: faster)</li>
 *   <li>Dpad Left = went in but hit the TOP lip (too high: slower)</li>
 *   <li>Dpad Down = MISSED SHORT / under (too low: faster)</li>
 *   <li>Dpad Up = MISSED LONG / over (too high: slower)</li>
 * </ul>
 * The speed search NARROWS IN: it remembers the fastest speed that was still too low and the slowest that was
 * already too high. Until it has both it steps ({@link #LIP_STEP} for a lip hit, {@link #MISS_STEP} for a miss);
 * once it has both it tries the exact MIDDLE of them, so every mark halves the gap (15 -> 7.5 -> 4 ...) and it
 * can never get stuck jumping between "15 too low" and "15 too high". Moving more than {@link #NEW_SPOT_IN} in
 * starts a fresh search.
 * At a fixed launch angle, more flywheel speed = the ball is higher when it reaches the Hive, so bottom-lip hits
 * need a little more speed and top-lip hits a little less.
 *
 * <p><b>STEP 2 - CALIBRATE (after Play), at a MIDDLE distance:</b> the turret aims by itself. Hold G2 RT to fire
 * and mark every ball. When the screen says READY TO SAVE ({@link #CLEAN_TO_SAVE} clean in a row), press G2 A.
 * The first save calibrates the shooter strength, so the robot can work out the speed for EVERY distance.
 *
 * <p><b>STEP 3 - CHECK, close and far:</b> drive closer / farther, fire and mark. If a spot needed nudges, press
 * G2 A at READY TO SAVE to save a correction for that distance. G2 B deletes the nearest correction.
 * G2 right stick click = re-calibrate the strength here (only if everything is off).
 *
 * <p>Other Gamepad 2: left stick up/down = aim higher/lower in the opening (if lip hits happen at EVERY distance),
 * left stick click = switch Hive side, right stick X = turn the turret by hand, Y = spin up, RB = flywheel off,
 * LT/Back/LB = intake.
 * Gamepad 1 drives exactly like the Turret TeleOp. No match timer.
 */
@TeleOp(name = "Turret Shot Table Builder", group = "Setup")
public class TeleOp_TurretShotTableBuilder extends TeleOp_TurretBaseCode {

    private String message = "";
    private boolean stickUp, stickDown;
    private boolean blue = ShotConfig.DEFAULT_ALLIANCE_BLUE;
    private int setupLine = 0;

    /** Flywheel change (ticks/sec) for a ball that went in but hit a lip. */
    public static double LIP_STEP = 15;
    /** Flywheel change (ticks/sec) for a ball that missed short / long. */
    public static double MISS_STEP = 40;
    /** Clean balls in a row before the screen says READY TO SAVE. */
    public static int CLEAN_TO_SAVE = 3;
    /** Smallest speed change the search makes (ticks/sec). */
    public static double MIN_STEP = 2;
    /** Moving this far (inches) from where the marking started = a new spot: the search starts over. */
    public static double NEW_SPOT_IN = 6;

    /** Fastest speed marked too low / slowest marked too high at this spot (NaN = none yet). */
    private double tooLowMax = Double.NaN, tooHighMin = Double.NaN;
    private double markDistance = Double.NaN;

    private int cleanInARow = 0;
    private int clean, bottomLip, topLip, shortMiss, longMiss;
    private String lastMark = "-";

    // ---- STEP 1 setup lines: name, step per press, min, max ----
    private static final String[] SETUP_NAMES = {
            "Launch angle (deg above level)",
            "Exit height (in, floor to ball exit)",
            "Exit forward (in, from robot centre, - = behind)",
            "Aim height in opening (0 bottom .. 1 top)",
            "Closest scoring distance (in, for LEDs)",
            "Farthest scoring distance (in, for LEDs)",
    };
    private static final double[] SETUP_STEP = {0.5, 0.25, 0.25, 0.05, 1, 1};
    private static final double[] SETUP_MIN = {5, 0, -20, 0, 0, 0};
    private static final double[] SETUP_MAX = {85, 40, 20, 1, 200, 300};

    private static double getSetup(int i) {
        switch (i) {
            case 0: return ShotConfig.LAUNCH_ANGLE_DEG;
            case 1: return ShotConfig.EXIT_HEIGHT_IN;
            case 2: return ShotConfig.EXIT_FORWARD_IN;
            case 3: return ShotConfig.AIM_HEIGHT_FRACTION;
            case 4: return ShotConfig.MIN_SHOT_DISTANCE_IN;
            default: return ShotConfig.MAX_SHOT_DISTANCE_IN;
        }
    }

    private static void setSetup(int i, double v) {
        switch (i) {
            case 0: ShotConfig.LAUNCH_ANGLE_DEG = v; break;
            case 1: ShotConfig.EXIT_HEIGHT_IN = v; break;
            case 2: ShotConfig.EXIT_FORWARD_IN = v; break;
            case 3: ShotConfig.AIM_HEIGHT_FRACTION = v; break;
            case 4: ShotConfig.MIN_SHOT_DISTANCE_IN = v; break;
            default: ShotConfig.MAX_SHOT_DISTANCE_IN = v; break;
        }
    }

    /** Alliance picked during INIT with Gamepad 1: X = blue, B = red. */
    @Override protected boolean blueAlliance() { return blue; }
    @Override protected boolean useMatchTimer() { return false; }
    @Override protected boolean hiveSideSwitchPressed() { return gamepad2.leftStickButtonWasPressed(); }
    @Override protected boolean hiveSideAutoPressed() { return false; }
    // The shot-result buttons below change the speed (no plain trim buttons, no presets).

    // =========================================================================
    // STEP 1: setup during INIT
    // =========================================================================

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) blue = true;
        if (gamepad1.bWasPressed()) blue = false;
        autoShot.lockAlliance(blue);

        int n = SETUP_NAMES.length;
        if (gamepad1.dpadDownWasPressed()) setupLine = (setupLine + 1) % n;
        if (gamepad1.dpadUpWasPressed()) setupLine = (setupLine + n - 1) % n;
        int dir = gamepad1.dpadRightWasPressed() ? 1 : gamepad1.dpadLeftWasPressed() ? -1 : 0;
        if (dir != 0) {
            double v = getSetup(setupLine) + dir * SETUP_STEP[setupLine];
            v = Math.round(v / SETUP_STEP[setupLine]) * SETUP_STEP[setupLine];
            setSetup(setupLine, Math.max(SETUP_MIN[setupLine], Math.min(SETUP_MAX[setupLine], v)));
            message = RobotSettings.save() ? "Saved" : RobotSettings.problem();
        }

        telemetry.addLine("STEP 1 - SETUP  (G1 Dpad Up/Down pick, Left/Right change)");
        for (int i = 0; i < n; i++) {
            telemetry.addLine(String.format(Locale.US, "%s %s = %s", i == setupLine ? ">>" : "  ",
                    SETUP_NAMES[i], RobotSettings.trim(getSetup(i))));
        }
        telemetry.addLine("Alliance (G1 X blue / B red): " + (blue ? "BLUE" : "RED"));
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addLine("Then press PLAY for step 2 (calibrate).");
        super.init_loop();
    }

    @Override
    public void start() {
        super.start();
        message = "";
    }

    // =========================================================================
    // STEPS 2 & 3: calibrate and check
    // =========================================================================

    @Override
    protected void handleDriverControls() {
        super.handleDriverControls();

        TargetTracker t = autoShot.getTracker();
        boolean haveDistance = t.isVisible() && t.hasDistance();
        double distance = haveDistance ? t.getDistanceInches() : Double.NaN;
        double height = t.getAimHeightInches();
        double speedNow = shooter.getTargetLaunchPower();

        boolean up = gamepad2.left_stick_y < -0.6, down = gamepad2.left_stick_y > 0.6;
        if (up && !stickUp) changeHeight(+0.05);
        if (down && !stickDown) changeHeight(-0.05);
        stickUp = up;
        stickDown = down;

        // New spot? (moved since marking started) -> fresh search.
        if (haveDistance && !Double.isNaN(markDistance) && Math.abs(distance - markDistance) > NEW_SPOT_IN) {
            resetMarks();
            message = "New spot - speed search starts over";
        }

        // Shot result marks: the speed search narrows in on the middle of the scoring window.
        if (gamepad2.xWasPressed())         mark("CLEAN", 0, distance);
        if (gamepad2.dpadRightWasPressed()) mark("IN, hit BOTTOM lip", -1, distance);
        if (gamepad2.dpadLeftWasPressed())  mark("IN, hit TOP lip", +1, distance);
        if (gamepad2.dpadDownWasPressed())  mark("MISSED SHORT", -2, distance);
        if (gamepad2.dpadUpWasPressed())    mark("MISSED LONG", +2, distance);

        // Save: the first save ever (no calibration yet this spot / empty table) calibrates the shooter strength;
        // after that each save is a correction for this distance.
        if (gamepad2.aWasPressed()) {
            if (!haveDistance || !t.isCellUp()) {
                message = "Cannot save: the turret must see an UP cell";
            } else if (ShotConfig.SHOT_TABLE.length == 0 && !calibratedThisRun) {
                calibrate(speedNow, distance, height);
            } else {
                boolean ok = RobotSettings.addShotRow(distance, speedNow);
                autoShot.reloadTable();
                shooter.resetTrim();   // the nudges are now built into the saved correction
                resetMarks();
                message = ok ? String.format(Locale.US, "Correction saved: %.0f in -> %.0f. Try another distance.", distance, speedNow)
                        : RobotSettings.problem();
            }
        }
        if (gamepad2.rightStickButtonWasPressed()) {
            if (!haveDistance || !t.isCellUp()) message = "Cannot calibrate: the turret must see an UP cell";
            else calibrate(speedNow, distance, height);
        }
        if (gamepad2.bWasPressed()) {
            double[] removed = RobotSettings.removeNearestShotRow(distance);
            autoShot.reloadTable();
            message = removed == null ? "No corrections to delete"
                    : String.format(Locale.US, "Deleted correction %.0f in -> %.0f", removed[0], removed[1]);
        }
    }

    @Override
    protected void addControlTelemetry() {
        super.addControlTelemetry();
        TargetTracker t = autoShot.getTracker();
        telemetry.addLine("MARK EVERY BALL (G2): X clean | Dpad R bottom lip | Dpad L top lip | Dpad Dn short | Dpad Up long");
        telemetry.addLine(String.format(Locale.US, "This spot: clean %d  bottom lip %d  top lip %d  short %d  long %d  (last: %s)",
                clean, bottomLip, topLip, shortMiss, longMiss, lastMark));
        telemetry.addLine(String.format(Locale.US, "Speed search: too low <= %s | too high >= %s",
                speedText(tooLowMax), speedText(tooHighMin)));
        telemetry.addLine(cleanInARow >= CLEAN_TO_SAVE
                ? ">>> READY TO SAVE: press G2 A <<<"
                : String.format(Locale.US, "Clean in a row: %d of %d needed to save", cleanInARow, CLEAN_TO_SAVE));
        telemetry.addLine(ShotConfig.SHOT_TABLE.length == 0 && !calibratedThisRun
                ? "STEP 2: middle distance - first save CALIBRATES"
                : "STEP 3: close / far - saves add corrections (G2 B deletes nearest)");
        telemetry.addLine(t.isVisible() && t.hasDistance()
                ? String.format(Locale.US, "Distance %.0f in  %s", t.getDistanceInches(), t.isCellUp() ? "UP cell" : "cell DOWN")
                : "Distance: turret does not see the tags");
        telemetry.addLine(String.format(Locale.US, "Flywheel %.0f (trim %+.0f)  launch %s deg  exit %s in",
                shooter.getTargetLaunchPower(), shooter.getPresetTrim(),
                RobotSettings.trim(ShotConfig.LAUNCH_ANGLE_DEG), RobotSettings.trim(ShotConfig.EXIT_HEIGHT_IN)));
        telemetry.addLine("Corrections: " + (ShotConfig.SHOT_TABLE.length == 0 ? "none"
                : RobotSettings.tableText(ShotConfig.SHOT_TABLE).replace(";", "  ")));
        if (!message.isEmpty()) telemetry.addLine(">> " + message);
    }

    private boolean calibratedThisRun = false;

    private void calibrate(double speedNow, double distance, double height) {
        if (ShotModel.scaleTo(speedNow, distance, height)) {
            shooter.resetTrim();   // the nudges are now built into the calibration
            resetMarks();
            calibratedThisRun = true;
            message = RobotSettings.save()
                    ? String.format(Locale.US, "CALIBRATED at %.0f in (saved). Step 3: try close and far.", distance)
                    : RobotSettings.problem();
        } else {
            message = "Formula has no answer here: check launch angle / exit height (step 1)";
        }
    }

    /**
     * Records one ball's result and picks the speed for the next ball.
     *
     * @param result 0 = clean, -1 = bottom lip (a bit low), -2 = short (low), +1 = top lip (a bit high), +2 = long
     */
    private void mark(String what, int result, double distance) {
        lastMark = what;
        if (Double.isNaN(markDistance) && !Double.isNaN(distance)) markDistance = distance;
        // Freeze the distance-based speed while searching here, so camera jitter cannot shift it between balls.
        autoShot.setSpeedLocked(true);
        double shotSpeed = shooter.getTargetLaunchPower();   // the speed this ball was fired at

        if (result == 0) { clean++; cleanInARow++; } else cleanInARow = 0;
        if (result == -1) bottomLip++;
        if (result == +1) topLip++;
        if (result == -2) shortMiss++;
        if (result == +2) longMiss++;
        if (result == 0) { message = what + " - keep this speed"; return; }

        boolean low = result < 0;
        if (low) {
            tooLowMax = Double.isNaN(tooLowMax) ? shotSpeed : Math.max(tooLowMax, shotSpeed);
            // Balls vary: a "too low" at or above an old "too high" means that old mark is no longer trusted.
            if (!Double.isNaN(tooHighMin) && tooHighMin <= tooLowMax) tooHighMin = Double.NaN;
        } else {
            tooHighMin = Double.isNaN(tooHighMin) ? shotSpeed : Math.min(tooHighMin, shotSpeed);
            if (!Double.isNaN(tooLowMax) && tooLowMax >= tooHighMin) tooLowMax = Double.NaN;
        }

        double next;
        if (!Double.isNaN(tooLowMax) && !Double.isNaN(tooHighMin)) {
            next = (tooLowMax + tooHighMin) / 2.0;   // bracketed: try the exact middle
        } else {
            double step = Math.abs(result) == 2 ? MISS_STEP : LIP_STEP;
            next = shotSpeed + (low ? step : -step);
        }
        double change = next - shotSpeed;
        if (Math.abs(change) < MIN_STEP) change = low ? MIN_STEP : -MIN_STEP;
        if (change > 0) shooter.increaseTargetSpeed(change);
        else shooter.decreaseTargetSpeed(-change);
        message = String.format(Locale.US, "%s -> next ball %.0f (%+.1f)", what, shooter.getTargetLaunchPower(), change);
    }

    private void resetMarks() {
        cleanInARow = clean = bottomLip = topLip = shortMiss = longMiss = 0;
        lastMark = "-";
        tooLowMax = tooHighMin = Double.NaN;
        markDistance = Double.NaN;
        autoShot.setSpeedLocked(false);   // follow the distance again
    }

    private static String speedText(double v) {
        return Double.isNaN(v) ? "?" : String.format(Locale.US, "%.0f", v);
    }

    private void changeHeight(double delta) {
        ShotConfig.AIM_HEIGHT_FRACTION = Math.max(0, Math.min(1,
                Math.round((ShotConfig.AIM_HEIGHT_FRACTION + delta) * 100) / 100.0));
        message = RobotSettings.save()
                ? String.format(Locale.US, "Aim height in opening %.2f (saved)", ShotConfig.AIM_HEIGHT_FRACTION)
                : RobotSettings.problem();
    }
}
