package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShotModel;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;

import java.util.Locale;

/**
 * SHOT TABLE BUILDER for the turret robot: teaches the robot which flywheel speed scores from which distance.
 * The result (shooter strength + per-distance corrections) is saved on the robot and used by EVERY TeleOp AND
 * autonomous (both get their speed from {@code AutoShot}, distance -> speed).
 *
 * <p><b>STEP 1 - SETUP (INIT, before Play), Gamepad 1:</b> Dpad Up/Down = pick a line, Left/Right = change it.
 * Launch angle (60), exit height, exit forward, and the FIRST TEST SPEED (used until anything is learned).
 * X = blue, B = red.
 *
 * <p><b>STEP 2 - THE LOOP (after Play), at any distance:</b> the turret aims by itself.
 * <ol>
 *   <li>Hold G2 RT. ONE ball is fired, then feeding PAUSES and the screen asks what that ball did.</li>
 *   <li>Answer on Gamepad 2: X = in CLEAN, Dpad Right = in but hit BOTTOM lip, Dpad Left = in but hit TOP lip,
 *       Dpad Down = missed SHORT, Dpad Up = missed LONG. The next speed is picked for you.</li>
 *   <li>Repeat. After {@link #CLEAN_TO_SAVE} clean balls in a row it SAVES BY ITSELF:
 *       the first save calibrates the shooter strength (so every distance gets a sensible speed), every
 *       later save adds a correction for that distance.</li>
 *   <li>Drive to another distance (at least {@link #NEW_SPOT_IN} in away) and repeat. Close, middle and far is
 *       enough; more spots = more exact.</li>
 * </ol>
 * The speed search narrows in: it remembers the fastest speed that was still too low and the slowest that was
 * already too high, and once it has both it tries the exact middle, so it can land on any speed (not just steps).
 *
 * <p>Other Gamepad 2: A = save now anyway, B = delete the correction nearest this distance, left stick up/down =
 * aim higher/lower in the opening (if lip hits happen at EVERY distance), left stick click = switch Hive side,
 * right stick X = turn the turret by hand, Y = spin up, RB = flywheel off, LT/Back/LB = intake.
 * Gamepad 1 drives exactly like the Turret TeleOp. No match timer.
 */
@TeleOp(name = "Turret Shot Table Builder", group = "Setup")
public class TeleOp_TurretShotTableBuilder extends TeleOp_TurretBaseCode {

    /** Speed change (ticks/sec) for a ball that went in but hit a lip, until the search has bracketed the speed. */
    public static double LIP_STEP = 15;
    /** Speed change (ticks/sec) for a ball that missed short / long, until the search has bracketed the speed. */
    public static double MISS_STEP = 40;
    /** Clean balls in a row before it saves by itself. */
    public static int CLEAN_TO_SAVE = 3;
    /** Smallest speed change the search makes (ticks/sec). */
    public static double MIN_STEP = 2;
    /** Moving this far (inches) from where the testing started = a new spot: the search starts over. */
    public static double NEW_SPOT_IN = 6;
    /** First test speed (ticks/sec) while NOTHING has been learned yet (set in step 1). */
    public static double FIRST_TEST_SPEED = 1700;

    private String message = "";
    private boolean stickUp, stickDown;
    private boolean blue = ShotConfig.DEFAULT_ALLIANCE_BLUE;
    private int setupLine = 0;

    /** The speed the next ball is fired at (the builder owns the flywheel speed). */
    private double testSpeed = Double.NaN;
    /** true = a ball just went and has not been answered yet: feeding is paused. */
    private boolean awaitingAnswer = false;
    private int lastShotCount = 0;
    private double lastBallSpeed = Double.NaN;

    /** Fastest speed answered too low / slowest answered too high at this spot (NaN = none yet). */
    private double tooLowMax = Double.NaN, tooHighMin = Double.NaN;
    /** Distance where testing at this spot started (NaN = no ball fired here yet). */
    private double spotDistance = Double.NaN;
    private int cleanInARow = 0;
    private int clean, bottomLip, topLip, shortMiss, longMiss;

    // ---- STEP 1 setup lines ----
    private static final String[] SETUP_NAMES = {
            "Launch angle (deg above level)",
            "Exit height (in, floor to ball exit)",
            "Exit forward (in, from robot centre, - = behind)",
            "First test speed (ticks/s, until something is learned)",
            "Aim height in opening (0 bottom .. 1 top)",
            "Closest scoring distance (in, for LEDs)",
            "Farthest scoring distance (in, for LEDs)",
    };
    private static final double[] SETUP_STEP = {0.5, 0.25, 0.25, 25, 0.05, 1, 1};
    private static final double[] SETUP_MIN = {5, 0, -20, 300, 0, 0, 0};
    private static final double[] SETUP_MAX = {85, 40, 20, 2400, 1, 200, 300};

    private static double getSetup(int i) {
        switch (i) {
            case 0: return ShotConfig.LAUNCH_ANGLE_DEG;
            case 1: return ShotConfig.EXIT_HEIGHT_IN;
            case 2: return ShotConfig.EXIT_FORWARD_IN;
            case 3: return FIRST_TEST_SPEED;
            case 4: return ShotConfig.AIM_HEIGHT_FRACTION;
            case 5: return ShotConfig.MIN_SHOT_DISTANCE_IN;
            default: return ShotConfig.MAX_SHOT_DISTANCE_IN;
        }
    }

    private static void setSetup(int i, double v) {
        switch (i) {
            case 0: ShotConfig.LAUNCH_ANGLE_DEG = v; break;
            case 1: ShotConfig.EXIT_HEIGHT_IN = v; break;
            case 2: ShotConfig.EXIT_FORWARD_IN = v; break;
            case 3: FIRST_TEST_SPEED = v; break;
            case 4: ShotConfig.AIM_HEIGHT_FRACTION = v; break;
            case 5: ShotConfig.MIN_SHOT_DISTANCE_IN = v; break;
            default: ShotConfig.MAX_SHOT_DISTANCE_IN = v; break;
        }
    }

    /** Alliance picked during INIT with Gamepad 1: X = blue, B = red. */
    @Override protected boolean blueAlliance() { return blue; }
    @Override protected boolean useMatchTimer() { return false; }
    @Override protected boolean hiveSideSwitchPressed() { return gamepad2.leftStickButtonWasPressed(); }
    @Override protected boolean hiveSideAutoPressed() { return false; }
    /** One ball at a time: feeding pauses until the last ball has been answered. */
    @Override protected boolean extraFeedPermit() { return !awaitingAnswer; }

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
        telemetry.addLine(learnedAnything() ? "Already learned: " + ShotConfig.SHOT_TABLE.length + " spot(s)"
                : "Nothing learned yet: the first ball uses the first test speed");
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addLine("Then press PLAY.");
        super.init_loop();
    }

    @Override
    public void start() {
        super.start();
        autoShot.setSpeedLocked(true);   // this OpMode sets the flywheel speed itself
        message = "";
        lastShotCount = shooter.getShotCount();
        resetSpot();
    }

    // =========================================================================
    // STEP 2: fire one ball, answer, repeat
    // =========================================================================

    @Override
    protected void handleDriverControls() {
        super.handleDriverControls();

        TargetTracker t = autoShot.getTracker();
        boolean haveDistance = t.isVisible() && t.hasDistance();
        double distance = haveDistance ? t.getDistanceInches() : Double.NaN;

        // New spot: moved away from where testing started -> fresh search there.
        if (haveDistance && !Double.isNaN(spotDistance) && Math.abs(distance - spotDistance) > NEW_SPOT_IN
                && !awaitingAnswer) {
            resetSpot();
            message = "New spot - starting from the best guess here";
        }

        // Before the first ball at a spot, the test speed follows the best guess for this distance.
        if (Double.isNaN(spotDistance)) testSpeed = startingSpeed();
        applySpeed();

        // A ball went: pause feeding until it is answered.
        int shots = shooter.getShotCount();
        if (shots > lastShotCount) {
            lastShotCount = shots;
            if (!awaitingAnswer) {
                awaitingAnswer = true;
                lastBallSpeed = testSpeed;
                if (Double.isNaN(spotDistance) && haveDistance) spotDistance = distance;
            }
        }

        boolean up = gamepad2.left_stick_y < -0.6, down = gamepad2.left_stick_y > 0.6;
        if (up && !stickUp) changeHeight(+0.05);
        if (down && !stickDown) changeHeight(-0.05);
        stickUp = up;
        stickDown = down;

        // Answers (also accepted if the ball was not detected).
        if (gamepad2.xWasPressed())         answer("IN CLEAN", 0, distance);
        if (gamepad2.dpadRightWasPressed()) answer("IN, hit BOTTOM lip", -1, distance);
        if (gamepad2.dpadLeftWasPressed())  answer("IN, hit TOP lip", +1, distance);
        if (gamepad2.dpadDownWasPressed())  answer("MISSED SHORT", -2, distance);
        if (gamepad2.dpadUpWasPressed())    answer("MISSED LONG", +2, distance);

        if (gamepad2.aWasPressed()) save(distance, t);
        if (gamepad2.bWasPressed()) {
            double[] removed = RobotSettings.removeNearestShotRow(distance);
            autoShot.reloadTable();
            message = removed == null ? "No saved spots to delete"
                    : String.format(Locale.US, "Deleted saved spot %.0f in -> %.0f", removed[0], removed[1]);
        }
    }

    /** Best guess for this distance: the learned table/model, or the first test speed if nothing is learned. */
    private double startingSpeed() {
        if (learnedAnything()) {
            double s = autoShot.autoSpeed();
            if (!Double.isNaN(s) && s > 0) return Math.min(2400, s);
            if (!Double.isNaN(testSpeed)) return testSpeed;
        }
        return FIRST_TEST_SPEED;
    }

    private static boolean learnedAnything() { return ShotConfig.SHOT_TABLE.length > 0; }

    private void applySpeed() {
        if (Double.isNaN(testSpeed)) return;
        if (Math.abs(shooter.getAutoBaseSpeed() - testSpeed) > 0.5 || !shooter.isAutoTarget()) {
            shooter.setAutoTarget(testSpeed);
        }
        if (shooter.getPresetTrim() != 0) shooter.resetTrim();
    }

    /**
     * One answer: picks the next speed.
     *
     * @param result 0 = clean, -1 = bottom lip (a bit low), -2 = short (low), +1 = top lip (a bit high), +2 = long
     */
    private void answer(String what, int result, double distance) {
        double shotSpeed = Double.isNaN(lastBallSpeed) ? testSpeed : lastBallSpeed;
        awaitingAnswer = false;
        lastBallSpeed = Double.NaN;
        if (Double.isNaN(spotDistance) && !Double.isNaN(distance)) spotDistance = distance;

        if (result == 0) { clean++; cleanInARow++; } else cleanInARow = 0;
        if (result == -1) bottomLip++;
        if (result == +1) topLip++;
        if (result == -2) shortMiss++;
        if (result == +2) longMiss++;

        if (result == 0) {
            message = String.format(Locale.US, "%s at %.0f - same speed again (%d of %d clean)",
                    what, shotSpeed, cleanInARow, CLEAN_TO_SAVE);
            if (cleanInARow >= CLEAN_TO_SAVE) save(distance, autoShot.getTracker());
            return;
        }

        boolean low = result < 0;
        if (low) {
            tooLowMax = Double.isNaN(tooLowMax) ? shotSpeed : Math.max(tooLowMax, shotSpeed);
            // Balls vary: a "too low" at or above an old "too high" means that old answer is no longer trusted.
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
        if (Math.abs(next - shotSpeed) < MIN_STEP) next = shotSpeed + (low ? MIN_STEP : -MIN_STEP);
        testSpeed = Math.max(0, Math.min(2400, next));
        message = String.format(Locale.US, "%s at %.0f -> next ball %.0f", what, shotSpeed, testSpeed);
    }

    /** Saves this spot: the first save ever calibrates the shooter strength, later saves add a correction. */
    private void save(double distance, TargetTracker t) {
        if (Double.isNaN(distance) || !t.isCellUp()) {
            message = "Cannot save: the turret must see an UP cell (keep the tags in view)";
            return;
        }
        double speed = testSpeed;
        boolean first = !learnedAnything();
        if (first && !ShotModel.scaleTo(speed, distance, t.getAimHeightInches())) {
            message = "Formula has no answer here: check launch angle / exit height (step 1)";
            return;
        }
        boolean ok = RobotSettings.addShotRow(distance, speed);   // also saves the calibration
        autoShot.reloadTable();
        message = !ok ? RobotSettings.problem() : first
                ? String.format(Locale.US, "CALIBRATED + saved %.0f in -> %.0f. Now drive to another distance.", distance, speed)
                : String.format(Locale.US, "SAVED %.0f in -> %.0f. Drive to another distance.", distance, speed);
        resetSpot();
        spotDistance = distance;   // stay "here" until the robot moves NEW_SPOT_IN away
        testSpeed = speed;
    }

    private void resetSpot() {
        awaitingAnswer = false;
        lastBallSpeed = Double.NaN;
        tooLowMax = tooHighMin = Double.NaN;
        spotDistance = Double.NaN;
        cleanInARow = clean = bottomLip = topLip = shortMiss = longMiss = 0;
    }

    @Override
    protected void addControlTelemetry() {
        TargetTracker t = autoShot.getTracker();
        if (awaitingAnswer) {
            telemetry.addLine(String.format(Locale.US, ">>> BALL FIRED at %.0f - WHAT DID IT DO? <<<", lastBallSpeed));
            telemetry.addLine("G2: X in CLEAN | Dpad R hit BOTTOM lip | Dpad L hit TOP lip | Dpad Dn SHORT | Dpad Up LONG");
        } else {
            telemetry.addLine(String.format(Locale.US, "Hold G2 RT: next ball at %.0f ticks/s%s", testSpeed,
                    learnedAnything() ? "" : "  (nothing learned yet: first test speed)"));
        }
        telemetry.addLine(t.isVisible() && t.hasDistance()
                ? String.format(Locale.US, "Distance %.0f in  %s", t.getDistanceInches(), t.isCellUp() ? "UP cell" : "cell DOWN - aim at the UP cell")
                : "Distance: turret does not see the tags");
        telemetry.addLine(String.format(Locale.US, "This spot: clean %d (in a row %d of %d)  bottom lip %d  top lip %d  short %d  long %d",
                clean, cleanInARow, CLEAN_TO_SAVE, bottomLip, topLip, shortMiss, longMiss));
        telemetry.addLine(String.format(Locale.US, "Search: too low <= %s | too high >= %s",
                speedText(tooLowMax), speedText(tooHighMin)));
        telemetry.addLine("Saved spots (G2 A save now, B delete nearest): " + (ShotConfig.SHOT_TABLE.length == 0 ? "none"
                : RobotSettings.tableText(ShotConfig.SHOT_TABLE).replace(";", "  ")));
        telemetry.addData("Flywheel", "%.0f of %.0f  %s", shooter.getLastSpeed(), shooter.getTargetLaunchPower(),
                shooter.isReady() ? "READY" : "...");
        telemetry.addData("Hive side (G2 LS click)", hiveSideText());
        if (!message.isEmpty()) telemetry.addLine(">> " + message);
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
