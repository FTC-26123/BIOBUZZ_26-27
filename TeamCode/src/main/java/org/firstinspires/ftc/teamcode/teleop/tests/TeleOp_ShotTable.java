package org.firstinspires.ftc.teamcode.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShotCalibration;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import java.util.Locale;

/**
 * SHOT TABLE BUILDER: teaches the robot which flywheel speed scores from which distance. The result (shooter
 * strength + per-distance corrections) is saved on the robot and used by the match TeleOps AND autonomous.
 * Point the turret forward at INIT.
 *
 * <p><b>STEP 1 - SETUP (INIT), Gamepad 1:</b> D-pad up/down = pick a line, right/left = change it. Launch angle
 * (60), exit height, exit forward, first test speed (used until anything is learned). X = blue, B = red.
 *
 * <p><b>STEP 2 - THE LOOP (after START), either gamepad:</b> hold RT: ONE ball fires, then feeding PAUSES until
 * you answer: X = in CLEAN, D-pad right = in, hit BOTTOM lip, D-pad left = in, hit TOP lip, D-pad down = missed
 * SHORT, D-pad up = missed LONG. The next speed is picked for you (it narrows in on the middle of "too low" and
 * "too high"). After {@link #CLEAN_TO_SAVE} clean in a row it SAVES BY ITSELF (the first save calibrates the
 * shooter strength). Then drive at least {@link #NEW_SPOT_IN} in closer / farther and repeat.
 *
 * <p><b>FRESH START:</b> in INIT press G1 Y twice (or hold BACK 2 s after START) to delete every saved spot.
 *
 * <p><b>LEARN {@link #SPOTS_TO_LEARN} SPOTS ON ONE SIDE:</b> leave the Hive as it is and save
 * {@link #SPOTS_TO_LEARN} distances, close to far (the screen suggests the next one). Then it switches to TEST.
 *
 * <p><b>TEST BOTH SIDES:</b> the flywheel uses the learned speeds only (nothing is saved). Answer every ball the
 * same way; the screen keeps a score per Hive side. Tip the Hive and test the other side: the turret follows
 * the UP side by itself. Right stick click (either gamepad) switches LEARN / TEST, to fix a bad distance.
 *
 * <p>Also: sticks drive (slow), LT intake on / LB off, A = save now, Y = delete the saved spot nearest this
 * distance, hold BACK 2 s = delete everything.
 */
@TeleOp(name = "Shot Table Builder", group = "Setup")
public class TeleOp_ShotTable extends OpMode {
    public static double LIP_STEP = 15;
    public static double MISS_STEP = 40;
    public static int CLEAN_TO_SAVE = 3;
    public static double MIN_STEP = 2;
    public static double NEW_SPOT_IN = 6;
    public static double FIRST_TEST_SPEED = 1700;
    /** Spots to learn (on one side of the Hive) before it switches to testing both sides. */
    public static int SPOTS_TO_LEARN = 10;

    private final Shooter shooter = new Shooter();
    private final Intake intake = new Intake();
    private final MecanumDrive drive = new MecanumDrive();
    private final Limelight limelight = new Limelight();
    private final TargetTracker tracker = new TargetTracker();
    private final TurretAim turretAim = new TurretAim();
    private final Leds leds = new Leds();
    private final ElapsedTime clock = new ElapsedTime(), backHold = new ElapsedTime();
    private boolean cameraReady, blue = ShotConfig.DEFAULT_ALLIANCE_BLUE, backDone, backWas;
    private String message = "";
    private int setupLine = 0;

    private double testSpeed = Double.NaN;
    private boolean awaitingAnswer = false;
    private int lastShotCount = 0;
    private double lastBallSpeed = Double.NaN;
    private double tooLowMax = Double.NaN, tooHighMin = Double.NaN;
    private double spotDistance = Double.NaN;
    private int cleanInARow, clean, bottomLip, topLip, shortMiss, longMiss;
    /** G1 Y pressed once in INIT: the next press deletes every saved spot. */
    private boolean deleteArmed = false;
    /** false = LEARN (speed search + save), true = TEST (learned speeds only, score per Hive side). */
    private boolean testing = false;
    private int shotSide = -1, lastKnownSide = -1;
    /** TEST score per side: [side][0 clean, 1 lip, 2 short, 3 long]. */
    private final int[][] score = new int[2][4];

    private static final String[] SETUP_NAMES = {
            "Launch angle (deg above level)",
            "Exit height (in, floor to ball exit)",
            "Exit forward (in, from robot centre, - = behind)",
            "First test speed (ticks/s, until something is learned)",
            "Aim height in opening (0 bottom .. 1 top)",
    };
    private static final double[] SETUP_STEP = {0.5, 0.25, 0.25, 25, 0.05};
    private static final double[] SETUP_MIN = {5, 0, -20, 300, 0};
    private static final double[] SETUP_MAX = {85, 40, 20, 2400, 1};

    private static double getSetup(int i) {
        switch (i) {
            case 0: return ShotConfig.LAUNCH_ANGLE_DEG;
            case 1: return ShotConfig.EXIT_HEIGHT_IN;
            case 2: return ShotConfig.EXIT_FORWARD_IN;
            case 3: return FIRST_TEST_SPEED;
            default: return ShotConfig.AIM_HEIGHT_FRACTION;
        }
    }

    private static void setSetup(int i, double v) {
        switch (i) {
            case 0: ShotConfig.LAUNCH_ANGLE_DEG = v; break;
            case 1: ShotConfig.EXIT_HEIGHT_IN = v; break;
            case 2: ShotConfig.EXIT_FORWARD_IN = v; break;
            case 3: FIRST_TEST_SPEED = v; break;
            default: ShotConfig.AIM_HEIGHT_FRACTION = v; break;
        }
    }

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        org.firstinspires.ftc.teamcode.subsystems.LimelightMount.teleOpVision = true;
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        drive.init(hardwareMap);
        drive.enablePositionHold(hardwareMap);
        cameraReady = limelight.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
        turretAim.init(hardwareMap);
        leds.init(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) blue = true;
        if (gamepad1.bWasPressed()) blue = false;
        // G1 Y twice = delete every saved spot (start fresh). The first save after that re-calibrates.
        if (gamepad1.yWasPressed()) {
            if (!deleteArmed) {
                deleteArmed = learnedAnything();
                message = deleteArmed ? "Press G1 Y AGAIN to DELETE all " + ShotConfig.SHOT_TABLE.length + " saved spot(s)"
                        : "No saved spots - already fresh";
            } else {
                RobotSettings.clearShotTable();
                deleteArmed = false;
                message = RobotSettings.problem().isEmpty() ? "DELETED all saved spots - starting fresh"
                        : RobotSettings.problem();
            }
        }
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
        telemetry.addLine("STEP 1 - SETUP  (D-pad up/down pick, right/left change)");
        for (int i = 0; i < n; i++) {
            telemetry.addLine(String.format(Locale.US, "%s %s = %s", i == setupLine ? ">>" : "  ",
                    SETUP_NAMES[i], RobotSettings.trim(getSetup(i))));
        }
        telemetry.addData("Alliance (X blue / B red)", blue ? "BLUE" : "RED");
        telemetry.addData("Turret", turretAim.initText());
        telemetry.addLine(learnedAnything() ? "Already learned: " + ShotConfig.SHOT_TABLE.length + " spot(s)  (G1 Y twice = DELETE all)"
                : "Nothing learned yet: the first ball uses the first test speed");
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addLine("Turret pointing forward, then START.");
        leds.show(cameraReady ? Leds.Signal.READY : Leds.Signal.PROBLEM);
    }

    @Override
    public void start() {
        if (cameraReady) limelight.start();
        turretAim.start();
        clock.reset();
        message = "";
        lastShotCount = shooter.getShotCount();
        resetSpot();
        testing = ShotConfig.SHOT_TABLE.length >= SPOTS_TO_LEARN;
        for (int[] k : score) java.util.Arrays.fill(k, 0);
    }

    @Override
    public void loop() {
        drive.driveWithPositionHold(0.5 * gamepad1.left_stick_y, 0.5 * gamepad1.left_stick_x,
                0.4 * gamepad1.right_stick_x, false);
        if (cameraReady) limelight.update();
        tracker.update(cameraReady ? limelight.getLastResult() : null, blue, clock.seconds());
        turretAim.update(drive.readPose(), drive.readVelocity(), cameraReady ? limelight.getLastResult() : null,
                blue, 0, clock.seconds());

        boolean haveDistance = tracker.isVisible() && tracker.hasDistance();
        double distance = haveDistance ? tracker.getDistanceInches() : Double.NaN;
        if (tracker.isVisible() && tracker.isCellUp() && tracker.getTrackedCell() >= 0) lastKnownSide = tracker.getTrackedCell();

        // Right stick click: switch LEARN / TEST.
        if ((gamepad1.rightStickButtonWasPressed() | gamepad2.rightStickButtonWasPressed()) && !awaitingAnswer) {
            testing = !testing;
            resetSpot();
            message = testing ? "TEST mode: learned speeds only - shoot both sides of the Hive"
                    : "LEARN mode: speed search + save at this distance";
        }

        if (testing) {
            testSpeed = startingSpeed(distance);   // the learned table/model for this distance
        } else {
            if (haveDistance && !Double.isNaN(spotDistance) && Math.abs(distance - spotDistance) > NEW_SPOT_IN
                    && !awaitingAnswer) {
                resetSpot();
                message = "New spot - starting from the best guess here";
            }
            if (Double.isNaN(spotDistance)) testSpeed = startingSpeed(distance);
        }
        shooter.setAutoTarget(testSpeed);

        if (gamepad1.right_trigger > 0.5 || gamepad2.right_trigger > 0.5) shooter.start();
        else shooter.holdFire();
        if (gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5) intake.start();
        else if (gamepad1.left_bumper || gamepad2.left_bumper) intake.stop();
        shooter.setFeedPermit(turretAim.feedAllowed() && !awaitingAnswer);

        int shots = shooter.getShotCount();
        if (shots > lastShotCount) {
            lastShotCount = shots;
            if (!awaitingAnswer) {
                awaitingAnswer = true;
                lastBallSpeed = testSpeed;
                shotSide = lastKnownSide;
                if (!testing && Double.isNaN(spotDistance) && haveDistance) spotDistance = distance;
            }
        }

        if (gamepad1.xWasPressed() | gamepad2.xWasPressed())                 answer("IN CLEAN", 0, distance);
        if (gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed()) answer("IN, hit BOTTOM lip", -1, distance);
        if (gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed())   answer("IN, hit TOP lip", +1, distance);
        if (gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed())   answer("MISSED SHORT", -2, distance);
        if (gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed())       answer("MISSED LONG", +2, distance);

        if (gamepad1.aWasPressed() | gamepad2.aWasPressed()) {
            if (testing) message = "TEST mode does not save - right stick click = LEARN first";
            else save(distance);
        }
        if (gamepad1.yWasPressed() | gamepad2.yWasPressed()) {
            double[] removed = RobotSettings.removeNearestShotRow(distance);
            message = removed == null ? "No saved spots to delete"
                    : String.format(Locale.US, "Deleted saved spot %.1f in -> %.0f", removed[0], removed[1]);
        }
        boolean back = gamepad1.back || gamepad2.back;
        if (back && !backWas) {
            backHold.reset();
            backDone = false;
        }
        backWas = back;
        if (back && !backDone && backHold.seconds() >= 2) {
            RobotSettings.clearShotTable();
            backDone = true;
            resetSpot();
            message = "Everything deleted: start again at a middle distance";
        }

        shooter.update();
        boolean atSpeed = Shooter.isUntuned() || shooter.isReady();
        leds.show(Leds.pick(!cameraReady, haveDistance && tracker.isCellUp() && atSpeed && !awaitingAnswer, true));
        show(distance);
    }

    private double startingSpeed(double distance) {
        if (learnedAnything() && Double.isFinite(distance)) {
            double s = new ShotCalibration(ShotConfig.SHOT_TABLE).speedFor(distance, tracker.getAimHeightInches());
            if (Double.isFinite(s) && s > 0) return Math.max(300, Math.min(2400, s));
        }
        if (learnedAnything() && !Double.isNaN(testSpeed)) return testSpeed;
        return FIRST_TEST_SPEED;
    }

    private static boolean learnedAnything() { return ShotConfig.SHOT_TABLE.length > 0; }

    /** @param result 0 clean, -1 bottom lip, -2 short, +1 top lip, +2 long */
    private void answer(String what, int result, double distance) {
        double shotSpeed = Double.isNaN(lastBallSpeed) ? testSpeed : lastBallSpeed;
        awaitingAnswer = false;
        lastBallSpeed = Double.NaN;

        if (testing) {
            int side = shotSide >= 0 ? shotSide : lastKnownSide;
            shotSide = -1;
            int slot = result == 0 ? 0 : Math.abs(result) == 1 ? 1 : result < 0 ? 2 : 3;
            if (side >= 0) score[side][slot]++;
            message = String.format(Locale.US, "TEST side %s, %s in: %s at %.0f%s",
                    side >= 0 ? String.valueOf(side + 1) : "?", speedText(distance), what, shotSpeed,
                    Math.abs(result) == 2 ? "  (keeps missing here? right stick click -> LEARN, fix this distance)" : "");
            return;
        }
        if (Double.isNaN(spotDistance) && !Double.isNaN(distance)) spotDistance = distance;

        if (result == 0) { clean++; cleanInARow++; } else cleanInARow = 0;
        if (result == -1) bottomLip++;
        if (result == +1) topLip++;
        if (result == -2) shortMiss++;
        if (result == +2) longMiss++;

        if (result == 0) {
            message = String.format(Locale.US, "%s at %.0f - same speed again (%d of %d clean)",
                    what, shotSpeed, cleanInARow, CLEAN_TO_SAVE);
            if (cleanInARow >= CLEAN_TO_SAVE) save(distance);
            return;
        }
        boolean low = result < 0;
        if (low) {
            tooLowMax = Double.isNaN(tooLowMax) ? shotSpeed : Math.max(tooLowMax, shotSpeed);
            if (!Double.isNaN(tooHighMin) && tooHighMin <= tooLowMax) tooHighMin = Double.NaN;
        } else {
            tooHighMin = Double.isNaN(tooHighMin) ? shotSpeed : Math.min(tooHighMin, shotSpeed);
            if (!Double.isNaN(tooLowMax) && tooLowMax >= tooHighMin) tooLowMax = Double.NaN;
        }
        double next;
        if (!Double.isNaN(tooLowMax) && !Double.isNaN(tooHighMin)) {
            next = (tooLowMax + tooHighMin) / 2.0;
        } else {
            double step = Math.abs(result) == 2 ? MISS_STEP : LIP_STEP;
            next = shotSpeed + (low ? step : -step);
        }
        if (Math.abs(next - shotSpeed) < MIN_STEP) next = shotSpeed + (low ? MIN_STEP : -MIN_STEP);
        testSpeed = Math.max(300, Math.min(2400, next));
        message = String.format(Locale.US, "%s at %.0f -> next ball %.0f", what, shotSpeed, testSpeed);
    }

    private void save(double distance) {
        if (Double.isNaN(distance) || !tracker.isCellUp()) {
            message = "Cannot save: our raised cell must be in view (keep the tags in view)";
            return;
        }
        double speed = testSpeed;
        boolean first = !learnedAnything();
        if (first && !ShotCalibration.scaleTo(speed, distance, tracker.getAimHeightInches())) {
            message = "Formula has no answer here: check launch angle / exit height (step 1)";
            return;
        }
        boolean ok = RobotSettings.addShotRow(distance, speed);
        message = !ok ? "NOT saved: " + RobotSettings.problem() : first
                ? String.format(Locale.US, "CALIBRATED + saved %.1f in -> %.0f. Now drive to another distance.", distance, speed)
                : String.format(Locale.US, "SAVED %.1f in -> %.0f. Drive to another distance.", distance, speed);
        resetSpot();
        spotDistance = distance;
        testSpeed = speed;
        if (ok && ShotConfig.SHOT_TABLE.length >= SPOTS_TO_LEARN) {
            testing = true;
            resetSpot();
            message = String.format(Locale.US, "SAVED %.1f in -> %.0f. All %d spots learned - TEST mode: "
                    + "shoot from anywhere, then tip the Hive and test the other side.", distance, speed, SPOTS_TO_LEARN);
        }
    }

    /** Next distance to learn: {@link #SPOTS_TO_LEARN} spread from closest to farthest, first with no spot near it. */
    private static double nextSuggestedDistance() {
        int n = Math.max(1, SPOTS_TO_LEARN);
        double lo = ShotConfig.MIN_SHOT_DISTANCE_IN, hi = Math.max(lo, ShotConfig.MAX_SHOT_DISTANCE_IN);
        double gap = n > 1 ? (hi - lo) / (n - 1) : 0;
        for (int i = 0; i < n; i++) {
            double d = lo + i * gap;
            boolean covered = false;
            for (double[] r : ShotConfig.SHOT_TABLE) if (Math.abs(r[0] - d) <= Math.max(3.0, gap / 2)) covered = true;
            if (!covered) return d;
        }
        return Double.NaN;
    }

    private void resetSpot() {
        awaitingAnswer = false;
        lastBallSpeed = Double.NaN;
        tooLowMax = tooHighMin = Double.NaN;
        spotDistance = Double.NaN;
        cleanInARow = clean = bottomLip = topLip = shortMiss = longMiss = 0;
    }

    private void show(double distance) {
        if (testing) {
            telemetry.addLine("TEST BOTH SIDES (learned speeds only, right stick click = back to LEARN)");
            for (int sd = 0; sd < 2; sd++) {
                int[] k = score[sd];
                int total = k[0] + k[1] + k[2] + k[3];
                telemetry.addLine(String.format(Locale.US, "  Side %d%s: %d balls  in %d (%d clean, %d lip)  short %d  long %d",
                        sd + 1, sd == lastKnownSide ? " (now)" : "", total, k[0] + k[1], k[0], k[1], k[2], k[3]));
            }
            telemetry.addLine("  Tip the Hive to test the other side - the turret follows the UP side by itself.");
        } else {
            double next = nextSuggestedDistance();
            telemetry.addLine(String.format(Locale.US, "LEARN on ONE side: %d of %d spots saved%s",
                    ShotConfig.SHOT_TABLE.length, SPOTS_TO_LEARN, Double.isNaN(next) ? ""
                            : String.format(Locale.US, "  -> next: drive to about %.0f in", next)));
        }
        if (awaitingAnswer) {
            telemetry.addLine(String.format(Locale.US, ">>> BALL FIRED at %.0f - WHAT DID IT DO? <<<", lastBallSpeed));
            telemetry.addLine("X in CLEAN | D-pad R hit BOTTOM lip | D-pad L hit TOP lip | D-pad Dn SHORT | D-pad Up LONG");
        } else {
            telemetry.addLine(String.format(Locale.US, "Hold RT: next ball at %.0f ticks/s%s", testSpeed,
                    learnedAnything() ? "" : "  (nothing learned yet: first test speed)"));
        }
        telemetry.addData("Distance", Double.isFinite(distance)
                ? String.format(Locale.US, "%.1f in %s", distance, tracker.isCellUp() ? "(cell UP)" : "(cell DOWN - aim at the UP cell)")
                : "our cell not in view");
        if (!testing) {
            telemetry.addLine(String.format(Locale.US, "This spot: clean %d (in a row %d of %d)  bottom lip %d  top lip %d  short %d  long %d",
                    clean, cleanInARow, CLEAN_TO_SAVE, bottomLip, topLip, shortMiss, longMiss));
            telemetry.addLine(String.format(Locale.US, "Search: too low <= %s | too high >= %s",
                    speedText(tooLowMax), speedText(tooHighMin)));
        }
        telemetry.addData("Flywheel", "%.0f of %.0f  %s", shooter.getLastSpeed(), shooter.getTargetLaunchPower(),
                Shooter.isUntuned() ? "NOT TUNED (fires anyway)" : shooter.isReady() ? "READY" : "...");
        String waiting = shooter.feedWaitReason();
        if (!waiting.isEmpty() && !awaitingAnswer) telemetry.addData("Feed waiting for", waiting);
        turretAim.addTelemetry(telemetry);
        telemetry.addLine("Saved spots (A save now, Y delete nearest, hold BACK clear): "
                + (ShotConfig.SHOT_TABLE.length == 0 ? "none" : RobotSettings.tableText(ShotConfig.SHOT_TABLE)));
        if (!ShotConfig.AUTO_SHOT_ENABLED || !ShotConfig.AUTO_SPEED_ENABLED) {
            telemetry.addLine("NOTE: the match TeleOp only uses the table with Robot Settings > Camera: "
                    + "Camera enabled ON and Auto speed ON.");
        }
        if (!message.isEmpty()) telemetry.addLine(">> " + message);
    }

    private static String speedText(double v) {
        return Double.isNaN(v) ? "?" : String.format(Locale.US, "%.0f", v);
    }

    @Override
    public void stop() {
        shooter.stop();
        intake.stop();
        drive.stop();
        turretAim.stop();
        if (cameraReady) limelight.stop();
    }
}
