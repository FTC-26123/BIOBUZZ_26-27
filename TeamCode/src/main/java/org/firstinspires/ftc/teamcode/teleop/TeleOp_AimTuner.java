package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.AprilTagAlignment;
import org.firstinspires.ftc.teamcode.subsystems.AutoShot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;

import java.util.Locale;

/**
 * AIM TUNER: tunes the auto-rotate PD exactly the way "How To Auto-Rotate to an AprilTag with Mecanum Drive"
 * (B. Pratt) does it, one page at a time, plus a TEST button that measures the result for you.
 *
 * <p>Same as the video, on every page: sticks drive, HOLD LT = auto-align, B = step size,
 * Dpad Left/Right = kP - / +, Dpad Up/Down = kD + / -. Extra:
 * <ul>
 *   <li>LB / RB = previous / next page</li>
 *   <li>Y = TEST: the robot turns itself ~15 deg off the target, lets go, and times the auto-align (time to get on
 *       target, overshoot, wobble). It then says "raise kP", "lower kP", "add kD"... so there is no guessing.</li>
 *   <li>X = AUTO-FIND on the kP page and the kD page (runs the test over and over with bigger gains and keeps the
 *       best). On the direction page X flips the turn direction.</li>
 *   <li>A = SAVE everything to Robot Settings (TeleOp and autonomous use it straight away).</li>
 * </ul>
 * Pages: 1 DIRECTION, 2 kP (kD is OFF here, like the video), 3 kD, 4 MIN POWER, 5 TOLERANCE, 6 SAVE.
 * The robot stays where it is (only turns). Stand it 3-6 ft from our UP cell, facing it.
 */
@Disabled
@TeleOp(name = "Aim Tuner (step by step)", group = "Setup")
public class TeleOp_AimTuner extends OpMode {
    private static final String[] PAGES = {"1 DIRECTION", "2 kP", "3 kD", "4 MIN POWER", "5 TOLERANCE", "6 SAVE"};
    private static final double[] STEPS = {0.1, 0.01, 0.001, 0.0001};   // the video's step sizes (1.0 removed)

    private final Shooter shooter = new Shooter();
    private final Intake intake = new Intake();
    private final MecanumDrive drive = new MecanumDrive();
    private final Limelight limelight = new Limelight();
    private final AprilTagAlignment align = new AprilTagAlignment();
    private final AutoShot autoShot = new AutoShot();
    private final ElapsedTime runtime = new ElapsedTime(), timer = new ElapsedTime(), settleTimer = new ElapsedTime();

    private int page = 0, stepIndex = 2;
    private String message = "", verdict = "";

    // ---- test (kick off target, then auto-align and measure)
    private enum Test { NONE, KICK, PAUSE, ALIGN, MIN_RIGHT, MIN_GAP, MIN_LEFT }
    private Test test = Test.NONE;
    private int kickDir = 1;
    private double startErr, overshoot, settleSec, kickStartErr;
    private boolean settled;
    private double finalSum, finalSq;
    private int finalN, signFlips;
    private double lastTurn;
    private String lastResult = "";

    // ---- auto-find
    private enum Auto { OFF, KP, KD }
    private Auto auto = Auto.OFF;
    private double lastGoodGain = Double.NaN;

    // ---- min power
    private double rampPower, minRight = Double.NaN, minLeft = Double.NaN;

    // ---- noise while still
    private final double[] noise = new double[40];
    private int noiseN = 0, noiseNext = 0;

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        align.init(limelight, runtime);
        boolean was = ShotConfig.AUTO_SHOT_ENABLED;
        ShotConfig.AUTO_SHOT_ENABLED = true;   // this OpMode always needs the camera
        autoShot.init(hardwareMap, limelight, align, shooter, runtime);
        ShotConfig.AUTO_SHOT_ENABLED = was;
        drive.init(hardwareMap, align);
        drive.enablePositionHold(hardwareMap);
    }

    @Override
    public void init_loop() {
        autoShot.selectAlliance(gamepad1, telemetry);
        telemetry.addLine("G1 X = blue, B = red. Then press PLAY.");
        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();
        autoShot.start();
    }

    @Override
    public void loop() {
        TargetTracker t = autoShot.getTracker();
        applyGains();
        boolean aimHeld = gamepad1.left_trigger > 0.3;
        autoShot.update(aimHeld || test == Test.ALIGN);
        align.update();

        if (test == Test.NONE) handleButtons(t);
        else if (gamepad1.bWasPressed() || gamepad1.left_trigger > 0.3) { stopTest("Test stopped."); auto = Auto.OFF; }

        // ---------------- drive (same code path as TeleOp)
        if (test == Test.NONE) {
            if (aimHeld) align.autoRotate(); else align.setManualRotation();
            drive.driveWithPositionHold(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                    gamepad1.right_stick_button, aimHeld);
            if (!aimHeld && t.isVisible() && sticksIdle()) addNoise(t.getAimErrorDeg());
        } else {
            runTest(t);
        }
        shooter.update();
        show(t);
    }

    private boolean sticksIdle() {
        return Math.abs(gamepad1.left_stick_x) + Math.abs(gamepad1.left_stick_y) + Math.abs(gamepad1.right_stick_x) < 0.1;
    }

    private void applyGains() {
        align.setRotationGains(ShotConfig.AIM_KP, page == 1 ? 0 : ShotConfig.AIM_KD);
        align.setAimDirection(ShotConfig.AIM_DIRECTION);
        align.setAngleTolerance(ShotConfig.AIM_STOP_DEG);
        align.setRotationLimits(ShotConfig.AIM_MIN_POWER, ShotConfig.AIM_MAX_POWER);
    }

    // ------------------------------------------------------------------ buttons
    private void handleButtons(TargetTracker t) {
        if (gamepad1.leftBumperWasPressed()) { page = Math.max(0, page - 1); verdict = ""; }
        if (gamepad1.rightBumperWasPressed()) { page = Math.min(PAGES.length - 1, page + 1); verdict = ""; }
        if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % STEPS.length;
        double step = STEPS[stepIndex];
        if (page == 3) {         // MIN POWER
            if (gamepad1.dpadUpWasPressed()) ShotConfig.AIM_MIN_POWER = clamp(ShotConfig.AIM_MIN_POWER + 0.01, 0, 0.3);
            if (gamepad1.dpadDownWasPressed()) ShotConfig.AIM_MIN_POWER = clamp(ShotConfig.AIM_MIN_POWER - 0.01, 0, 0.3);
        } else if (page == 4) {  // TOLERANCE
            if (gamepad1.dpadUpWasPressed()) ShotConfig.AIM_STOP_DEG = round(ShotConfig.AIM_STOP_DEG + 0.1, 0.1);
            if (gamepad1.dpadDownWasPressed()) ShotConfig.AIM_STOP_DEG = Math.max(0.1, round(ShotConfig.AIM_STOP_DEG - 0.1, 0.1));
            if (gamepad1.dpadRightWasPressed()) ShotConfig.AIM_FIRE_TOLERANCE_DEG += 0.25;
            if (gamepad1.dpadLeftWasPressed()) ShotConfig.AIM_FIRE_TOLERANCE_DEG = Math.max(0.25, ShotConfig.AIM_FIRE_TOLERANCE_DEG - 0.25);
        } else {                 // the video's mapping
            if (gamepad1.dpadRightWasPressed()) ShotConfig.AIM_KP = Math.max(0, ShotConfig.AIM_KP + step);
            if (gamepad1.dpadLeftWasPressed()) ShotConfig.AIM_KP = Math.max(0, ShotConfig.AIM_KP - step);
            if (gamepad1.dpadUpWasPressed()) ShotConfig.AIM_KD = Math.max(0, ShotConfig.AIM_KD + step);
            if (gamepad1.dpadDownWasPressed()) ShotConfig.AIM_KD = Math.max(0, ShotConfig.AIM_KD - step);
        }
        if (gamepad1.xWasPressed()) {
            if (page == 0) { ShotConfig.AIM_DIRECTION = -ShotConfig.AIM_DIRECTION; message = "Direction flipped."; }
            else if (page == 1) { auto = Auto.KP; ShotConfig.AIM_KP = 0.004; lastGoodGain = Double.NaN; startKick(t); }
            else if (page == 2) { auto = Auto.KD; ShotConfig.AIM_KD = 0; lastGoodGain = Double.NaN; startKick(t); }
            else if (page == 4) applyNoiseSuggestion();
        }
        if (gamepad1.yWasPressed()) {
            if (page == 3) startMinPower(t); else startKick(t);
        }
        if (gamepad1.aWasPressed()) {
            message = RobotSettings.save() ? "SAVED. TeleOp and autonomous use these now." : RobotSettings.problem();
        }
    }

    // ------------------------------------------------------------------ the test
    private void startKick(TargetTracker t) {
        if (!t.isVisible()) { message = "No target in view: face our UP cell first."; auto = Auto.OFF; return; }
        test = Test.KICK;
        kickDir = -kickDir;
        kickStartErr = t.getAimErrorDeg();
        timer.reset();
        message = "";
    }

    private void runTest(TargetTracker t) {
        double err = t.isVisible() ? t.getAimErrorDeg() : Double.NaN;
        switch (test) {
            case KICK: {
                align.setManualRotation();
                turn(0.35 * kickDir);
                boolean farEnough = !Double.isNaN(err) && Math.abs(err - kickStartErr) >= 15;
                if (farEnough || Double.isNaN(err) || timer.seconds() > 0.8) {
                    if (Double.isNaN(err)) { stopTest("Lost the tags while turning away - stand farther back."); return; }
                    test = Test.PAUSE;
                    timer.reset();
                }
                break;
            }
            case PAUSE:
                align.setManualRotation();
                turn(0);
                if (timer.seconds() >= 0.3 && !Double.isNaN(err)) {
                    test = Test.ALIGN;
                    timer.reset();
                    startErr = err;
                    overshoot = 0;
                    settled = false;
                    settleSec = Double.NaN;
                    finalSum = finalSq = 0;
                    finalN = 0;
                    signFlips = 0;
                    lastTurn = 0;
                    settleTimer.reset();
                }
                break;
            case ALIGN: {
                align.autoRotate();
                drive.driveWithPositionHold(0, 0, 0, false, true);   // exactly what TeleOp does while AIM is held
                if (!Double.isNaN(err)) {
                    overshoot = Math.max(overshoot, -Math.signum(startErr) * err);
                    boolean in = Math.abs(err) <= ShotConfig.AIM_FIRE_TOLERANCE_DEG;
                    if (!in) settleTimer.reset();
                    if (!settled && in && settleTimer.seconds() >= 0.3) {
                        settled = true;
                        settleSec = timer.seconds() - 0.3;
                    }
                    if (settled) {
                        finalSum += err;
                        finalSq += err * err;
                        finalN++;
                        double turn = align.getAddedRotationPower();
                        if (turn != 0 && lastTurn != 0 && Math.signum(turn) != Math.signum(lastTurn)) signFlips++;
                        if (turn != 0) lastTurn = turn;
                    }
                }
                if ((settled && timer.seconds() >= settleSec + 1.0) || timer.seconds() > 3.5) finishKick();
                break;
            }
            case MIN_RIGHT: case MIN_LEFT: {
                align.setManualRotation();
                rampPower = 0.12 * timer.seconds();   // ramps 0.12 power per second
                double dir = test == Test.MIN_RIGHT ? 1 : -1;
                turn(dir * rampPower);
                if (Double.isNaN(err)) { stopTest("Lost the tags - face the cell squarely."); return; }
                if (Math.abs(err - kickStartErr) > 0.7 || rampPower > 0.4) {
                    if (test == Test.MIN_RIGHT) { minRight = rampPower; test = Test.MIN_GAP; timer.reset(); }
                    else {
                        minLeft = rampPower;
                        double moving = (minRight + minLeft) / 2;
                        ShotConfig.AIM_MIN_POWER = round(Math.min(0.3, 0.85 * moving), 0.01);
                        stopTest(String.format(Locale.US, "Starts turning at %.2f (right) / %.2f (left). Min power set to %.2f. A = save.",
                                minRight, minLeft, ShotConfig.AIM_MIN_POWER));
                    }
                }
                break;
            }
            case MIN_GAP:
                turn(0);
                if (timer.seconds() > 0.6 && !Double.isNaN(err)) { test = Test.MIN_LEFT; rampPower = 0; kickStartErr = err; timer.reset(); }
                break;
            default: break;
        }
    }

    /** Absolute turn power, positive = clockwise (right), whatever the drive speed setting. */
    private void turn(double power) {
        drive.driveWithPositionHold(0, 0, power / Math.max(0.05, drive.getSpeedMultiplier()), true);
    }

    private void finishKick() {
        double mean = finalN == 0 ? Double.NaN : finalSum / finalN;
        double wobble = finalN == 0 ? Double.NaN : Math.sqrt(Math.max(0, finalSq / finalN - mean * mean));
        boolean jitter = signFlips >= 3 || wobble > 0.5;
        lastResult = String.format(Locale.US, "%.0f deg off -> on target in %s, overshoot %.1f deg, wobble %.2f deg%s",
                Math.abs(startErr), settled ? String.format(Locale.US, "%.2f s", settleSec) : "NEVER (3.5 s)",
                overshoot, Double.isNaN(wobble) ? 0 : wobble, jitter ? ", JITTER" : "");
        // Video rules: kP until it overshoots, then back off; then a little kD; too much kD = jitter.
        if (page == 1 || auto == Auto.KP) {
            if (overshoot > 1.0) verdict = "kP TOO HIGH (overshoots): lower it (Dpad Left)";
            else if (!settled || settleSec > 1.0) verdict = "kP too low (slow): raise it (Dpad Right)";
            else verdict = "kP GOOD. RB = next page (kD).";
        } else if (page == 2 || auto == Auto.KD) {
            if (jitter) verdict = "kD TOO HIGH (jitter): lower it (Dpad Down)";
            else if (overshoot > 0.3) verdict = "Still overshoots: add a little kD (Dpad Up)";
            else verdict = "kD GOOD. RB = next page.";
        } else {
            verdict = settled && overshoot <= 1.0 && !jitter ? "Aim is GOOD." : "Go back to the kP / kD pages.";
        }
        test = Test.NONE;
        stepAuto(settled, overshoot, jitter);
    }

    /** Auto-find: kP grows until it overshoots (keep the last good one); kD grows until the overshoot is gone. */
    private void stepAuto(boolean ok, double over, boolean jitter) {
        TargetTracker t = autoShot.getTracker();
        if (auto == Auto.KP) {
            boolean good = ok && over <= 1.0 && !jitter;
            if (good) lastGoodGain = ShotConfig.AIM_KP;
            if (!good && !Double.isNaN(lastGoodGain)) {
                ShotConfig.AIM_KP = round(lastGoodGain * 0.9, 0.0005);
                auto = Auto.OFF;
                message = String.format(Locale.US, "AUTO kP = %.4f (last one before overshoot, -10%%). Check with Y, then RB.", ShotConfig.AIM_KP);
                return;
            }
            if (ShotConfig.AIM_KP > 0.1) {
                auto = Auto.OFF;
                message = "Auto kP stopped at 0.1 - check Aim max power / direction.";
                return;
            }
            ShotConfig.AIM_KP = round(ShotConfig.AIM_KP * 1.35, 0.0005);
            startKick(t);
        } else if (auto == Auto.KD) {
            if (jitter) {
                ShotConfig.AIM_KD = Double.isNaN(lastGoodGain) ? 0 : lastGoodGain;
                auto = Auto.OFF;
                message = String.format(Locale.US, "AUTO kD = %.4f (jitter above that).", ShotConfig.AIM_KD);
                return;
            }
            lastGoodGain = ShotConfig.AIM_KD;
            if (ok && over <= 0.3) {
                auto = Auto.OFF;
                message = String.format(Locale.US, "AUTO kD = %.4f (no overshoot).", ShotConfig.AIM_KD);
                return;
            }
            if (ShotConfig.AIM_KD >= 0.02) { auto = Auto.OFF; message = "Auto kD stopped at 0.02."; return; }
            ShotConfig.AIM_KD = ShotConfig.AIM_KD == 0 ? 0.0005 : round(ShotConfig.AIM_KD * 1.6, 0.0001);
            startKick(t);
        }
    }

    private void startMinPower(TargetTracker t) {
        if (!t.isVisible()) { message = "No target in view: face our UP cell first."; return; }
        test = Test.MIN_RIGHT;
        rampPower = 0;
        timer.reset();
        kickStartErr = t.getAimErrorDeg();
        minRight = minLeft = Double.NaN;
        message = "Measuring the least power that turns the robot...";
    }

    private void stopTest(String why) {
        test = Test.NONE;
        align.setManualRotation();
        drive.stop();
        message = why;
    }

    // ------------------------------------------------------------------ noise -> tolerance
    private void addNoise(double v) {
        noise[noiseNext] = v;
        noiseNext = (noiseNext + 1) % noise.length;
        noiseN = Math.min(noise.length, noiseN + 1);
    }

    private double noiseSd() {
        if (noiseN < 10) return Double.NaN;
        double s = 0, q = 0;
        for (int i = 0; i < noiseN; i++) { s += noise[i]; q += noise[i] * noise[i]; }
        double m = s / noiseN;
        return Math.sqrt(Math.max(0, q / noiseN - m * m));
    }

    private void applyNoiseSuggestion() {
        double sd = noiseSd();
        if (Double.isNaN(sd)) { message = "Hold still facing the target for 1 s first."; return; }
        ShotConfig.AIM_STOP_DEG = Math.max(0.3, round(2.5 * sd, 0.1));
        ShotConfig.AIM_FIRE_TOLERANCE_DEG = Math.max(ShotConfig.AIM_STOP_DEG + 0.75, round(4 * sd, 0.25));
        message = String.format(Locale.US, "Camera jiggle %.2f deg -> stop %.1f, fire tolerance %.2f.", sd,
                ShotConfig.AIM_STOP_DEG, ShotConfig.AIM_FIRE_TOLERANCE_DEG);
    }

    // ------------------------------------------------------------------ screen
    private void show(TargetTracker t) {
        telemetry.addLine("=== AIM TUNER  page " + PAGES[page] + "  (LB/RB page, A save) ===");
        telemetry.addLine(t.isVisible()
                ? String.format(Locale.US, "Target %s, error %+.2f deg, dist %.0f in", t.isCellUp() ? "UP" : "down",
                t.getAimErrorDeg(), t.getDistanceInches())
                : "NO TARGET in view - face our UP cell");
        switch (page) {
            case 0:
                telemetry.addLine("Hold LT. The robot must turn TOWARD the cell.");
                telemetry.addLine("Turns away / spins? Press X to flip.  Then RB.");
                telemetry.addData("Direction", "%+.0f", ShotConfig.AIM_DIRECTION);
                break;
            case 1:
                telemetry.addLine("kD is OFF on this page (video: tune P first).");
                telemetry.addLine("Raise kP (Dpad Right) until it overshoots, then back off.");
                telemetry.addLine("Y = test it.  X = AUTO-FIND kP.");
                break;
            case 2:
                telemetry.addLine("Add tiny kD (Dpad Up) until the overshoot is gone. Jitter = too much.");
                telemetry.addLine("Y = test it.  X = AUTO-FIND kD.");
                break;
            case 3:
                telemetry.addLine("Least turn power so it never stalls just short of the target.");
                telemetry.addLine("Y = MEASURE it automatically.  Dpad Up/Down = +/- 0.01.");
                telemetry.addData("Min power", "%.2f", ShotConfig.AIM_MIN_POWER);
                break;
            case 4:
                double sd = noiseSd();
                telemetry.addLine("Hold still facing the target; X = set from the camera jiggle.");
                telemetry.addData("Camera jiggle", Double.isNaN(sd) ? "measuring..." : String.format(Locale.US, "%.2f deg", sd));
                telemetry.addData("Stop deg (Dpad Up/Down)", "%.1f", ShotConfig.AIM_STOP_DEG);
                telemetry.addData("Fire tolerance (Dpad L/R)", "%.2f", ShotConfig.AIM_FIRE_TOLERANCE_DEG);
                break;
            case 5:
                telemetry.addLine("Press A to SAVE. Then drive around holding LT to check (video final demo).");
                break;
        }
        telemetry.addData("kP (Dpad L/R)", "%.4f%s", ShotConfig.AIM_KP, page == 1 ? "" : "");
        telemetry.addData("kD (Dpad U/D)", "%.4f%s", ShotConfig.AIM_KD, page == 1 ? "  (OFF on this page)" : "");
        telemetry.addData("Step (B)", STEPS[stepIndex]);
        telemetry.addData("Max power / min / stop", "%.2f / %.2f / %.1f deg", ShotConfig.AIM_MAX_POWER,
                ShotConfig.AIM_MIN_POWER, ShotConfig.AIM_STOP_DEG);
        if (test != Test.NONE) telemetry.addLine("TESTING (" + test + ")... LT or B = stop" + (auto != Auto.OFF ? "  AUTO-FIND " + auto : ""));
        if (!lastResult.isEmpty()) telemetry.addLine("Last test: " + lastResult);
        if (!verdict.isEmpty()) telemetry.addLine(">> " + verdict);
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    private static double round(double v, double step) { return Math.round(v / step) * step; }

    @Override
    public void stop() {
        drive.stop();
        shooter.stop();
        autoShot.stop();
    }
}
