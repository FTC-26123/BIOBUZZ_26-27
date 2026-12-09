package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.AprilTagAlignment;
import org.firstinspires.ftc.teamcode.subsystems.ArcFit;
import org.firstinspires.ftc.teamcode.subsystems.AutoShot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShotWindowFinder;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * TWO DRIVER SHOT BUILDER: works out our SHOT ARC step by step, so the robot knows the right flywheel speed from
 * ANYWHERE on the field.
 *
 * <p>GAMEPAD 1 = exactly the One Controller TeleOp: sticks drive, Dpad Right = drive speed, click LEFT stick = AIM,
 * hold RT = fire, Y = spin up, RB = flywheel off, LT = intake, Back = eject, LB = intake stop,
 * Dpad Up/Down = preset, B/A = trim +/-, X = clear trim, hold right stick button = position hold off.
 *
 * <p>GAMEPAD 2 = shooter + intake + the shot builder:
 * <ul>
 *   <li>RT (press) = fire exactly ONE ball.  Right stick button = spin up.  RB = flywheel off</li>
 *   <li>LT = intake, LB = intake stop, Back = eject.  Click LEFT stick = AIM (same as G1)</li>
 *   <li>After each ball: A = SCORED, X = SHORT, Y = LONG (over / bounced out)</li>
 *   <li>B = SAVE this spot (when the screen says WINDOW FOUND)</li>
 *   <li>Dpad Left / Right = next test speed - / + 25 (only if you want to override)</li>
 *   <li>Dpad Up = switch FIND (build) / CHECK (test the arc from anywhere).  Dpad Down = undo the last spot</li>
 * </ul>
 *
 * <p>HOW: (1) Drive to a CLOSE spot, aim. G2 fires one ball at a time and presses A/X/Y; the robot picks the
 * next speed by itself until it has found the window (lowest and highest speed that score). B saves the middle.
 * (2) Same at a FAR spot. Now the launch angle and scale are fitted: the arc is known. (3) Dpad Up = CHECK: drive
 * anywhere, aim, fire - the speed comes from the arc. If a spot misses, switch back to FIND there and save it too.
 * Everything is saved on the robot as you go (shot table rows + launch angle + scale). The spot you are in the
 * middle of (every ball marked so far) is saved after every press too, so stopping the OpMode, a crash or a
 * battery swap loses nothing: start it again, drive back to the same spot, and it carries on.
 * There is NO match timer here: it runs until you press stop.
 */
@Disabled
@TeleOp(name = "Two Driver Shot Builder", group = "Setup")
public class TeleOp_TwoDriverShotBuilder extends OpMode {

    private final Shooter shooter = new Shooter();
    private final Intake intake = new Intake();
    private final MecanumDrive driveTrain = new MecanumDrive();
    private final ElapsedTime runtime = new ElapsedTime();
    private final Limelight limelight = new Limelight();
    private final AprilTagAlignment aprilTagAlignment = new AprilTagAlignment();
    private final AutoShot autoShot = new AutoShot();
    private final Leds leds = new Leds();

    private boolean findMode = true;
    private ShotWindowFinder finder;
    private double finderDistance = Double.NaN;
    private final List<ArcFit.Spot> spots = new ArrayList<>();
    private ArcFit.Result lastFit;

    // one-ball firing
    private boolean singleShot = false;
    private int shotsAtFire = 0;
    private final ElapsedTime singleTimer = new ElapsedTime();
    /** The ball waiting for A / X / Y: {distance, aim height, speed}; null when none. */
    private double[] pendingBall;
    private boolean saveAnywayArmed = false, g2TriggerWasDown = false;
    private double lastAimHeight = Double.NaN;
    private int checkScored, checkShort, checkLong;
    private String message = "";
    private String lastError = "";
    /** true while a spot brought back from last time is kept, even though the robot is somewhere else. */
    private boolean resumedHold = false;
    private int errorCount = 0;
    private static final String TAG = "ShotBuilder";

    @Override
    public void init() {
        aprilTagAlignment.init(limelight, runtime);
        autoShot.init(hardwareMap, limelight, aprilTagAlignment, shooter, runtime);
        driveTrain.init(hardwareMap, aprilTagAlignment);
        intake.init(hardwareMap);
        leds.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        driveTrain.enablePositionHold(hardwareMap);
        // Earlier sessions' rows count as spots too, so the arc can be fitted across days.
        for (double[] r : ShotConfig.SHOT_TABLE) {
            // Aim height unknown until the camera sees the cell: filled in when fitting.
            if (r.length >= 2) spots.add(new ArcFit.Spot(r[0], Double.NaN, r[1], r[1] - 25, r[1] + 25));
        }
        restoreSession();
        if (!ShotConfig.AUTO_SHOT_ENABLED) message = "Camera is OFF: turn on Robot Settings > Camera > Camera enabled";
    }

    @Override
    public void init_loop() {
        autoShot.selectAlliance(gamepad1, telemetry);
        telemetry.addLine("G1 X = blue, B = red.  " + spots.size() + " saved spots loaded.");
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();
        autoShot.start();
    }

    /**
     * Never lets one bad loop end the OpMode: the error is shown on the screen and in the log, the work so far is
     * saved, and the next loop carries on.
     */
    @Override
    public void loop() {
        try {
            runLoop();
        } catch (RuntimeException e) {
            errorCount++;
            lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
            Log.e(TAG, "loop error (kept running)", e);
            singleShot = false;
            pendingBall = null;
            try { shooter.holdFire(); } catch (RuntimeException ignored) { }
            saveSession();
            telemetry.addLine("!! ERROR, kept running (" + errorCount + "): " + lastError);
            telemetry.update();
        }
    }

    private void runLoop() {
        boolean aim = gamepad1.left_stick_button || gamepad2.left_stick_button;
        autoShot.setSpeedLocked(findMode);
        autoShot.update(aim);
        aprilTagAlignment.update();
        if (aim) aprilTagAlignment.autoRotate(); else aprilTagAlignment.setManualRotation();

        // ---------------- Gamepad 1: driving (One Controller TeleOp)
        if (gamepad1.dpadRightWasPressed()) driveTrain.switchSpeed();
        driveTrain.driveWithPositionHold(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                gamepad1.right_stick_button, aim);

        TargetTracker t = autoShot.getTracker();
        if (t.isVisible() && !Double.isNaN(t.getAimHeightInches())) lastAimHeight = t.getAimHeightInches();
        boolean haveDist = t.hasDistance() && t.isCellUp();
        double dist = haveDist ? t.getDistanceInches() : Double.NaN;

        // ---------------- builder buttons (G2)
        if (gamepad2.dpadUpWasPressed()) {
            findMode = !findMode;
            message = findMode ? "FIND mode: build a spot here." : "CHECK mode: speed comes from the arc. Fire from anywhere.";
            checkScored = checkShort = checkLong = 0;
            saveSession();
        }
        if (gamepad2.dpadDownWasPressed()) undoSpot();
        if (findMode) findModeSpeed(haveDist, dist, t);
        else if (haveDist) {
            double s = autoShot.autoSpeed();
            if (!Double.isNaN(s)) shooter.setAutoTarget(s);
        }

        // ---------------- shooter + intake (G1 One Controller buttons merged with G2)
        handleIntake();
        handleShooter(haveDist, dist, t);
        handlePresets();
        handleMarks();
        if (gamepad2.bWasPressed()) saveSpot();
        shooter.update();
        leds.showTeleOp(autoShot, shooter, intake, aim, 0);   // 0 = no match-time warnings: no timer here
        show(t, haveDist, dist);
    }

    // ------------------------------------------------------------------ FIND mode
    private void findModeSpeed(boolean haveDist, double dist, TargetTracker t) {
        boolean offSpot = haveDist && finder != null && Math.abs(dist - finderDistance) > 6;
        if (haveDist && !offSpot && resumedHold) resumedHold = false;   // back on the resumed spot
        if (haveDist && (finder == null || (offSpot && !resumedHold))) newSpot(dist);
        if (offSpot && resumedHold) {
            message = String.format(Locale.US, "Resumed spot is at %.0f in, you are at %.0f. Drive back, or fire here to start a new spot.",
                    finderDistance, dist);
        }
        if (finder == null) return;
        if (gamepad2.dpadRightWasPressed()) { finder.setNextSpeed(finder.nextSpeed() + 25); saveSession(); }
        if (gamepad2.dpadLeftWasPressed()) { finder.setNextSpeed(finder.nextSpeed() - 25); saveSession(); }
        shooter.setAutoTarget(finder.nextSpeed());
    }

    private void newSpot(double dist) {
        double model = autoShot.autoSpeed();
        finder = new ShotWindowFinder(Double.isNaN(model) ? shooter.getTargetLaunchPower() : model);
        finderDistance = dist;
        pendingBall = null;
        saveAnywayArmed = false;
        resumedHold = false;
        shooter.setAutoTarget(finder.nextSpeed());
        message = String.format(Locale.US, "NEW SPOT at %.0f in. Start speed %.0f.", dist, finder.nextSpeed());
        saveSession();
    }

    private void handleMarks() {
        ShotWindowFinder.Result r = null;
        if (gamepad2.aWasPressed()) r = ShotWindowFinder.Result.SCORED;
        if (gamepad2.xWasPressed()) r = ShotWindowFinder.Result.SHORT;
        if (gamepad2.yWasPressed()) r = ShotWindowFinder.Result.LONG;
        if (r == null) return;
        if (pendingBall == null) { message = "Fire a ball first (G2 RT), then mark it."; return; }
        singleShot = false;   // marked before the robot counted it: the mark wins
        if (findMode && finder != null) {
            finder.record(pendingBall[2], r);
            saveAnywayArmed = false;
            message = String.format(Locale.US, "%.0f = %s. Next speed %.0f.", pendingBall[2], r, finder.nextSpeed());
        } else {
            if (r == ShotWindowFinder.Result.SCORED) checkScored++;
            else if (r == ShotWindowFinder.Result.SHORT) checkShort++;
            else checkLong++;
            message = String.format(Locale.US, "CHECK at %.0f in: %s", pendingBall[0], r);
        }
        pendingBall = null;
        saveSession();
    }

    private void saveSpot() {
        if (!findMode || finder == null) { message = "B saves a spot in FIND mode."; return; }
        if (finder.scoredCount() == 0) { message = "Nothing has scored here yet."; return; }
        if (!finder.isDone() && !saveAnywayArmed) {
            saveAnywayArmed = true;
            message = "Window not finished yet (less exact). Press B again to save anyway.";
            return;
        }
        double speed = finder.recommended();
        double height = defaultAimHeight();
        spots.add(new ArcFit.Spot(finderDistance, height, speed, finder.lowEdge(), finder.highEdge()));
        RobotSettings.addShotRow(finderDistance, speed);
        fitArc();
        autoShot.reloadTable();
        message = String.format(Locale.US, "SAVED spot %.0f in -> %.0f (window %.0f wide%s). %s", finderDistance, speed,
                finder.width(), finder.width() < 50 ? " - RISKY distance" : "", nextStepText());
        finder = null;
        saveAnywayArmed = false;
        saveSession();
    }

    private void undoSpot() {
        if (spots.isEmpty()) { message = "No spots to undo."; return; }
        ArcFit.Spot s = spots.remove(spots.size() - 1);
        RobotSettings.removeNearestShotRow(s.distanceIn);
        fitArc();
        autoShot.reloadTable();
        message = String.format(Locale.US, "Removed spot %.0f in.", s.distanceIn);
        saveSession();
    }

    /** Fits launch angle + scale to the spots and saves them. */
    private void fitArc() {
        List<ArcFit.Spot> use = new ArrayList<>();
        for (ArcFit.Spot s : spots) {
            use.add(Double.isNaN(s.aimHeightIn)
                    ? new ArcFit.Spot(s.distanceIn, defaultAimHeight(), s.speed, s.low, s.high) : s);
        }
        lastFit = ArcFit.fit(use, ShotConfig.LAUNCH_ANGLE_DEG);
        if (lastFit == null) return;
        ShotConfig.LAUNCH_ANGLE_DEG = Math.round(lastFit.angleDeg * 10) / 10.0;
        ShotConfig.TICKS_PER_IN_PER_SEC = lastFit.ticksPerInPerSec;
        ShotConfig.USE_SHOT_MODEL = true;
        if (!RobotSettings.save()) message = RobotSettings.problem();
    }

    private String nextStepText() {
        if (spots.size() == 0) return "STEP 1: drive to a CLOSE spot.";
        if (lastFit == null || !lastFit.angleFitted) return "STEP 2: drive to a FAR spot (at least 18 in farther).";
        if (spots.size() == 2) return "STEP 3: ARC KNOWN. Optional: a MIDDLE spot, then Dpad Up = CHECK from anywhere.";
        return "ARC KNOWN. Dpad Up = CHECK from anywhere.";
    }

    private double defaultAimHeight() {
        return Double.isNaN(lastAimHeight) ? 40 : lastAimHeight;
    }

    // ------------------------------------------------------------------ shooter + intake
    private void handleIntake() {
        if (gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5) intake.start();
        else if (gamepad1.back || gamepad2.back) intake.out();
        else if (gamepad1.left_bumper || gamepad2.left_bumper) intake.stop();
    }

    private void handleShooter(boolean haveDist, double dist, TargetTracker t) {
        boolean g2Trigger = gamepad2.right_trigger > 0.5;
        boolean g2Pressed = g2Trigger && !g2TriggerWasDown;
        g2TriggerWasDown = g2Trigger;
        if (g2Pressed && findMode && resumedHold && haveDist && Math.abs(dist - finderDistance) > 6) {
            newSpot(dist);   // firing away from the resumed spot = start a new one here (speed takes effect now)
        }
        if (g2Pressed) {
            singleShot = true;
            shotsAtFire = shooter.getShotCount();
            singleTimer.reset();
            if (pendingBall != null) message = "Last ball was not marked (A/X/Y) - skipped.";
            pendingBall = new double[] {dist, t.getAimHeightInches(), shooter.getTargetLaunchPower()};
        }
        if (singleShot && pendingBall != null) {
            pendingBall[2] = shooter.getTargetLaunchPower();   // the speed the ball actually leaves at
        }
        if (singleShot) {
            if (pendingBall == null) {
                singleShot = false;   // the spot changed under it: nothing left to fill in
            } else if (shooter.getShotCount() > shotsAtFire) {
                singleShot = false;
                message = "Ball away. Mark it: A scored, X short, Y long.";
            } else if (singleTimer.seconds() > 4) {
                singleShot = false;
                pendingBall = null;
                message = "No ball went through in 4 s (empty, stuck, or not aimed with AIM held).";
            }
        }
        boolean fire = gamepad1.right_trigger > 0.5 || singleShot;
        if (gamepad1.right_bumper || gamepad2.right_bumper) { shooter.stop(); singleShot = false; }
        else if (fire) shooter.start();
        else shooter.holdFire();
        if (gamepad1.yWasPressed() || gamepad2.rightStickButtonWasPressed()) shooter.spinUp();
    }

    private void handlePresets() {   // G1 One Controller preset buttons
        if (gamepad1.dpadUpWasPressed()) shooter.switchSpeed();
        if (gamepad1.dpadDownWasPressed()) shooter.previousSpeed();
        if (gamepad1.bWasPressed()) shooter.increaseTargetSpeed(Shooter.TRIM_STEP);
        if (gamepad1.aWasPressed()) shooter.decreaseTargetSpeed(Shooter.TRIM_STEP);
        if (gamepad1.xWasPressed()) shooter.resetTrim();
    }

    // ------------------------------------------------------------------ screen
    private void show(TargetTracker t, boolean haveDist, double dist) {
        telemetry.addLine("=== SHOT BUILDER  " + (findMode ? "FIND (build a spot)" : "CHECK (arc from anywhere)")
                + "  G2 Dpad Up = switch ===");
        telemetry.addLine(haveDist ? String.format(Locale.US, "Dist %.0f in   aim err %+.1f%s", dist, t.getAimErrorDeg(),
                autoShot.isAimed() ? " AIMED" : " (click a LEFT stick to aim)") : "No UP cell in view: face it and click a LEFT stick");
        telemetry.addData("Flywheel", "%.0f of %.0f  %s%s", shooter.getLastSpeed(), shooter.getTargetLaunchPower(),
                shooter.isReady() ? "READY" : shooter.isRunning() ? "..." : "off",
                shooter.isFirstBallPending() && shooter.isFiring() ? "  (1st ball settling)" : "");
        if (findMode) {
            if (finder == null) telemetry.addLine(nextStepText());
            else {
                telemetry.addLine(String.format(Locale.US, "Spot %.0f in   NEXT SPEED %.0f  (G2 Dpad L/R)", finderDistance, finder.nextSpeed()));
                telemetry.addLine(finder.summary());
                telemetry.addLine(">> " + finder.hint());
            }
        } else {
            double s = autoShot.autoSpeed();
            telemetry.addLine(String.format(Locale.US, "Arc speed here %s   check: %d scored, %d short, %d long",
                    Double.isNaN(s) ? "-" : String.format(Locale.US, "%.0f", s), checkScored, checkShort, checkLong));
            if (checkShort + checkLong >= 2 && checkShort + checkLong > checkScored)
                telemetry.addLine(">> Misses here: Dpad Up = FIND and save this spot too.");
        }
        telemetry.addLine(String.format(Locale.US, "Spots saved %d   launch angle %.1f deg   scale %.2f%s", spots.size(),
                ShotConfig.LAUNCH_ANGLE_DEG, ShotConfig.TICKS_PER_IN_PER_SEC,
                lastFit == null ? "" : String.format(Locale.US, "   fit error %.0f t/s%s", lastFit.rmsError,
                        lastFit.angleFitted ? "" : " (angle not fitted yet)")));
        if (pendingBall != null && !singleShot) telemetry.addLine("Mark the last ball: A scored / X short / Y long");
        if (intake.isJammed()) telemetry.addLine("!! FEED JAMMED - eject with Back !!");
        if (!message.isEmpty()) telemetry.addLine(message);
        if (!lastError.isEmpty()) telemetry.addLine("Last error (kept running): " + lastError);
        telemetry.update();
    }

    /** Each step is guarded on its own so a problem in one never stops the others (or the save). */
    @Override
    public void stop() {
        saveSession();
        try { driveTrain.stop(); } catch (RuntimeException e) { Log.e(TAG, "stop drive", e); }
        try { shooter.stop(); } catch (RuntimeException e) { Log.e(TAG, "stop shooter", e); }
        try { intake.stop(); } catch (RuntimeException e) { Log.e(TAG, "stop intake", e); }
        try { autoShot.stop(); } catch (RuntimeException e) { Log.e(TAG, "stop camera", e); }
    }

    // ------------------------------------------------------------------ work-in-progress file
    private static File sessionFile() {
        return new File(RobotSettings.file().getParentFile(), "biobuzz-shotbuilder-session.properties");
    }

    /** Saves the spot being built (every marked ball) so nothing is lost if the OpMode ends. Never throws. */
    private void saveSession() {
        try {
            Properties p = new Properties();
            p.setProperty("findMode", Boolean.toString(findMode));
            if (finder != null && !Double.isNaN(finderDistance)) {
                p.setProperty("distance", Double.toString(finderDistance));
                p.setProperty("start", Double.toString(finder.startSpeed()));
                p.setProperty("next", Double.toString(finder.nextSpeed()));
                StringBuilder b = new StringBuilder();
                for (double[] h : finder.history()) b.append(h[0]).append(':').append((int) h[1]).append(';');
                p.setProperty("balls", b.toString());
            }
            File f = sessionFile(), tmp = new File(f.getPath() + ".tmp");
            try (OutputStream out = new FileOutputStream(tmp)) { p.store(out, "Two Driver Shot Builder work in progress"); }
            if (!tmp.renameTo(f)) { f.delete(); tmp.renameTo(f); }
        } catch (Exception e) {
            Log.e(TAG, "could not save session", e);
        }
    }

    /** Brings back the spot that was being built last time. Never throws. */
    private void restoreSession() {
        try {
            File f = sessionFile();
            if (!f.exists()) return;
            Properties p = new Properties();
            try (InputStream in = new FileInputStream(f)) { p.load(in); }
            findMode = !"false".equals(p.getProperty("findMode"));
            String d = p.getProperty("distance");
            if (d == null) return;
            ShotWindowFinder w = new ShotWindowFinder(Double.parseDouble(p.getProperty("start")));
            for (String ball : p.getProperty("balls", "").split(";")) {
                if (ball.isEmpty()) continue;
                String[] parts = ball.split(":");
                w.record(Double.parseDouble(parts[0]), ShotWindowFinder.Result.values()[Integer.parseInt(parts[1])]);
            }
            w.setNextSpeed(Double.parseDouble(p.getProperty("next", Double.toString(w.nextSpeed()))));
            finder = w;
            finderDistance = Double.parseDouble(d);
            resumedHold = true;
            message = String.format(Locale.US, "RESUMED the spot at %.0f in (%d balls marked). Drive back there to carry on.",
                    finderDistance, w.balls());
        } catch (Exception e) {
            Log.e(TAG, "could not restore session", e);
            message = "Could not read last session (started fresh).";
        }
    }
}
