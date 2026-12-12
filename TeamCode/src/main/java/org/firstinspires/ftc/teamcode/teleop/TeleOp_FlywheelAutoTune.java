package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * FLYWHEEL AUTO TUNE - tunes the whole flywheel BY ITSELF so every ball leaves at the same speed. Press A, wait
 * about 1.5 minutes, press A to save. No balls needed for the automatic part.
 *
 * <pre>
 * 1. FEEDFORWARD (kS, kV): runs 6 fixed powers and fits the power each speed needs (battery voltage taken out).
 * 2. SMOOTH HOLD (kP): bang-bang off, tries kP from small to big. For each it holds speed, cuts power until the
 *    speed drops {@link #DIP_DROP} (like a ball going through) and times the recovery. Keeps the fastest kP that does not overshoot or wobble.
 * 3. BANG-BANG BAND: bang-bang on, tries bands from narrow to wide with the same fake ball. Keeps the band that
 *    gets back to speed fastest without overshoot/wobble (bang-bang off if none beats step 2).
 * 4. BALL-TO-BALL GATE: holds speed and measures how much the reading jitters and how long the wheel takes to
 *    truly settle after a ball. Sets the feed window (Resume below/above), the wait between balls and the first
 *    ball settle time from that, so a ball only goes when the wheel is exactly back at speed.
 * 5. Result screen: A = SAVE, B = throw away.
 * 6. (Optional) Load balls, hold RT: every ball's flywheel speed at the moment it was fed is listed with the
 *    spread. Under ~30 ticks/s = balls land in the same place.
 * </pre>
 * There is no speed to pick: every kP / band is tried at a LOW, MIDDLE and HIGH shooting speed (the slowest,
 * middle and fastest speed presets) and only kept if it is good at all three; the jitter is measured at all three.
 */
@TeleOp(name = "Flywheel Auto Tune", group = "Tuning")
public class TeleOp_FlywheelAutoTune extends OpMode {
    private static final double[] POWERS = {0.25, 0.35, 0.45, 0.55, 0.65, 0.75};
    private static final double[] KP_TRIES = {0.0005, 0.001, 0.0015, 0.002, 0.003, 0.004, 0.006, 0.008, 0.011, 0.015, 0.02};
    private static final double[] BAND_TRIES = {30, 45, 60, 80, 110, 150, 200};
    private static final double SETTLE_SEC = 1.6, AVERAGE_SEC = 0.8;
    /**
     * Fake ball: power is cut until the speed has dropped this much (like a real ball going through), at most
     * {@link #DIP_MAX_SEC}. Raise it if your real balls drop the wheel more (watch "Speed now" while shooting).
     */
    public static double DIP_DROP = 150;
    private static final double DIP_MAX_SEC = 1.0, BACK_BAND = 20, BACK_HOLD_SEC = 0.15, RESPONSE_LIMIT_SEC = 2.0;
    private static final double WATCH_SEC = 0.8;           // watch this long after coming back (wobble + settle)
    private static final double MAX_OVERSHOOT = 30, MAX_WOBBLE = 15;
    private static final double NOISE_SEC = 2.5;

    private final Shooter shooter = new Shooter();
    private final Intake intake = new Intake();
    private final ElapsedTime timer = new ElapsedTime(), backTimer = new ElapsedTime();

    private enum Phase { READY, FEEDFORWARD, TRIAL_SETTLE, TRIAL_DIP, TRIAL_RECOVER, NOISE, DONE, SAVED }
    private enum Stage { KP, BAND }
    private Phase phase = Phase.READY;
    private Stage stage = Stage.KP;
    private double testSpeed = 1600;
    /** Low / middle / high shooting speeds every candidate is tried at. */
    private double[] tuneSpeeds = {1500, 1700, 1900};
    private int speedIndex = 0;
    // worst result of the current candidate over all tune speeds
    private double candBack, candOver, candWobble, candSettle;
    private String message = "";

    // feedforward
    private int powerIndex = 0;
    private double sumSpeed, sumNorm;
    private int samples;
    private final List<double[]> ffPoints = new ArrayList<>();   // {speed, normalized power}
    private double fitKS = Double.NaN, fitKV = Double.NaN, fitR2 = Double.NaN;

    // trials (kP sweep, then band sweep)
    private int tryIndex = 0, badInARow = 0;
    private double bestKP = Double.NaN, bestKpTime = Double.POSITIVE_INFINITY, bestKpSettle = 0;
    private double bestBand = Double.NaN, bestBandTime = Double.POSITIVE_INFINITY, bestBandSettle = 0;
    private double overshoot, wobbleSum, wobbleSq, backSec, lastExitSec;
    private int wobbleN;
    private boolean backInBand, inBandNow;
    private final StringBuilder log = new StringBuilder();

    // noise
    private double noiseSum, noiseSq;
    private int noiseN;
    private double noiseSd = Double.NaN;

    // the old values (put back unless saved)
    private double oldKS, oldKV, oldKP, oldBand, oldBetween, oldBelow, oldAbove, oldFirst;
    private boolean oldBang;

    // real-ball check
    private final List<Double> ballSpeeds = new ArrayList<>();
    private String lastStatus = "";

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        rememberOld();
        double lo = Double.POSITIVE_INFINITY, hi = 0;
        for (double v : Shooter.LAUNCHING_POWERS) { if (v > 0) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }
        if (hi > 0 && hi - lo >= 100) tuneSpeeds = new double[] {lo, (lo + hi) / 2.0, hi};
        testSpeed = tuneSpeeds[1];
    }

    private void rememberOld() {
        oldKS = Shooter.kS; oldKV = Shooter.kF; oldKP = Shooter.kP;
        oldBang = Shooter.USE_BANG_BANG; oldBand = Shooter.BANG_BAND;
        oldBetween = Shooter.BETWEEN_BALLS_SEC; oldBelow = Shooter.RESUME_BELOW_TARGET;
        oldAbove = Shooter.RESUME_ABOVE_TARGET; oldFirst = Shooter.FIRST_BALL_SETTLE_SEC;
    }

    private void putBackOld() {
        Shooter.kS = oldKS; Shooter.kF = oldKV; Shooter.kP = oldKP;
        Shooter.USE_BANG_BANG = oldBang; Shooter.BANG_BAND = oldBand;
        Shooter.BETWEEN_BALLS_SEC = oldBetween; Shooter.RESUME_BELOW_TARGET = oldBelow;
        Shooter.RESUME_ABOVE_TARGET = oldAbove; Shooter.FIRST_BALL_SETTLE_SEC = oldFirst;
    }

    @Override
    public void init_loop() { show(); }

    @Override
    public void loop() {
        switch (phase) {
            case READY:
                if (gamepad1.aWasPressed()) beginFeedforward();
                ballCheck();
                break;
            case FEEDFORWARD: feedforwardStep(); break;
            case TRIAL_SETTLE: case TRIAL_DIP: case TRIAL_RECOVER: trialStep(); break;
            case NOISE: noiseStep(); break;
            case DONE: case SAVED:
                if (gamepad1.aWasPressed() && phase == Phase.DONE) save();
                if (gamepad1.bWasPressed()) restore("Started over: old settings back.");
                ballCheck();
                break;
        }
        boolean running = phase != Phase.READY && phase != Phase.DONE && phase != Phase.SAVED;
        if (running && gamepad1.bWasPressed()) restore("Stopped: old settings back.");
        shooter.update();
        show();
    }

    // ------------------------------------------------------------------ step 1: kS + kV
    private void beginFeedforward() {
        rememberOld();
        ffPoints.clear();
        log.setLength(0);
        powerIndex = 0;
        startPower();
        phase = Phase.FEEDFORWARD;
        message = "";
    }

    private void startPower() {
        shooter.setAutoTarget(testSpeed);
        shooter.setTuneMode(Shooter.TuneMode.OPEN_LOOP);
        shooter.setOpenLoopPower(POWERS[powerIndex]);
        shooter.spinUp();
        timer.reset();
        sumSpeed = sumNorm = 0;
        samples = 0;
    }

    private void feedforwardStep() {
        double t = timer.seconds();
        if (t >= SETTLE_SEC) {
            sumSpeed += shooter.getLastSpeed();
            sumNorm += POWERS[powerIndex] * shooter.getBatteryVoltage() / 12.0;
            samples++;
        }
        if (t < SETTLE_SEC + AVERAGE_SEC) return;
        double speed = sumSpeed / Math.max(1, samples);
        if (speed > 100) ffPoints.add(new double[] {speed, sumNorm / Math.max(1, samples)});
        if (++powerIndex < POWERS.length && speed < 2350) { startPower(); return; }
        if (!fitLine()) {
            restore("Could not fit kS/kV: is the flywheel spinning? (" + ffPoints.size() + " good points)");
            return;
        }
        Shooter.kS = fitKS;
        Shooter.kF = fitKV;
        // Step 2: kP with bang-bang OFF.
        stage = Stage.KP;
        Shooter.USE_BANG_BANG = false;
        tryIndex = 0;
        resetCandidate();
        badInARow = 0;
        bestKP = Double.NaN;
        bestKpTime = Double.POSITIVE_INFINITY;
        beginTrial();
    }

    /** Least squares: normalized power = kS + kV x speed. */
    private boolean fitLine() {
        int n = ffPoints.size();
        if (n < 3) return false;
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        for (double[] p : ffPoints) { sx += p[0]; sy += p[1]; sxx += p[0] * p[0]; sxy += p[0] * p[1]; syy += p[1] * p[1]; }
        double den = n * sxx - sx * sx;
        if (Math.abs(den) < 1e-9) return false;
        fitKV = (n * sxy - sx * sy) / den;
        fitKS = (sy - fitKV * sx) / n;
        double r = (n * sxy - sx * sy) / Math.sqrt(den * (n * syy - sy * sy));
        fitR2 = r * r;
        fitKS = Math.max(0, fitKS);
        return fitKV > 0;
    }

    // ------------------------------------------------------------------ steps 2 + 3: fake-ball trials
    private void resetCandidate() {
        speedIndex = 0;
        candBack = candOver = candWobble = candSettle = 0;
    }

    private void beginTrial() {
        testSpeed = tuneSpeeds[speedIndex];
        if (stage == Stage.KP) Shooter.kP = KP_TRIES[tryIndex];
        else Shooter.BANG_BAND = BAND_TRIES[tryIndex];
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.setAutoTarget(testSpeed);
        shooter.spinUp();
        phase = Phase.TRIAL_SETTLE;
        timer.reset();
    }

    private void trialStep() {
        double err = shooter.getLastSpeed() - testSpeed;
        switch (phase) {
            case TRIAL_SETTLE:
                if (timer.seconds() > 4) { judge(Double.POSITIVE_INFINITY, 999, 999, 0); return; }   // never got there
                if (Math.abs(err) <= BACK_BAND && timer.seconds() > 1.5) {
                    shooter.setTuneMode(Shooter.TuneMode.OPEN_LOOP);   // fake ball: power cut
                    shooter.setOpenLoopPower(0);
                    phase = Phase.TRIAL_DIP;
                    timer.reset();
                }
                break;
            case TRIAL_DIP:
                if (err <= -DIP_DROP || timer.seconds() >= DIP_MAX_SEC) {
                    shooter.setTuneMode(Shooter.TuneMode.NORMAL);
                    phase = Phase.TRIAL_RECOVER;
                    timer.reset();
                    backTimer.reset();
                    overshoot = 0;
                    backInBand = false;
                    wobbleSum = wobbleSq = 0;
                    wobbleN = 0;
                }
                break;
            case TRIAL_RECOVER:
                overshoot = Math.max(overshoot, err);
                if (!backInBand) {
                    if (Math.abs(err) <= BACK_BAND) {
                        if (backTimer.seconds() >= BACK_HOLD_SEC) {
                            backInBand = true;
                            backSec = timer.seconds() - BACK_HOLD_SEC;
                            timer.reset();
                            inBandNow = true;
                            lastExitSec = 0;
                        }
                    } else backTimer.reset();
                    if (!backInBand && timer.seconds() > RESPONSE_LIMIT_SEC) judge(Double.POSITIVE_INFINITY, overshoot, 999, 0);
                } else {
                    // After coming back: how much does it wobble, and when did it last leave the band (= settle)?
                    wobbleSum += err;
                    wobbleSq += err * err;
                    wobbleN++;
                    boolean in = Math.abs(err) <= BACK_BAND;
                    if (inBandNow && !in) lastExitSec = timer.seconds();
                    if (!inBandNow && in) lastExitSec = timer.seconds();
                    inBandNow = in;
                    if (timer.seconds() >= WATCH_SEC) {
                        double mean = wobbleSum / wobbleN;
                        double sd = Math.sqrt(Math.max(0, wobbleSq / wobbleN - mean * mean));
                        judge(backSec, overshoot, sd, lastExitSec);
                    }
                }
                break;
            default: break;
        }
    }

    /** One fake ball at one speed done: keep the worst numbers, then the next speed or judge the candidate. */
    private void judge(double back, double over, double wobble, double settle) {
        candBack = Math.max(candBack, back);
        candOver = Math.max(candOver, over);
        candWobble = Math.max(candWobble, wobble);
        candSettle = Math.max(candSettle, settle);
        if (++speedIndex < tuneSpeeds.length && !Double.isInfinite(back)) { beginTrial(); return; }
        back = Double.isInfinite(back) ? back : candBack;
        over = candOver;
        wobble = candWobble;
        settle = candSettle;
        resetCandidate();
        boolean good = back < RESPONSE_LIMIT_SEC && over <= MAX_OVERSHOOT && wobble <= MAX_WOBBLE;
        double value = stage == Stage.KP ? KP_TRIES[tryIndex] : BAND_TRIES[tryIndex];
        log.append(String.format(Locale.US, "%s %s: back %s s, over %.0f, wobble %.0f %s%n",
                stage == Stage.KP ? "kP" : "band", stage == Stage.KP ? String.format(Locale.US, "%.4f", value)
                        : String.format(Locale.US, "%.0f", value),
                Double.isInfinite(back) ? "--" : String.format(Locale.US, "%.2f", back), over, wobble, good ? "ok" : "X"));
        if (stage == Stage.KP) {
            if (good && back < bestKpTime) { bestKpTime = back; bestKP = value; bestKpSettle = settle; }
            badInARow = good ? 0 : (Double.isNaN(bestKP) ? 0 : badInARow + 1);
            tryIndex++;
            if (tryIndex >= KP_TRIES.length || badInARow >= 2) { endKp(); return; }
        } else {
            if (good && back < bestBandTime) { bestBandTime = back; bestBand = value; bestBandSettle = settle; }
            tryIndex++;
            if (tryIndex >= BAND_TRIES.length) { endBand(); return; }
        }
        beginTrial();
    }

    private void endKp() {
        if (Double.isNaN(bestKP)) {
            restore("No kP passed (always overshot or wobbled). Check the flywheel for rubbing / loose belt.");
            return;
        }
        Shooter.kP = bestKP;
        // Step 3: bang-bang band with the chosen kP.
        stage = Stage.BAND;
        Shooter.USE_BANG_BANG = true;
        tryIndex = 0;
        resetCandidate();
        bestBand = Double.NaN;
        bestBandTime = Double.POSITIVE_INFINITY;
        beginTrial();
    }

    private void endBand() {
        double settle;
        // Bang-bang only if it actually recovers faster than the smooth controller alone.
        if (!Double.isNaN(bestBand) && bestBandTime < bestKpTime - 0.02) {
            Shooter.USE_BANG_BANG = true;
            Shooter.BANG_BAND = bestBand;
            settle = bestBandSettle;
        } else {
            Shooter.USE_BANG_BANG = false;
            Shooter.BANG_BAND = oldBand;
            settle = bestKpSettle;
        }
        // Wait between balls: the time the wheel still moves around after it is first back, plus a margin.
        Shooter.BETWEEN_BALLS_SEC = round2(clamp(settle + 0.05, 0.08, 0.40));
        Shooter.FIRST_BALL_SETTLE_SEC = round2(Math.max(0.20, Shooter.BETWEEN_BALLS_SEC));
        // Step 4: measure the jitter of the speed reading while holding, at every tune speed.
        speedIndex = 0;
        noiseSd = 0;
        beginNoise();
    }

    private void beginNoise() {
        testSpeed = tuneSpeeds[speedIndex];
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.setAutoTarget(testSpeed);
        shooter.spinUp();
        noiseSum = noiseSq = 0;
        noiseN = 0;
        phase = Phase.NOISE;
        timer.reset();
    }

    // ------------------------------------------------------------------ step 4: jitter -> feed window
    private void noiseStep() {
        if (timer.seconds() < 1.5) return;   // settle first
        double err = shooter.getLastSpeed() - testSpeed;
        noiseSum += err;
        noiseSq += err * err;
        noiseN++;
        if (timer.seconds() < 1.5 + NOISE_SEC) return;
        double mean = noiseSum / Math.max(1, noiseN);
        noiseSd = Math.max(noiseSd, Math.sqrt(Math.max(0, noiseSq / Math.max(1, noiseN) - mean * mean)));
        if (++speedIndex < tuneSpeeds.length) { beginNoise(); return; }
        speedIndex = 0;
        testSpeed = tuneSpeeds[1];
        // Feed window: as tight as the sensor allows (it reads in ~20 tick/s steps), so a ball only goes when the
        // wheel is really at speed. 2.5 x jitter keeps a steady wheel inside it; never tighter than 20.
        double window = Math.ceil(clamp(2.5 * noiseSd + 5, 20, 60) / 5.0) * 5.0;
        Shooter.RESUME_BELOW_TARGET = window;
        Shooter.RESUME_ABOVE_TARGET = window;
        phase = Phase.DONE;
        message = "DONE. A = SAVE.  B = throw away.  Then (optional) hold RT with balls to check the spread.";
    }

    private void save() {
        message = RobotSettings.save() ? "SAVED. Every OpMode uses these settings now." : RobotSettings.problem();
        rememberOld();
        phase = Phase.SAVED;
    }

    private void restore(String why) {
        putBackOld();
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.stop();
        phase = Phase.READY;
        message = why;
    }

    // ------------------------------------------------------------------ step 6: real balls
    private void ballCheck() {
        if (gamepad1.right_trigger > 0.5) {
            shooter.setAutoTarget(testSpeed);
            shooter.start();
        } else shooter.holdFire();
        if (gamepad1.left_trigger > 0.5) intake.start();
        else if (gamepad1.left_bumper) intake.stop();
        if (gamepad1.xWasPressed()) ballSpeeds.clear();
        String status = shooter.getShooterStatus();
        if ("Shooting".equals(status) && !"Shooting".equals(lastStatus)) ballSpeeds.add(shooter.getLastSpeed());
        lastStatus = status;
    }

    // ------------------------------------------------------------------ screen
    private void show() {
        telemetry.addLine("=== FLYWHEEL AUTO TUNE ===   (B = stop)");
        telemetry.addData("Tune speeds (low / mid / high)", "%.0f / %.0f / %.0f   now %.0f",
                tuneSpeeds[0], tuneSpeeds[1], tuneSpeeds[2], testSpeed);
        switch (phase) {
            case READY:
                telemetry.addLine("Clear the flywheel, no balls in it. Press A to start (about 3-4 min).");
                break;
            case FEEDFORWARD:
                telemetry.addLine(String.format(Locale.US, "Step 1/4 feedforward: power %.2f (%d of %d)",
                        POWERS[powerIndex], powerIndex + 1, POWERS.length));
                break;
            case TRIAL_SETTLE: case TRIAL_DIP: case TRIAL_RECOVER:
                telemetry.addLine(stage == Stage.KP
                        ? String.format(Locale.US, "Step 2/4 smooth hold: kP %.4f (%d of %d)", KP_TRIES[tryIndex], tryIndex + 1, KP_TRIES.length)
                        : String.format(Locale.US, "Step 3/4 bang-bang: band %.0f (%d of %d)", BAND_TRIES[tryIndex], tryIndex + 1, BAND_TRIES.length));
                break;
            case NOISE:
                telemetry.addLine("Step 4/4 measuring speed jitter for the feed window...");
                break;
            default: break;
        }
        if (!Double.isNaN(fitKV)) {
            telemetry.addData("kS", "%.3f   (was %.3f)", Shooter.kS, oldKS);
            telemetry.addData("kV", "%.6f   (was %.6f)   line fit %.3f %s", Shooter.kF, oldKV, fitR2,
                    fitR2 < 0.98 ? "- POOR: something rubs or slips" : "- good");
        }
        if (phase == Phase.DONE || phase == Phase.SAVED) {
            telemetry.addData("kP", "%.4f   (was %.4f)", Shooter.kP, oldKP);
            telemetry.addData("Bang-bang", Shooter.USE_BANG_BANG
                    ? String.format(Locale.US, "ON, band %.0f  (back to speed %.2f s vs %.2f s without)", Shooter.BANG_BAND, bestBandTime, bestKpTime)
                    : String.format(Locale.US, "OFF (did not beat smooth control: %.2f s)", bestKpTime));
            telemetry.addData("Feed window", "+/- %.0f ticks/s  (speed jitter %.1f)", Shooter.RESUME_BELOW_TARGET, noiseSd);
            telemetry.addData("Wait between balls", "%.2f s   first ball settle %.2f s",
                    Shooter.BETWEEN_BALLS_SEC, Shooter.FIRST_BALL_SETTLE_SEC);
        }
        if (log.length() > 0) telemetry.addLine(log.toString().trim());
        telemetry.addData("Speed now", "%.0f  (target %.0f)  battery %.1f V", shooter.getLastSpeed(),
                shooter.getTargetLaunchPower(), shooter.getBatteryVoltage());
        if (!ballSpeeds.isEmpty()) {
            double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
            StringBuilder b = new StringBuilder();
            for (double s : ballSpeeds) { lo = Math.min(lo, s); hi = Math.max(hi, s); b.append(String.format(Locale.US, "%.0f ", s)); }
            telemetry.addLine("Ball speeds at feed (G1 RT fire, LT intake, X clears): " + b);
            telemetry.addLine(String.format(Locale.US, "Spread %.0f ticks/s %s", hi - lo,
                    hi - lo <= 30 ? "- consistent" : "- too wide: raise 'Wait between balls s' in Robot Settings"));
        }
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
    private static double round2(double v) { return Math.round(v * 100) / 100.0; }

    @Override
    public void stop() {
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.stop();
        intake.stop();
        if (phase != Phase.SAVED) putBackOld();
    }
}
