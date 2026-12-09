package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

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
 * FLYWHEEL AUTO TUNE: finds kS, kV and kP BY ITSELF. Robot on blocks or on the floor, no balls needed for steps
 * 1-2. About 45 seconds. Same controller as the match code (power = kS + kV x target + kP x error).
 *
 * <pre>
 * 1. Press A. The wheel runs at 6 fixed powers; from the speed at each one it fits kS and kV (a straight line,
 *    battery voltage taken out). This is the part that makes every ball leave at the same speed.
 * 2. Then it tries kP values from small to big. For each: hold speed, cut the power for 0.12 s (like a ball
 *    going through), and time how fast the speed comes back, how far it overshoots and how much it wobbles.
 *    It keeps the FASTEST kP that does not overshoot or wobble.
 * 3. Read the result. A = SAVE.  B = start over.
 * 4. (Optional) Load balls, hold RT: every ball's speed at the moment it was fed is listed with the spread.
 *    A spread under ~40 ticks/s means balls will land in the same place.
 * </pre>
 * Dpad Up/Down (before starting) = the speed to tune kP at (use your most common shooting speed).
 * Nothing is saved until A on the result screen.
 */
@Disabled
@TeleOp(name = "Flywheel Auto Tune (kS kV kP)", group = "Tuning")
public class TeleOp_FlywheelAutoTune extends OpMode {
    private static final double[] POWERS = {0.25, 0.35, 0.45, 0.55, 0.65, 0.75};
    private static final double[] KP_TRIES = {0.0005, 0.001, 0.0015, 0.002, 0.003, 0.004, 0.006, 0.008, 0.011, 0.015, 0.02};
    private static final double SETTLE_SEC = 1.6, AVERAGE_SEC = 0.8;
    private static final double DIP_SEC = 0.12, BACK_BAND = 20, BACK_HOLD_SEC = 0.15, RESPONSE_LIMIT_SEC = 2.0;
    private static final double MAX_OVERSHOOT = 30, MAX_WOBBLE = 15;

    private final Shooter shooter = new Shooter();
    private final Intake intake = new Intake();
    private final ElapsedTime timer = new ElapsedTime(), backTimer = new ElapsedTime();

    private enum Phase { READY, FEEDFORWARD, KP_SETTLE, KP_DIP, KP_RECOVER, DONE, SAVED }
    private Phase phase = Phase.READY;
    private double testSpeed = 1600;
    private String message = "";

    // feedforward
    private int powerIndex = 0;
    private double sumSpeed, sumNorm;
    private int samples;
    private final List<double[]> ffPoints = new ArrayList<>();   // {speed, normalized power}
    private double fitKS = Double.NaN, fitKV = Double.NaN, fitR2 = Double.NaN;

    // kP
    private int kpIndex = 0, badInARow = 0;
    private double bestKP = Double.NaN, bestTime = Double.POSITIVE_INFINITY, overshoot, wobbleSum, wobbleSq;
    private int wobbleN;
    private boolean backInBand;
    private final StringBuilder kpLog = new StringBuilder();
    private double oldKS, oldKV, oldKP;

    // real-ball check
    private final List<Double> ballSpeeds = new ArrayList<>();
    private String lastStatus = "";

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        oldKS = Shooter.kS;
        oldKV = Shooter.kF;
        oldKP = Shooter.kP;
        testSpeed = Shooter.LAUNCHING_POWERS[0];
    }

    @Override
    public void init_loop() { show(); }

    @Override
    public void loop() {
        switch (phase) {
            case READY:
                if (gamepad1.dpadUpWasPressed()) testSpeed += 50;
                if (gamepad1.dpadDownWasPressed()) testSpeed = Math.max(400, testSpeed - 50);
                if (gamepad1.aWasPressed()) beginFeedforward();
                ballCheck();
                break;
            case FEEDFORWARD: feedforwardStep(); break;
            case KP_SETTLE: case KP_DIP: case KP_RECOVER: kpStep(); break;
            case DONE: case SAVED:
                if (gamepad1.aWasPressed() && phase == Phase.DONE) save();
                if (gamepad1.bWasPressed()) restore("Started over: old gains back.");
                ballCheck();
                break;
        }
        if (phase != Phase.READY && phase != Phase.DONE && phase != Phase.SAVED && gamepad1.bWasPressed()) {
            restore("Stopped: old gains back.");
        }
        shooter.update();
        show();
    }

    // ------------------------------------------------------------------ step 1: kS + kV
    private void beginFeedforward() {
        ffPoints.clear();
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
        kpIndex = 0;
        badInARow = 0;
        bestKP = Double.NaN;
        bestTime = Double.POSITIVE_INFINITY;
        kpLog.setLength(0);
        beginKp();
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

    // ------------------------------------------------------------------ step 2: kP
    private void beginKp() {
        Shooter.kP = KP_TRIES[kpIndex];
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.setAutoTarget(testSpeed);
        shooter.spinUp();
        phase = Phase.KP_SETTLE;
        timer.reset();
    }

    private void kpStep() {
        double speed = shooter.getLastSpeed(), err = speed - testSpeed;
        switch (phase) {
            case KP_SETTLE:
                if (timer.seconds() > 4) { judgeKp(Double.POSITIVE_INFINITY, 999, 999); return; }   // never got there
                if (Math.abs(err) <= BACK_BAND && timer.seconds() > 1.5) {
                    shooter.setTuneMode(Shooter.TuneMode.OPEN_LOOP);
                    shooter.setOpenLoopPower(0);
                    phase = Phase.KP_DIP;
                    timer.reset();
                }
                break;
            case KP_DIP:
                if (timer.seconds() >= DIP_SEC) {
                    shooter.setTuneMode(Shooter.TuneMode.NORMAL);
                    phase = Phase.KP_RECOVER;
                    timer.reset();
                    backTimer.reset();
                    overshoot = 0;
                    backInBand = false;
                    wobbleSum = wobbleSq = 0;
                    wobbleN = 0;
                }
                break;
            case KP_RECOVER:
                overshoot = Math.max(overshoot, err);
                if (!backInBand) {
                    if (Math.abs(err) <= BACK_BAND) {
                        if (backTimer.seconds() >= BACK_HOLD_SEC) { backInBand = true; bestCandidateTime = timer.seconds() - BACK_HOLD_SEC; timer.reset(); }
                    } else backTimer.reset();
                    if (!backInBand && timer.seconds() > RESPONSE_LIMIT_SEC) judgeKp(Double.POSITIVE_INFINITY, overshoot, 999);
                } else {
                    // 0.6 s after coming back: how much does it wobble around the target?
                    wobbleSum += err;
                    wobbleSq += err * err;
                    wobbleN++;
                    if (timer.seconds() >= 0.6) {
                        double mean = wobbleSum / wobbleN;
                        double sd = Math.sqrt(Math.max(0, wobbleSq / wobbleN - mean * mean));
                        judgeKp(bestCandidateTime, overshoot, sd);
                    }
                }
                break;
            default: break;
        }
    }

    private double bestCandidateTime;

    private void judgeKp(double backSec, double over, double wobble) {
        boolean good = backSec < RESPONSE_LIMIT_SEC && over <= MAX_OVERSHOOT && wobble <= MAX_WOBBLE;
        kpLog.append(String.format(Locale.US, "kP %.4f: back %s s, over %.0f, wobble %.0f %s%n", KP_TRIES[kpIndex],
                Double.isInfinite(backSec) ? "--" : String.format(Locale.US, "%.2f", backSec), over, wobble,
                good ? "ok" : "X"));
        if (good && backSec < bestTime) { bestTime = backSec; bestKP = KP_TRIES[kpIndex]; }
        badInARow = good ? 0 : (Double.isNaN(bestKP) ? 0 : badInARow + 1);
        kpIndex++;
        if (kpIndex >= KP_TRIES.length || badInARow >= 2) { finish(); return; }
        beginKp();
    }

    private void finish() {
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        if (Double.isNaN(bestKP)) {
            restore("No kP passed (always overshot or wobbled). Check the flywheel for rubbing / loose belt.");
            return;
        }
        Shooter.kP = bestKP;
        shooter.spinUp();
        phase = Phase.DONE;
        message = "DONE. A = SAVE these gains.  B = throw away.  Hold RT with balls to check the spread.";
    }

    private void save() {
        message = RobotSettings.save() ? "SAVED. Every OpMode uses these gains now." : RobotSettings.problem();
        oldKS = Shooter.kS;
        oldKV = Shooter.kF;
        oldKP = Shooter.kP;
        phase = Phase.SAVED;
    }

    private void restore(String why) {
        Shooter.kS = oldKS;
        Shooter.kF = oldKV;
        Shooter.kP = oldKP;
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.stop();
        phase = Phase.READY;
        message = why;
    }

    // ------------------------------------------------------------------ step 4: real balls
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
        telemetry.addData("Tune speed (Dpad Up/Down)", "%.0f ticks/s", testSpeed);
        switch (phase) {
            case READY:
                telemetry.addLine("Clear the flywheel, no balls in it. Press A to start (about 45 s).");
                break;
            case FEEDFORWARD:
                telemetry.addLine(String.format(Locale.US, "Step 1/2 kS + kV: power %.2f (%d of %d)",
                        POWERS[powerIndex], powerIndex + 1, POWERS.length));
                break;
            case KP_SETTLE: case KP_DIP: case KP_RECOVER:
                telemetry.addLine(String.format(Locale.US, "Step 2/2 kP: trying %.4f (%s)", KP_TRIES[kpIndex], phase));
                break;
            default: break;
        }
        if (!Double.isNaN(fitKV)) {
            telemetry.addData("kS", "%.3f   (was %.3f)", Shooter.kS, oldKS);
            telemetry.addData("kV", "%.6f   (was %.6f)   line fit %.3f %s", Shooter.kF, oldKV, fitR2,
                    fitR2 < 0.98 ? "- POOR: something rubs or slips" : "- good");
        }
        if (phase == Phase.DONE || phase == Phase.SAVED) {
            telemetry.addData("kP", "%.4f   (was %.4f)   back to speed in %.2f s", Shooter.kP, oldKP, bestTime);
        }
        if (kpLog.length() > 0) telemetry.addLine(kpLog.toString().trim());
        telemetry.addData("Speed now", "%.0f  (target %.0f)  battery %.1f V", shooter.getLastSpeed(),
                shooter.getTargetLaunchPower(), shooter.getBatteryVoltage());
        if (!ballSpeeds.isEmpty()) {
            double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
            StringBuilder b = new StringBuilder();
            for (double s : ballSpeeds) { lo = Math.min(lo, s); hi = Math.max(hi, s); b.append(String.format(Locale.US, "%.0f ", s)); }
            telemetry.addLine("Ball speeds at feed (X clears): " + b);
            telemetry.addLine(String.format(Locale.US, "Spread %.0f ticks/s %s", hi - lo,
                    hi - lo <= 40 ? "- consistent" : "- too wide: raise 'Wait between balls s' or re-tune"));
        }
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.stop();
        intake.stop();
        if (phase != Phase.SAVED) { Shooter.kS = oldKS; Shooter.kF = oldKV; Shooter.kP = oldKP; }
    }
}
