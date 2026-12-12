package org.firstinspires.ftc.teamcode.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * SHOOTER AUTO TUNE: the robot finds every shooter number by itself. You press A, wait about 3-4 minutes,
 * read PASS / FAIL, and press A again to save. Either gamepad works.
 *
 * <p>Same order the tuning guides use (WPILib, CTRE, B. Pratt): feedforward first, then kP, then bang-bang.
 * <ol>
 *   <li>Check: a short spin at low power. Stops with a clear message if the wheel does not turn or reads backwards.</li>
 *   <li>kS + kV: the wheel runs at 6 fixed powers; a straight line through (speed, power) gives kS and kV with the
 *       battery voltage taken out.</li>
 *   <li>kP: tries kP values from small to big with bang-bang OFF. Each time it holds speed, cuts power for 0.12 s
 *       (like a ball) and times the recovery. Keeps the fastest kP that does not overshoot or wobble.</li>
 *   <li>Bang-bang: cuts power for longer (a big drop) and compares "no bang-bang" with several switch-over points.
 *       Keeps bang-bang only if it recovers faster without overshooting.</li>
 * </ol>
 * There is NO speed to pick: every kP and bang-bang setting is tried at a LOW, MIDDLE and HIGH shooting speed (the
 * slowest, middle and fastest speed presets) and judged on its WORST result, so it works at every distance.
 * kI and kD are set to 0 (a flywheel with good feedforward does not need them) and voltage compensation ON.
 *
 * <p>You cannot save a FAIL. Stopping the OpMode, pressing B, or a FAIL always puts the old numbers back.
 *
 * <p>FINE TUNE (press Y on the start screen or after a PASS): change any number by hand and test it at once.
 * <pre>
 *   D-pad up/down     pick a number          D-pad right/left  change it (hold LB = 10x, RB = 1/10)
 *   X                 flywheel on/off        Y                 "ball test": cuts power 0.12 s, times the recovery
 *   RT (hold)         fire real balls        LT / LB           intake on / off    Back = clear the ball list
 *   A                 SAVE                   B                 throw changes away (back to the saved numbers)
 * </pre>
 */
@TeleOp(name = "Shooter Auto Tune", group = "Setup")
public class TeleOp_ShooterAutoTune extends OpMode {
    // Feedforward test
    private static final double CHECK_POWER = 0.35, CHECK_SEC = 1.5, MIN_CHECK_SPEED = 150;
    private static final double[] POWERS = {0.25, 0.35, 0.45, 0.55, 0.65, 0.75};
    private static final double SETTLE_SEC = 1.6, AVERAGE_SEC = 0.8, MAX_TEST_SPEED = 2350;
    private static final double MIN_FIT = 0.98, MIN_KV = 0.0001, MAX_KV = 0.002, MAX_KS = 0.3, MAX_HOLD_POWER = 0.9;
    // kP test
    private static final double[] KP_TRIES = {0.0005, 0.001, 0.0015, 0.002, 0.003, 0.004, 0.006, 0.008, 0.011, 0.015,
            0.02};
    private static final double KP_DIP_SEC = 0.12;
    // Bang-bang test: switch-over points tried ("off below"; "on below" = off + BANG_GAP). NaN = bang-bang off.
    private static final double[] BANG_OFF_TRIES = {Double.NaN, 100, 200, 300, 450};
    private static final double BANG_GAP = 150, BANG_DIP_SEC = 0.35, BANG_MIN_GAIN_SEC = 0.05;
    // Judging a recovery
    private static final double BACK_BAND = 20, BACK_HOLD_SEC = 0.15, RESPONSE_LIMIT_SEC = 2.0, SETTLE_LIMIT_SEC = 4;
    private static final double MAX_OVERSHOOT = 30, MAX_WOBBLE = 15;

    private final Shooter shooter = new Shooter();
    private final Intake intake = new Intake();
    private final Leds leds = new Leds();
    private final ElapsedTime timer = new ElapsedTime(), backTimer = new ElapsedTime();

    private enum Phase { READY, CHECK, FEEDFORWARD, TRIAL_SETTLE, TRIAL_DIP, TRIAL_RECOVER, DONE, SAVED, FINE }
    private enum Stage { KP, BANG }
    private Phase phase = Phase.READY;
    private Stage stage = Stage.KP;
    private double testSpeed;
    /** Low / middle / high shooting speeds every kP / bang-bang candidate is tried at (worst result counts). */
    private double[] tuneSpeeds = {1500, 1700, 1900};
    private int speedIndex = 0;
    private double candBack, candOver, candWobble;
    private String message = "";
    private final List<String> problems = new ArrayList<>();

    // Old values, put back unless saved
    private double oldKS, oldKV, oldKP, oldKI, oldKD, oldOn, oldOff;
    private boolean oldBang, oldVolt;

    // Feedforward
    private int powerIndex;
    private double sumSpeed, sumNorm, checkSpeed;
    private int samples;
    private final List<double[]> ffPoints = new ArrayList<>();   // {speed, power normalized to 12 V}
    private double fitKS = Double.NaN, fitKV = Double.NaN, fitR2 = Double.NaN;

    // Trials (kP and bang-bang)
    private int trialIndex, badInARow;
    private double bestValue = Double.NaN, bestTime = Double.POSITIVE_INFINITY, baselineTime = Double.NaN;
    private double overshoot, wobbleSum, wobbleSq, candidateTime, kpRecoverySec = Double.NaN;
    private int wobbleN;
    private boolean backInBand;
    private final StringBuilder log = new StringBuilder();

    // Real-ball check
    private final List<Double> ballSpeeds = new ArrayList<>();
    private String lastStatus = "";

    // Fine tune
    private static final String[] FINE = {
            "kS", "kV", "kP", "Bang-bang on below", "Bang-bang off below", "Bang-bang", "kI", "kD", "Voltage comp"
    };
    private int fineSelected;
    private boolean fineRunning;
    private int dipStage;   // 0 = none, 1 = power cut, 2 = recovering
    private double dipOvershoot;
    private String dipResult = "";
    private final ElapsedTime dipTimer = new ElapsedTime(), dipBandTimer = new ElapsedTime();

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        leds.init(hardwareMap);
        rememberOld();
        double lo = Double.POSITIVE_INFINITY, hi = 0;
        for (double v : Shooter.LAUNCHING_POWERS) { if (v > 0) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }
        if (hi > 0 && hi - lo >= 100) tuneSpeeds = new double[] {lo, (lo + hi) / 2.0, hi};
        testSpeed = tuneSpeeds[1];
    }

    @Override
    public void init_loop() { show(); }

    @Override
    public void loop() {
        boolean a = gamepad1.aWasPressed() | gamepad2.aWasPressed();
        boolean b = gamepad1.bWasPressed() | gamepad2.bWasPressed();
        // Read every other press once per loop, in every phase, so a press made earlier (e.g. Y during the
        // 1.5-minute tune) can never act later.
        pressY = gamepad1.yWasPressed() | gamepad2.yWasPressed();
        pressX = gamepad1.xWasPressed() | gamepad2.xWasPressed();
        pressUp = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
        pressDown = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
        pressLeft = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
        pressRight = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
        pressBack = gamepad1.backWasPressed() | gamepad2.backWasPressed();
        switch (phase) {
            case READY:
                if (a) beginCheck();
                else if (pressY) beginFine();
                break;
            case CHECK: checkStep(); break;
            case FEEDFORWARD: feedforwardStep(); break;
            case TRIAL_SETTLE: case TRIAL_DIP: case TRIAL_RECOVER: trialStep(); break;
            case DONE:
                if (a && problems.isEmpty()) save();
                if (pressY && problems.isEmpty()) beginFine();
                ballCheck();
                break;
            case SAVED:
                if (pressY) beginFine();
                if (b) {
                    shooter.stop();
                    message = "Flywheel stopped. Y = fine tune.";
                }
                ballCheck();
                break;
            case FINE: fineStep(a); break;
            default: break;
        }
        if (b && phase != Phase.READY && phase != Phase.SAVED) restore("Stopped: the old numbers are back.");
        shooter.update();
        show();
    }

    // ------------------------------------------------------------------ step 1: does the wheel turn?
    private void beginCheck() {
        problems.clear();
        log.setLength(0);
        fitKS = fitKV = fitR2 = Double.NaN;
        message = "";
        Shooter.kI = 0;
        Shooter.kD = 0;
        Shooter.VOLTAGE_COMPENSATION = true;
        openLoop(CHECK_POWER);
        phase = Phase.CHECK;
    }

    private void checkStep() {
        if (timer.seconds() < CHECK_SEC) return;
        checkSpeed = shooter.getLastSpeed();
        if (checkSpeed < -MIN_CHECK_SPEED) {
            restore("FAIL: the flywheel speed reads BACKWARDS. Fix the shooter motor direction, then run again.");
        } else if (checkSpeed < MIN_CHECK_SPEED) {
            restore(String.format(Locale.US, "FAIL: the flywheel barely turns (%.0f ticks/s at %.2f power). "
                    + "Check it is not jammed and the encoder cable is plugged in.", checkSpeed, CHECK_POWER));
        } else {
            ffPoints.clear();
            powerIndex = 0;
            openLoop(POWERS[0]);
            phase = Phase.FEEDFORWARD;
        }
    }

    // ------------------------------------------------------------------ step 2: kS + kV
    private void openLoop(double power) {
        shooter.setAutoTarget(testSpeed);
        shooter.setTuneMode(Shooter.TuneMode.OPEN_LOOP);
        shooter.setOpenLoopPower(power);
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
        if (++powerIndex < POWERS.length && speed < MAX_TEST_SPEED) {
            openLoop(POWERS[powerIndex]);
            return;
        }
        if (!fitLine()) {
            restore("FAIL: could not measure kS/kV (" + ffPoints.size() + " good points). Is the wheel spinning freely?");
            return;
        }
        if (fitR2 < MIN_FIT) problems.add(String.format(Locale.US,
                "Line fit %.3f is below %.2f: something rubs, slips or the belt is loose", fitR2, MIN_FIT));
        if (fitKV < MIN_KV || fitKV > MAX_KV) problems.add(String.format(Locale.US,
                "kV %.6f is not believable (expected %.4f to %.4f)", fitKV, MIN_KV, MAX_KV));
        if (fitKS > MAX_KS) problems.add(String.format(Locale.US, "kS %.3f is too high: the wheel is dragging", fitKS));
        double holdPower = fitKS + fitKV * testSpeed;
        if (holdPower > MAX_HOLD_POWER) problems.add(String.format(Locale.US,
                "Holding %.0f ticks/s needs %.0f%% power: lower the tune speed (no room to recover)",
                testSpeed, holdPower * 100));
        if (!problems.isEmpty()) {
            finishWithProblems();
            return;
        }
        Shooter.kS = fitKS;
        Shooter.kF = fitKV;
        beginStage(Stage.KP);
    }

    /** Least squares: normalized power = kS + kV x speed. */
    private boolean fitLine() {
        int n = ffPoints.size();
        if (n < 3) return false;
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        for (double[] p : ffPoints) {
            sx += p[0];
            sy += p[1];
            sxx += p[0] * p[0];
            sxy += p[0] * p[1];
            syy += p[1] * p[1];
        }
        double den = n * sxx - sx * sx;
        double spread = n * syy - sy * sy;
        if (Math.abs(den) < 1e-9 || spread <= 0) return false;
        fitKV = (n * sxy - sx * sy) / den;
        fitKS = Math.max(0, (sy - fitKV * sx) / n);
        double r = (n * sxy - sx * sy) / Math.sqrt(den * spread);
        fitR2 = r * r;
        return fitKV > 0;
    }

    // ------------------------------------------------------------------ steps 3-4: kP, then bang-bang
    private void beginStage(Stage s) {
        stage = s;
        trialIndex = 0;
        badInARow = 0;
        bestValue = Double.NaN;
        bestTime = Double.POSITIVE_INFINITY;
        baselineTime = Double.NaN;
        resetCandidate();
        beginTrial();
    }

    private void resetCandidate() {
        speedIndex = 0;
        candBack = candOver = candWobble = 0;
    }

    private double[] tries() { return stage == Stage.KP ? KP_TRIES : BANG_OFF_TRIES; }

    private void beginTrial() {
        testSpeed = tuneSpeeds[speedIndex];
        double value = tries()[trialIndex];
        if (stage == Stage.KP) {
            Shooter.kP = value;
            Shooter.BANG_BANG = false;
        } else {
            Shooter.BANG_BANG = !Double.isNaN(value);
            if (Shooter.BANG_BANG) {
                Shooter.BANG_BANG_OFF_BELOW = value;
                Shooter.BANG_BANG_ON_BELOW = value + BANG_GAP;
            }
        }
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
                if (timer.seconds() > SETTLE_LIMIT_SEC) {
                    judge(Double.POSITIVE_INFINITY, 999, 999);   // never got to speed
                } else if (Math.abs(err) <= BACK_BAND && timer.seconds() > 1.5) {
                    shooter.setTuneMode(Shooter.TuneMode.OPEN_LOOP);
                    shooter.setOpenLoopPower(0);
                    phase = Phase.TRIAL_DIP;
                    timer.reset();
                }
                break;
            case TRIAL_DIP:
                if (timer.seconds() >= (stage == Stage.KP ? KP_DIP_SEC : BANG_DIP_SEC)) {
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
                            candidateTime = timer.seconds() - BACK_HOLD_SEC;
                            timer.reset();
                        }
                    } else {
                        backTimer.reset();
                    }
                    if (!backInBand && timer.seconds() > RESPONSE_LIMIT_SEC) judge(Double.POSITIVE_INFINITY, overshoot, 999);
                } else {
                    // 0.6 s after coming back: how much does it wobble around the target?
                    wobbleSum += err;
                    wobbleSq += err * err;
                    wobbleN++;
                    if (timer.seconds() >= 0.6) {
                        double mean = wobbleSum / wobbleN;
                        judge(candidateTime, overshoot, Math.sqrt(Math.max(0, wobbleSq / wobbleN - mean * mean)));
                    }
                }
                break;
            default: break;
        }
    }

    /** One fake ball at one speed done: keep the worst numbers, then the next speed or judge the candidate. */
    private void judge(double backSec, double over, double wobble) {
        candBack = Math.max(candBack, backSec);
        candOver = Math.max(candOver, over);
        candWobble = Math.max(candWobble, wobble);
        if (++speedIndex < tuneSpeeds.length && !Double.isInfinite(backSec)) { beginTrial(); return; }
        backSec = candBack;
        over = candOver;
        wobble = candWobble;
        resetCandidate();
        double value = tries()[trialIndex];
        boolean good = backSec < RESPONSE_LIMIT_SEC && over <= MAX_OVERSHOOT && wobble <= MAX_WOBBLE;
        String name = stage == Stage.KP ? String.format(Locale.US, "kP %.4f", value)
                : Double.isNaN(value) ? "No bang-bang" : String.format(Locale.US, "Bang-bang off below %.0f", value);
        log.append(String.format(Locale.US, "%s: back %s s, over %.0f, wobble %.0f %s%n", name,
                Double.isInfinite(backSec) ? "--" : String.format(Locale.US, "%.2f", backSec), over, wobble,
                good ? "ok" : "X"));
        if (stage == Stage.BANG && Double.isNaN(value)) baselineTime = good ? backSec : Double.POSITIVE_INFINITY;
        if (good && backSec < bestTime) {
            bestTime = backSec;
            bestValue = value;
        }
        badInARow = good ? 0 : (Double.isInfinite(bestTime) ? 0 : badInARow + 1);   // 2 fails after a pass = stop
        trialIndex++;
        boolean stageOver = trialIndex >= tries().length || (stage == Stage.KP && badInARow >= 2);
        if (stageOver) finishStage();
        else beginTrial();
    }

    private void finishStage() {
        if (stage == Stage.KP) {
            if (Double.isInfinite(bestTime)) {
                problems.add("No kP passed (always overshot or wobbled): check for rubbing or a loose belt");
                finishWithProblems();
                return;
            }
            Shooter.kP = bestValue;
            kpRecoverySec = bestTime;
            log.append("-> kP ").append(RobotSettings.trim(bestValue)).append('\n');
            beginStage(Stage.BANG);
            return;
        }
        // Bang-bang only if it beats "no bang-bang" by a real margin.
        boolean useBang = !Double.isNaN(bestValue) && !Double.isInfinite(bestTime)
                && (Double.isNaN(baselineTime) || bestTime < baselineTime - BANG_MIN_GAIN_SEC);
        Shooter.BANG_BANG = useBang;
        if (useBang) {
            Shooter.BANG_BANG_OFF_BELOW = bestValue;
            Shooter.BANG_BANG_ON_BELOW = bestValue + BANG_GAP;
            log.append("-> bang-bang ON, off below ").append(RobotSettings.trim(bestValue)).append('\n');
        } else {
            Shooter.BANG_BANG_OFF_BELOW = oldOff;
            Shooter.BANG_BANG_ON_BELOW = oldOn;
            log.append("-> bang-bang OFF (it did not recover faster)\n");
        }
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        testSpeed = tuneSpeeds[1];
        shooter.setAutoTarget(testSpeed);
        shooter.spinUp();
        phase = Phase.DONE;
        message = "PASS. A = SAVE.  B = throw away.  (Optional: load balls, hold RT, check the spread.)";
    }

    private void finishWithProblems() {
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        restoreValues();
        shooter.stop();
        phase = Phase.DONE;
        message = "FAIL - nothing can be saved. Fix the problem above, then stop and run again. Old numbers are back.";
    }

    // ------------------------------------------------------------------ save / restore
    private void rememberOld() {
        oldKS = Shooter.kS;
        oldKV = Shooter.kF;
        oldKP = Shooter.kP;
        oldKI = Shooter.kI;
        oldKD = Shooter.kD;
        oldBang = Shooter.BANG_BANG;
        oldOn = Shooter.BANG_BANG_ON_BELOW;
        oldOff = Shooter.BANG_BANG_OFF_BELOW;
        oldVolt = Shooter.VOLTAGE_COMPENSATION;
    }

    private void restoreValues() {
        Shooter.kS = oldKS;
        Shooter.kF = oldKV;
        Shooter.kP = oldKP;
        Shooter.kI = oldKI;
        Shooter.kD = oldKD;
        Shooter.BANG_BANG = oldBang;
        Shooter.BANG_BANG_ON_BELOW = oldOn;
        Shooter.BANG_BANG_OFF_BELOW = oldOff;
        Shooter.VOLTAGE_COMPENSATION = oldVolt;
    }

    private void save() {
        if (RobotSettings.save()) {
            message = "SAVED. Every OpMode (TeleOp and autonomous) uses these numbers now.";
            rememberOld();
            phase = Phase.SAVED;
        } else {
            message = "Could not save: " + RobotSettings.problem();
        }
    }

    private void restore(String why) {
        problems.clear();
        restoreValues();
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.stop();
        phase = Phase.READY;
        message = why;
    }

    // ------------------------------------------------------------------ optional: real balls
    private void ballCheck() {
        if (!problems.isEmpty()) return;
        boolean wheelAllowed = phase != Phase.FINE || fineRunning;
        if (wheelAllowed && (gamepad1.right_trigger > 0.5 || gamepad2.right_trigger > 0.5)) {
            shooter.setAutoTarget(testSpeed);
            shooter.start();
        } else {
            shooter.holdFire();
        }
        if (gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5) intake.start();
        else if (gamepad1.left_bumper || gamepad2.left_bumper) intake.stop();
        if (pressBack) ballSpeeds.clear();
        String status = shooter.getShooterStatus();
        if ("Shooting".equals(status) && !"Shooting".equals(lastStatus)) ballSpeeds.add(shooter.getLastSpeed());
        lastStatus = status;
    }

    // ------------------------------------------------------------------ fine tune
    private boolean pressY, pressX, pressUp, pressDown, pressLeft, pressRight, pressBack;

    private void beginFine() {
        problems.clear();   // a failed auto run must not block firing in fine tune
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.setAutoTarget(testSpeed);
        shooter.spinUp();
        fineRunning = true;
        dipStage = 0;
        dipResult = "";
        phase = Phase.FINE;
        message = "FINE TUNE: changes are tried at once. A = save, B = throw away.";
    }

    private void fineStep(boolean save) {
        boolean up = pressUp;
        boolean down = pressDown;
        int dir = (pressRight ? 1 : 0) - (pressLeft ? 1 : 0);
        if (up) fineSelected = (fineSelected + FINE.length - 1) % FINE.length;
        if (down) fineSelected = (fineSelected + 1) % FINE.length;
        RobotSettings.Setting setting = RobotSettings.find("Shooter PIDF", FINE[fineSelected]);
        if (dir != 0 && setting != null) {
            if (setting.kind == RobotSettings.Kind.BOOL) {
                setting.set(dir > 0 ? 1 : 0);
            } else {
                double step = setting.step;
                if (gamepad1.left_bumper || gamepad2.left_bumper) step *= 10;
                if (gamepad1.right_bumper || gamepad2.right_bumper) step /= 10;
                setting.set(setting.get() + dir * step);
            }
            message = setting.label + " = " + setting.text() + "  (not saved yet: A)";
        }
        if (pressX) {
            fineRunning = !fineRunning;
            dipStage = 0;
            shooter.setTuneMode(Shooter.TuneMode.NORMAL);
            if (fineRunning) {
                shooter.setAutoTarget(testSpeed);
                shooter.spinUp();
            } else {
                shooter.stop();
            }
        }
        if (pressY && fineRunning && dipStage == 0) {
            shooter.setTuneMode(Shooter.TuneMode.OPEN_LOOP);
            shooter.setOpenLoopPower(0);
            dipStage = 1;
            dipTimer.reset();
            dipResult = "testing...";
        }
        double err = shooter.getLastSpeed() - testSpeed;
        if (dipStage == 1 && dipTimer.seconds() >= KP_DIP_SEC) {
            shooter.setTuneMode(Shooter.TuneMode.NORMAL);
            dipStage = 2;
            dipTimer.reset();
            dipBandTimer.reset();
            dipOvershoot = 0;
        } else if (dipStage == 2) {
            dipOvershoot = Math.max(dipOvershoot, err);
            if (Math.abs(err) > BACK_BAND) dipBandTimer.reset();
            if (dipBandTimer.seconds() >= BACK_HOLD_SEC) {
                double back = dipTimer.seconds() - BACK_HOLD_SEC;
                dipResult = String.format(Locale.US, "back to speed in %.2f s, overshoot %.0f  %s", back, dipOvershoot,
                        dipOvershoot > MAX_OVERSHOOT ? "- too much: lower kP or raise 'off below'"
                                : back > 0.6 ? "- slow: raise kP or lower 'on below'" : "- good");
                dipStage = 0;
            } else if (dipTimer.seconds() > RESPONSE_LIMIT_SEC) {
                dipResult = "did not get back to speed in 2 s: raise kV or kP";
                dipStage = 0;
            }
        }
        if (dipStage == 0) ballCheck();
        if (save) {
            if (RobotSettings.save()) {
                rememberOld();
                message = "SAVED. Every OpMode uses these numbers now.";
            } else {
                message = "Could not save: " + RobotSettings.problem();
            }
        }
    }

    // ------------------------------------------------------------------ screen
    private void show() {
        // LEDs: RED fail, YELLOW tuning / spinning up, GREEN pass, saved, or wheel at speed in fine tune.
        boolean failed = !problems.isEmpty() || message.startsWith("FAIL");
        boolean tuning = phase == Phase.CHECK || phase == Phase.FEEDFORWARD || phase == Phase.TRIAL_SETTLE
                || phase == Phase.TRIAL_DIP || phase == Phase.TRIAL_RECOVER;
        boolean good = phase == Phase.DONE || phase == Phase.SAVED || phase == Phase.FINE && shooter.isReady();
        leds.show(Leds.pick(failed, good && !tuning, tuning || shooter.isRunning()));
        telemetry.addLine("=== SHOOTER AUTO TUNE ===   B = stop");
        switch (phase) {
            case READY:
                telemetry.addLine("1. No balls in the shooter. Hands clear of the flywheel.");
                telemetry.addLine("2. Press A and wait (about 3-4 minutes). No speed to pick: it tunes at all three.");
                telemetry.addLine("   (Y = skip to FINE TUNE with the saved numbers)");
                telemetry.addData("Tune speeds (low / mid / high)", "%.0f / %.0f / %.0f",
                        tuneSpeeds[0], tuneSpeeds[1], tuneSpeeds[2]);
                if (shooter.getBatteryVoltage() < 12.3) {
                    telemetry.addLine("Battery is low: it still works, but a charged battery gives cleaner results.");
                }
                break;
            case CHECK:
                telemetry.addLine("Step 1/4  Checking the flywheel turns the right way...");
                break;
            case FEEDFORWARD:
                telemetry.addLine(String.format(Locale.US, "Step 2/4  kS + kV: power %.2f (%d of %d)",
                        POWERS[powerIndex], powerIndex + 1, POWERS.length));
                break;
            case TRIAL_SETTLE: case TRIAL_DIP: case TRIAL_RECOVER:
                telemetry.addLine(String.format(Locale.US, "Step %s  try %d of %d  at %.0f ticks/s (%s)",
                        stage == Stage.KP ? "3/4  kP" : "4/4  bang-bang", trialIndex + 1, tries().length,
                        testSpeed, speedIndex == 0 ? "low" : speedIndex == 1 ? "middle" : "high"));
                break;
            case FINE:
                telemetry.addLine("FINE TUNE | D-pad pick/change (LB x10, RB /10) | X wheel on/off | Y ball test");
                telemetry.addLine("RT fire, LT/LB intake | A SAVE | B throw away");
                for (int i = 0; i < FINE.length; i++) {
                    RobotSettings.Setting s = RobotSettings.find("Shooter PIDF", FINE[i]);
                    if (s != null) telemetry.addData((i == fineSelected ? ">> " : "   ") + s.label, s.text());
                }
                RobotSettings.Setting current = RobotSettings.find("Shooter PIDF", FINE[fineSelected]);
                if (current != null) telemetry.addLine(current.help);
                telemetry.addData("Ball test", dipResult.isEmpty() ? "press Y with the wheel running" : dipResult);
                telemetry.addData("Power / control", "%.2f  %s", shooter.getLastPower(),
                        fineRunning ? "running" : "off (X)");
                break;
            default: break;
        }
        if (phase == Phase.DONE || phase == Phase.SAVED) {
            telemetry.addLine(problems.isEmpty() ? "RESULT: PASS" : "RESULT: FAIL");
            for (String p : problems) telemetry.addLine(" x " + p);
            if (problems.isEmpty()) {
                telemetry.addData("kS", "%.3f", Shooter.kS);
                telemetry.addData("kV", "%.6f   (line fit %.3f)", Shooter.kF, fitR2);
                telemetry.addData("kP", "%.4f   (back to speed in %.2f s after a ball)", Shooter.kP, kpRecoverySec);
                telemetry.addData("kI / kD", "0 / 0");
                telemetry.addData("Bang-bang", Shooter.BANG_BANG ? String.format(Locale.US, "ON (%.0f / %.0f)",
                        Shooter.BANG_BANG_ON_BELOW, Shooter.BANG_BANG_OFF_BELOW) : "OFF");
                telemetry.addData("Voltage comp", Shooter.VOLTAGE_COMPENSATION ? "ON" : "OFF");
            }
        }
        if (log.length() > 0) telemetry.addLine(log.toString().trim());
        telemetry.addData("Speed now", "%.0f  (target %.0f)  battery %.1f V", shooter.getLastSpeed(),
                shooter.getTargetLaunchPower(), shooter.getBatteryVoltage());
        if (!ballSpeeds.isEmpty()) {
            double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
            StringBuilder b = new StringBuilder();
            for (double s : ballSpeeds) {
                lo = Math.min(lo, s);
                hi = Math.max(hi, s);
                b.append(String.format(Locale.US, "%.0f ", s));
            }
            telemetry.addLine("Ball speeds at feed (Back clears): " + b);
            telemetry.addLine(String.format(Locale.US, "Spread %.0f ticks/s %s", hi - lo,
                    hi - lo <= 40 ? "- consistent" : "- too wide: raise 'Wait between balls s' or run again"));
        }
        if (!message.isEmpty()) telemetry.addLine(message);
    }

    @Override
    public void stop() {
        shooter.setTuneMode(Shooter.TuneMode.NORMAL);
        shooter.stop();
        intake.stop();
        if (phase != Phase.SAVED) restoreValues();
    }
}
