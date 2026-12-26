package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Launcher flywheel subsystem.
 *
 * Features:
 *  - Software PIDF velocity control (derivative on filtered measurement, no kick on target change)
 *  - Battery voltage compensation of the feedforward term
 *  - One ball at a time: feeding only happens while the flywheel is inside its speed window. The moment a shot
 *    pulls the speed down, the gate closes (windmill braked, transfer stopped) and reopens as soon as the speed
 *    is back, so every ball leaves at the target speed with no extra waiting
 *  - Flywheel-only mode ("Spinning") so TeleOp can keep the wheel at speed between volleys
 *  - Speed presets with a per-preset trim the drivers can change during a match
 *
 * Status values: "Off", "Starting", "Shooting", "Spinning", "Stopping".
 *   Starting = fire requested, waiting for the flywheel (gate closed)
 *   Shooting = fire requested and flywheel in its window (feeding)
 *   Spinning = flywheel held at speed, not feeding (TeleOp only)
 *
 * NOTE: All PID gains and thresholds below are starting points. Tune them on the robot.
 */
public class Shooter {

    // ---------------------- Hardware & Subsystem Dependencies ----------------------
    private DcMotorEx shooter;
    private Intake intake;
    private VoltageSensor voltageSensor;

    // ---------------------- Speed Presets & Limits (ticks/sec) ----------------------
    /** Preset speeds. Editable on the robot (Robot Settings OpMode), so the contents can change at run time. */
    public static final double[] LAUNCHING_POWERS = {1515, 1600, 1700, 1900};
    public static final double MAX_TARGET_VELOCITY = 2400; // set to your motor's real limit
    /** One press of a driver trim button changes the current preset by this much (ticks/sec). */
    public static double TRIM_STEP = 25;
    /**
     * Speed Adjust TeleOps: the trim step sizes the driver can pick from (ticks/sec), smallest first.
     * Edit this list to use other steps. The starting step is the one nearest TRIM_STEP.
     */
    public static final double[] TRIM_STEPS = {2.5, 5, 10, 15, 25};
    private int trimStepIndex = -1;   // -1 = not picked yet: start from the step nearest TRIM_STEP
    /** Driver trim added to each preset; kept per preset so a correction made at one spot is still there later. */
    private final double[] presetTrim = new double[LAUNCHING_POWERS.length];
    private int launchingIndex = 0;
    /**
     * AUTO speed (set by AutoShot from the camera distance). While active it replaces the preset; the driver's
     * trim buttons then move {@link #autoTrim}, one offset that applies at every distance.
     */
    private boolean autoActive = false;
    private double autoBase = 0, autoTrim = 0;
    /** false = hold fire even at speed (AutoShot: not pointed at the basket yet). Always true unless set. */
    private boolean feedPermit = true;
    /** Balls counted as shot: the flywheel speed dropped while the feed was open (see getShotCount). */
    private int shotCount = 0;
    /** Slow average of the flywheel speed while feeding: the level a shot's drop is measured from. */
    private double feedReference = 0;
    private boolean feedReferenceValid = false;

    // ---------------------- Feeding / Readiness Thresholds ----------------------
    private static final double READY_TOLERANCE = 50;      // +/- window for isReady() (display)
    /**
     * Gate always closes (feeding pauses) when speed < target - this. A smaller sudden drop is caught earlier
     * by {@link #SHOT_DROP}. (The older, now hidden autonomous programs count shots with PreloadShotCounter,
     * which expects to see the drop before the gate closes; BioBuzzAuto uses getShotCount() instead.)
     */
    public static double PAUSE_BELOW_TARGET = 100;
    public static double RESUME_BELOW_TARGET = 20;  // gate may reopen when speed >= target - this ...
    public static double RESUME_ABOVE_TARGET = 30;  // ... and speed <= target + this (no over-speed shots)
    public static double PAUSE_ABOVE_TARGET = 150;  // gate closes when speed > target + this (target lowered)
    private static final double MIN_PAUSE_SEC = 0.05;      // minimum time feeding stays paused
    /**
     * Extra wait between balls: after a ball goes through, the feed reopens only once the flywheel has been back
     * at speed for this long (seconds). 0 = reopen the moment the speed is back. Robot Settings > Shooter gate.
     */
    public static double BETWEEN_BALLS_SEC = 0.25;
    /**
     * FIRST BALL FIX. The first ball of a volley only goes once the flywheel has been inside its speed window,
     * without leaving it, for this long (seconds). Without it the first ball went the instant the speed first
     * touched the window on the way up, while the controller was still settling, so it flew differently from
     * balls 2-4 (which already wait {@link #BETWEEN_BALLS_SEC}). Robot Settings > Shooter gate.
     */
    public static double FIRST_BALL_SETTLE_SEC = 0.30;
    /**
     * Extra flywheel speed (ticks/sec) for the FIRST ball of a volley only. 0 = off. If the first ball still lands
     * short of balls 2-4 after the settle time, raise it (+); if it lands long, lower it (-).
     */
    public static double FIRST_BALL_EXTRA_SPEED = 0;
    private final ElapsedTime stableTimer = new ElapsedTime();
    private boolean stableInWindow = false, firstBallPending = true;
    private double betweenBallsOverride = Double.NaN;
    private final ElapsedTime inWindowTimer = new ElapsedTime();
    private boolean wasInWindow = false, afterShot = false;
    /**
     * A ball going through shows as a sudden drop in flywheel speed. While feeding, a drop of at least this many
     * ticks/sec below the steady feeding speed counts as one shot and closes the gate until the speed is back,
     * even when the speed is still above target - PAUSE_BELOW_TARGET. Lower it if balls are not being counted
     * (the autonomous then waits for its "no more balls" timeout); raise it if the gate closes with no ball
     * (speed ripple). The hub reports speed in steps of about 20, so keep it above 40.
     */
    public static double SHOT_DROP = 45;
    private static final double STOPPED_VELOCITY = 20;     // below this the flywheel counts as stopped

    // ---------------------- Voltage Compensation ----------------------
    private static final double REFERENCE_VOLTAGE = 12.0;  // voltage kF was tuned at
    private static final double MIN_VOLTAGE = 9.0;
    private static final double MAX_VOLTAGE = 14.0;
    private static final double VOLTAGE_REFRESH_SEC = 0.25;
    private double cachedVoltage = REFERENCE_VOLTAGE;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private boolean voltageRead = false;

    // ---------------------- Flywheel gains (normalized at 12 V) ----------------------
    // All start at 0: tune them with the "Shooter Tune (EASY + fine tune)" OpMode, which saves them to
    // Robot Settings > Shooter PIDF. The saved values are the ones every OpMode uses (no rebuild needed).
    // Flywheel control as in "PID Control Full Course: Flywheels" (B. Pratt):
    //   power = kS + kV x target + kP x error + kI x sum(error) - kD x d(speed)/dt
    // kS = power that just starts the wheel turning, kV (field name kF) = power per tick/sec.
    public static double kS = 0;
    /** kV: feedforward power per tick/sec of target (called kF in older code). */
    public static double kF = 0;
    public static double kP = 0;
    /** Usually 0 on a flywheel. Only adds up within INTEGRAL_ZONE of the target. */
    public static double kI = 0;
    /** Usually 0 on a flywheel. Acts on the filtered speed, so changing the target gives no kick. */
    public static double kD = 0;

    // ---------------------- Bang-bang ----------------------
    /** Full power while the wheel is more than BANG_BANG_ON_BELOW under target, until within BANG_BANG_OFF_BELOW. */
    public static boolean BANG_BANG = true;
    public static double BANG_BANG_ON_BELOW = 350;
    public static double BANG_BANG_OFF_BELOW = 200;

    /** Scale the power by 12 V / battery so a low battery shoots the same. */
    public static boolean VOLTAGE_COMPENSATION = true;

    /**
     * Tuning only: NORMAL = full controller, KS_ONLY = power is just kS, FEEDFORWARD_ONLY = kS + kV, no feedback,
     * OPEN_LOOP = exactly {@link #setOpenLoopPower} (no feedforward, no voltage scaling).
     */
    public enum TuneMode { NORMAL, KS_ONLY, FEEDFORWARD_ONLY, OPEN_LOOP }
    private TuneMode tuneMode = TuneMode.NORMAL;
    private double openLoopPower = 0;

    /** Tuning only (TuneMode.OPEN_LOOP): this exact motor power, no feedforward, no voltage scaling. */
    public void setOpenLoopPower(double power) { openLoopPower = Math.max(0, Math.min(1, power)); }

    /** Tuning OpModes only. Every other OpMode leaves this at NORMAL. */
    public void setTuneMode(TuneMode mode) {
        tuneMode = mode == null ? TuneMode.NORMAL : mode;
        resetPID();
    }

    private static final double FILTER_SECONDS = 0.035;          // speed filter time constant
    private static final double INTEGRAL_ZONE = 150;             // ticks/sec: kI only adds up this close
    private static final double MAX_INTEGRAL_POWER = 0.15;
    private static final double MAX_FEEDBACK_POWER = 0.25;       // most that kP + kI + kD can add or take away

    private boolean boosting;
    private double integralSum = 0;
    private double filteredVelocity = 0;
    private double lastFilteredVelocity = 0;
    private double lastPower = 0;
    private final ElapsedTime pidTimer = new ElapsedTime();
    private boolean pidInitialized = false;
    /** Flywheel speed sampled once per update(); everything inside one loop uses this same reading. */
    private double velocity = 0;

    // ---------------------- Status ----------------------
    private static final String OFF = "Off", STARTING = "Starting", SHOOTING = "Shooting",
            SPINNING = "Spinning", STOPPING = "Stopping";
    private String shooterStatus = OFF;
    private final ElapsedTime pauseTimer = new ElapsedTime();
    /** true = feed whenever the flywheel is in its window; false = flywheel only. */
    private boolean feedRequested = false;

    // ---------------------- Feed sequence (see advanceFeed) ----------------------
    /** NONE = shooter is not driving the intake; HOLD = gate closed, waiting for flywheel speed. */
    private enum FeedStage { NONE, HOLD, FEED }
    private FeedStage feedStage = FeedStage.NONE;
    private final FeedRecovery recovery = new FeedRecovery();
    private final ElapsedTime recoveryClock = new ElapsedTime();
    private double predictiveDuty;
    public double getPredictiveDuty() { return predictiveDuty; }
    /** Feeder-to-exit latency decreases while the first ball is in transit. */
    public double getRemainingReleaseDelaySec() {
        return recovery.remainingReleaseSec(feedStage == FeedStage.FEED
                ? recoveryClock.seconds() : Double.NaN, ControlExperiments.RELEASE_DELAY_SEC);
    }
    public boolean isBoosting() { return boosting; }
    private boolean driverIntakeWasOn = false; // roller state to restore when feeding ends
    private double gateTarget = 0;             // target the gate was last judged against

    // =====================================================================
    // Initialization
    // =====================================================================

    /**
     * Initializes flywheel motor and voltage sensor from the hardware map.
     */
    public void init(HardwareMap hwMap, Intake intake) {
        RobotSettings.ensureLoaded();
        BulkReads.enable(hwMap);
        this.intake = intake;

        shooter = hwMap.get(DcMotorEx.class, "shooter"); // throws if misconfigured (intended)
        shooter.setDirection(MotorDirections.shooter());
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT: a flywheel should coast, not be braked. Braking wastes the stored speed and makes the next
        // spin-up start from zero.
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = null;
        for (VoltageSensor sensor : hwMap.voltageSensor) {
            voltageSensor = sensor;
            break;
        }
        voltageRead = false;

        shooterStatus = OFF;
        feedRequested = false;
        feedStage = FeedStage.NONE;
        autoActive = false;
        feedPermit = true;
        resetPID();
    }

    // =====================================================================
    // Public control API
    // =====================================================================

    /**
     * FIRE: spools the flywheel up to the active target and feeds whenever it is inside its speed window.
     * Safe to call every loop (holding a trigger): it does nothing if firing is already requested.
     * Does nothing if the target is 0. Safe to call while "Stopping".
     */
    public void start() {
        if (getTargetLaunchPower() <= 0) {
            shooterStatus = OFF;
            return;
        }
        if (feedRequested && (STARTING.equals(shooterStatus) || SHOOTING.equals(shooterStatus))) return;
        feedRequested = true;
        firstBallPending = true;   // the first ball of this volley waits for a settled flywheel
        resetStability();
        afterShot = false;   // the first ball of a volley does not wait
        if (SPINNING.equals(shooterStatus) || STARTING.equals(shooterStatus) || SHOOTING.equals(shooterStatus)) {
            // Flywheel already running: keep its PID state, the gate opens as soon as the speed is in the window.
            shooterStatus = STARTING;
            return;
        }
        shooterStatus = STARTING;
        pauseTimer.reset();
        resetPID();
        feedStage = FeedStage.NONE;
    }

    /**
     * FLYWHEEL ONLY: brings the flywheel to the target speed and keeps it there without feeding. Use it to be
     * ready before reaching the shooting spot. If the shooter is firing, this stops the feeding and keeps the
     * flywheel running.
     */
    public void spinUp() {
        if (getTargetLaunchPower() <= 0) return;
        if (OFF.equals(shooterStatus) || STOPPING.equals(shooterStatus)) {
            pauseTimer.reset();
            resetPID();
            resetStability();
            feedRequested = false;
            feedStage = FeedStage.NONE;
            shooterStatus = SPINNING;
        } else {
            holdFire();
        }
    }

    /**
     * Stops feeding but keeps the flywheel at speed ("Spinning"), ready for the next volley. Does nothing unless
     * the shooter is firing. The intake goes back to what the driver had before the volley (running or stopped).
     */
    public void holdFire() {
        if (!feedRequested) return;
        feedRequested = false;
        firstBallPending = true;
        if (STARTING.equals(shooterStatus) || SHOOTING.equals(shooterStatus)) {
            releaseIntake();
            shooterStatus = SPINNING;
        }
    }

    /**
     * Begins shutdown: feeding stops immediately; the flywheel is cut to 0 power and coasts, and status becomes
     * "Off" once it has slowed down.
     */
    public void stop() {
        if (!OFF.equals(shooterStatus)) {
            shooterStatus = STOPPING;
        }
        feedRequested = false;
        releaseIntake();
        if (shooter != null) {
            shooter.setPower(0);
        }
        lastPower = 0;
        resetPID();
    }

    /**
     * Raises the trim (ticks/sec). In manual mode it changes the current preset and stays with that preset;
     * in AUTO speed mode it changes the one auto trim that is added at every distance.
     */
    public void increaseTargetSpeed(double delta) {
        double wanted = Math.max(0, Math.min(MAX_TARGET_VELOCITY, getTargetLaunchPower() + delta));
        if (autoActive) autoTrim = wanted - autoBase;
        else presetTrim[launchingIndex] = wanted - LAUNCHING_POWERS[launchingIndex];
    }

    /** Lowers the trim of the current preset (ticks/sec). The trim stays with that preset. */
    public void decreaseTargetSpeed(double delta) {
        increaseTargetSpeed(-delta);
    }

    /** The trim step picked with {@link #biggerTrimStep()} / {@link #smallerTrimStep()} (ticks/sec). */
    public double getTrimStep() {
        if (trimStepIndex < 0) {
            trimStepIndex = 0;
            for (int i = 1; i < TRIM_STEPS.length; i++) {
                if (Math.abs(TRIM_STEPS[i] - TRIM_STEP) < Math.abs(TRIM_STEPS[trimStepIndex] - TRIM_STEP)) trimStepIndex = i;
            }
        }
        return TRIM_STEPS[trimStepIndex];
    }

    /** Next bigger trim step (stops at the biggest). */
    public void biggerTrimStep() {
        getTrimStep();
        trimStepIndex = Math.min(TRIM_STEPS.length - 1, trimStepIndex + 1);
    }

    /** Next smaller trim step (stops at the smallest). */
    public void smallerTrimStep() {
        getTrimStep();
        trimStepIndex = Math.max(0, trimStepIndex - 1);
    }

    /** The picked trim step for telemetry, e.g. "2.5" or "10". */
    public String getTrimStepText() {
        double step = getTrimStep();
        return step == Math.rint(step) ? String.format(java.util.Locale.US, "%.0f", step)
                : String.format(java.util.Locale.US, "%.1f", step);
    }

    /** Removes the driver trim from the current preset. */
    public void resetTrim() {
        if (autoActive) autoTrim = 0;
        else presetTrim[launchingIndex] = 0;
    }

    /**
     * AUTO speed: use this flywheel speed (from the distance table) instead of the preset. The driver's auto
     * trim is added on top. Stays active until {@link #clearAutoTarget()} or a preset button is pressed.
     */
    public void setAutoTarget(double ticksPerSec) {
        if (Double.isNaN(ticksPerSec) || ticksPerSec <= 0) return;
        autoBase = Math.min(MAX_TARGET_VELOCITY, ticksPerSec);
        autoActive = true;
    }

    /** Per-OpMode recovery wait; leaves Robot Settings and other shooter instances unchanged. */
    public void setMinimumBetweenBallsSeconds(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0) throw new IllegalArgumentException("Invalid between-ball delay");
        betweenBallsOverride = seconds;
    }

    /** Back to the manual presets. */
    public void clearAutoTarget() {
        autoActive = false;
    }

    /** @return true while the speed comes from the distance table rather than a preset. */
    public boolean isAutoTarget() {
        return autoActive;
    }

    /** @return the table speed last given to {@link #setAutoTarget} (without the driver trim). */
    public double getAutoBaseSpeed() {
        return autoBase;
    }

    /**
     * Extra condition for feeding, on top of flywheel speed. false = keep the gate closed (for example: not
     * pointed at the basket yet). The flywheel keeps running. Defaults to true; autonomous never changes it.
     */
    public void setFeedPermit(boolean permit) {
        feedPermit = permit;
    }

    /**
     * Next preset (1500 -> 1600 -> 1700 -> 1900 -> 1500 ticks/sec, each plus its own trim).
     */
    public void switchSpeed() {
        if (autoActive) { autoActive = false; return; }   // first press: leave AUTO speed, keep the current preset
        launchingIndex = (launchingIndex + 1) % LAUNCHING_POWERS.length;
    }

    /** Previous preset. */
    public void previousSpeed() {
        if (autoActive) { autoActive = false; return; }   // first press: leave AUTO speed, keep the current preset
        launchingIndex = (launchingIndex + LAUNCHING_POWERS.length - 1) % LAUNCHING_POWERS.length;
    }

    // =====================================================================
    // Getters
    // =====================================================================

    /**
     * Fresh flywheel speed straight from the motor. Autonomous shot counting relies on this being a new reading.
     * For display and anything inside the control loop prefer {@link #getLastSpeed()}, which costs no hub read.
     */
    public double getCurrentSpeed() {
        return shooter != null ? shooter.getVelocity() : 0;
    }

    /** Flywheel speed as sampled by the most recent update() (no extra hub read). */
    public double getLastSpeed() {
        return velocity;
    }

    public double getTargetLaunchPower() {
        double target = autoActive ? autoBase + autoTrim
                : LAUNCHING_POWERS[launchingIndex] + presetTrim[launchingIndex];
        return Math.max(0, Math.min(MAX_TARGET_VELOCITY, target));
    }

    /**
     * The speed the controller and the feed gate actually use: the driver's target, plus
     * {@link #FIRST_BALL_EXTRA_SPEED} while the first ball of a volley is still waiting to go.
     */
    private double controlTarget() {
        double t = getTargetLaunchPower();
        if (t > 0 && feedRequested && firstBallPending && FIRST_BALL_EXTRA_SPEED != 0) {
            t = Math.max(0, Math.min(MAX_TARGET_VELOCITY, t + FIRST_BALL_EXTRA_SPEED));
        }
        return t;
    }

    /** true while the next ball is the first of a volley (it waits for {@link #FIRST_BALL_SETTLE_SEC}). */
    public boolean isFirstBallPending() { return firstBallPending; }

    /** Seconds the flywheel has stayed inside its feed window without leaving it (0 when outside). */
    public double getStableSeconds() { return stableInWindow ? stableTimer.seconds() : 0; }


    public String getShooterStatus() {
        return shooterStatus;
    }

    public int getLaunchingIndex() {
        return launchingIndex;
    }

    public int getPresetCount() {
        return LAUNCHING_POWERS.length;
    }

    /** Untrimmed speed of the current preset. */
    public double getPresetSpeed() {
        return LAUNCHING_POWERS[launchingIndex];
    }

    /** Driver trim in effect (ticks/sec, may be negative): the preset's trim, or the auto trim in AUTO speed. */
    public double getPresetTrim() {
        return getTargetLaunchPower() - (autoActive ? autoBase : LAUNCHING_POWERS[launchingIndex]);
    }

    /** One line for the driver: "2/4  1600 +25 = 1625", or "AUTO  1640 +25 = 1665" in AUTO speed. */
    public String getPresetText() {
        if (autoActive) {
            return String.format(java.util.Locale.US, "AUTO  %.0f %+.1f = %.1f", autoBase, getPresetTrim(),
                    getTargetLaunchPower());
        }
        return String.format(java.util.Locale.US, "%d/%d  %.0f %+.1f = %.1f", launchingIndex + 1,
                LAUNCHING_POWERS.length, getPresetSpeed(), getPresetTrim(), getTargetLaunchPower());
    }

    public double getLastPower() {
        return lastPower;
    }

    /** @return true while firing is requested (feeding whenever the flywheel is in its window). */
    public boolean isFiring() {
        return feedRequested && (STARTING.equals(shooterStatus) || SHOOTING.equals(shooterStatus));
    }

    /** @return true while the flywheel is being driven (Starting, Shooting or Spinning). */
    public boolean isRunning() {
        return STARTING.equals(shooterStatus) || SHOOTING.equals(shooterStatus) || SPINNING.equals(shooterStatus);
    }

    /**
     * @return Battery voltage (cached, clamped to a sane range). Falls back to the
     *         reference voltage if no sensor is available.
     */
    public double getBatteryVoltage() {
        if (voltageSensor == null) {
            return REFERENCE_VOLTAGE;
        }
        if (!voltageRead || voltageTimer.seconds() >= VOLTAGE_REFRESH_SEC) {
            double v = voltageSensor.getVoltage();
            if (!Double.isNaN(v) && v > 0) {
                cachedVoltage = Math.max(MIN_VOLTAGE, Math.min(MAX_VOLTAGE, v));
            }
            voltageRead = true;
            voltageTimer.reset();
        }
        return cachedVoltage;
    }

    /**
     * Two-sided check: speed within +/- READY_TOLERANCE of target, using the speed from the last update().
     * Intended for telemetry/driver display; feeding uses the hysteresis window instead.
     */
    public boolean isReady() {
        double target = getTargetLaunchPower();
        return isRunning() && !boosting && target > 0 && Math.abs(velocity - target) <= READY_TOLERANCE;
    }

    /**
     * Adds tuning telemetry. Caller is responsible for telemetry.update().
     */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter status", shooterStatus);
        telemetry.addData("Preset", getPresetText());
        telemetry.addData("Target (t/s)", "%.0f", getTargetLaunchPower());
        telemetry.addData("Velocity (t/s)", "%.0f", velocity);
        telemetry.addData("Power", "%.3f", lastPower);
        if (isUntuned()) telemetry.addLine("Shooter NOT TUNED: fire feeds right away (run Shooter Tune)");
        telemetry.addData("Flywheel control", boosting ? "Bang-bang (full power)"
                : VOLTAGE_COMPENSATION ? "PIDF + voltage comp" : "PIDF");
        telemetry.addData("Battery (V)", "%.2f", getBatteryVoltage());
        telemetry.addData("Ready (+/-50)", isReady());
        telemetry.addData("Feed step", feedStage.name());
    }

    // =====================================================================
    // Main update loop - call every loop iteration
    // =====================================================================

    /** Continue the existing velocity PIDF without feeding. Call start() before using this.
     * Used by delayed autonomous: spin up while all three Intake outputs stay stopped. */
    public void updateSpinupOnly() {
        if (intake != null) intake.stop();
        if (intake != null) intake.update();
        recovery.clear();
        feedStage = FeedStage.NONE;   // the intake was just stopped; the next update() starts the sequence again
        velocity = getCurrentSpeed();
        if (isRunning()) {
            if (getTargetLaunchPower() <= 0) stop();
            else {
                if (intake != null) intake.setBatteryVoltage(getBatteryVoltage());
                updatePIDF();
                trackStability();
                shooterStatus = STARTING;
            }
        } else {
            idle();
        }
    }

    public void update() {
        if (intake != null) intake.update();
        velocity = getCurrentSpeed();   // the only flywheel speed read this loop
        if (!isRunning()) {
            idle();
            return;
        }
        if (getTargetLaunchPower() <= 0) {
            stop(); // target dropped to 0: wind down
            return;
        }
        if (intake != null) intake.setBatteryVoltage(getBatteryVoltage());
        updatePIDF();
        trackStability();
        if (feedRequested) {
            handleAutoShooting();
        } else {
            // Flywheel only. The driver owns the intake.
            shooterStatus = SPINNING;
        }
    }

    // =====================================================================
    // Internals
    // =====================================================================

    /** Restarts the stability clock every loop the speed is outside the feed window. */
    private void trackStability() {
        double t = controlTarget();
        boolean in = velocity >= t - RESUME_BELOW_TARGET && velocity <= t + RESUME_ABOVE_TARGET;
        if (!in) stableTimer.reset();
        stableInWindow = in;
    }

    /** "Off" and "Stopping": no power; Stopping becomes Off once the wheel has coasted down. */
    private void idle() {
        boosting = false;
        resetStability();
        if (shooter != null) {
            shooter.setPower(0);
        }
        lastPower = 0;
        if (STOPPING.equals(shooterStatus) && velocity < STOPPED_VELOCITY) {
            shooterStatus = OFF;
        }
    }

    private void resetStability() {
        stableInWindow = false;
        stableTimer.reset();
    }

    /** Clears the integral term (tuning: call after changing gains so old windup does not carry over). */
    public void resetIntegral() {
        integralSum = 0;
    }

    private void resetPID() {
        recovery.clear();
        predictiveDuty = 0;
        integralSum = 0;
        pidTimer.reset();
        pidInitialized = false;
    }

    /**
     * Bang-bang far below target, then PIDF: kS + kV x target (feedforward) plus kP, kI, kD on the filtered speed,
     * all scaled by 12 V / battery when VOLTAGE_COMPENSATION is on. kD acts on the speed, not the error, so a
     * target change gives no kick.
     */
    private void updatePIDF() {
        predictiveDuty = 0;
        double target = controlTarget();
        double measuredDt = pidTimer.seconds();
        pidTimer.reset();

        if (!Double.isFinite(velocity)) {
            boosting = false;
            pidInitialized = false;
            applyPower(0);
            return;
        }
        if (tuneMode == TuneMode.OPEN_LOOP) {
            boosting = false;
            filteredVelocity = lastFilteredVelocity = velocity;
            pidInitialized = true;
            applyPower(openLoopPower);
            return;
        }

        boolean fresh = !pidInitialized || measuredDt <= 0.00001 || measuredDt > 0.25;
        double dt = fresh ? 0 : measuredDt;
        if (fresh) {
            filteredVelocity = lastFilteredVelocity = velocity;
            integralSum = 0;
            pidInitialized = true;
        } else {
            filteredVelocity += -Math.expm1(-dt / FILTER_SECONDS) * (velocity - filteredVelocity);
        }

        // Bang-bang: full power far below target, back to PIDF once close (hysteresis between the two numbers).
        double offBelow = Math.min(BANG_BANG_OFF_BELOW, BANG_BANG_ON_BELOW);
        boosting = BANG_BANG && tuneMode == TuneMode.NORMAL
                && target - velocity > (boosting ? offBelow : BANG_BANG_ON_BELOW);
        if (boosting) {
            integralSum = 0;
            lastFilteredVelocity = filteredVelocity;
            applyPower(1);
            return;
        }

        // The simulator's default flywheel is a zero-friction, 2,800 ticks/sec model.
        boolean simulated = InSimulator.YES && tuneMode == TuneMode.NORMAL;
        double staticDuty = simulated ? 0 : kS;
        double speedGain = simulated ? 1.0 / 2800.0 : kF;
        double proportionalGain = simulated ? .001 : kP;
        double integralGain = simulated ? 0 : kI;
        double derivativeGain = simulated ? 0 : kD;

        double duty = staticDuty;
        if (tuneMode != TuneMode.KS_ONLY) duty += speedGain * target;
        if (tuneMode == TuneMode.NORMAL) {
            double error = target - filteredVelocity;
            if (!fresh && Math.abs(error) < INTEGRAL_ZONE) integralSum += error * dt;
            if (integralGain > 0) {
                double limit = MAX_INTEGRAL_POWER / integralGain;
                integralSum = Math.max(-limit, Math.min(limit, integralSum));
            } else {
                integralSum = 0;
            }
            double acceleration = fresh ? 0 : (filteredVelocity - lastFilteredVelocity) / dt;
            double feedback = proportionalGain * error + integralGain * integralSum - derivativeGain * acceleration;
            duty += Math.max(-MAX_FEEDBACK_POWER, Math.min(MAX_FEEDBACK_POWER, feedback));
            if (ControlExperiments.PREDICTIVE_RECOVERY && !isUntuned() && feedPermit && feedRequested
                    && feedStage == FeedStage.FEED && !fresh) {
                predictiveDuty = recovery.extraDuty(recoveryClock.seconds(), ControlExperiments.RECOVERY_CONTACT_SEC,
                        ControlExperiments.RECOVERY_EXTRA_DUTY, target - velocity, RESUME_ABOVE_TARGET);
                duty += predictiveDuty;
            }
        }
        lastFilteredVelocity = filteredVelocity;
        applyPower(duty * (VOLTAGE_COMPENSATION ? REFERENCE_VOLTAGE / getBatteryVoltage() : 1));
    }

    private void applyPower(double duty) {
        lastPower = Math.max(0, Math.min(1, duty));
        if (shooter != null) shooter.setPower(lastPower);
    }

    /**
     * Speed gate with hysteresis, then the feed sequence:
     *  - "Starting": the gate opens once the minimum pause has passed and the speed is inside
     *                [target - RESUME_BELOW_TARGET, target + RESUME_ABOVE_TARGET].
     *  - "Shooting": the gate closes when speed < target - PAUSE_BELOW_TARGET (a ball just went through, or the
     *                battery sagged), speed > target + PAUSE_ABOVE_TARGET, or the driver changed the target and the
     *                speed is not inside the new window yet.
     */
    /**
     * Why balls are not feeding right now while fire is held ("" when feeding or not firing). For the Driver Station.
     */
    public String feedWaitReason() {
        if (!feedRequested || feedStage == FeedStage.FEED) return "";
        if (!feedPermit) return "AIM (turret or camera not on target; see Fire only when aimed / Aim gate)";
        if (isUntuned()) return "";
        double target = controlTarget();
        if (boosting) return String.format(java.util.Locale.US, "flywheel spinning up (%.0f of %.0f)", velocity, target);
        if (velocity < target - RESUME_BELOW_TARGET) {
            return String.format(java.util.Locale.US, "flywheel too SLOW: %.0f, needs %.0f+ (tune the shooter)",
                    velocity, target - RESUME_BELOW_TARGET);
        }
        if (velocity > target + RESUME_ABOVE_TARGET) {
            return String.format(java.util.Locale.US, "flywheel too FAST: %.0f, needs under %.0f", velocity,
                    target + RESUME_ABOVE_TARGET);
        }
        return "speed settling (a moment)";
    }

    /** True when no flywheel gains are set (all 0): the speed cannot be held, so the speed gate is skipped. */
    public static boolean isUntuned() { return kS == 0 && kF == 0 && kP == 0 && kI == 0 && kD == 0; }

    private void handleAutoShooting() {
        double target = controlTarget();
        double speed = velocity;

        if (isUntuned()) {
            // No PID values yet: holding fire feeds straight away (no speed window), still respecting the aim gates.
            shooterStatus = feedPermit ? SHOOTING : STARTING;
            gateTarget = target;
            advanceFeed(feedPermit);
            return;
        }

        boolean inWindow = speed >= target - RESUME_BELOW_TARGET && speed <= target + RESUME_ABOVE_TARGET;
        // A changed target (preset or trim) must be re-earned: never feed at the old speed.
        boolean targetMoved = target != gateTarget && !inWindow;
        gateTarget = target;

        if (SHOOTING.equals(shooterStatus)) {
            // A speed drop while the feed is open is a ball going through the flywheel: count it and close the
            // gate so the next ball waits for the speed to come back.
            boolean shot = false;
            if (feedStage == FeedStage.FEED) {
                if (!feedReferenceValid) {
                    feedReference = speed;
                    feedReferenceValid = true;
                }
                shot = speed <= feedReference - SHOT_DROP || speed < target - PAUSE_BELOW_TARGET;
                if (shot) {
                    shotCount++;
                    firstBallPending = false;
                }
                else feedReference += 0.15 * (speed - feedReference);
            } else {
                feedReferenceValid = false;
            }
            if (shot || !feedPermit || speed < target - PAUSE_BELOW_TARGET || speed > target + PAUSE_ABOVE_TARGET
                    || targetMoved) {
                // Whatever closed the gate, the next ball waits for the speed to be back and settled: a counted load
                // drop can stay inside the window, so restart the wait now instead of reusing an old timer.
                afterShot = true;
                inWindowTimer.reset();
                shooterStatus = STARTING;
                pauseTimer.reset();
                feedReferenceValid = false;
            }
        } else {
            feedReferenceValid = false;
            shooterStatus = STARTING;
            if (inWindow && !wasInWindow) inWindowTimer.reset();
            // Between balls, the speed must have been back for BETWEEN_BALLS_SEC before the next ball goes.
            double recoveryWait = Double.isNaN(betweenBallsOverride) ? BETWEEN_BALLS_SEC : betweenBallsOverride;
            boolean settled = afterShot ? inWindowTimer.seconds() >= recoveryWait
                    : !firstBallPending || (stableInWindow && stableTimer.seconds() >= FIRST_BALL_SETTLE_SEC);
            if (feedPermit && pauseTimer.seconds() >= MIN_PAUSE_SEC && inWindow && settled) {
                shooterStatus = SHOOTING;
                afterShot = false;
            }
        }
        wasInWindow = inWindow;
        advanceFeed(SHOOTING.equals(shooterStatus) && feedPermit);
    }

    /**
     * Feed sequence, called every loop while firing is requested. {@code gateOpen} is true while the flywheel is
     * inside its speed window.
     *  HOLD - gate closed: windmill and transfer stopped. Nothing can reach the flywheel.
     *  FEED - gate open: windmill at 100%, roller and transfer on. The moment the flywheel speed drops (a ball
     *         went through) the gate closes again: back to HOLD until the speed has recovered.
     */
    private void advanceFeed(boolean gateOpen) {
        if (intake == null) return;

        if (feedStage == FeedStage.NONE) {
            // Taking the intake over from the driver: remember whether it was running so it can be restored.
            driverIntakeWasOn = intake.isRollerIn();
            closeGate();
        }

        switch (feedStage) {
            case HOLD:
                if (!intake.isHoldingFeed()) intake.holdFeed();   // re-assert if a driver command changed it
                if (gateOpen) openGate();
                break;
            case FEED:
                if (!gateOpen) {
                    closeGate();
                } else {
                    intake.start();
                    intake.startWindmill();
                }
                break;
            default:
                break;
        }
    }

    private void closeGate() {
        recovery.clear();
        feedStage = FeedStage.HOLD;
        intake.holdFeed();
    }

    private void openGate() {
        recovery.open(recoveryClock.seconds());
        feedStage = FeedStage.FEED;
        intake.resumeWindmill();
        intake.start();
    }

    /**
     * Hands the intake back when feeding ends: if the driver had the intake running before the volley it goes
     * back to intaking (roller in, windmill gate, gentle transfer); otherwise everything stops.
     */
    private void releaseIntake() {
        recovery.clear();
        if (intake != null && feedStage != FeedStage.NONE) {
            intake.stop();
            if (driverIntakeWasOn) intake.start();
        }
        feedStage = FeedStage.NONE;
    }

    /**
     * Estimated number of balls shot since the last {@link #resetShotCount()}: one per flywheel speed drop while
     * feeding (see {@link #SHOT_DROP}). It is an estimate (no ball sensor): a ball that barely slows the flywheel
     * is not counted.
     */
    public int getShotCount() {
        return shotCount;
    }

    public void resetShotCount() {
        shotCount = 0;
    }

    /** @return the current step of the feed sequence, for telemetry. */
    public String getFeedStage() {
        return feedStage.name();
    }
}
