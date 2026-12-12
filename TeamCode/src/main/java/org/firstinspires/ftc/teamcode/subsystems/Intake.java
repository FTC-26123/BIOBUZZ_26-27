package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Subsystem controlling the intake roller motor, the windmill feeder servo, and the transfer motor.
 *
 * <p>INTAKING (driver intake on, not shooting): roller in, transfer running with it, and the windmill turning
 * BACKWARDS at {@link #WINDMILL_INTAKE_REVERSE_POWER} (80%) so balls are held back from the shooter until it fires.
 * Turning the intake off stops all three.
 *
 * <p>WINDMILL: a continuous-rotation SERVO (CRServo) named "windmill". Feeding = 100% forward, eject = 100%
 * backward, intaking = 80% backward, otherwise stopped.
 *
 * <p>TRANSFER: closed-loop velocity while feeding or ejecting (soft start + overcurrent protection); gentle
 * open-loop power while only intaking. It brakes at zero power. Every stop path goes through {@link #stopTransfer()}.
 *
 * <p>Shooting (driven by {@link Shooter}): {@link #resumeWindmill()} + {@link #start()} feed a ball; between shots,
 * while the flywheel recovers, {@link #holdFeed()} stops the windmill and transfer so the next ball waits.
 */
public class Intake {

    // ---------------------- Hardware ----------------------
    private DcMotor intake;
    /** The windmill CRServo (a DC motor only in the simulator, which has no servo named "windmill"). */
    private DcMotorSimple windmill;
    private DcMotorEx transfer;

    // ---------------------- Roller ----------------------
    public static final double INTAKE_POWER = 0.80;
    public static final double INTAKE_IN = -INTAKE_POWER;
    public static final double INTAKE_OUT = INTAKE_POWER;

    // ---------------------- Shared speed units ----------------------
    /** Encoder ticks per motor-shaft revolution for a goBILDA 6000 RPM (1:1) motor. */
    public static final double MOTOR_TICKS_PER_REV = 28.0;
    /** Default feed speed for the transfer, motor RPM. */
    public static final double FEED_RPM = 2000.0;
    /** {@link #FEED_RPM} in ticks/sec: 2000 * 28 / 60 = 933.3. */
    public static final double FEED_TICKS_PER_SEC = FEED_RPM * MOTOR_TICKS_PER_REV / 60.0;

    // ---------------------- Windmill (continuous-rotation servo) ----------------------
    /** Hardware config name of the windmill CRServo. */
    public static final String WINDMILL_NAME = "windmill";
    /** Feed power: 100%. Eject uses the same power backwards. */
    public static final double WINDMILL_FEED_POWER = 1.0;
    /** While intaking (not shooting) the windmill runs BACKWARDS at this power (0..1). Robot Settings > Intake. */
    public static double WINDMILL_INTAKE_REVERSE_POWER = 0.8;

    // Kept so older references still compile (ticks/sec).
    public static final double WINDMILL_VELOCITY = FEED_TICKS_PER_SEC;
    public static final double WINDMILL_IN = WINDMILL_VELOCITY;
    public static final double WINDMILL_OUT = -WINDMILL_VELOCITY;

    // ---------------------- Transfer ----------------------
    /** Signed velocity (ticks/sec) that moves elements INWARD (toward the shooter). */
    public static final double TRANSFER_VELOCITY = -6000.0 * MOTOR_TICKS_PER_REV / 60.0;   // 100%: full motor speed
    /** Kept so older references still compile; a velocity in ticks/sec. Prefer {@link #TRANSFER_VELOCITY}. */
    public static final double TRANSFER_POWER = TRANSFER_VELOCITY;
    /** Kept so older references still compile; prefer {@link #TRANSFER_VELOCITY}. */
    public static final double TRANSFER_SERVO_POWER = TRANSFER_POWER;
    /** Upper limit for transfer speeds, ticks/sec (goBILDA 6000 RPM free speed). */
    private static final double TRANSFER_MAX_VELOCITY = 6000.0 * MOTOR_TICKS_PER_REV / 60.0;
    /**
     * Open-loop power (0..1) for the transfer while intaking with the windmill not feeding. Raise it if balls do
     * not climb the transfer; set 0 to keep the transfer off while intaking.
     */
    public static double TRANSFER_INTAKE_POWER = 1.0;
    /** Soft start for the transfer velocity (ticks/sec per second) and its starting fraction. */
    public static final double TRANSFER_RAMP_TICKS_PER_SEC2 = 6000;
    public static final double TRANSFER_START_FRACTION = 0.40;
    /**
     * Motor protection: if the transfer draws more than this many amps for {@link #TRANSFER_OVERCURRENT_DELAY_SEC}
     * while feeding or ejecting, it stops for {@link #TRANSFER_COOLDOWN_SEC}, then soft-starts again. 0 = off.
     */
    public static double TRANSFER_CURRENT_LIMIT_AMPS = 6.0;
    public static final double TRANSFER_OVERCURRENT_DELAY_SEC = 0.25;
    public static final double TRANSFER_COOLDOWN_SEC = 0.40;
    /**
     * Transfer power (0..1, open loop) while the gate is closed between shots. 0 = stopped. A small value keeps the
     * next ball pressed against the windmill for a quicker follow-up shot.
     */
    public static double TRANSFER_HOLD_POWER = 0.0;
    /** Motor currents are read this often (each read costs a hub round trip). */
    private static final double CURRENT_READ_SEC = 0.05;

    // ---------------------- Live settings (the tuning TeleOp changes these) ----------------------
    private double intakePower = INTAKE_POWER;
    private double transferFeedVelocity = TRANSFER_VELOCITY;
    private double transferIntakePower = TRANSFER_INTAKE_POWER;

    // ---------------------- State ----------------------
    private enum WindmillState { OFF, FEED, EJECT, HOLD, INTAKE }
    private enum TransferState { STOPPED, GENTLE, FEED, REVERSE }
    private WindmillState windmillState = WindmillState.OFF;
    private TransferState transferState = TransferState.STOPPED;
    private boolean rollerIn = false;
    private boolean transferOpenLoop = false;
    private double windmillPower = 0;
    private double transferTarget = 0, transferCommand = 0;
    private double overCurrentSeconds = 0, cooldownRemaining = 0, sinceCurrentRead = 0;
    private double transferAmps = 0, transferPeakAmps = 0;
    private long lastUpdateNanos = 0;
    private String intakeStatus = "Off";

    /** Re-reads the intake settings that are copied into this object (after they were changed). */
    public void applySettings() {
        transferIntakePower = TRANSFER_INTAKE_POWER;
        if (windmill != null) windmill.setDirection(windmillDirection());
        if (intake != null) intake.setDirection(MotorDirections.intake());
        if (transfer != null) transfer.setDirection(MotorDirections.transfer());
    }

    /** Direction of the windmill (Robot Settings > Motor directions). */
    public static DcMotorSimple.Direction windmillDirection() { return MotorDirections.windmill(); }

    /**
     * Finds the windmill CRServo. The simulator only has a DC motor named "windmill"; that is used as a
     * fallback so simulated runs still work (set open loop, coasting).
     */
    public static DcMotorSimple findWindmill(HardwareMap hwMap) {
        try {
            return hwMap.get(CRServo.class, WINDMILL_NAME);
        } catch (RuntimeException noServo) {
            DcMotorEx motor = hwMap.get(DcMotorEx.class, WINDMILL_NAME);   // throws if neither exists (intended)
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            return motor;
        }
    }

    /** Initializes the roller and transfer motors and the windmill servo. The transfer starts stopped with BRAKE. */
    public void init(HardwareMap hwMap) {
        RobotSettings.ensureLoaded();
        // Pick up the saved settings (the fields above were set when this object was created).
        transferIntakePower = TRANSFER_INTAKE_POWER;
        BulkReads.enable(hwMap);
        intake = hwMap.get(DcMotor.class, "intake");
        intake.setDirection(MotorDirections.intake());
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        windmill = findWindmill(hwMap);
        windmill.setDirection(windmillDirection());
        setWindmill(WindmillState.OFF);

        transfer = hwMap.get(DcMotorEx.class, "transfer");
        transfer.setDirection(MotorDirections.transfer());
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferOpenLoop = false;
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rollerIn = false;
        stopTransfer();
    }

    // =====================================================================
    // Public actions
    // =====================================================================

    /**
     * Runs the roller inwards and the transfer with it (full feed speed if the windmill is feeding, else gently).
     * When not shooting, the windmill turns backwards at {@link #WINDMILL_INTAKE_REVERSE_POWER}.
     */
    public void start() {
        intakeStatus = "Running Inwards";
        intake.setPower(-intakePower);
        rollerIn = true;
        windmillToIntake();
        transferInward();
    }

    /** Windmill backwards for intaking, unless it is feeding or holding a shot (the shooter owns it then). */
    private void windmillToIntake() {
        if (windmillState != WindmillState.FEED && windmillState != WindmillState.HOLD) {
            setWindmill(WindmillState.INTAKE);
        }
    }

    /** Runs the roller, windmill, and transfer in reverse to eject game elements. */
    public void out() {
        intakeStatus = "Running Reverse";
        intake.setPower(intakePower);
        rollerIn = false;
        setWindmill(WindmillState.EJECT);
        transferAtVelocity(-transferFeedVelocity, TransferState.REVERSE);
    }

    /** Stops the roller, windmill and transfer. */
    public void stop() {
        stopRoller();
        setWindmill(WindmillState.OFF);
        stopTransfer();
    }

    /** Stops the roller, and the transfer and windmill too if they were only running for intaking. */
    public void stopRoller() {
        intakeStatus = "Off";
        intake.setPower(0);
        rollerIn = false;
        if (windmillState == WindmillState.INTAKE) setWindmill(WindmillState.OFF);
        if (transferState == TransferState.GENTLE) stopTransfer();
    }

    /** Sets a custom roller speed. Positive = inwards, negative = reverse (ejects). */
    public void switchSpeed(double speedInput) {
        double speed = Math.max(-1.0, Math.min(1.0, speedInput));
        if (speed > 0) {
            intakeStatus = String.format(java.util.Locale.US, "Running Inwards at (%.2f)", speed);
            intake.setPower(-speed);
            rollerIn = true;
            windmillToIntake();
            transferInward();
        } else if (speed < 0) {
            intakeStatus = String.format(java.util.Locale.US, "Running Reverse at (%.2f)", speed);
            intake.setPower(-speed);
            rollerIn = false;
            setWindmill(WindmillState.EJECT);
            transferAtVelocity(-transferFeedVelocity, TransferState.REVERSE);
        } else {
            stop();
        }
    }

    /** Windmill forward at 100% AND the transfer at full feed speed. */
    public void startWindmill() {
        setWindmill(WindmillState.FEED);
        transferAtVelocity(transferFeedVelocity, TransferState.FEED);
    }

    /**
     * Closes the gate between shots: the windmill and transfer stop, so the next ball stays where it is until the
     * flywheel is back at speed. The roller is left as it was. Reopen with {@link #resumeWindmill()}.
     */
    public void holdFeed() {
        intakeStatus = "Holding (flywheel recovering)";
        setWindmill(WindmillState.HOLD);
        if (TRANSFER_HOLD_POWER > 0) transferGentle(TRANSFER_HOLD_POWER);
        else stopTransfer();
    }

    /** Reopens the gate after {@link #holdFeed()}: windmill at 100%, transfer soft-starts behind it. */
    public void resumeWindmill() {
        startWindmill();
    }

    /** @return true while the gate is closed by {@link #holdFeed()}. */
    public boolean isHoldingFeed() { return windmillState == WindmillState.HOLD; }

    /** @return true while the roller is running inward (intaking or feeding). */
    public boolean isRollerIn() { return rollerIn; }

    /**
     * Stops windmill feeding. While the intake is on, the windmill goes back to turning backwards and a transfer
     * that was feeding drops to its gentle intake power.
     */
    public void stopWindmill() {
        setWindmill(rollerIn ? WindmillState.INTAKE : WindmillState.OFF);
        if (transferState == TransferState.FEED) {
            if (rollerIn) transferGentle();
            else stopTransfer();   // intake is off: nothing should keep running
        }
    }

    public void startTransfer() {
        transferAtVelocity(transferFeedVelocity, TransferState.FEED);
    }

    /** Stops the transfer motor and re-asserts BRAKE so it cannot be left coasting. */
    public void stopTransfer() {
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setPower(0.0);
        transferState = TransferState.STOPPED;
        transferCommand = transferTarget = 0;
        cooldownRemaining = overCurrentSeconds = 0;
    }

    /** @deprecated the transfer is a motor now; use {@link #startTransfer()}. */
    @Deprecated
    public void startTransferServo() { startTransfer(); }

    /** @deprecated the transfer is a motor now; use {@link #stopTransfer()}. */
    @Deprecated
    public void stopTransferServo() { stopTransfer(); }

    public String getIntakeStatus() { return intakeStatus; }

    // =====================================================================
    // Live settings
    // =====================================================================

    /** Roller power 0..1 used when intaking inward or ejecting. */
    public void setIntakePower(double power) { intakePower = Math.max(0, Math.min(1, power)); }
    public double getIntakePower() { return intakePower; }

    /** Transfer full feed speed in motor RPM (direction stays the same as TRANSFER_VELOCITY). */
    public void setTransferFeedRpm(double rpm) {
        double ticks = Math.max(0, Math.min(TRANSFER_MAX_VELOCITY, rpm * MOTOR_TICKS_PER_REV / 60.0));
        transferFeedVelocity = Math.signum(TRANSFER_VELOCITY) * ticks;
    }
    public double getTransferFeedRpm() { return Math.abs(transferFeedVelocity) * 60.0 / MOTOR_TICKS_PER_REV; }

    /** Open-loop transfer power 0..1 while intaking with the windmill not feeding. */
    public void setTransferIntakePower(double power) { transferIntakePower = Math.max(0, Math.min(1, power)); }
    public double getTransferIntakePower() { return transferIntakePower; }

    /** Kept for Shooter and autonomous: the windmill always feeds at 100% power, so this does nothing. */
    public void setWindmillFeedFromFlywheel(double flywheelTargetTicksPerSec) { }

    /** Kept for Shooter: the windmill servo already runs at 100% power, so the battery voltage is not used. */
    public void setBatteryVoltage(double volts) { }

    // =====================================================================
    // Per-loop update
    // =====================================================================

    /**
     * Call once per loop (Shooter.update/updateSpinupOnly and the autonomous feeder already do). Runs the transfer
     * soft start and overcurrent protection, and samples the transfer current.
     */
    public void update() {
        long now = System.nanoTime();
        double dt = lastUpdateNanos == 0 ? 0 : Math.min(0.1, (now - lastUpdateNanos) / 1e9);
        lastUpdateNanos = now;
        if (transfer == null) return;

        updateTransferRamp(dt);
        sinceCurrentRead += dt;
        if (sinceCurrentRead >= CURRENT_READ_SEC) {
            double readDt = sinceCurrentRead;
            sinceCurrentRead = 0;
            transferAmps = transfer.getCurrent(CurrentUnit.AMPS);
            transferPeakAmps = Math.max(transferPeakAmps, transferAmps);
            updateTransferOvercurrent(readDt);
        }
    }

    // ---------------------- Telemetry getters ----------------------
    public double getTransferCurrentAmps() { return transferAmps; }
    public double getTransferPeakCurrentAmps() { return transferPeakAmps; }
    public void resetPeakCurrent() { transferPeakAmps = 0; }
    /** Windmill power currently applied (-1..1). */
    public double getWindmillPower() { return windmillPower; }
    /** No jam detection any more (no dead spots, and the servo has no encoder): always false. */
    public boolean isJammed() { return false; }
    public boolean isTransferOvercurrentCooling() { return cooldownRemaining > 0; }

    // =====================================================================
    // Windmill
    // =====================================================================

    private void setWindmill(WindmillState state) {
        windmillState = state;
        switch (state) {
            case FEED:  windmillPower = WINDMILL_FEED_POWER; break;    // 100% forward
            case EJECT: windmillPower = -WINDMILL_FEED_POWER; break;   // 100% backward
            case INTAKE: windmillPower = -Math.max(0, Math.min(1, WINDMILL_INTAKE_REVERSE_POWER)); break;
            default:    windmillPower = 0; break;                      // OFF and HOLD: stopped
        }
        windmill.setPower(windmillPower);
    }

    // =====================================================================
    // Transfer helpers
    // =====================================================================

    private void transferInward() {
        if (windmillState == WindmillState.FEED) {
            transferAtVelocity(transferFeedVelocity, TransferState.FEED);
        } else if (windmillState == WindmillState.HOLD) {
            // Gate closed between shots: never push the next ball at intake power against the stopped windmill.
            if (TRANSFER_HOLD_POWER > 0) transferGentle(TRANSFER_HOLD_POWER);
            else stopTransfer();
        } else {
            transferGentle();
        }
    }

    private boolean transferClosedLoopRunning() {
        return !transferOpenLoop && (transferState == TransferState.FEED || transferState == TransferState.REVERSE);
    }

    /** Closed-loop transfer velocity (ticks/sec) with soft start. */
    private void transferAtVelocity(double ticksPerSec, TransferState state) {
        if (transferOpenLoop) {
            transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            transferOpenLoop = false;
        }
        transferTarget = ticksPerSec;
        if (transferCommand == 0 || Math.signum(transferCommand) != Math.signum(ticksPerSec)) {
            transferCommand = TRANSFER_START_FRACTION * ticksPerSec;
            if (lastUpdateNanos == 0) lastUpdateNanos = System.nanoTime();
        }
        transferState = state;
        transfer.setVelocity(cooldownRemaining > 0 ? 0 : transferCommand);
    }

    /**
     * Open-loop low power inward. Open loop on purpose: a velocity PID would ramp to full power when a ball
     * stalls against the stopped windmill.
     */
    private void transferGentle() { transferGentle(transferIntakePower); }

    private void transferGentle(double power) {
        if (!transferOpenLoop) {
            transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferOpenLoop = true;
        }
        transfer.setPower(Math.signum(TRANSFER_VELOCITY) * power);
        transferState = TransferState.GENTLE;
        transferCommand = transferTarget = 0;
        cooldownRemaining = overCurrentSeconds = 0;
    }

    private void updateTransferRamp(double dt) {
        if (!transferClosedLoopRunning()) return;
        if (cooldownRemaining > 0) {
            cooldownRemaining -= dt;
            if (cooldownRemaining <= 0) {
                cooldownRemaining = 0;
                transferCommand = TRANSFER_START_FRACTION * transferTarget;
                transfer.setVelocity(transferCommand);
            }
            return;
        }
        if (transferCommand == transferTarget) return;
        double step = TRANSFER_RAMP_TICKS_PER_SEC2 * dt;
        double diff = transferTarget - transferCommand;
        transferCommand = Math.abs(diff) <= step ? transferTarget : transferCommand + Math.signum(diff) * step;
        transfer.setVelocity(transferCommand);
    }

    private void updateTransferOvercurrent(double readDt) {
        boolean armed = TRANSFER_CURRENT_LIMIT_AMPS > 0 && transferClosedLoopRunning() && cooldownRemaining <= 0
                && Math.abs(transferCommand) >= 0.9 * Math.abs(transferTarget);   // ignore the start-up surge
        if (!armed || transferAmps <= TRANSFER_CURRENT_LIMIT_AMPS) { overCurrentSeconds = 0; return; }
        overCurrentSeconds += readDt;
        if (overCurrentSeconds >= TRANSFER_OVERCURRENT_DELAY_SEC) {
            overCurrentSeconds = 0;
            cooldownRemaining = TRANSFER_COOLDOWN_SEC;
            transferCommand = 0;
            transfer.setVelocity(0);
        }
    }
}
