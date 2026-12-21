package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The match TeleOps' turret: always tracking our cell (Limelight to find it, Pinpoint odometry to stay on it while
 * the robot moves), with an optional manual stick that takes over while it is pushed.
 *
 * <ul>
 *   <li>Zero: re-uses the zero from autonomous (or a limit switch) when there is one; otherwise the turret must
 *       point STRAIGHT FORWARD at INIT.</li>
 *   <li>Robot speed comes straight from Pinpoint (smoothed), for the latency lead, the turning feedforward and
 *       the moving-shot lead.</li>
 *   <li>With no target yet it sweeps slowly to find one (Robot Settings > Turret > Search when lost).</li>
 * </ul>
 * With no "turret" motor configured, everything here does nothing.
 */
public final class TurretAim {
    private static final double STICK_DEADBAND = 0.1, VELOCITY_FILTER_SEC = 0.06;

    private Turret turret;
    private String problem = "No \"turret\" motor in the robot configuration";
    private Pose lastPose;
    private double lastSec = Double.NaN, vx, vy, omega;

    /** Call in init(). */
    public void init(HardwareMap hardwareMap) {
        LimelightMount.teleOpVision = true;   // TeleOp: UP-cell margin on (the auto turns it off)
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, "turret");
        if (motor == null) return;
        try {
            turret = new Turret(hardwareMap);
            turret.initZero();
            turret.setSearchEnabled(true);
        } catch (RuntimeException e) {
            turret = null;
            problem = e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage();
        }
    }

    /** Driver's Hive-side lock: -1 = AUTO (the UP cell), 0 / 1 = only that cell of our alliance. */
    public void setLockedCell(int cell) {
        if (turret != null) turret.setLockedCell(cell);
    }

    /** A working turret (false when there is none or it switched itself off with a fault). */
    public boolean isAvailable() { return turret != null && !turret.isFaulted(); }

    /** Call in start(): homes to a limit switch if they are turned on and it is not zeroed from one yet. */
    public void start() {
        if (turret != null) turret.startHoming();
    }

    /**
     * Call once per loop, after the drive and camera updates.
     *
     * @param velocity    Pinpoint velocity (null = work it out from the pose)
     * @param manualStick -1..1, positive = counter-clockwise; 0 (or inside the deadband) = automatic tracking
     */
    public void update(Pose pose, Velocity velocity, LLResult frame, boolean blue, double manualStick, double nowSec) {
        if (turret == null) return;
        double dt = nowSec - lastSec;
        double rawVx = 0, rawVy = 0, rawOmega = 0;
        if (velocity != null) {
            rawVx = velocity.vx;
            rawVy = velocity.vy;
            rawOmega = velocity.omega;
        } else if (pose != null && lastPose != null && dt > 1e-3 && dt < 0.25) {
            rawVx = (pose.x() - lastPose.x()) / dt;
            rawVy = (pose.y() - lastPose.y()) / dt;
            rawOmega = Math.atan2(Math.sin(pose.heading() - lastPose.heading()),
                    Math.cos(pose.heading() - lastPose.heading())) / dt;
        }
        if (!Double.isFinite(rawVx) || !Double.isFinite(rawVy) || !Double.isFinite(rawOmega)) {
            rawVx = rawVy = rawOmega = 0;
        }
        double gain = dt > 0 && dt < 0.25 ? 1 - Math.exp(-dt / VELOCITY_FILTER_SEC) : 1;
        vx += gain * (rawVx - vx);
        vy += gain * (rawVy - vy);
        omega += gain * (rawOmega - omega);
        lastPose = pose;
        lastSec = nowSec;
        if (Math.abs(manualStick) > STICK_DEADBAND) {
            turret.manual(manualStick);
        } else {
            turret.update(pose, vx, vy, omega, frame, blue, true);
        }
    }

    /** LED red: the turret is faulted, or the target is in its dead zone. */
    public boolean problem() { return turret != null && (turret.isFaulted() || turret.isOutOfReach()); }

    /** LED yellow: searching for the cell, or turning onto it. */
    public boolean working() {
        return turret != null && !turret.isFaulted() && (turret.isSearching() || turret.isBusy()
                || turret.hasTarget() && !turret.isAimed());
    }

    /** No turret motor in the configuration, or it could not start. */
    public boolean hardwareMissing() { return turret == null; }

    /** False only when "Fire only when aimed" is on, the turret has a target, and it is not on it yet. */
    public boolean feedAllowed() {
        // A faulted turret is off: never let it block shooting (the driver aims with the robot instead).
        if (turret != null && !ControlExperiments.ODOMETRY_FALLBACK && Turret.FIRE_ONLY_WHEN_AIMED
                && !turret.isVisionFresh()) return false;
        return turret == null || turret.isFaulted() || !Turret.FIRE_ONLY_WHEN_AIMED || !turret.hasTarget()
                || turret.isAimed();
    }

    public Turret getTurret() { return turret; }
    public void setRemainingReleaseDelaySec(double seconds) {
        if (turret != null) turret.setRemainingReleaseDelaySec(seconds);
    }
    public boolean applyIntercept(AutoShot autoShot) { return autoShot.applyIntercept(turret); }

    public void addTelemetry(Telemetry telemetry) {
        if (turret == null) {
            telemetry.addData("Turret", problem);
            return;
        }
        turret.addTelemetry(telemetry);
        if (turret.isFaulted()) telemetry.addLine("!! TURRET OFF: " + turret.getStatus() + " !!");
    }

    /** INIT screen line. */
    public String initText() {
        if (turret == null) return problem;
        if (turret.isZeroedFromSwitch()) return String.format(java.util.Locale.US,
                "Zero remembered from a limit switch (turret at %.0f deg)", turret.getAngleDegrees());
        if (turret.usesRememberedZero()) return String.format(java.util.Locale.US,
                "Zero kept from the last OpMode (turret at %.0f deg). Restart the app to re-zero.",
                turret.getAngleDegrees());
        if (Turret.USE_LIMIT_SWITCHES && Turret.SWITCHES_CALIBRATED && Turret.HOME_AT_START) {
            return "Will home to a limit switch at START";
        }
        return "Zeroed here: the turret must point STRAIGHT FORWARD now";
    }

    public void stop() {
        if (turret != null) turret.stop();
    }
}
