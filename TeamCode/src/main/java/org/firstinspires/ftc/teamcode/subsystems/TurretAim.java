package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The match TeleOps' turret: always tracking our cell (Limelight to find it, Pinpoint odometry to stay on it while
 * the robot moves), with an optional manual stick that takes over while it is pushed.
 *
 * <p>The turret must point STRAIGHT FORWARD when INIT is pressed: that is its zero, and the travel limits are
 * measured from it. With no "turret" motor configured, everything here does nothing.
 */
public final class TurretAim {
    private static final double STICK_DEADBAND = 0.1;

    private Turret turret;
    private String problem = "No \"turret\" motor in the robot configuration";
    private Pose lastPose;
    private double lastSec = Double.NaN;

    /** Call in init(), with the turret pointing straight forward. */
    public void init(HardwareMap hardwareMap) {
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, "turret");
        if (motor == null) return;
        try {
            turret = new Turret(hardwareMap);
            turret.initZero();   // a zero remembered from a limit switch, else "pointing forward now"
        } catch (RuntimeException e) {
            turret = null;
            problem = e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage();
        }
    }

    public boolean isAvailable() { return turret != null; }

    /** Call in start(): homes to a limit switch if they are turned on and it is not zeroed from one yet. */
    public void start() {
        if (turret != null) turret.startHoming();
    }

    /**
     * Call once per loop, after the camera update.
     *
     * @param manualStick -1..1, positive = counter-clockwise; 0 (or inside the deadband) = automatic tracking
     */
    public void update(Pose pose, LLResult frame, boolean blue, double manualStick, double nowSec) {
        if (turret == null) return;
        double vx = 0, vy = 0, omega = 0;
        if (pose != null && lastPose != null && nowSec - lastSec > 1e-3 && nowSec - lastSec < 0.25) {
            double dt = nowSec - lastSec;
            vx = (pose.x() - lastPose.x()) / dt;
            vy = (pose.y() - lastPose.y()) / dt;
            omega = Math.atan2(Math.sin(pose.heading() - lastPose.heading()),
                    Math.cos(pose.heading() - lastPose.heading())) / dt;
        }
        lastPose = pose;
        lastSec = nowSec;
        if (Math.abs(manualStick) > STICK_DEADBAND) {
            turret.manual(manualStick);
        } else {
            turret.update(pose, vx, vy, omega, frame, blue, true);
        }
    }

    /** False only when "Fire only when aimed" is on, the turret has a target, and it is not on it yet. */
    public boolean feedAllowed() {
        return turret == null || !Turret.FIRE_ONLY_WHEN_AIMED || !turret.hasTarget() || turret.isAimed();
    }

    public void addTelemetry(Telemetry telemetry) {
        if (turret == null) {
            telemetry.addData("Turret", problem);
            return;
        }
        telemetry.addData("Turret", "%s | %.0f deg -> %.0f | %s", turret.getStatus(), turret.getAngleDegrees(),
                turret.getTargetDegrees(), turret.isAimed() ? "AIMED" : turret.hasTarget() ? "turning" : "no target");
        if (Turret.USE_LIMIT_SWITCHES && !turret.getSwitchMessage().isEmpty()) {
            telemetry.addData("Turret switches", turret.getSwitchMessage());
        }
    }

    /** INIT screen line. */
    public String initText() {
        if (turret == null) return problem;
        if (turret.isZeroedFromSwitch()) return "Zero remembered from a limit switch";
        if (Turret.USE_LIMIT_SWITCHES && Turret.SWITCHES_CALIBRATED && Turret.HOME_AT_START) {
            return "Will home to a limit switch at START";
        }
        return "Zeroed: keep the turret pointing STRAIGHT FORWARD until START";
    }

    public void stop() {
        if (turret != null) turret.stop();
    }
}
