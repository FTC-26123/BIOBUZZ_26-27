package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.TouchSensor;

import java.util.ArrayDeque;
import java.util.Deque;

/** A limited-travel turret with a Limelight that rotates with it. Pedro positions are in inches. */
public final class Turret {
    /** 117 RPM Yellow Jacket and the 64T-to-176T turret reduction. */
    public static final double REAL_TURRET_TICKS_PER_REV = 1425.1 * (176.0 / 64.0);
    private static final double SIM_TURRET_TICKS_PER_REV = 1440.0;

    public static double ticksPerRevolution() {
        return InSimulator.YES ? SIM_TURRET_TICKS_PER_REV : REAL_TURRET_TICKS_PER_REV;
    }

    private static final double MAX_FRAME_AGE_SEC = 0.18;
    private static final double MAX_TARGET_AGE_SEC = 0.30;
    private static final double FILTER_SEC = 0.075;
    private static final double MAX_TARGET_STEP_IN = 16;
    private static final double MAX_POWER = 0.25;
    private static final double LEAD_SEC = 0.08;

    private final DcMotorEx motor;
    private final TouchSensor leftLimit, rightLimit;
    private final double ticksPerRad, minAngle, maxAngle, pivotForward, pivotLeft;
    private final double lensForwardMeters, lensRightMeters;
    private final Deque<Sample> history = new ArrayDeque<>();
    private final TargetTracker tracker = new TargetTracker();
    private final HiveMotion hiveMotion = new HiveMotion();

    private boolean homed, travelLimited;
    private int zeroTicks, targetCell = -1;
    private double lastObservation = Double.NEGATIVE_INFINITY;
    private double lastFrame = Double.NaN;
    private double targetX, targetY;
    private boolean lastBlue;
    private double targetDeg = Double.NaN;
    private String status = "Set the physical zero";

    public Turret(DcMotorEx motor, TouchSensor leftLimit, TouchSensor rightLimit,
                  DcMotorSimple.Direction direction, double ticksPerRevolution,
                  double minDeg, double maxDeg, double pivotForward, double pivotLeft,
                  double lensForward, double lensRight) {
        if (!finite(ticksPerRevolution, minDeg, maxDeg, pivotForward, pivotLeft, lensForward, lensRight)
                || ticksPerRevolution < 1 || ticksPerRevolution > 1e6 || minDeg >= 0 || maxDeg <= 0
                || maxDeg - minDeg >= 360) {
            throw new IllegalArgumentException("Measure turret ticks and both travel limits first");
        }
        this.motor = motor;
        this.leftLimit = leftLimit;
        this.rightLimit = rightLimit;
        this.ticksPerRad = ticksPerRevolution / (2 * Math.PI);
        this.minAngle = Math.toRadians(minDeg);
        this.maxAngle = Math.toRadians(maxDeg);
        this.pivotForward = pivotForward;
        this.pivotLeft = pivotLeft;
        lensForwardMeters = lensForward * 0.0254;
        lensRightMeters = lensRight * 0.0254;
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Call only with the turret physically pointed straight forward. Keeps raw encoder counts intact. */
    public void setForwardZero() {
        stop();
        if (pressed(leftLimit) || pressed(rightLimit)) {
            homed = false;
            status = "Release the travel switches before zeroing";
            return;
        }
        zeroTicks = motor.getCurrentPosition();
        motor.setTargetPosition(zeroTicks);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        homed = true;
        history.clear();
        clearTarget();
        hiveMotion.reset();
        lastFrame = Double.NaN;
        status = "Zero set";
    }

    /** Call after the Pedro and camera updates even while aim is released, to fill the capture history. */
    public void update(Pose pose, Velocity velocity, LLResult frame, boolean blue, boolean aim) {
        update(pose, velocity, frame, blue, aim, Double.NaN, true);
    }

    /** Use an odometry bearing for acquisition. Stable vision can trim the firing bearing. */
    public void update(Pose pose, Velocity velocity, LLResult frame, boolean blue, boolean aim,
                       double fieldBearing, boolean visionTrim) {
        double now = System.nanoTime() * 1e-9;
        if (!homed || pose == null || velocity == null || !finite(pose.x(), pose.y(), pose.heading(),
                velocity.vx, velocity.vy, velocity.omega)) {
            stop();
            history.clear();
            clearTarget();
            hiveMotion.reset();
            status = homed ? "Invalid Pedro pose" : "Set the physical zero";
            return;
        }
        if (blue != lastBlue) {
            clearTarget();
            lastFrame = Double.NaN;
            hiveMotion.reset();
            lastBlue = blue;
        }

        double angle = getAngleRadians();
        history.addLast(new Sample(now, pose.x(), pose.y(), pose.heading(), angle));
        while (history.peekFirst().time < now - 0.4) history.removeFirst();
        observe(frame, blue, now);

        boolean visible = now - lastObservation <= MAX_TARGET_AGE_SEC
                && hiveMotion.state(now) == HiveMotion.State.STABLE;
        if (!aim || (!visible && !Double.isFinite(fieldBearing))) {
            stop();
            status = aim ? "Hive: " + hiveMotion.state(now) : "Aim released";
            return;
        }

        double heading = pose.heading() + velocity.omega * LEAD_SEC;
        double x = pose.x() + velocity.vx * LEAD_SEC + pivotForward * Math.cos(heading)
                - pivotLeft * Math.sin(heading);
        double y = pose.y() + velocity.vy * LEAD_SEC + pivotForward * Math.sin(heading)
                + pivotLeft * Math.cos(heading);
        double middle = (minAngle + maxAngle) * 0.5;
        double visionBearing = Math.atan2(targetY - y, targetX - x);
        double bearing = fieldBearing;
        if (!Double.isFinite(bearing)) {
            bearing = visionBearing;
        } else if (visible && visionTrim) {
            double residual = wrap(visionBearing - bearing);
            double trimLimit = Math.toRadians(2);
            bearing += Math.max(-trimLimit, Math.min(trimLimit, residual * 0.35));
        }
        double requested = middle + wrap(bearing - heading - middle);
        double target = Math.max(minAngle, Math.min(maxAngle, requested));
        travelLimited = target != requested;
        // Hold the nearby end of travel in the blind sector behind the robot.
        // Crossing the angle wrap there should never command a full turret sweep.
        if (travelLimited && angle > maxAngle - Math.toRadians(15)) target = maxAngle;
        if (travelLimited && angle < minAngle + Math.toRadians(15)) target = minAngle;
        boolean left = pressed(leftLimit), right = pressed(rightLimit);
        int ticks = (int) Math.max(Math.ceil(minAngle * ticksPerRad),
                Math.min(Math.floor(maxAngle * ticksPerRad), Math.round(target * ticksPerRad)));
        int currentTicks = motor.getCurrentPosition() - zeroTicks;
        if ((left && right) || (left && ticks >= currentTicks) || (right && ticks <= currentTicks)) {
            stop();
            travelLimited = true;
            status = "Travel switch pressed";
            return;
        }
        motor.setTargetPosition(zeroTicks + ticks);
        motor.setPower(MAX_POWER);
        targetDeg = Math.toDegrees(ticks / ticksPerRad);
        status = travelLimited ? "At soft limit" : visible && visionTrim
                ? "Tracking alliance cell " + targetCell : "Odometry acquisition";
    }

    private void observe(LLResult frame, boolean blue, double now) {
        if (frame == null || frame.getPipelineIndex() != ShotConfig.APRILTAG_PIPELINE) return;
        double stamp = frame.getTimestamp();
        double age = (frame.getStaleness() + frame.getCaptureLatency() + frame.getTargetingLatency()) * 0.001;
        if (!finite(stamp, age) || stamp == lastFrame || age < 0 || age > MAX_FRAME_AGE_SEC) return;

        Sample sample = captureSample(now - age);
        if (sample == null) return;
        lastFrame = stamp;
        tracker.update(frame, blue, now, lensForwardMeters, lensRightMeters);
        updateHiveMotion(frame, blue, sample.time);
        if (!tracker.isVisible()) return;
        if (!tracker.isCellUp() || hiveMotion.state(now) != HiveMotion.State.STABLE) {
            clearTarget();
            return;
        }

        double x = sample.x + pivotForward * Math.cos(sample.heading) - pivotLeft * Math.sin(sample.heading);
        double y = sample.y + pivotForward * Math.sin(sample.heading) + pivotLeft * Math.cos(sample.heading);
        double cameraHeading = sample.heading + sample.angle;
        double forward = tracker.getAimForwardInches(), right = tracker.getAimRightInches();
        double seenX = x + forward * Math.cos(cameraHeading) + right * Math.sin(cameraHeading);
        double seenY = y + forward * Math.sin(cameraHeading) - right * Math.cos(cameraHeading);
        if (!finite(seenX, seenY) || sample.time <= lastObservation) return;

        int cell = tracker.getBasketFirstTag();
        double dt = sample.time - lastObservation;
        if (cell != targetCell || dt > MAX_TARGET_AGE_SEC) {
            targetX = seenX;
            targetY = seenY;
        } else {
            if (Math.hypot(seenX - targetX, seenY - targetY) > MAX_TARGET_STEP_IN) return;
            double gain = 1 - Math.exp(-dt / FILTER_SEC);
            targetX += gain * (seenX - targetX);
            targetY += gain * (seenY - targetY);
        }
        lastObservation = sample.time;
        targetCell = cell;
    }

    private Sample captureSample(double at) {
        Sample prior = history.peekFirst();
        if (prior == null || at < prior.time) return null;
        for (Sample next : history) {
            if (next.time >= at) {
                if (next.time == prior.time) return next;
                double f = (at - prior.time) / (next.time - prior.time);
                return new Sample(at, prior.x + f * (next.x - prior.x), prior.y + f * (next.y - prior.y),
                        prior.heading + f * wrap(next.heading - prior.heading),
                        prior.angle + f * (next.angle - prior.angle));
            }
            prior = next;
        }
        return null;
    }

    private int loweredCell=-1;
    private double loweredSince=Double.NaN,lastLowered=Double.NEGATIVE_INFINITY;

    public boolean isFreshLoweredCell(int cell){
        double now=System.nanoTime()*1e-9;
        return loweredCell==cell&&now-lastLowered<.25&&lastLowered-loweredSince>=.14;
    }

    private void updateHiveMotion(LLResult frame, boolean blue, double capture) {
        int first = blue ? ShotConfig.BLUE_FIRST_TAG : ShotConfig.RED_FIRST_TAG;
        int count = ShotConfig.TAGS_PER_BASKET * ShotConfig.BASKETS_PER_ALLIANCE;
        int[] ids = new int[count];
        double[] heights = new double[count];
        double pitch = Math.toRadians(LimelightMount.PITCH_DEGREES);
        for (int i = 0; i < count; i++) {
            ids[i] = first + i;
            heights[i] = Double.NaN;
        }
        if (frame.isValid() && frame.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
                int index = tag.getFiducialId() - first;
                if (index < 0 || index >= count) continue;
                Pose3D pose = tag.getTargetPoseCameraSpace();
                if (pose == null || pose.getPosition() == null) continue;
                Position p = pose.getPosition().toUnit(DistanceUnit.METER);
                if (p.z <= 0.05 || !finite(p.x, p.y, p.z)) continue;
                heights[index] = (LimelightMount.HEIGHT_METERS
                        + p.z * Math.sin(pitch) - p.y * Math.cos(pitch)) / 0.0254;
            }
        }
        int cell=-1;
        for(int start=0;start<count;start+=ShotConfig.TAGS_PER_BASKET){
            int low=0,seen=0;
            for(int i=start;i<start+ShotConfig.TAGS_PER_BASKET;i++){
                if(Double.isFinite(heights[i])){
                    seen++;
                    if(heights[i]<LimelightMount.BASKET_UP_TAG_HEIGHT_IN-4)low++;
                }
            }
            if(seen>=2&&low==seen){cell=first+start;break;}
        }
        if(cell>=0){
            if(cell!=loweredCell||capture-lastLowered>.25)loweredSince=capture;
            loweredCell=cell;lastLowered=capture;
        }
        hiveMotion.accept(capture, tracker.isCellUp() ? tracker.getBasketFirstTag() : -1, ids, heights);
    }

    public boolean isStableCell(int expectedFirstTag) {
        double now = System.nanoTime() * 1e-9;
        return targetCell == expectedFirstTag && now - lastObservation <= MAX_TARGET_AGE_SEC
                && hiveMotion.state(now) == HiveMotion.State.STABLE;
    }

    public HiveMotion.State getHiveState() {
        return hiveMotion.state(System.nanoTime() * 1e-9);
    }

    private void clearTarget() {
        lastObservation = Double.NEGATIVE_INFINITY;
        targetCell = -1;
    }

    private double getAngleRadians() { return (motor.getCurrentPosition() - zeroTicks) / ticksPerRad; }
    public double getAngleDegrees() { return homed ? Math.toDegrees(getAngleRadians()) : Double.NaN; }
    public double getTargetDegrees() { return targetDeg; }
    public boolean isTravelLimited() { return travelLimited; }
    public String getStatus() { return status; }

    public void stop() {
        motor.setPower(0);
        travelLimited = false;
        targetDeg = Double.NaN;
    }

    private static boolean pressed(TouchSensor sensor) { return sensor != null && sensor.isPressed(); }

    private static boolean finite(double... values) {
        for (double value : values) if (!Double.isFinite(value)) return false;
        return true;
    }

    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static final class Sample {
        final double time, x, y, heading, angle;

        Sample(double time, double x, double y, double heading, double angle) {
            this.time = time;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.angle = angle;
        }
    }
}
