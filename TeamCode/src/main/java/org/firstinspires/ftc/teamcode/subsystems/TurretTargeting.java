package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Where our cell is on the field, for the turret. The Limelight finds it; Pinpoint odometry keeps it pinned to
 * the field while the robot and turret move.
 *
 * <ul>
 *   <li>Latency: every camera frame is matched to where the robot and turret were when the picture was TAKEN
 *       (a 0.4 s history of pose and turret angle), not where they are now, so driving does not drag the aim.</li>
 *   <li>Each frame's cell centre comes from {@link TargetTracker} (each tag's own position and known offset).</li>
 *   <li>The field position is smoothed, and a jump of more than 20 in (auto: 16) in one frame is ignored as a bad read.</li>
 *   <li>Only a stable, raised cell is used (HiveMotion), and the target is dropped if the cell drops or tips.</li>
 * </ul>
 */
public final class TurretTargeting {
    // TeleOp (LimelightMount.teleOpVision) is looser; the turret AUTO keeps the values its routes were tested with.
    private static double maxFrameAgeSec() { return LimelightMount.teleOpVision ? 0.25 : 0.18; }
    /** How long after the last good frame the camera still counts as "seeing" the cell. */
    public static double maxTargetAgeSec() { return LimelightMount.teleOpVision ? 0.45 : 0.30; }
    private static final double FILTER_SEC = 0.075;
    private static double maxTargetStepIn() { return LimelightMount.teleOpVision ? 20 : 16; }
    private static final double HISTORY_SEC = 0.4;

    private final Deque<Sample> history = new ArrayDeque<>();
    private final TargetTracker tracker = new TargetTracker();

    /** The tag tracker (latest frame's tags). */
    public TargetTracker tracker() { return tracker; }

    /**
     * Driver's Hive-side lock: -1 = AUTO (whichever of our cells is UP), 0 / 1 = only that cell. Switching drops
     * the remembered target so odometry does not keep aiming at the old side.
     */
    public void setLockedCell(int cell) {
        int c = (cell == 0 || cell == 1) ? cell : -1;
        if (c != tracker.getLockedCell()) {
            tracker.setLockedCell(c);
            clearTarget();
        }
    }
    private final HiveMotion hiveMotion = new HiveMotion();

    private int targetCell = -1;
    private double lastObservation = Double.NEGATIVE_INFINITY;
    private double lastFrame = Double.NaN;
    private double targetX, targetY;
    private boolean lastBlue, allianceSet;
    private int loweredCell = -1;
    private double loweredSince = Double.NaN, lastLowered = Double.NEGATIVE_INFINITY;

    /** Forget everything (new zero, bad pose). */
    public void reset() {
        history.clear();
        clearTarget();
        hiveMotion.reset();
        lastFrame = Double.NaN;
    }

    public void clearTarget() {
        lastObservation = Double.NEGATIVE_INFINITY;
        targetCell = -1;
    }

    /** Pivot position on the field for a robot pose (inches, radians). */
    public static double pivotX(double x, double heading) {
        return x + Turret.PIVOT_FORWARD_IN * Math.cos(heading) - Turret.PIVOT_LEFT_IN * Math.sin(heading);
    }

    public static double pivotY(double y, double heading) {
        return y + Turret.PIVOT_FORWARD_IN * Math.sin(heading) + Turret.PIVOT_LEFT_IN * Math.cos(heading);
    }

    /** Call every loop with the robot pose and turret angle (radians), then {@link #observe}. */
    public void record(double now, double x, double y, double heading, double turretAngle, boolean blue) {
        if (!allianceSet || blue != lastBlue) {
            reset();
            lastBlue = blue;
            allianceSet = true;
        }
        history.addLast(new Sample(now, x, y, heading, turretAngle));
        while (history.size() > 1 && history.peekFirst().time < now - HISTORY_SEC) history.removeFirst();
    }

    public void observe(LLResult frame, boolean blue, double now) {
        if (frame == null || frame.getPipelineIndex() != ShotConfig.APRILTAG_PIPELINE) return;
        double stamp = frame.getTimestamp();
        double age = (frame.getStaleness() + frame.getCaptureLatency() + frame.getTargetingLatency()) * 0.001;
        if (!Double.isFinite(stamp) || !Double.isFinite(age) || stamp == lastFrame || age < 0
                || age > maxFrameAgeSec()) {
            return;
        }
        Sample sample = captureSample(now - age);
        if (sample == null) return;
        lastFrame = stamp;
        tracker.update(frame, blue, now, LimelightMount.FORWARD_METERS, LimelightMount.RIGHT_METERS);
        updateHiveMotion(frame, blue, sample.time);
        if (!tracker.isVisible()) return;
        if (!tracker.isCellUp() || hiveMotion.state(now) != HiveMotion.State.STABLE) {
            clearTarget();
            return;
        }

        double x = pivotX(sample.x, sample.heading), y = pivotY(sample.y, sample.heading);
        double cameraHeading = sample.heading + sample.angle;
        double forward = tracker.getAimForwardInches(), right = tracker.getAimRightInches();
        double seenX = x + forward * Math.cos(cameraHeading) + right * Math.sin(cameraHeading);
        double seenY = y + forward * Math.sin(cameraHeading) - right * Math.cos(cameraHeading);
        if (!Double.isFinite(seenX) || !Double.isFinite(seenY) || sample.time <= lastObservation) return;

        int cell = tracker.getBasketFirstTag();
        double dt = sample.time - lastObservation;
        if (cell != targetCell || dt > maxTargetAgeSec()) {
            targetX = seenX;
            targetY = seenY;
        } else {
            if (Math.hypot(seenX - targetX, seenY - targetY) > maxTargetStepIn()) return;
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
                        prior.heading + f * TurretMath.wrap(next.heading - prior.heading),
                        prior.angle + f * (next.angle - prior.angle));
            }
            prior = next;
        }
        return null;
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
                if (p.z <= 0.05 || !Double.isFinite(p.x) || !Double.isFinite(p.y) || !Double.isFinite(p.z)) continue;
                heights[index] = (LimelightMount.HEIGHT_METERS
                        + p.z * Math.sin(pitch) - p.y * Math.cos(pitch)) / 0.0254;
            }
        }
        int cell = -1;
        for (int start = 0; start < count; start += ShotConfig.TAGS_PER_BASKET) {
            int low = 0, seen = 0;
            for (int i = start; i < start + ShotConfig.TAGS_PER_BASKET; i++) {
                if (Double.isFinite(heights[i])) {
                    seen++;
                    if (heights[i] < LimelightMount.downThreshold()) low++;
                }
            }
            if (seen >= 2 && low == seen) {
                cell = first + start;
                break;
            }
        }
        if (cell >= 0) {
            if (cell != loweredCell || capture - lastLowered > 0.25) loweredSince = capture;
            loweredCell = cell;
            lastLowered = capture;
        }
        hiveMotion.accept(capture, tracker.isCellUp() ? tracker.getBasketFirstTag() : -1, ids, heights);
    }

    public boolean hasTarget() { return targetCell >= 0; }

    public double targetX() { return targetX; }

    public double targetY() { return targetY; }

    public int targetCell() { return targetCell; }

    /** The camera saw the (stable) cell within the last {@link #maxTargetAgeSec()}. */
    public boolean seesTarget(double now) {
        return now - lastObservation <= maxTargetAgeSec() && hiveMotion.state(now) == HiveMotion.State.STABLE;
    }

    public boolean isStableCell(int expectedFirstTag, double now) {
        return targetCell == expectedFirstTag && seesTarget(now);
    }

    public boolean isFreshLoweredCell(int cell, double now) {
        return loweredCell == cell && now - lastLowered < 0.25 && lastLowered - loweredSince >= 0.14;
    }

    public HiveMotion.State hiveState(double now) { return hiveMotion.state(now); }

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
