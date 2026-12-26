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
 *   <li>Only a stable, raised cell is used (HiveMotion); while the Hive is moving there is no target.</li>
 *   <li>Odometry first: the first sighting of an UP cell stores where the very front of BOTH cells is (they sit
 *       back to back, {@link #HIVE_CELL_SPACING_IN} apart along the way the Hive faces). After that the turret aims
 *       at the stored point by odometry; the camera only corrects it: the first {@link #AVERAGE_FRAMES} frames are
 *       averaged, then each frame nudges it slowly ({@link #CORRECTION_FILTER_SEC}).</li>
 *   <li>When the Hive tips, the target switches to the other stored cell by itself (the camera sees the new UP
 *       cell, or sees the old one lowered).</li>
 * </ul>
 */
public final class TurretTargeting {
    // TeleOp (LimelightMount.teleOpVision) is looser; the turret AUTO keeps the values its routes were tested with.
    private static double maxFrameAgeSec() { return LimelightMount.teleOpVision ? 0.25 : 0.18; }
    /** How long after the last good frame the camera still counts as "seeing" the cell. */
    public static double maxTargetAgeSec() { return LimelightMount.teleOpVision ? 0.45 : 0.30; }
    private static double maxTargetStepIn() { return LimelightMount.teleOpVision ? 20 : 16; }
    private static final double HISTORY_SEC = 0.4;

    /** From one cell's front to the other's, straight back through the Hive (field map aim points, AutoField). */
    public static double HIVE_CELL_SPACING_IN = Math.hypot(
            org.firstinspires.ftc.teamcode.Auton.AutoField.DOWN_CELL[0] - org.firstinspires.ftc.teamcode.Auton.AutoField.UP_CELL[0],
            org.firstinspires.ftc.teamcode.Auton.AutoField.DOWN_CELL[1] - org.firstinspires.ftc.teamcode.Auton.AutoField.UP_CELL[1]);
    /** After the first sighting, this many frames are averaged evenly before the slow correction takes over. */
    public static int AVERAGE_FRAMES = 10;
    /** Once averaged, the camera only nudges the stored cell this slowly (s): odometry is trusted first. */
    public static double CORRECTION_FILTER_SEC = 0.5;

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
            selectStoredTarget();   // aim at the stored position of the newly picked side at once
        }
    }
    private final HiveMotion hiveMotion = new HiveMotion();

    private int targetCell = -1;
    /** Remembered front of each of our cells (index 0 / 1) in the odometry frame. */
    private final double[] cellX = new double[2], cellY = new double[2];
    private final boolean[] cellKnown = new boolean[2];
    /** Placed from the other cell's sighting (not seen itself yet): a direct sighting replaces it. */
    private final boolean[] cellDerived = new boolean[2];
    private final int[] cellFrames = new int[2];
    private final double[] cellWeight = new double[2], cellHeight = {Double.NaN, Double.NaN};
    private double lastConfidence;
    private final double[] cellSeenAt = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY};
    /** Index (0 / 1) of the cell that is UP, from the last sighting; -1 = not known yet. */
    private int upCell = -1;
    private int firstTag;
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
        forgetCells();
        hiveMotion.reset();
        lastFrame = Double.NaN;
    }

    public void clearTarget() {
        lastObservation = Double.NEGATIVE_INFINITY;
        targetCell = -1;
    }

    private void forgetCells() {
        for (int c = 0; c < 2; c++) {
            cellKnown[c] = cellDerived[c] = false;
            cellFrames[c] = 0;
            cellWeight[c] = 0;
            cellHeight[c] = Double.NaN;
            lastConfidence = 0;
            cellSeenAt[c] = Double.NEGATIVE_INFINITY;
        }
        upCell = -1;
    }

    /** The side to shoot into: the driver's lock, else the UP cell. -1 = not known. */
    private int wantedCell() {
        int locked = tracker.getLockedCell();
        return locked >= 0 ? locked : upCell;
    }

    /** Aim at the stored front of the wanted cell, if it is known (odometry only until the camera sees it). */
    private void selectStoredTarget() {
        int c = wantedCell();
        if (c < 0 || !cellKnown[c]) return;
        targetX = cellX[c];
        targetY = cellY[c];
        targetCell = firstTag + c * ShotConfig.TAGS_PER_BASKET;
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
        firstTag = blue ? ShotConfig.BLUE_FIRST_TAG : ShotConfig.RED_FIRST_TAG;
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
        Sample sample = ControlExperiments.COMPENSATE_CAMERA_LATENCY ? captureSample(now - age) : history.peekLast();
        if (sample == null) return;
        lastFrame = stamp;
        tracker.update(frame, blue, now, LimelightMount.FORWARD_METERS, LimelightMount.RIGHT_METERS);
        updateHiveMotion(frame, blue, sample.time);
        if (!tracker.isVisible()) return;
        int seen = (tracker.getBasketFirstTag() - firstTag) / ShotConfig.TAGS_PER_BASKET;
        if (seen < 0 || seen > 1) return;
        if (hiveMotion.state(now) != HiveMotion.State.STABLE) {
            clearTarget();   // the Hive is moving: no target until it settles
            return;
        }
        if (!tracker.isCellUp()) {
            // Only a lowered cell in view: the Hive tipped, the OTHER cell is up. Aim at its stored front.
            upCell = 1 - seen;
            if (targetCell != firstTag + wantedCellOr(upCell) * ShotConfig.TAGS_PER_BASKET) clearTarget();
            selectStoredTarget();
            return;
        }
        upCell = seen;

        double x = pivotX(sample.x, sample.heading), y = pivotY(sample.y, sample.heading);
        double cameraHeading = sample.heading + sample.angle;
        double forward = tracker.getAimForwardInches(), right = tracker.getAimRightInches();
        double seenX = x + forward * Math.cos(cameraHeading) + right * Math.sin(cameraHeading);
        double seenY = y + forward * Math.sin(cameraHeading) - right * Math.cos(cameraHeading);
        if (!Double.isFinite(seenX) || !Double.isFinite(seenY) || sample.time <= cellSeenAt[seen]) return;

        // Confidence uses tag geometry, capture age and motion between pose samples.
        Sample newest = history.peekLast();
        double angularRate = newest != null && newest.time > sample.time + 1e-3
                ? TurretMath.wrap(newest.heading + newest.angle - sample.heading - sample.angle)
                    / (newest.time - sample.time) : 0;
        double quality = ControlExperiments.WEIGHTED_VISION
                ? ControlExperiments.visionWeight(tracker.getTagCount(), tracker.getCentreSpreadInches(), age, angularRate) : 1;
        if (quality <= 0) return;
        double measuredHeight = tracker.getAimHeightInches();
        // Store / correct this cell's front: first sighting sets it, the next frames are averaged, then slow nudges.
        boolean first = !cellKnown[seen] || cellDerived[seen];
        if (first) {
            cellX[seen] = seenX;
            cellY[seen] = seenY;
            cellFrames[seen] = 1;
            cellWeight[seen] = quality;
            cellHeight[seen] = measuredHeight;
        } else {
            if (Math.hypot(seenX - cellX[seen], seenY - cellY[seen]) > maxTargetStepIn()) return;   // bad read
            cellFrames[seen]++;
            double dt = sample.time - cellSeenAt[seen];
            cellWeight[seen] += quality;
            double gain = cellFrames[seen] <= AVERAGE_FRAMES ? quality / cellWeight[seen]
                    : 1 - Math.exp(-quality * Math.max(0, dt) / Math.max(1e-3, CORRECTION_FILTER_SEC));
            cellX[seen] += gain * (seenX - cellX[seen]);
            cellY[seen] += gain * (seenY - cellY[seen]);
            if (Double.isFinite(measuredHeight)) cellHeight[seen] = Double.isFinite(cellHeight[seen])
                    ? cellHeight[seen] + gain * (measuredHeight - cellHeight[seen]) : measuredHeight;
        }
        lastConfidence = quality;
        cellKnown[seen] = true;
        cellDerived[seen] = false;
        cellSeenAt[seen] = sample.time;

        // The other cell: straight back through the Hive from this one's front, along the way the Hive faces.
        int other = 1 - seen;
        if (!cellKnown[other] || cellDerived[other]) {
            double oX = tracker.getOutForward() * Math.cos(cameraHeading) + tracker.getOutRight() * Math.sin(cameraHeading);
            double oY = tracker.getOutForward() * Math.sin(cameraHeading) - tracker.getOutRight() * Math.cos(cameraHeading);
            double ox = cellX[seen] - HIVE_CELL_SPACING_IN * oX, oy = cellY[seen] - HIVE_CELL_SPACING_IN * oY;
            if (!cellKnown[other] || tracker.isOutFitted()) {
                // A guess from one tag at first; frames with 2+ tags (a fitted Hive direction) average it in.
                int n = tracker.isOutFitted() ? ++cellFrames[other] : 1;
                double g = cellKnown[other] ? Math.max(1.0 / Math.max(1, n), 0.1) : 1.0;
                cellX[other] += g * (ox - cellX[other]);
                cellY[other] += g * (oy - cellY[other]);
                if (!cellKnown[other]) { cellX[other] = ox; cellY[other] = oy; }
                cellKnown[other] = true;
                cellDerived[other] = true;
                if (Double.isFinite(cellHeight[seen])) cellHeight[other] = cellHeight[seen];
            }
        }

        if (wantedCell() == seen) {
            targetX = cellX[seen];
            targetY = cellY[seen];
            targetCell = firstTag + seen * ShotConfig.TAGS_PER_BASKET;
            lastObservation = sample.time;
        } else {
            selectStoredTarget();   // the driver locked the other side: keep aiming at its stored front
        }
    }

    private int wantedCellOr(int fallback) {
        int c = wantedCell();
        return c >= 0 ? c : fallback;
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
    public double targetHeight() {
        int c = wantedCell();
        return c >= 0 && cellKnown[c] ? cellHeight[c] : Double.NaN;
    }
    public double confidence(double now) {
        return hasTarget() ? lastConfidence * Math.exp(-Math.max(0, now - lastObservation) / 0.5) : 0;
    }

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
