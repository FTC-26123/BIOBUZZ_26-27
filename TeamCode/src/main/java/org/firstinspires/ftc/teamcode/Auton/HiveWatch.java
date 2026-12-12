package org.firstinspires.ftc.teamcode.Auton;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.subsystems.InSimulator;
import org.firstinspires.ftc.teamcode.subsystems.LimelightMount;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;

/**
 * Watches ONE of our Hive cells through the Limelight and says whether it is UP or DOWN, with debouncing:
 * the cell has to look the same way for a while (it swings when it tips) and a short loss of the tags (a ball in
 * front of the lens) does not reset anything. It reads the heights of that cell's own 4 tags straight from the
 * frame, so the other cell being in view never counts. UP = tags at least LimelightMount.upThreshold high.
 */
public final class HiveWatch {
    private static final double MAX_FRAME_AGE_MS = 150;

    private int cell = -1;
    private double upSince = -1, downSince = -1, lastSeen = Double.NEGATIVE_INFINITY;
    private boolean everSeen = false, wasUp = false;
    private double lastTagHeight = Double.NaN;

    /** Starts watching another cell (0 = tags first..first+3, 1 = first+4..first+7). Forgets the previous one. */
    public void watch(int cell) {
        if (cell == this.cell) return;
        this.cell = cell;
        upSince = downSince = -1;
        lastSeen = Double.NEGATIVE_INFINITY;
        lastConfirmed = 0;
        everSeen = wasUp = false;
        lastTagHeight = Double.NaN;
    }

    public int cell() { return cell; }

    public void update(LLResult frame, boolean blue, double now) {
        double height = cellHeightInches(frame, blue);
        if (Double.isFinite(height)) {
            everSeen = true;
            lastSeen = now;
            lastTagHeight = height;
            wasUp = height >= LimelightMount.upThreshold(wasUp);
            if (wasUp) {
                downSince = -1;
                if (upSince < 0) upSince = now;
            } else {
                upSince = -1;
                if (downSince < 0) downSince = now;
            }
        } else if (now - lastSeen > AutoConfig.HIVE_VIEW_GRACE_SEC) {
            upSince = downSince = -1;
        }
    }

    /** Mean height (inches above the floor) of the watched cell's tags in this frame, NaN if none usable. */
    private double cellHeightInches(LLResult frame, boolean blue) {
        if (cell < 0 || frame == null || !frame.isValid() || frame.getStaleness() > MAX_FRAME_AGE_MS) return Double.NaN;
        if (!InSimulator.YES && frame.getPipelineIndex() != ShotConfig.APRILTAG_PIPELINE) return Double.NaN;
        if (frame.getFiducialResults() == null) return Double.NaN;
        int first = (blue ? ShotConfig.BLUE_FIRST_TAG : ShotConfig.RED_FIRST_TAG) + cell * ShotConfig.TAGS_PER_BASKET;
        double pitch = Math.toRadians(LimelightMount.PITCH_DEGREES), sum = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult tag : frame.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < first || id >= first + ShotConfig.TAGS_PER_BASKET) continue;
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.METER);
            if (!(p.z > 0.05) || !Double.isFinite(p.x) || !Double.isFinite(p.y)) continue;
            sum += (LimelightMount.HEIGHT_METERS + p.z * Math.sin(pitch) - p.y * Math.cos(pitch)) / 0.0254;
            n++;
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** UP without a break for TIP_CONFIRM_SEC. */
    public boolean confirmedUp(double now) { return upSince >= 0 && now - upSince >= AutoConfig.TIP_CONFIRM_SEC; }

    /** DOWN without a break for DOWN_CONFIRM_SEC. */
    public boolean confirmedDown(double now) { return downSince >= 0 && now - downSince >= AutoConfig.DOWN_CONFIRM_SEC; }

    /** DOWN without a break for at least {@code seconds}. */
    public boolean downFor(double now, double seconds) { return downSince >= 0 && now - downSince >= seconds; }

    public boolean everSeen() { return everSeen; }

    private int lastConfirmed = 0;   // +1 UP, -1 DOWN, 0 never confirmed (since watch())

    /** Last CONFIRMED state of this cell: +1 UP, -1 DOWN, 0 never. Kept while the cell is out of view. */
    public int lastConfirmed(double now) {
        if (confirmedUp(now)) lastConfirmed = 1;
        else if (confirmedDown(now)) lastConfirmed = -1;
        return lastConfirmed;
    }

    public String text(double now) {
        if (cell < 0) return "-";
        String state = confirmedUp(now) ? "UP" : confirmedDown(now) ? "DOWN"
                : upSince >= 0 ? "up?" : downSince >= 0 ? "down?" : everSeen ? "not in view" : "never seen";
        return String.format(java.util.Locale.US, "cell %d %s (tags %.1f in, UP at %.1f)", cell, state, lastTagHeight,
                LimelightMount.upThreshold(wasUp));
    }
}
