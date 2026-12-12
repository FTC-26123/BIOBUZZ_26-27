package org.firstinspires.ftc.teamcode.Auton;

import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;

/**
 * Watches ONE of our Hive cells through the Limelight and says whether it is UP or DOWN, with debouncing:
 * the cell has to look the same way for a while (it swings when it tips) and a short loss of the tags (a ball in
 * front of the lens) does not reset anything. Call {@link #update} every loop after the tracker was updated with
 * its locked cell set to {@link #cell}.
 */
public final class HiveWatch {
    private int cell = -1;
    private double upSince = -1, downSince = -1, lastSeen = Double.NEGATIVE_INFINITY;
    private boolean everSeen = false;
    private double lastTagHeight = Double.NaN;

    /** Starts watching another cell (forgets everything about the previous one). */
    public void watch(int cell) {
        if (cell == this.cell) return;
        this.cell = cell;
        upSince = downSince = -1;
        lastSeen = Double.NEGATIVE_INFINITY;
        lastConfirmed = 0;
        everSeen = false;
        lastTagHeight = Double.NaN;
    }

    public int cell() { return cell; }

    public void update(TargetTracker tracker, double now) {
        boolean seen = tracker != null && tracker.isVisible() && tracker.getTrackedCell() == cell;
        if (seen) {
            everSeen = true;
            lastSeen = now;
            lastTagHeight = tracker.getTagHeightInches();
            if (tracker.isCellUp()) {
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
        return String.format(java.util.Locale.US, "cell %d %s (tags %.1f in)", cell, state, lastTagHeight);
    }
}
