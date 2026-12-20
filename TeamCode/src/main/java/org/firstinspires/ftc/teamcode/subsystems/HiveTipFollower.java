package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Driver locked one Hive side and the Hive tipped: once the camera has seen that side LOWERED for
 * {@link #TIP_SWITCH_SEC}, the lock flips to the other side by itself (AUTO always follows the UP side anyway).
 */
public final class HiveTipFollower {
    /** How long the locked side must be seen lowered before the lock flips, seconds. */
    public static double TIP_SWITCH_SEC = 0.4;

    private double loweredSince = Double.NaN;

    /** @return the lock to use from now on (-1 = AUTO, 0 / 1 = that side). */
    public int follow(int lockedCell, TargetTracker tracker, double nowSec) {
        if (lockedCell < 0 || tracker == null || !tracker.isVisible() || tracker.getTrackedCell() != lockedCell) {
            if (lockedCell < 0 || (tracker != null && tracker.isVisible())) loweredSince = Double.NaN;
            return lockedCell;
        }
        if (tracker.isCellUp()) {
            loweredSince = Double.NaN;
            return lockedCell;
        }
        if (Double.isNaN(loweredSince)) {
            loweredSince = nowSec;
            return lockedCell;
        }
        if (nowSec - loweredSince >= TIP_SWITCH_SEC) {
            loweredSince = Double.NaN;
            return 1 - lockedCell;
        }
        return lockedCell;
    }
}
