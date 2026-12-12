package org.firstinspires.ftc.teamcode.subsystems;

import java.util.HashMap;
import java.util.Map;

/** Classifies fresh alliance AprilTags using changes in measured tag height. Times are seconds. */
public final class HiveMotion {
    public enum State { UNKNOWN, TIPPING, SETTLING, STABLE }

    private static final double SAMPLE_WINDOW = 0.14;
    private static final double MAX_GAP = 0.35;        // a dropped frame or two does not restart it
    private static final double MOVE_INCHES = 5.5;     // camera noise at range stays under this
    private static final double TIP_HOLD = 0.45;
    private static final double STABLE_DWELL = 0.25;   // locks on sooner (the search stops for 0.7 s)

    private final Map<Integer, Height> heights = new HashMap<>();
    private double lastFrame = Double.NEGATIVE_INFINITY;
    private double stableSince = Double.NaN;
    private double tippingUntil = Double.NEGATIVE_INFINITY;
    private int cell = -1;
    private boolean raised;

    public void accept(double time, int raisedCell, int[] ids, double[] inches) {
        if (!Double.isFinite(time) || time <= lastFrame) return;
        boolean measured = false;
        for (double height : inches) measured |= Double.isFinite(height);
        if (!measured) return;
        if (time - lastFrame > MAX_GAP) {
            heights.clear();
            stableSince = Double.NaN;
        }
        lastFrame = time;
        boolean moving = raisedCell >= 0 && cell >= 0 && raisedCell != cell;
        int movers = 0;
        double largestMotion = 0;

        for (int i = 0; i < ids.length; i++) {
            if (!Double.isFinite(inches[i])) continue;
            Height prior = heights.get(ids[i]);
            if (prior == null || time - prior.time > MAX_GAP) {
                heights.put(ids[i], new Height(time, inches[i]));
            } else if (time - prior.time >= SAMPLE_WINDOW) {
                double shift = Math.abs(inches[i] - prior.inches);
                if (shift >= MOVE_INCHES) movers++;
                largestMotion = Math.max(largestMotion, shift);
                heights.put(ids[i], new Height(time, inches[i]));
            }
        }

        moving |= movers >= 2 || largestMotion >= 10;
        raised = raisedCell >= 0;
        if (raised) cell = raisedCell;
        if (moving) tippingUntil = time + TIP_HOLD;

        if (!raised || time < tippingUntil) {
            stableSince = Double.NaN;
        } else if (Double.isNaN(stableSince)) {
            stableSince = time;
        }
    }

    public void reset() {
        heights.clear();
        lastFrame = tippingUntil = Double.NEGATIVE_INFINITY;
        stableSince = Double.NaN;
        cell = -1;
        raised = false;
    }

    public State state(double now) {
        if (now - lastFrame > MAX_GAP) return State.UNKNOWN;
        if (now < tippingUntil) return State.TIPPING;
        if (!raised) return State.UNKNOWN;
        return now - stableSince >= STABLE_DWELL ? State.STABLE : State.SETTLING;
    }

    private static final class Height {
        final double time, inches;
        Height(double time, double inches) {
            this.time = time;
            this.inches = inches;
        }
    }
}
