package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Locale;

/**
 * Finds the flywheel SPEED WINDOW at one spot from shot results, and picks the next speed to try.
 *
 * <p>After every ball the driver says what it did: SCORED, SHORT (fell short / hit the front lip) or LONG (went
 * over / bounced out the back). The finder keeps four numbers:
 * <ul>
 *   <li>highest speed that was SHORT, lowest speed that was LONG</li>
 *   <li>lowest and highest speed that SCORED</li>
 * </ul>
 * and then halves the gap at each edge of the window until both edges are known to within {@link #EDGE_STEP}.
 * The answer is the middle of the window. Typically 6 to 9 balls per spot.
 *
 * <p>Pure Java (no hardware) so it can be checked off the robot.
 */
public final class ShotWindowFinder {
    public enum Result { SCORED, SHORT, LONG }

    /** First jump when nothing has scored yet (ticks/sec). */
    public static double SEARCH_STEP = 60;
    /** An edge is "found" once the gap between a miss and a score is at most this (ticks/sec). */
    public static double EDGE_STEP = 20;
    /** Speeds are rounded to this (ticks/sec). */
    public static double ROUND = 5;

    private double next;
    private double maxShort = Double.NEGATIVE_INFINITY, minLong = Double.POSITIVE_INFINITY;
    private double scoredLo = Double.POSITIVE_INFINITY, scoredHi = Double.NEGATIVE_INFINITY;
    private int balls = 0, scored = 0;
    private final double start;
    private final java.util.List<double[]> history = new java.util.ArrayList<>();

    public ShotWindowFinder(double startSpeed) { start = startSpeed; next = round(startSpeed); }

    /** The speed this spot started from. */
    public double startSpeed() { return start; }

    /** Every ball so far: {speed, result ordinal}. Replaying them rebuilds the same finder. */
    public java.util.List<double[]> history() { return java.util.Collections.unmodifiableList(history); }

    /** Records one ball fired at {@code speed}. Updates {@link #nextSpeed()}. */
    public void record(double speed, Result r) {
        history.add(new double[] {speed, r.ordinal()});
        balls++;
        switch (r) {
            case SCORED:
                scored++;
                scoredLo = Math.min(scoredLo, speed);
                scoredHi = Math.max(scoredHi, speed);
                break;
            case SHORT: maxShort = Math.max(maxShort, speed); break;
            case LONG:  minLong = Math.min(minLong, speed); break;
        }
        next = round(choose());
    }

    private double choose() {
        boolean shortKnown = maxShort > Double.NEGATIVE_INFINITY, longKnown = minLong < Double.POSITIVE_INFINITY;
        if (scored == 0) {
            if (shortKnown && longKnown) return (maxShort + minLong) / 2;
            if (shortKnown) return maxShort + SEARCH_STEP;
            if (longKnown) return minLong - SEARCH_STEP;
            return next;
        }
        // Low edge: between the highest SHORT and the lowest SCORE.
        if (!lowEdgeFound()) return shortKnown && maxShort < scoredLo ? (maxShort + scoredLo) / 2 : scoredLo - SEARCH_STEP;
        if (!highEdgeFound()) return longKnown && minLong > scoredHi ? (scoredHi + minLong) / 2 : scoredHi + SEARCH_STEP;
        return recommended();
    }

    private boolean lowEdgeFound() {
        if (maxShort == Double.NEGATIVE_INFINITY || scored == 0) return false;
        return scoredLo - maxShort <= EDGE_STEP;   // also true when results overlap (noisy spot)
    }

    private boolean highEdgeFound() {
        if (minLong == Double.POSITIVE_INFINITY || scored == 0) return false;
        return minLong - scoredHi <= EDGE_STEP;
    }

    /** true when both edges of the window are known. */
    public boolean isDone() { return lowEdgeFound() && highEdgeFound(); }

    /** Best guess at the low edge of the window (NaN until something scored). */
    public double lowEdge() {
        if (scored == 0) return Double.NaN;
        return maxShort > Double.NEGATIVE_INFINITY && maxShort < scoredLo ? (maxShort + scoredLo) / 2 : scoredLo;
    }

    /** Best guess at the high edge of the window (NaN until something scored). */
    public double highEdge() {
        if (scored == 0) return Double.NaN;
        return minLong < Double.POSITIVE_INFINITY && minLong > scoredHi ? (scoredHi + minLong) / 2 : scoredHi;
    }

    /** Middle of the window (the speed to record), NaN until something scored. */
    public double recommended() {
        return scored == 0 ? Double.NaN : round((lowEdge() + highEdge()) / 2);
    }

    /** Width of the window; under 50 means this distance is risky in a match. */
    public double width() { return scored == 0 ? 0 : highEdge() - lowEdge(); }

    public double nextSpeed() { return next; }

    /** Driver override of the next speed (manual +/-). */
    public void setNextSpeed(double speed) { next = round(speed); }

    public int balls() { return balls; }
    public int scoredCount() { return scored; }

    /** One telemetry line. */
    public String summary() {
        return String.format(Locale.US, "balls %d (scored %d)  short<=%s  score %s..%s  long>=%s",
                balls, scored, f(maxShort), f(scoredLo), f(scoredHi), f(minLong));
    }

    /** What the driver should do next, in words. */
    public String hint() {
        if (scored == 0) {
            if (balls == 0) return "Fire ONE ball (G2 RT), then press A scored / X short / Y long";
            return "Nothing scored yet - keep firing one ball at a time";
        }
        if (!lowEdgeFound()) return "Finding the LOW edge (where balls start falling short)";
        if (!highEdgeFound()) return "Finding the HIGH edge (where balls start going over)";
        return String.format(Locale.US, "WINDOW FOUND: %.0f..%.0f  -> press B to save %.0f", lowEdge(), highEdge(),
                recommended());
    }

    private static String f(double v) {
        return Double.isInfinite(v) ? "-" : String.format(Locale.US, "%.0f", v);
    }

    private static double round(double v) {
        return ROUND <= 0 ? v : Math.round(v / ROUND) * ROUND;
    }
}
