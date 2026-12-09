package org.firstinspires.ftc.teamcode.subsystems;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Works out the Limelight's PITCH and FORWARD offset with NO tape measure, from tag sightings taken at several
 * robot poses known from odometry (Pinpoint).
 *
 * <p>Idea: a tag on the field does not move. For each station we know where the robot is (odometry) and where
 * each tag is relative to the camera. With the RIGHT pitch and forward offset, every station puts each tag at the
 * SAME field spot and the SAME height. With a wrong pitch the tag drifts as the robot backs away (and its height
 * changes); with a wrong forward offset the tag swings sideways as the robot turns. So the solver picks the pitch
 * and forward offset that make every tag hold still. Driving back fixes pitch; turning in place fixes forward.
 *
 * <p>Camera axes: x right, y down, z out of the lens (metres, Limelight camera space). Odometry: inches, heading
 * radians counter-clockwise. Camera height and left/right are measured and passed in.
 *
 * <p>Pure Java (no hardware) so it can be checked off the robot.
 */
public final class CameraMountSolver {

    /** One stop of the robot: its pose and the averaged camera-space position of each tag it saw. */
    public static final class Station {
        public final double x, y, heading;
        public final Map<Integer, double[]> tags = new HashMap<>();
        public Station(double xIn, double yIn, double headingRad) { x = xIn; y = yIn; heading = headingRad; }
    }

    public static final class Result {
        public double pitchDeg, forwardIn;
        /** RMS of how far each tag's field position wanders between stations (inches). Small = good. */
        public double spreadIn;
        /** RMS of how much each tag's height wanders between stations (inches). */
        public double heightSpreadIn;
        /** Mean tag height (inches) - should match the real sticker height. */
        public double tagHeightIn;
        /** false when the robot did not turn enough to pin down the forward offset (it was kept as given). */
        public boolean forwardSolved;
        public double travelIn, turnDeg;
        public int stationsUsed, sightings;
    }

    private static final double M = 0.0254;

    /**
     * @param heightIn  floor to lens (measured)
     * @param rightIn   lens right of the robot centre line (measured)
     * @param forwardGuessIn used as the answer when the turns are too small to solve it
     */
    public static Result solve(List<Station> stations, double heightIn, double rightIn, double forwardGuessIn) {
        List<Station> use = new ArrayList<>();
        for (Station s : stations) if (!s.tags.isEmpty()) use.add(s);
        if (use.size() < 3) return null;

        double minH = Double.POSITIVE_INFINITY, maxH = Double.NEGATIVE_INFINITY, maxTravel = 0;
        double h0 = use.get(0).heading;
        for (Station s : use) {
            double rel = Math.atan2(Math.sin(s.heading - h0), Math.cos(s.heading - h0));   // no wrap at +/-180
            minH = Math.min(minH, rel);
            maxH = Math.max(maxH, rel);
            maxTravel = Math.max(maxTravel, Math.hypot(s.x - use.get(0).x, s.y - use.get(0).y));
        }
        boolean solveForward = Math.toDegrees(maxH - minH) >= 15;

        // Coarse grid, then two finer passes around the best point.
        double bestP = 0, bestF = forwardGuessIn, best = Double.POSITIVE_INFINITY;
        double pFrom = -10, pTo = 80, pStep = 0.5;
        double fFrom = solveForward ? -20 : forwardGuessIn, fTo = solveForward ? 20 : forwardGuessIn, fStep = 0.5;
        for (int pass = 0; pass < 3; pass++) {
            for (double p = pFrom; p <= pTo + 1e-9; p += pStep) {
                for (double f = fFrom; f <= fTo + 1e-9; f += fStep) {
                    double c = cost(use, p, f, heightIn, rightIn, null);
                    if (c < best) { best = c; bestP = p; bestF = f; }
                }
            }
            pFrom = bestP - 2 * pStep; pTo = bestP + 2 * pStep; pStep /= 10;
            if (solveForward) { fFrom = bestF - 2 * fStep; fTo = bestF + 2 * fStep; fStep /= 10; }
        }
        Result r = new Result();
        r.pitchDeg = bestP;
        r.forwardIn = bestF;
        r.forwardSolved = solveForward;
        r.travelIn = maxTravel;
        r.turnDeg = Math.toDegrees(maxH - minH);
        r.stationsUsed = use.size();
        cost(use, bestP, bestF, heightIn, rightIn, r);
        return r;
    }

    /**
     * Sum over tags of (squared wander of the field position) + (squared wander of the height), inches^2.
     * Fills the spread numbers of {@code out} when given.
     */
    static double cost(List<Station> st, double pitchDeg, double forwardIn, double heightIn, double rightIn,
                       Result out) {
        double p = Math.toRadians(pitchDeg), cp = Math.cos(p), sp = Math.sin(p);
        Map<Integer, double[]> sums = new HashMap<>();   // id -> {sx, sy, su, sxx+syy, suu, n}
        for (Station s : st) {
            double ch = Math.cos(s.heading), sh = Math.sin(s.heading);
            for (Map.Entry<Integer, double[]> e : s.tags.entrySet()) {
                double[] c = e.getValue();
                double fwd = (c[2] * cp + c[1] * sp) / M + forwardIn;
                double right = c[0] / M + rightIn;
                double up = heightIn + (c[2] * sp - c[1] * cp) / M;
                double wx = s.x + fwd * ch + right * sh;
                double wy = s.y + fwd * sh - right * ch;
                double[] a = sums.get(e.getKey());
                if (a == null) { a = new double[6]; sums.put(e.getKey(), a); }
                a[0] += wx; a[1] += wy; a[2] += up; a[3] += wx * wx + wy * wy; a[4] += up * up; a[5]++;
            }
        }
        double total = 0, pos = 0, hgt = 0, hsum = 0;
        int n = 0, ids = 0;
        for (double[] a : sums.values()) {
            if (a[5] < 2) continue;
            double k = a[5];
            double vPos = a[3] - (a[0] * a[0] + a[1] * a[1]) / k;
            double vUp = a[4] - a[2] * a[2] / k;
            total += vPos + vUp;
            pos += vPos;
            hgt += vUp;
            hsum += a[2];
            n += (int) k;
            ids++;
        }
        if (out != null) {
            out.sightings = n;
            out.spreadIn = n == 0 ? Double.NaN : Math.sqrt(Math.max(0, pos) / n);
            out.heightSpreadIn = n == 0 ? Double.NaN : Math.sqrt(Math.max(0, hgt) / n);
            out.tagHeightIn = n == 0 ? Double.NaN : hsum / n;
        }
        return ids == 0 ? Double.POSITIVE_INFINITY : total;
    }
}
