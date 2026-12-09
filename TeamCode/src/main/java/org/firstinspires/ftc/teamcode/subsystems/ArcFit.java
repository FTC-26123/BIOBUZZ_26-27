package org.firstinspires.ftc.teamcode.subsystems;

import java.util.List;

/**
 * Works out the SHOT ARC from measured spots, so the shot model gives the right speed from ANY distance.
 *
 * <p>Each spot = (distance, aim height, flywheel speed that was the middle of the scoring window). The model
 * ({@link ShotCalibration}) is: speed = scale x ballSpeed(distance, height, launch angle). Two unknowns: the real launch
 * angle and the scale. One spot fixes only the scale; two or more spots far apart fix both. The fit tries every
 * angle (0.05 deg steps) and, for each, the least-squares best scale; it keeps the angle with the smallest error.
 *
 * <p>Pure Java (uses only {@link ShotCalibration#ballSpeed(double, double, double)}).
 */
public final class ArcFit {
    private ArcFit() { }

    /** One measured spot. */
    public static final class Spot {
        public final double distanceIn, aimHeightIn, speed, low, high;
        public Spot(double distanceIn, double aimHeightIn, double speed, double low, double high) {
            this.distanceIn = distanceIn;
            this.aimHeightIn = aimHeightIn;
            this.speed = speed;
            this.low = low;
            this.high = high;
        }
    }

    /** Fit result. */
    public static final class Result {
        public final double angleDeg, ticksPerInPerSec, rmsError;
        public final boolean angleFitted;
        Result(double angleDeg, double scale, double rms, boolean angleFitted) {
            this.angleDeg = angleDeg;
            this.ticksPerInPerSec = scale;
            this.rmsError = rms;
            this.angleFitted = angleFitted;
        }
    }

    /** Spots closer together than this (inches) cannot tell the angle apart; only the scale is fitted. */
    public static double MIN_SPREAD_IN = 18;

    /**
     * @param currentAngleDeg used as-is when the spots cannot fix the angle (one spot, or all close together)
     * @return the fit, or null when no spot can be used
     */
    public static Result fit(List<Spot> spots, double currentAngleDeg) {
        if (spots == null || spots.isEmpty()) return null;
        double minD = Double.POSITIVE_INFINITY, maxD = Double.NEGATIVE_INFINITY;
        for (Spot s : spots) { minD = Math.min(minD, s.distanceIn); maxD = Math.max(maxD, s.distanceIn); }
        boolean fitAngle = spots.size() >= 2 && maxD - minD >= MIN_SPREAD_IN;

        double bestAngle = currentAngleDeg, bestScale = Double.NaN, bestErr = Double.POSITIVE_INFINITY;
        double from = fitAngle ? 20 : currentAngleDeg, to = fitAngle ? 80 : currentAngleDeg;
        for (double a = from; a <= to + 1e-9; a += 0.05) {
            double sv = 0, vv = 0;
            boolean ok = true;
            for (Spot s : spots) {
                double v = ShotCalibration.ballSpeed(s.distanceIn, s.aimHeightIn, a);
                if (Double.isNaN(v)) { ok = false; break; }
                sv += s.speed * v;
                vv += v * v;
            }
            if (!ok || vv <= 0) continue;
            double k = sv / vv, err = 0;
            for (Spot s : spots) {
                // Error weighted by the window: a miss inside a wide window matters less.
                double width = Math.max(20, s.high - s.low);
                double e = (s.speed - k * ShotCalibration.ballSpeed(s.distanceIn, s.aimHeightIn, a)) / width;
                err += e * e;
            }
            if (err < bestErr) { bestErr = err; bestAngle = a; bestScale = k; }
        }
        if (Double.isNaN(bestScale)) return null;
        double rms = 0;
        for (Spot s : spots) {
            double e = s.speed - bestScale * ShotCalibration.ballSpeed(s.distanceIn, s.aimHeightIn, bestAngle);
            rms += e * e;
        }
        return new Result(bestAngle, bestScale, Math.sqrt(rms / spots.size()), fitAngle);
    }
}
