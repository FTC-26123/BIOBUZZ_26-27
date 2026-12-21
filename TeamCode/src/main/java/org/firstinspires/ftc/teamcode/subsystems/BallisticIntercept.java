package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Fixed-elevation interception with a moving launcher. Units: inches, seconds, radians.
 * No FTC dependencies; deliberately does not model drag, spin, or a rotating barrel's tangential velocity.
 */
public final class BallisticIntercept {
    private BallisticIntercept() {}
    private static final double G = 386.09;
    private static final int BRACKETS = 64, BISECTIONS = 30;

    public static final class Solution {
        public final double bearingRad, flightSec, equivalentDistanceIn, ballSpeedInPerSec;
        Solution(double bearing, double t, double distance, double speed) {
            bearingRad = bearing; flightSec = t;
            equivalentDistanceIn = distance; ballSpeedInPerSec = speed;
        }
    }

    /**
     * @param dx target relative to the predicted turret pivot at release, world X
     * @param dy target relative to the predicted turret pivot at release, world Y
     * @param vx inherited pivot velocity, world X
     * @param vy inherited pivot velocity, world Y
     * @param height target height minus exit height
     * @param exitOffset horizontal pivot-to-exit distance in the firing direction
     * @param angle fixed launch elevation
     * @return earliest physically feasible intercept or null; never emits NaN commands
     */
    public static Solution solve(double dx, double dy, double vx, double vy, double height,
                                 double exitOffset, double angle) {
        if (!finite(dx, dy, vx, vy, height, exitOffset, angle) || Math.abs(exitOffset) > 30
                || angle <= Math.toRadians(2) || angle >= Math.toRadians(88)
                || Math.hypot(vx, vy) > 150 || Math.hypot(dx, dy) < 1) return null;
        double tan = Math.tan(angle), cos = Math.cos(angle);
        // Find a bracket of f(t) = (|r-vt|-offset)tan(theta) - g*t^2/2 - height.
        // Scanning instead of unbounded Newton iterations avoids divergence and nonpositive roots.
        double low = 0.005;
        double fl = residual(dx, dy, vx, vy, height, exitOffset, tan, low);
        for (int i = 1; i <= BRACKETS; i++) {
            double high = 0.005 + i * (2.5 - 0.005) / BRACKETS;
            double fh = residual(dx, dy, vx, vy, height, exitOffset, tan, high);
            if (fl == 0 || fh == 0 || Math.signum(fl) != Math.signum(fh)) {
                double a = low, b = high, fa = fl;
                for (int j = 0; j < BISECTIONS; j++) {
                    double m = (a + b) * 0.5;
                    double fm = residual(dx, dy, vx, vy, height, exitOffset, tan, m);
                    if (Math.signum(fm) == Math.signum(fa) && fa != 0) { a = m; fa = fm; }
                    else b = m;
                }
                double t = (a + b) * 0.5;
                double rx = dx - vx * t, ry = dy - vy * t;
                double d = Math.hypot(rx, ry), horizontal = d - exitOffset;
                double speed = horizontal / (cos * t);
                if (horizontal > 1 && speed > 0 && Double.isFinite(speed)) {
                    return new Solution(Math.atan2(ry, rx), t, d, speed);
                }
            }
            low = high; fl = fh;
        }
        return null;
    }

    private static double residual(double dx, double dy, double vx, double vy, double h,
                                   double offset, double tan, double t) {
        return (Math.hypot(dx - vx * t, dy - vy * t) - offset) * tan - G * t * t / 2 - h;
    }

    private static boolean finite(double... values) {
        for (double v : values) if (!Double.isFinite(v)) return false;
        return true;
    }
}
