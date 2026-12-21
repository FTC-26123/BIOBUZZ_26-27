package org.firstinspires.ftc.teamcode.Auton;

/** Conservative timing estimator: never reduces the pre-existing park margins. Pure Java for desktop checks. */
public final class AutoTimeBudget {
    private double shotInterval = Double.NaN, routeScale = 1;
    public void reset() { shotInterval = Double.NaN; routeScale = 1; }
    public void observeShotInterval(double seconds) {
        if (!Double.isFinite(seconds) || seconds <= 0 || seconds > 5) return;
        shotInterval = Double.isFinite(shotInterval) ? 0.7 * shotInterval + 0.3 * seconds : seconds;
    }
    public void observeRoute(double expected, double actual) {
        if (!Double.isFinite(expected) || !Double.isFinite(actual) || expected < 0.5 || actual <= 0) return;
        double ratio = Math.max(1, Math.min(2.5, actual / expected));
        routeScale = Math.max(1, 0.7 * routeScale + 0.3 * ratio);
    }
    public double routeSeconds(double baseline) { return baseline * routeScale; }
    public double volleySeconds(int balls, double baselinePerBall) {
        if (balls <= 0) return 0;
        double per = Double.isFinite(shotInterval) ? Math.max(baselinePerBall, shotInterval * 1.15) : baselinePerBall;
        return balls * Math.max(0, per);
    }
    public int affordableBalls(double now, double deadline, double reserved, int requested, double perBall) {
        if (!Double.isFinite(now) || !Double.isFinite(deadline) || !Double.isFinite(reserved)
                || !Double.isFinite(perBall) || perBall <= 0) return 0;
        return Math.max(0, Math.min(requested, (int) Math.floor((deadline - now - reserved) / perBall)));
    }
}
