package org.firstinspires.ftc.teamcode.subsystems;

/** One finite feedforward pulse per feeder opening, before the measured load dip. */
public final class FeedRecovery {
    private double openAt = Double.NaN;
    public void open(double now) { openAt = now; }
    public void clear() { openAt = Double.NaN; }

    /** Until this opening is timed, assume the whole delay remains. */
    public double remainingReleaseSec(double now, double configuredDelay) {
        if (!Double.isFinite(configuredDelay)) return 0;
        double delay = ControlExperiments.clamp(configuredDelay, 0, 0.35);
        if (!Double.isFinite(now) || !Double.isFinite(openAt) || now < openAt) return delay;
        return Math.max(0, delay - (now - openAt));
    }

    public double extraDuty(double now, double contactSec, double maxDuty, double error, double overspeedLimit) {
        if (!Double.isFinite(now) || !Double.isFinite(openAt) || !Double.isFinite(contactSec)
                || !Double.isFinite(maxDuty) || !Double.isFinite(error) || !Double.isFinite(overspeedLimit)
                || error < -Math.max(0, overspeedLimit) || now < openAt) return 0;
        double elapsed = now - openAt;
        double contact = ControlExperiments.clamp(contactSec, 0.04, 0.30);
        // Pulse peaks just before expected contact and disappears shortly afterwards.
        double start = Math.max(0, contact - 0.07), end = contact + 0.08;
        if (elapsed < start || elapsed > end) return 0;
        double shape = elapsed <= contact
                ? (elapsed - start) / (contact - start)
                : (end - elapsed) / (end - contact);
        return ControlExperiments.clamp(maxDuty, 0, 0.15) * ControlExperiments.clamp(shape, 0, 1);
    }
}
