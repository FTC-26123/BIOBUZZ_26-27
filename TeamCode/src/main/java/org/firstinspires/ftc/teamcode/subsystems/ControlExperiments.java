package org.firstinspires.ftc.teamcode.subsystems;

/** Bounded, opt-in improvements. Robot Settings > Control experiments; never silently replace a tuned baseline. */
public final class ControlExperiments {
    private ControlExperiments() {}
    public static boolean BALLISTIC_INTERCEPT = false;
    public static boolean WEIGHTED_VISION = false;
    public static boolean PREDICTIVE_RECOVERY = false;
    public static boolean GAIN_SCHEDULING = false;
    public static boolean ADAPTIVE_AUTO_BUDGET = false;
    public static boolean CSV_LOG = false;
    // Ablation switches: leave ON during matches. OFF is for controlled comparison trials only.
    public static boolean COMPENSATE_CAMERA_LATENCY = true;
    public static boolean ODOMETRY_FALLBACK = true;
    public static boolean TURRET_RATE_FEEDFORWARD = true;
    public static double RELEASE_DELAY_SEC = 0.10;
    public static double RECOVERY_EXTRA_DUTY = 0.06;
    public static double RECOVERY_CONTACT_SEC = 0.10;
    public static double NEAR_TARGET_KP_SCALE = 0.75;

    public static double clamp(double x, double min, double max) {
        return Math.max(min, Math.min(max, x));
    }

    /** 0..1 reliability proxy, not a statistical probability. Age, motion, geometry and agreement all matter. */
    public static double visionWeight(int tags, double spreadIn, double ageSec, double angularRateRadSec) {
        if (tags < 1 || !Double.isFinite(ageSec) || ageSec < 0 || !Double.isFinite(angularRateRadSec)) return 0;
        double count = clamp(tags / 3.0, 0.25, 1);
        double spread = Double.isFinite(spreadIn) && spreadIn >= 0
                ? 1 / (1 + Math.pow(spreadIn / 3, 2)) : 0.4;
        return clamp(count * spread * Math.exp(-ageSec / 0.18)
                / (1 + 0.15 * Math.abs(angularRateRadSec)), 0.05, 1);
    }

    /** Smooth bounded gain scheduling around the target; no online changes to stored gains. */
    public static double gainScale(double absErrorDeg, double nearScale) {
        if (!Double.isFinite(absErrorDeg) || !Double.isFinite(nearScale)) return 1;
        double x = clamp((Math.abs(absErrorDeg) - 2) / 12, 0, 1);
        return clamp(nearScale, 0.5, 1) + (1 - clamp(nearScale, 0.5, 1)) * x * x * (3 - 2 * x);
    }
}
