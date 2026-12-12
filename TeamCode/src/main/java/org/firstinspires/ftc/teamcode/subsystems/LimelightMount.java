package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Where the Limelight sits on the robot. The ONLY copy: TeleOp, autonomous, Robot Settings and the
 * Limelight Check OpMode all read and write these fields.
 */
public final class LimelightMount {
    /** MEASURED on the robot: floor to lens centre, and lens left/right of the centre line. */
    public static final double MEASURED_HEIGHT_IN = 15.5, MEASURED_RIGHT_IN = 0;
    public static double HEIGHT_METERS = MEASURED_HEIGHT_IN * 0.0254;
    /** Camera tilt above horizontal. */
    public static double PITCH_DEGREES = 40;
    /** Turret pivot to lens, forward, with the turret pointing forward (the camera turns with the turret). */
    public static double FORWARD_METERS = 7 * 0.0254;
    public static double RIGHT_METERS = MEASURED_RIGHT_IN * 0.0254;
    /** Tags higher than this = the basket is UP (Robot Settings > Auto DOWN side). */
    public static double BASKET_UP_TAG_HEIGHT_IN = 43.7;
    /**
     * Turret tracking counts a cell as UP this far BELOW the line above (camera height error, tilt, a slightly
     * low cell). Once UP it stays UP until it is another 3 in lower, so it does not flicker at the edge.
     */
    public static double UP_MARGIN_IN = 6;
    /** Extra drop before an UP cell counts as DOWN again. */
    public static final double UP_HYSTERESIS_IN = 3;

    /**
     * TeleOp / test OpModes: true (margin + hysteresis on). The turret AUTO sets it false so its raised / lowered
     * cell decisions use exactly Basket up tag in, as before. Every OpMode sets it in init (it is static).
     */
    public static boolean teleOpVision = true;   // also the looser HiveMotion timing

    /** Tag height (in) that counts as UP; with the margin on it is lower, and lower again when already UP. */
    public static double upThreshold(boolean wasUp) {
        if (!teleOpVision) return BASKET_UP_TAG_HEIGHT_IN;
        return BASKET_UP_TAG_HEIGHT_IN - UP_MARGIN_IN - (wasUp ? UP_HYSTERESIS_IN : 0);
    }

    /**
     * Below this every seen tag of a cell = it is LOWERED. Auto: Basket up tag in - 4 (unchanged). TeleOp: 2 in
     * under the lowest UP line, so a cell is never UP and LOWERED at the same time.
     */
    public static double downThreshold() {
        return teleOpVision ? upThreshold(true) - 2 : BASKET_UP_TAG_HEIGHT_IN - 4;
    }

    private LimelightMount() { }

    public static boolean calibrated() { return Double.isFinite(FORWARD_METERS); }
}
