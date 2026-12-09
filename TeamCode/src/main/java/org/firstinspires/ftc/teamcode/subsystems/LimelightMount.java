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

    private LimelightMount() { }

    public static boolean calibrated() { return Double.isFinite(FORWARD_METERS); }
}
