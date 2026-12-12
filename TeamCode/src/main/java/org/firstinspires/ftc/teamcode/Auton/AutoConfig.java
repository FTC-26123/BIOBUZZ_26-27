package org.firstinspires.ftc.teamcode.Auton;

/**
 * Every setting for the autonomous programs. The numbers here are only the DEFAULTS: most can be changed on the
 * robot with the "Robot Settings" OpMode (groups "Auto ..."), saved on the Control Hub, no rebuild.
 *
 * <p>Words used here:
 * <ul>
 *   <li>UP side   = we start on the wall in front of our Hive cell that is raised at the start (the "Basket 1"
 *       end, next to our garden). Every UP-side auton starts from the same spot: {@link AutoField#UP_START}.</li>
 *   <li>DOWN side = we start on the opposite wall, in front of our cell that is down at the start. Every
 *       DOWN-side auton starts from the same spot: {@link AutoField#DOWN_START}.</li>
 * </ul>
 * All field positions are in {@link AutoField}; the autons themselves are in {@code Auton/opmodes}.
 */
public final class AutoConfig {
    private AutoConfig() { }

    // =====================================================================
    // ROBOT SIZE (used for parking against the wall and for the garden pickup)
    // =====================================================================
    /** MEASURE: robot length, front bumper to back bumper (inches). */
    public static double ROBOT_LENGTH_IN = 18.0;
    /** MEASURE: robot width, side to side (inches). */
    public static double ROBOT_WIDTH_IN = 16.0;

    // =====================================================================
    // SHOOTING (turret + Limelight distance speed, same code as the turret TeleOps)
    // =====================================================================
    /** Balls loaded by hand before the match. */
    public static int BALLS = 4;
    /**
     * Flywheel speed (ticks/sec) used only until the Limelight / odometry distance gives a speed from the shot
     * model + shot table (the same table the turret TeleOps use). Also the speed if the camera is off.
     */
    public static double FALLBACK_SHOOTER_SPEED = 1515;
    /** true = flywheel speed follows the distance to the Hive (shot model + shot table), like the TeleOps. */
    public static boolean USE_DISTANCE_SPEED = true;
    /** Wait after each ball, at speed, before feeding the next one (seconds). */
    public static double BETWEEN_BALLS_SEC = 0.5;
    /**
     * Feeding with no ball counted for this long: the feed is restarted (a ball stuck at the gate, a missed count),
     * up to FEED_RETRIES times. Only then is the robot taken to be empty. A volley has no time limit of its own:
     * only the parking rule ends it early.
     */
    public static double NO_SHOT_GIVE_UP_SEC = 2.5;
    public static int FEED_RETRIES = 2;
    /** During a volley: off the shot mark (and not rolling onto it) this long -> drive back onto it. */
    public static double RECENTRE_AFTER_SEC = 1.0;
    /** During a volley: turret not on target this long -> accept TURRET_LOOSE_SCALE x the aim tolerance. */
    public static double TURRET_LOOSEN_AFTER_SEC = 1.5;
    public static double TURRET_LOOSE_SCALE = 2.0;
    /** After the last counted ball, keep the flywheel running this long so the ball is clear. */
    public static double AFTER_LAST_SHOT_SEC = 0.3;
    /** Standing shots: feeding allowed within this distance (inches) of the shot mark. */
    public static double ON_MARK_INCHES = 3.0;
    /**
     * SHOOT WHILE MOVING: true = feeding may start while the robot is still rolling onto the shot mark (the turret
     * leads the shot for the robot's speed, the flywheel follows the "moving" distance).
     */
    public static boolean SHOOT_WHILE_MOVING = true;
    /** Moving shots only start this close to the shot mark (inches)... */
    public static double MOVING_SHOT_RADIUS_IN = 14.0;
    /** ...and slower than this (inches/second). */
    public static double MOVING_SHOT_MAX_IN_PER_SEC = 30.0;
    /** With the camera on but the Hive not seen yet, wait this long at the mark before shooting on odometry. */
    public static double CAMERA_WAIT_SEC = 1.0;

    // =====================================================================
    // CAMERA / HIVE STATE
    // =====================================================================
    /** false = autonomous never uses the Limelight (turret aims on odometry, speed = FALLBACK_SHOOTER_SPEED). */
    public static boolean USE_CAMERA = true;
    /**
     * FILL IN (measure): a cell counts as UP when its AprilTags are higher than this above the floor (inches).
     * The field model has the tags near 34-39 in when down and 48-53 in when up. (Also used by the TeleOps.)
     */
    public static double BASKET_UP_TAG_HEIGHT_IN = 43.7;
    /** A cell must look UP this long without a break before we believe it (it swings when it tips). */
    public static double TIP_CONFIRM_SEC = 0.4;
    /** A cell must look DOWN this long without a break before we believe it. */
    public static double DOWN_CONFIRM_SEC = 0.25;
    /** Tags out of view for less than this does not reset the UP / DOWN timers (balls crossing the lens). */
    public static double HIVE_VIEW_GRACE_SEC = 0.3;
    /** Garden autons: at the shot mark, look at the Hive at most this long before deciding UP / not UP. */
    public static double HIVE_CHECK_SEC = 1.5;
    // Garden autons, cell not seen after HIVE_CHECK_SEC: they keep looking as long again, then go by the last
    // state seen this match (never seen = it is still UP, as at the start). Only a cell SEEN DOWN means "not UP".
    /** During a volley that needs the cell UP: cell seen DOWN this long -> stop the volley. */
    public static double HIVE_DOWN_ABORT_SEC = 0.75;

    // =====================================================================
    // DOWN SIDE: wait for our cell to tip up
    // =====================================================================
    /** Keep the flywheel spinning while waiting, so the first ball leaves the moment the cell is up. */
    public static boolean DOWN_SPIN_FLYWHEEL_WHILE_WAITING = true;
    /**
     * >>> LAST 5 SECONDS RULE <<< From this time on the clock (seconds) the DOWN-side auton stops waiting AND stops
     * shooting and goes to park, whatever it is doing. Checked before anything else every loop, so a tip seen at
     * exactly this time (or later) is never shot at.
     */
    public static double DOWN_PARK_ANYWAY_AT_SEC = 25.0;

    // =====================================================================
    // GARDEN (UP-side garden autons)
    // =====================================================================
    /** Balls shot from the preload before going to the garden (the rest stay in the robot). */
    public static int GARDEN_FIRST_VOLLEY = 3;
    /** Balls to take out of the garden (it holds 4 in a row; we take the ones farthest from the corner). */
    public static int GARDEN_BALLS = 3;
    /** MEASURE: width of the intake opening (inches). Sets where the slow pass stops so only GARDEN_BALLS go in. */
    public static double INTAKE_MOUTH_WIDTH_IN = 14.0;
    /** MEASURE: how far the intake rollers reach in front of the front bumper (inches). */
    public static double INTAKE_REACH_IN = 2.0;
    /** Speed of the slow pass along the garden balls (inches/second). */
    public static double GARDEN_SWEEP_IN_PER_SEC = 8.0;
    /** After the pass, keep the intake running here this long (seconds). */
    public static double GARDEN_DWELL_SEC = 0.6;
    /** Never get closer than this to a wall during the pass (inches). */
    public static double GARDEN_WALL_GAP_IN = 2.0;

    // =====================================================================
    // PARKING (just barely into the zone, entered from the side we started on, never touching the wall)
    // =====================================================================
    /** Gap between the robot's side and the loading-zone wall when parked (inches). */
    public static double PARK_WALL_GAP_IN = 2.5;
    /** How far the robot's leading bumper goes past the zone's edge (inches). Small = "just barely in". */
    public static double PARK_DEPTH_IN = 3.0;
    /** Length of the slow, straight slide into the zone (inches). */
    public static double PARK_SLIDE_IN = 10.0;
    /** Speed of that slide (inches/second). */
    public static double PARK_SLIDE_IN_PER_SEC = 12.0;

    // =====================================================================
    // TIME LIMITS
    // =====================================================================
    /** The robot must be parked by this time on the autonomous clock. */
    public static double PARK_BY_SEC = 29.5;
    /** Everything is switched off at this time no matter what. */
    public static double HARD_STOP_SEC = 29.7;
    /** Extra safety margin on top of the calculated driving time to the parking spot. */
    public static double PARK_MARGIN_SEC = 0.7;
    /** A drive leg that takes longer than this accepts a wider arrival window instead of waiting forever. */
    public static double LEG_LATE_SEC = 4.0;
    /**
     * A drive leg that has not got closer for this long (blocked, wheel slip) is started again from where the
     * robot really is. After STALL_RETRIES restarts the robot takes the spot it reached and goes on with the next
     * waypoint, so a blocked path never stops the auton.
     */
    public static double STALL_SEC = 1.2;
    public static int STALL_RETRIES = 3;
}
