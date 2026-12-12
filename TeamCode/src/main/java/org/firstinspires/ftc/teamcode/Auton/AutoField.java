package org.firstinspires.ftc.teamcode.Auton;

import java.util.ArrayList;
import java.util.List;

/**
 * Every field position and every path the autonomous programs drive, for the RED alliance, in Pedro-visualizer
 * inches (origin at the bottom-left corner of a 141.5 in field, +x right, +y up, heading 0 = +x, degrees).
 * Blue is the same field turned 180 degrees about the centre ({@link #toField}). No robot hardware or Pedro classes
 * here, so tools/auton/AutoRouteChecks.java can check every path against the field on a laptop.
 *
 * <pre>
 *  Red half of the field (Blue is the mirror):
 *
 *   y=141.5 +----------------------------------------------- top wall
 *           |  pot(46.75,140)   DOWN start (61.1,132.3) facing down
 *           |  [ZONE y 118.75]  DOWN shot (57.0,114.0)
 *           |  [ parking    ]          Hive cell "DOWN" (58,86)  - metal frame x 44-97, y 50-91
 *           |  [ zone x<9.75]          Hive cell "UP"   (58,55)
 *           |  [ZONE y 95.75]
 *           |  pot(1,46.75)            UP shot (57.0,27.5)
 *           |  garden balls (1.4-9.8, 1.4)  UP start (56.6,9.2) facing up
 *   y=0     +----------------------------------------------- bottom wall
 * </pre>
 * The parking zone is on the left wall. UP-side robots enter it from below (front first, heading 90) and stop with
 * their bumper just past the zone's bottom edge; DOWN-side robots enter from above (heading 270). Each stops in the
 * half nearer its own start wall and never crosses the other half, where the teammate parks.
 */
public final class AutoField {
    private AutoField() { }

    public static final double FIELD_IN = 141.5, CENTER = 70.75;

    /** Which start: UP = in front of our raised cell (garden end), DOWN = in front of our lowered cell. */
    public enum Side { UP, DOWN }

    // ------------------------------------------------------------------ starts and shot marks (x, y, heading)
    /** Same spot for every UP-side auton: back on the wall, facing our UP cell (field-centred -0.360, -1.564 m). */
    public static final double[] UP_START = {56.577, 9.165, 90};
    /** Same spot for every DOWN-side auton: back on the wall, facing our DOWN cell (field-centred -0.245, +1.564 m). */
    public static final double[] DOWN_START = {61.104, 132.335, 270};
    /** Every auton shoots its preloads FROM THE START SPOT (no drive first); speed from the distance + shot table. */
    public static final double[] UP_SHOT = UP_START, DOWN_SHOT = DOWN_START;
    /** Later volleys (after the garden / at the other cell): back on the start spot, 2 in off the wall. */
    public static final double[] UP_RETURN_SHOT = {UP_START[0], UP_START[1] + 2.0, 90};
    public static final double[] DOWN_RETURN_SHOT = {DOWN_START[0], DOWN_START[1] - 2.0, 270};

    // ------------------------------------------------------------------ Hive cells (aim points)
    /** Aim point of our UP-side cell (Basket 1 end) and DOWN-side cell (Basket 2 end). */
    public static final double[] UP_CELL = {58.0, 55.31}, DOWN_CELL = {58.0, 86.19};
    /**
     * Cell index used by TargetTracker / Turret: tags FIRST..FIRST+3 = cell 0 = the Basket 2 (DOWN-side) end,
     * FIRST+4..FIRST+7 = cell 1 = the Basket 1 (UP-side) end. Same for both alliances.
     */
    public static final int UP_CELL_INDEX = 1, DOWN_CELL_INDEX = 0;

    public static double[] cell(Side side) { return side == Side.UP ? UP_CELL : DOWN_CELL; }
    public static int cellIndex(Side side) { return side == Side.UP ? UP_CELL_INDEX : DOWN_CELL_INDEX; }
    public static double[] start(Side side) { return side == Side.UP ? UP_START : DOWN_START; }
    public static double[] shot(Side side) { return side == Side.UP ? UP_SHOT : DOWN_SHOT; }

    // ------------------------------------------------------------------ obstacles (for the checks and the plan)
    /** Metal frame of the Hive (robot must stay outside): x and y ranges. */
    public static final double FRAME_X0 = 44.35, FRAME_X1 = 97.15, FRAME_Y0 = 50.25, FRAME_Y1 = 91.25;
    /** Fixed flower pots (centres) and a generous radius. */
    public static final double[][] POTS = {{1.15, 46.75}, {46.75, 140.35}, {94.75, 1.15}, {140.35, 94.75}};
    public static final double POT_RADIUS_IN = 4.0;
    /** Our parking (loading) zone on the left wall. */
    public static final double ZONE_X1 = 9.75, ZONE_Y0 = 95.75, ZONE_Y1 = 118.75;
    /** Our garden: 4 balls in a row along the bottom wall, centres x (outermost first), y, radius. */
    public static final double[] GARDEN_BALL_X = {9.8, 7.0, 4.2, 1.4};
    public static final double GARDEN_BALL_Y = 1.4, BALL_R = 1.4;

    // ------------------------------------------------------------------ corridor points left of the frame
    /** Lane up the left side of the frame (centre x): 4 in from the metal, clear of a robot parked in the zone. */
    public static final double LANE_X = 32.0;
    static final double[] BOTTOM_CORNER = {24.0, 30.0};
    static final double[] TURN_SPOT = {24.0, 72.0};
    static final double LANE_LOW_Y = 80.0, LANE_TOP_Y = 112.0;
    static final double[] TOP_CORNER = {50.0, 118.0};

    private static double halfL() { return AutoConfig.ROBOT_LENGTH_IN / 2; }
    private static double halfW() { return AutoConfig.ROBOT_WIDTH_IN / 2; }

    // ------------------------------------------------------------------ parking spots
    /** Robot centre x when parked: its side PARK_WALL_GAP_IN from the wall. */
    public static double parkX() { return AutoConfig.PARK_WALL_GAP_IN + halfW(); }
    /** Final parked pose for this start side (bumper PARK_DEPTH_IN past the zone edge on our side). */
    public static double[] parkPose(Side side) {
        return side == Side.UP
                ? new double[] {parkX(), ZONE_Y0 + AutoConfig.PARK_DEPTH_IN - halfL(), 90}
                : new double[] {parkX(), ZONE_Y1 - AutoConfig.PARK_DEPTH_IN + halfL(), 270};
    }
    /** Where the straight slide into the zone starts (outside the zone, on our side). */
    public static double[] parkEntry(Side side) {
        double[] p = parkPose(side);
        if (side == Side.UP) return new double[] {p[0], p[1] - AutoConfig.PARK_SLIDE_IN, 90};
        double top = FIELD_IN - halfL() - 2.0;   // stay 2 in off the top wall
        return new double[] {p[0], Math.min(p[1] + AutoConfig.PARK_SLIDE_IN, top), 270};
    }

    // ------------------------------------------------------------------ garden pickup
    /** Robot centre y for the pass: intake rollers reach the ball centres, bumper never closer than the gap. */
    public static double gardenLaneY() {
        return Math.max(GARDEN_BALL_Y + halfL() + AutoConfig.INTAKE_REACH_IN, halfL() + AutoConfig.GARDEN_WALL_GAP_IN);
    }
    /** Start of the pass: the whole intake opening is still past the outermost ball. */
    public static double gardenSweepStartX() {
        return GARDEN_BALL_X[0] + BALL_R + AutoConfig.INTAKE_MOUTH_WIDTH_IN / 2 + 2.0;
    }
    /**
     * End of the pass: the edge of the intake opening has just passed the centre of ball number GARDEN_BALLS
     * (counted from the outside) but stops short of the next one. Never closer to the side wall than the gap.
     */
    public static double gardenSweepEndX() {
        int n = Math.max(1, Math.min(GARDEN_BALL_X.length, AutoConfig.GARDEN_BALLS));
        double x = GARDEN_BALL_X[n - 1] - BALL_R / 2 + AutoConfig.INTAKE_MOUTH_WIDTH_IN / 2;
        return Math.max(x, halfW() + AutoConfig.GARDEN_WALL_GAP_IN);
    }

    // =====================================================================
    // Paths. Each Waypoint is the END of one straight leg (the leg starts where the robot is).
    // =====================================================================

    /** End of one straight leg. slowInPerSec NaN = normal Pedro speed; otherwise a slow moving-hold leg. */
    public static final class Waypoint {
        public final String name;
        public final double x, y, deg, turnDoneAt, slowInPerSec;
        public Waypoint(String name, double x, double y, double deg, double turnDoneAt, double slowInPerSec) {
            this.name = name; this.x = x; this.y = y; this.deg = deg;
            this.turnDoneAt = turnDoneAt; this.slowInPerSec = slowInPerSec;
        }
        public boolean slow() { return !Double.isNaN(slowInPerSec); }
    }

    static Waypoint wp(String name, double x, double y, double deg) {
        return new Waypoint(name, x, y, deg, 1.0, Double.NaN);
    }
    static Waypoint wp(String name, double[] p) { return wp(name, p[0], p[1], p[2]); }
    static Waypoint turning(String name, double x, double y, double deg, double turnDoneAt) {
        return new Waypoint(name, x, y, deg, turnDoneAt, Double.NaN);
    }
    static Waypoint slow(String name, double x, double y, double deg, double inPerSec) {
        return new Waypoint(name, x, y, deg, 1.0, inPerSec);
    }

    /** UP start spot (or return spot) -> garden, lined up for the slow pass. */
    public static List<Waypoint> toGarden() {
        List<Waypoint> out = new ArrayList<>();
        double lane = gardenLaneY(), x0 = gardenSweepStartX();
        // Straight forward off the wall first: the robot cannot turn round with its back on the wall.
        out.add(wp("Forward off the wall", UP_START[0], 24.0, 90));
        // Turn round (intake towards the wall) well away from the walls, finished before the robot gets close.
        out.add(turning("Turn towards the garden", x0 + 4.0, lane + 9.0, 270, 0.7));
        out.add(wp("Line up on the garden", x0, lane, 270));
        return out;
    }

    /** The slow pass itself (separate so the intake can be started first). */
    public static Waypoint gardenSweep() {
        return slow("Slow pass over the garden", gardenSweepEndX(), gardenLaneY(), 270, AutoConfig.GARDEN_SWEEP_IN_PER_SEC);
    }

    /** Garden -> back onto the UP start spot (back out, turn round away from the wall, then straight back). */
    public static List<Waypoint> gardenToUpShot() {
        List<Waypoint> out = new ArrayList<>();
        out.add(wp("Back out of the garden", 22.0, 22.0, 270));
        out.add(turning("Turn back towards the Hive", UP_START[0], 24.0, 90, 0.7));
        out.add(wp("Back onto the start spot", UP_RETURN_SHOT));
        return out;
    }

    /** UP start spot -> DOWN start spot, up the lane left of the frame, turning round at the top. */
    public static List<Waypoint> upShotToDownShot() {
        List<Waypoint> out = new ArrayList<>();
        out.add(wp("To the left lane", LANE_X, 30.0, 90));
        out.add(wp("Up the left lane", LANE_X, LANE_TOP_Y, 90));
        out.add(turning("Turn round towards the Hive", DOWN_START[0], 116.0, 270, 0.7));
        out.add(wp("Back onto the DOWN start spot", DOWN_RETURN_SHOT));
        return out;
    }

    /**
     * From wherever the robot is (Red frame) to the parked pose of {@code side}, entering the zone from that side.
     * Used for every park, including "out of time" parks from the middle of something else.
     */
    public static List<Waypoint> park(Side side, double x, double y, double deg) {
        List<Waypoint> out = new ArrayList<>();
        boolean top = y >= 104, bottom = y <= 34, left = x <= 36;
        // On the lane the robot is squared up (90 or 270, whichever is nearer): a skewed robot is wider.
        double laneDeg = Math.abs(wrapDeg(deg - 90)) <= 90 ? 90 : 270;
        if (side == Side.UP) {
            if (top || (!bottom && !left && y >= 70)) {
                // Straight off the top wall first (the DOWN start spot sits next to a flower pot).
                if (y > TOP_CORNER[1] + 2) out.add(wp("Straight off the wall", x, TOP_CORNER[1], deg));
                if (x > LANE_X + 1 || y > LANE_TOP_Y + 1) out.add(wp("To the left lane", LANE_X, LANE_TOP_Y, laneDeg));
                out.add(wp("Down the left lane", LANE_X, LANE_LOW_Y, laneDeg));
                if (laneDeg != 90) out.add(wp("Step away from the frame", TURN_SPOT[0] + 2, LANE_LOW_Y, laneDeg));
                out.add(wp("Turn to face the zone", TURN_SPOT[0], TURN_SPOT[1], 90));
            } else if (left && !bottom) {
                if (y > LANE_LOW_Y) out.add(wp("Down the left lane", LANE_X, LANE_LOW_Y, laneDeg));
                if (laneDeg != 90) out.add(wp("Step away from the frame", TURN_SPOT[0] + 2, LANE_LOW_Y, laneDeg));
                out.add(wp("Turn to face the zone", TURN_SPOT[0], TURN_SPOT[1], 90));
            } else {
                double turn = Math.abs(wrapDeg(deg - 90));
                if (turn > 30) out.add(wp("Clear the wall before turning", Math.max(x, 22.0), Math.max(y, 22.0), deg));
                out.add(wp("Round the frame corner", BOTTOM_CORNER[0], BOTTOM_CORNER[1], 90));
            }
        } else {
            if (bottom || (!top && !left && y < 70)) {
                out.add(wp("To the left lane", LANE_X, Math.max(30.0, Math.min(y, 34.0)), laneDeg));
                out.add(wp("Up the left lane", LANE_X, LANE_TOP_Y, laneDeg));
            } else if (left && !top) {
                out.add(wp("Up the left lane", LANE_X, LANE_TOP_Y, laneDeg));
            } else {
                // Straight off the top wall first (the start sits next to a flower pot), then away from the Hive.
                if (y > TOP_CORNER[1] + 2) out.add(wp("Straight off the wall", x, TOP_CORNER[1], 270));
                if (x > TOP_CORNER[0]) out.add(wp("Away from the Hive", TOP_CORNER[0], TOP_CORNER[1], 270));
            }
        }
        double[] entry = parkEntry(side), end = parkPose(side);
        out.add(wp("To the zone entry", entry));
        out.add(slow("Slide just into the zone", end[0], end[1], end[2], AutoConfig.PARK_SLIDE_IN_PER_SEC));
        return out;
    }

    /** Rough driving time (s) for a list of legs from (x, y, deg): conservative 40 in/s, turns at 120 deg/s. */
    public static double seconds(double x, double y, double deg, List<Waypoint> legs) {
        double t = 0.4;
        for (Waypoint w : legs) {
            double d = Math.hypot(w.x - x, w.y - y);
            t += (w.slow() ? d / Math.max(1, w.slowInPerSec) : d / 40.0) + Math.abs(wrapDeg(w.deg - deg)) / 120.0 + 0.35;
            x = w.x; y = w.y; deg = w.deg;
        }
        return t;
    }

    public static double wrapDeg(double d) {
        d = d % 360.0;
        if (d > 180) d -= 360;
        if (d < -180) d += 360;
        return d;
    }

    // =====================================================================
    // Red visualizer <-> field-centred (the odometry frame, inches/radians) for either alliance
    // =====================================================================

    /** Red visualizer (x, y, deg) -> field-centred {x, y, headingRad} for the alliance. */
    public static double[] toField(boolean blue, double x, double y, double deg) {
        double s = blue ? -1 : 1, h = Math.toRadians(deg + (blue ? 180 : 0));
        return new double[] {s * (x - CENTER), s * (y - CENTER), Math.atan2(Math.sin(h), Math.cos(h))};
    }

    /** Field-centred (x, y, headingRad) -> Red visualizer {x, y, deg}. */
    public static double[] toRed(boolean blue, double x, double y, double headingRad) {
        double s = blue ? -1 : 1;
        return new double[] {s * x + CENTER, s * y + CENTER, wrapDeg(Math.toDegrees(headingRad) - (blue ? 180 : 0))};
    }
}
