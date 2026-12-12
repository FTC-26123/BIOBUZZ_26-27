import org.firstinspires.ftc.teamcode.Auton.AutoConfig;
import org.firstinspires.ftc.teamcode.Auton.AutoField;
import org.firstinspires.ftc.teamcode.Auton.AutoField.Side;
import org.firstinspires.ftc.teamcode.Auton.AutoField.Waypoint;

import java.util.ArrayList;
import java.util.List;

/**
 * Laptop check of every autonomous path (tools/auton/check-auto-routes.ps1). Drives the robot footprint
 * (ROBOT_LENGTH_IN x ROBOT_WIDTH_IN, at the heading Pedro would have) along every leg of every plan, and along the
 * "out of time" park from every point of every plan, and checks it against: the walls, the metal Hive frame, the
 * four flower pots, a teammate already parked in the other half of the zone, and the parking rules (enter from our
 * own side, just barely in, never touching the wall). Also checks the garden pass takes exactly GARDEN_BALLS.
 */
public final class AutoRouteChecks {
    static final double WALL_MIN = 1.0, FRAME_MIN = 3.0, POT_MIN = 1.0, TEAMMATE_MIN = 1.0, STEP_IN = 0.5;
    static int failures = 0, poses = 0;

    public static void main(String[] args) {
        // ----- plans
        // Every plan shoots from the start spot first (no driving), so its route starts with the next drive.
        List<Waypoint> up4 = new ArrayList<>();
        List<Waypoint> down = new ArrayList<>();
        List<Waypoint> gardenA = new ArrayList<>(AutoField.toGarden());
        gardenA.add(AutoField.gardenSweep());
        gardenA.addAll(AutoField.gardenToUpShot());
        List<Waypoint> gardenB = new ArrayList<>(gardenA);
        gardenB.addAll(AutoField.upShotToDownShot());

        plan("UP Shoot 4 + Park", Side.UP, up4);
        plan("DOWN Wait for tip + Park", Side.DOWN, down);
        plan("UP Garden, recheck, park", Side.UP, gardenA);
        plan("UP Garden, other cell, park", Side.UP, gardenB);
        plan("UP Park only", Side.UP, new ArrayList<>());
        plan("DOWN Park only", Side.DOWN, new ArrayList<>());

        // ----- garden takes exactly GARDEN_BALLS
        double mouth = AutoConfig.INTAKE_MOUTH_WIDTH_IN / 2, end = AutoField.gardenSweepEndX(), start = AutoField.gardenSweepStartX();
        int taken = 0;
        for (double bx : AutoField.GARDEN_BALL_X) if (bx >= end - mouth) taken++;
        check(taken == AutoConfig.GARDEN_BALLS, "garden pass ends with " + taken + " ball centres inside the intake (want "
                + AutoConfig.GARDEN_BALLS + ")");
        check(start - mouth > AutoField.GARDEN_BALL_X[0] + AutoField.BALL_R, "garden pass starts with no ball in the intake");
        double front = AutoField.gardenLaneY() - AutoConfig.ROBOT_LENGTH_IN / 2;
        check(front - AutoConfig.INTAKE_REACH_IN <= AutoField.GARDEN_BALL_Y + 1e-9, "intake reaches the ball centres");
        check(front >= AutoConfig.GARDEN_WALL_GAP_IN, "bumper stays off the wall during the pass");

        // ----- Blue is the exact 180-degree turn of Red
        for (double[] p : new double[][] {AutoField.UP_START, AutoField.DOWN_RETURN_SHOT, AutoField.parkPose(Side.UP)}) {
            double[] f = AutoField.toField(true, p[0], p[1], p[2]);
            double[] back = AutoField.toRed(true, f[0], f[1], f[2]);
            check(Math.abs(back[0] - p[0]) < 1e-9 && Math.abs(back[1] - p[1]) < 1e-9
                    && Math.abs(AutoField.wrapDeg(back[2] - p[2])) < 1e-9, "Blue mirror round trip");
            double[] red = AutoField.toField(false, p[0], p[1], p[2]);
            check(Math.abs(f[0] + red[0]) < 1e-9 && Math.abs(f[1] + red[1]) < 1e-9, "Blue = Red turned 180 degrees");
        }

        System.out.printf("%d robot poses checked, %d failures%n", poses, failures);
        System.out.println(failures == 0 ? "PASS" : "FAIL");
        System.exit(failures == 0 ? 0 : 1);
    }

    /** One plan: its main route from the start, then its normal park, then a park from every point on the way. */
    static void plan(String name, Side side, List<Waypoint> route) {
        double[] s = AutoField.start(side);
        double[] at = {s[0], s[1], s[2]};
        List<double[]> visited = new ArrayList<>();
        visited.add(at.clone());
        boolean first = true;
        for (Waypoint w : route) {
            at = leg(name + " / " + w.name, side, at, w, first, visited);
            first = false;
        }
        parkFrom(name + " / park", side, at, route.isEmpty());
        // Out-of-time parks from anywhere along the plan.
        for (int i = 0; i < visited.size(); i += 6) parkFrom(name + " / early park from point " + i, side, visited.get(i), i == 0);
        System.out.printf("%-32s %3d legs, %.1f s to drive + park%n", name, route.size(),
                AutoField.seconds(s[0], s[1], s[2], route) + AutoField.seconds(at[0], at[1], at[2], AutoField.park(side, at[0], at[1], at[2])));
    }

    static void parkFrom(String name, Side side, double[] from, boolean fromStart) {
        List<Waypoint> legs = AutoField.park(side, from[0], from[1], from[2]);
        double[] at = from.clone();
        boolean first = fromStart;
        for (int i = 0; i < legs.size(); i++) {
            Waypoint w = legs.get(i);
            boolean slide = i == legs.size() - 1;
            if (slide) {
                // Enter from our own side, straight, front first.
                double dy = w.y - at[1];
                check(Math.abs(w.x - at[0]) < 1e-6 && (side == Side.UP ? dy > 0 : dy < 0)
                        && Math.abs(AutoField.wrapDeg(at[2] - w.deg)) < 1e-6, name + ": straight slide from our side");
                check(!overlapsZone(at), name + ": not in the zone before the slide");
            }
            at = leg(name + " / " + w.name, side, at, w, first, null);
            first = false;
        }
        double[] end = AutoField.parkPose(side);
        check(Math.hypot(at[0] - end[0], at[1] - end[1]) < 1e-6, name + ": ends on the park pose");
        double[][] c = corners(end[0], end[1], end[2]);
        double minX = 1e9, minY = 1e9, maxY = -1e9;
        for (double[] k : c) { minX = Math.min(minX, k[0]); minY = Math.min(minY, k[1]); maxY = Math.max(maxY, k[1]); }
        check(minX >= AutoConfig.PARK_WALL_GAP_IN - 1e-6, name + ": not touching the wall");
        double depth = side == Side.UP ? maxY - AutoField.ZONE_Y0 : AutoField.ZONE_Y1 - minY;
        check(depth > 0 && depth <= AutoConfig.PARK_DEPTH_IN + 1e-6, name + ": just barely in the zone (" + depth + " in)");
        double mid = (AutoField.ZONE_Y0 + AutoField.ZONE_Y1) / 2;
        check(side == Side.UP ? maxY <= mid : minY >= mid, name + ": stays in our half of the zone");
    }

    /** Straight leg with Pedro's heading interpolation; returns the end pose. */
    static double[] leg(String name, Side side, double[] from, Waypoint w, boolean leavingWall, List<double[]> visited) {
        double len = Math.hypot(w.x - from[0], w.y - from[1]);
        double turn = AutoField.wrapDeg(w.deg - from[2]);
        int n = Math.max(2, (int) Math.ceil(len / STEP_IN));
        if (len < 1.0) n = Math.max(n, (int) Math.ceil(Math.abs(turn) / 2));   // turn in place
        for (int i = 0; i <= n; i++) {
            double u = i / (double) n;
            double f = len < 1.0 ? u : Math.min(1, u / w.turnDoneAt);
            double x = from[0] + (w.x - from[0]) * u, y = from[1] + (w.y - from[1]) * u, h = from[2] + turn * f;
            pose(name, side, x, y, h, leavingWall && i < n / 2);
            if (visited != null) visited.add(new double[] {x, y, h});
        }
        return new double[] {w.x, w.y, w.deg};
    }

    static void pose(String name, Side side, double x, double y, double deg, boolean leavingWall) {
        poses++;
        double[][] c = corners(x, y, deg);
        double wall = leavingWall ? -0.01 : WALL_MIN;   // the start pose has its back on the wall
        for (double[] k : c) {
            if (k[0] < wall || k[1] < wall || k[0] > AutoField.FIELD_IN - wall || k[1] > AutoField.FIELD_IN - wall) {
                fail(name, x, y, deg, "wall");
                return;
            }
        }
        double frame = polyRectDistance(c, AutoField.FRAME_X0, AutoField.FRAME_Y0, AutoField.FRAME_X1, AutoField.FRAME_Y1);
        if (frame < FRAME_MIN) { fail(name, x, y, deg, String.format("frame %.2f in", frame)); return; }
        for (double[] pot : AutoField.POTS) {
            double d = pointPolyDistance(pot[0], pot[1], c) - AutoField.POT_RADIUS_IN;
            if (d < POT_MIN) { fail(name, x, y, deg, String.format("flower pot (%.0f,%.0f) %.2f in", pot[0], pot[1], d)); return; }
        }
        // Teammate already parked in the OTHER half of the zone (same size robot, parked like us).
        double[] mate = AutoField.parkPose(side == Side.UP ? Side.DOWN : Side.UP);
        double[][] m = corners(mate[0], mate[1], mate[2]);
        double dm = polyPolyDistance(c, m);
        if (dm < TEAMMATE_MIN) fail(name, x, y, deg, String.format("teammate %.2f in", dm));
    }

    static boolean overlapsZone(double[] p) {
        double[][] c = corners(p[0], p[1], p[2]);
        return polyRectDistance(c, 0, AutoField.ZONE_Y0, AutoField.ZONE_X1, AutoField.ZONE_Y1) <= 0;
    }

    static double[][] corners(double x, double y, double deg) {
        double hl = AutoConfig.ROBOT_LENGTH_IN / 2, hw = AutoConfig.ROBOT_WIDTH_IN / 2;
        double c = Math.cos(Math.toRadians(deg)), s = Math.sin(Math.toRadians(deg));
        double[][] local = {{hl, hw}, {hl, -hw}, {-hl, -hw}, {-hl, hw}};
        double[][] out = new double[4][];
        for (int i = 0; i < 4; i++) out[i] = new double[] {x + local[i][0] * c - local[i][1] * s, y + local[i][0] * s + local[i][1] * c};
        return out;
    }

    static double polyRectDistance(double[][] poly, double x0, double y0, double x1, double y1) {
        return polyPolyDistance(poly, new double[][] {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
    }

    static double polyPolyDistance(double[][] a, double[][] b) {
        if (inside(a[0], b) || inside(b[0], a)) return 0;
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < a.length; i++) for (int j = 0; j < b.length; j++) {
            double[] p = a[i], q = a[(i + 1) % a.length], r = b[j], t = b[(j + 1) % b.length];
            if (cross(p, q, r, t)) return 0;
            best = Math.min(best, Math.min(Math.min(seg(p, r, t), seg(q, r, t)), Math.min(seg(r, p, q), seg(t, p, q))));
        }
        return best;
    }

    static double pointPolyDistance(double x, double y, double[][] poly) {
        double[] p = {x, y};
        if (inside(p, poly)) return 0;
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < poly.length; i++) best = Math.min(best, seg(p, poly[i], poly[(i + 1) % poly.length]));
        return best;
    }

    static boolean inside(double[] p, double[][] poly) {
        boolean in = false;
        for (int i = 0, j = poly.length - 1; i < poly.length; j = i++) {
            if ((poly[i][1] > p[1]) != (poly[j][1] > p[1])
                    && p[0] < (poly[j][0] - poly[i][0]) * (p[1] - poly[i][1]) / (poly[j][1] - poly[i][1]) + poly[i][0]) in = !in;
        }
        return in;
    }

    static double seg(double[] p, double[] a, double[] b) {
        double dx = b[0] - a[0], dy = b[1] - a[1], l = dx * dx + dy * dy;
        double t = l == 0 ? 0 : Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l));
        return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
    }

    static boolean cross(double[] p, double[] q, double[] r, double[] s) {
        double d1 = orient(r, s, p), d2 = orient(r, s, q), d3 = orient(p, q, r), d4 = orient(p, q, s);
        return d1 * d2 < 0 && d3 * d4 < 0;
    }

    static double orient(double[] a, double[] b, double[] c) {
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    }

    static final java.util.Set<String> reported = new java.util.HashSet<>();

    static void fail(String name, double x, double y, double deg, String what) {
        failures++;
        String key = name.replaceAll(" from point \\d+", "") + what.replaceAll("[\\d.]+ in", "");
        if (reported.add(key)) System.out.printf("FAIL %s at (%.1f, %.1f, %.0f deg): %s%n", name, x, y, deg, what);
    }

    static void check(boolean ok, String what) {
        if (!ok) { failures++; System.out.println("FAIL " + what); }
    }
}
