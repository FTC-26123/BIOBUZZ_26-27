package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AprilTagAlignment;
import org.firstinspires.ftc.teamcode.subsystems.AutoShot;
import org.firstinspires.ftc.teamcode.subsystems.ControlExperiments;
import org.firstinspires.ftc.teamcode.subsystems.ControlLog;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.LimelightMount;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShotCalibration;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretTargeting;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Shared engine of every autonomous program. It owns the hardware and does, every loop and in this order:
 * <ol>
 *   <li>Hard stop at {@link AutoConfig#HARD_STOP_SEC}; odometry check.</li>
 *   <li>Limelight + flywheel speed from distance ({@link AutoShot}, same as the turret TeleOps), the
 *       {@link HiveWatch} for the cell we care about, then the {@link Turret} (vision, else odometry to the
 *       known cell position; leads the shot while moving).</li>
 *   <li>PARKING RULES, before the plan can do anything: the subclass's "park anyway" time
 *       ({@link #parkAnywayAtSec()}) and "leave in time to be parked by PARK_BY_SEC".</li>
 *   <li>The subclass's plan ({@link #step}), then the parking drive.</li>
 *   <li>Shooter: feeding is only allowed during a volley, with the turret on target and the robot on (or
 *       rolling slowly onto) the shot mark.</li>
 * </ol>
 * Positions come from {@link AutoField} (Red frame) and are turned for Blue here.
 */
public abstract class BioBuzzAutoBase extends OpMode {

    // =====================================================================
    // What each auton provides
    // =====================================================================

    /** true = Blue alliance, false = Red. */
    protected abstract boolean blue();

    /** Which start (and so which side of the parking zone, entered from that side). */
    protected abstract AutoField.Side side();

    /** Short name for telemetry. */
    protected abstract String planName();

    /** Called once when Play is pressed (clock = 0). */
    protected abstract void begin();

    /** Called every loop while the plan runs (never while parking). */
    protected abstract void step(double now, Pose p);

    /** From this time on the clock the auton parks whatever it is doing. Default: only the drive-time rule. */
    protected double parkAnywayAtSec() { return Double.POSITIVE_INFINITY; }

    // =====================================================================
    // Hardware
    // =====================================================================

    protected final ElapsedTime clock = new ElapsedTime();
    protected final Intake intake = new Intake();
    protected final Shooter shooter = new Shooter();
    /** null when the turret motor is missing or not set up (the auton then drives and parks but never shoots). */
    protected Turret turret;
    private String turretProblem = "";
    protected final Limelight limelight = new Limelight();
    protected final AprilTagAlignment alignment = new AprilTagAlignment();
    protected final AutoShot autoShot = new AutoShot();
    protected final HiveWatch hive = new HiveWatch();
    protected Follower follower;
    private GoBildaPinpointDriver pinpoint;

    private enum Mode { PLAN, PARK, DONE }
    private Mode mode = Mode.DONE;
    private boolean started = false, hardwareReady = false, flagsSaved = false;
    private boolean savedAutoShot, savedAutoSpeed;
    private String status = "Ready", detail = "";

    // driving
    private final List<AutoField.Waypoint> route = new ArrayList<>();
    private int routeIndex;
    private AutoField.Waypoint leg;
    private Pose legStart, legEnd;
    private double legStarted;
    private boolean driving = false;
    // stall recovery
    private double bestToGo, bestTurn, lastProgress;
    private int legRestarts;
    // odometry dropout
    private double odometryBadSince = -1;
    private int odometryDropouts;

    // aiming
    private int aimCell = -1;

    // volley
    private boolean volleyActive = false, volleyNeedsUp;
    private int volleyBalls, volleyStartCount, lastCount;
    private double volleyStarted, lastShotAt, feedingSince;
    private Pose volleyMark;
    private double[] volleyMarkRed;
    private boolean volleyStopIfDown, recentring;
    private int feedRetries;
    private double offMarkSince = -1, turretOffSince = -1;
    private String volleyResult = "";
    private int totalShots = 0;
    private final AutoTimeBudget budget = new AutoTimeBudget();
    private final ControlLog controlLog = new ControlLog();
    private double legExpectedSec;
    private boolean interceptValid = true;

    // =====================================================================
    // OpMode
    // =====================================================================

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        if (!flagsSaved) {
            savedAutoShot = ShotConfig.AUTO_SHOT_ENABLED;
            savedAutoSpeed = ShotConfig.AUTO_SPEED_ENABLED;
            flagsSaved = true;
        }
        ShotConfig.AUTO_SHOT_ENABLED = AutoConfig.USE_CAMERA;
        ShotConfig.AUTO_SPEED_ENABLED = AutoConfig.USE_DISTANCE_SPEED;

        follower = Constants.create(hardwareMap);
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        } catch (RuntimeException e) {
            pinpoint = null;
        }
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        shooter.setMinimumBetweenBallsSeconds(AutoConfig.BETWEEN_BALLS_SEC);
        LimelightMount.teleOpVision = false;   // raised / lowered cell: exactly "Basket up tag in"
        try {
            turret = new Turret(hardwareMap);
            turret.setSearchEnabled(false);   // the auton always gives it the bearing to the cell
            // Re-uses a zero remembered since power-on (earlier OpMode or a limit switch); otherwise zeroes HERE,
            // so the turret must point straight forward now.
            turret.initZero();
        } catch (RuntimeException e) {
            turret = null;
            turretProblem = e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage();
        }
        alignment.init(limelight, clock);
        autoShot.init(hardwareMap, limelight, alignment, shooter, clock);
        autoShot.lockAlliance(blue());
        hardwareReady = true;

        follower.setPose(pose(AutoField.start(side())));
        follower.update();
        started = false;
        mode = Mode.DONE;
        status = "Ready";
    }

    @Override
    public void init_loop() {
        double[] s = AutoField.start(side());
        double[] f = AutoField.toField(blue(), s[0], s[1], s[2]);
        telemetry.addLine("=== " + (blue() ? "BLUE" : "RED") + "  " + side() + " SIDE  -  " + planName() + " ===");
        telemetry.addLine(side() == AutoField.Side.UP
                ? "Start: back on the wall in front of our RAISED cell (garden end), facing the Hive."
                : "Start: back on the wall in front of our LOWERED cell (parking-zone end), facing the Hive.");
        telemetry.addData("Start (field m)", "%.3f, %.3f  heading %.0f deg", f[0] * .0254, f[1] * .0254,
                Math.toDegrees(f[2]));
        telemetry.addLine("Turret pointing STRAIGHT FORWARD before INIT. Load " + AutoConfig.BALLS + " balls.");
        telemetry.addData("Camera", autoShot.isActive() ? "found (aim, speed, Hive UP/DOWN)"
                : AutoConfig.USE_CAMERA ? "NOT FOUND - odometry aim, fixed speed, cannot see the Hive"
                : "off (AutoConfig.USE_CAMERA)");
        telemetry.addData("Turret", turret == null ? "NOT READY: " + turretProblem
                : turret.usesRememberedZero() ? "zero remembered from earlier" : "zeroed at INIT (must point forward)");
        telemetry.update();
    }

    @Override
    public void start() {
        clock.reset();
        budget.reset();
        controlLog.start((blue() ? "blue" : "red") + "-auto");
        started = true;
        autoShot.start();
        follower.setPose(pose(AutoField.start(side())));
        shooter.resetShotCount();
        shooter.setAutoTarget(AutoConfig.FALLBACK_SHOOTER_SPEED);
        aimAt(side());
        mode = Mode.PLAN;
        status = "Starting";
        begin();
    }

    @Override
    public void loop() {
        double now = clock.seconds();
        if (!started || mode == Mode.DONE) { report(now, follower.pose()); return; }
        if (now >= AutoConfig.HARD_STOP_SEC) { finish("End of autonomous"); return; }

        follower.update();
        Pose p = follower.pose();
        if (!odometryOk(p)) {
            // A bad Pinpoint read or a pod flicker: wheels and feed stop for this loop and the auton carries on
            // as soon as the readings are good again (the current drive leg is restarted from the real pose).
            if (odometryBadSince < 0) {
                odometryBadSince = now;
                odometryDropouts++;
            }
            follower.drivetrain.stop();
            shooter.setFeedPermit(false);
            shooter.update();
            note(String.format(Locale.US, "Odometry not ready for %.1f s: paused, resumes by itself",
                    now - odometryBadSince));
            report(now, p);
            return;
        }
        if (odometryBadSince >= 0) {
            odometryBadSince = -1;
            note("Odometry back: carrying on");
            if (driving) startLeg();
        }

        // Camera (+ flywheel speed from the camera distance), Hive state, turret, odometry speed.
        autoShot.update(false);
        LLResult frame = limelight.getLastResult();
        hive.update(frame, blue(), now);
        aimTurret(p, frame);
        odometrySpeed(p);
        interceptValid = autoShot.applyIntercept(turret);

        // PARKING RULES come first, so nothing the plan does in this loop can delay them.
        if (mode == Mode.PLAN) {
            if (now >= parkAnywayAtSec()) {
                beginPark(p, String.format(Locale.US, "%.1f s reached: parking now", parkAnywayAtSec()));
            } else if (now + parkSeconds(p) + AutoConfig.PARK_MARGIN_SEC >= AutoConfig.PARK_BY_SEC) {
                beginPark(p, "Out of time: parking");
            }
        }
        if (mode == Mode.PLAN) step(now, p);
        if (mode == Mode.PARK && driveDone(now, p)) {
            finish("Parked");
            return;
        }

        shooter.setFeedPermit(interceptValid && volleyPermit(now, p));   // after autoShot.update(), which opens the gate itself
        shooter.update();
        controlLog.sample(now, p, follower.velocity(), turret, shooter);
        report(now, p);
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        if (hardwareReady) {
            shooter.stop();
            intake.stop();
            if (turret != null) turret.stop();
            autoShot.stop();
        }
        controlLog.close();
        if (flagsSaved) {
            ShotConfig.AUTO_SHOT_ENABLED = savedAutoShot;
            ShotConfig.AUTO_SPEED_ENABLED = savedAutoSpeed;
        }
    }

    // =====================================================================
    // Tools for the plans
    // =====================================================================

    /** Aim the turret at (and watch the UP/DOWN state of) the cell in front of that start side. */
    protected void aimAt(AutoField.Side cellSide) {
        aimCell = AutoField.cellIndex(cellSide);
        hive.watch(aimCell);
    }

    /** Flywheel on (no feeding). */
    protected void spinUp() { shooter.spinUp(); }

    protected void say(String newStatus) { status = newStatus; detail = ""; }

    protected void note(String text) { detail = text; }

    protected double now() { return clock.seconds(); }

    /** Distance (inches) from p to a Red-frame mark. */
    protected double distanceTo(Pose p, double[] markRed) {
        Pose m = pose(markRed);
        return Math.hypot(p.x() - m.x(), p.y() - m.y());
    }

    /** Close enough to a Red-frame shot mark to start a volley (rolling onto it, or on it). */
    protected boolean nearMark(Pose p, double[] markRed) {
        return distanceTo(p, markRed) <= (AutoConfig.SHOOT_WHILE_MOVING ? AutoConfig.MOVING_SHOT_RADIUS_IN
                : AutoConfig.ON_MARK_INCHES);
    }

    protected double speedInPerSec() {
        return Math.hypot(follower.velocity().vx, follower.velocity().vy);
    }

    // ---------------- driving

    /** Drive a list of Red-frame waypoints (one straight leg each, from wherever the robot is). */
    protected void drive(List<AutoField.Waypoint> waypoints) {
        route.clear();
        route.addAll(waypoints);
        routeIndex = 0;
        legRestarts = 0;
        driving = !route.isEmpty();
        if (driving) startLeg();
    }

    /** Drive one leg. */
    protected void drive(AutoField.Waypoint waypoint) {
        List<AutoField.Waypoint> one = new ArrayList<>();
        one.add(waypoint);
        drive(one);
    }

    /** Follows the current route. @return true once the last waypoint has been reached (and is being held). */
    protected boolean driveDone(double now, Pose p) {
        if (!driving) return true;
        boolean last = routeIndex == route.size() - 1;
        // Stall recovery: not getting closer -> start the leg again from here; after STALL_RETRIES, take the spot.
        double toGo = Math.hypot(p.x() - legEnd.x(), p.y() - legEnd.y());
        double turnLeft = Math.abs(wrap(p.heading() - legEnd.heading()));
        if (toGo < bestToGo - 0.5 || turnLeft < bestTurn - Math.toRadians(3)) {
            bestToGo = Math.min(bestToGo, toGo);
            bestTurn = Math.min(bestTurn, turnLeft);
            lastProgress = now;
        }
        boolean stuck = false;
        if (now - lastProgress > AutoConfig.STALL_SEC && speedInPerSec() < 2) {
            if (legRestarts < AutoConfig.STALL_RETRIES) {
                legRestarts++;
                note("Not moving: restarting \"" + leg.name + "\" (" + legRestarts + ")");
                startLeg();
                return false;
            }
            stuck = true;
            note("Could not reach \"" + leg.name + "\": going on from here");
        }
        boolean late = now - legStarted > AutoConfig.LEG_LATE_SEC;
        boolean arrived;
        if (leg.slow()) {
            // Slow leg: hold a reference point that moves along the leg at the slow speed.
            double len = Math.hypot(legEnd.x() - legStart.x(), legEnd.y() - legStart.y());
            double duration = len / Math.max(1.0, leg.slowInPerSec);
            double u = duration <= 0 ? 1 : Math.min(1, Math.max(0, (now - legStarted) / duration));
            follower.hold(new Pose(legStart.x() + (legEnd.x() - legStart.x()) * u,
                    legStart.y() + (legEnd.y() - legStart.y()) * u, legEnd.heading()));
            boolean lateSlow = now - legStarted > duration + AutoConfig.LEG_LATE_SEC;
            arrived = u >= 1 && (lateSlow ? near(p, legEnd, 3.0, 8, 1e9) : near(p, legEnd, 1.0, 3, 4));
        } else {
            if (Math.hypot(p.x() - legEnd.x(), p.y() - legEnd.y()) < 2 && !follower.holding()) follower.hold(legEnd);
            arrived = last ? (late ? near(p, legEnd, 3.0, 6, 8) : near(p, legEnd, 1.0, 3, 3))
                    : (late ? near(p, legEnd, 3.0, 10, 12) : near(p, legEnd, 2.0, 8, 15));
        }
        if (!arrived && !stuck) return false;
        if (ControlExperiments.ADAPTIVE_AUTO_BUDGET && (arrived || stuck)) budget.observeRoute(legExpectedSec, now - legStarted);
        legRestarts = 0;
        if (last) {
            follower.hold(legEnd);
            driving = false;
            return true;
        }
        routeIndex++;
        startLeg();
        return false;
    }

    private void startLeg() {
        Pose p = follower.pose();
        // Skip waypoints the robot is already on (never the last one).
        while (routeIndex < route.size() - 1 && near(p, pose(route.get(routeIndex)), 1.5, 8, 1e9)) routeIndex++;
        leg = route.get(routeIndex);
        legStart = p;
        legEnd = pose(leg);
        legStarted = clock.seconds();
        List<AutoField.Waypoint> one = java.util.Collections.singletonList(leg);
        double[] red = AutoField.toRed(blue(), p.x(), p.y(), p.heading());
        legExpectedSec = AutoField.seconds(red[0], red[1], red[2], one);
        bestToGo = bestTurn = Double.POSITIVE_INFINITY;
        lastProgress = legStarted;
        if (leg.slow()) return;   // driveDone() holds a moving point
        if (Math.hypot(legEnd.x() - p.x(), legEnd.y() - p.y()) < 1.0) {
            follower.hold(legEnd);   // only a turn: no zero-length path
            return;
        }
        follower.follow(path(p, legEnd, leg.turnDoneAt));
    }

    private static Path path(Pose a, Pose b, double turnDoneAt) {
        Path path = Paths.line(a, b);
        return turnDoneAt >= 1 ? path.linear(a, b) : path.linear(a, b, turnDoneAt);
    }

    private boolean near(Pose p, Pose goal, double inches, double degrees, double inchesPerSecond) {
        return Math.hypot(p.x() - goal.x(), p.y() - goal.y()) < inches
                && Math.abs(wrap(p.heading() - goal.heading())) < Math.toRadians(degrees)
                && speedInPerSec() < inchesPerSecond;
    }

    // ---------------- shooting

    /**
     * Starts a volley of {@code balls} at a Red-frame shot mark. Feeding happens only while the turret is on
     * target and the robot is on the mark (or rolling slowly onto it, SHOOT_WHILE_MOVING).
     *
     * @param needUp true = only feed while our watched cell is confirmed UP (stops if it goes DOWN)
     */
    protected void beginVolley(int balls, double[] markRed, boolean needUp) {
        beginVolley(balls, markRed, needUp, needUp);
    }

    /**
     * @param stopIfDown true = no feeding while the watched cell is confirmed DOWN, and the volley ends once it
     *                   has been DOWN for HIVE_DOWN_ABORT_SEC (for a cell we could not see but believe UP)
     */
    protected void beginVolley(int balls, double[] markRed, boolean needUp, boolean stopIfDown) {
        volleyActive = true;
        volleyBalls = Math.max(0, balls);
        volleyNeedsUp = needUp;
        volleyStopIfDown = needUp || stopIfDown;
        volleyMarkRed = markRed.clone();
        volleyMark = pose(markRed);
        feedRetries = 0;
        recentring = false;
        offMarkSince = turretOffSince = -1;
        volleyStarted = clock.seconds();
        lastShotAt = volleyStarted;
        feedingSince = -1;
        volleyStartCount = lastCount = shooter.getShotCount();
        volleyResult = "";
        shooter.start();
    }

    protected boolean volleyActive() { return volleyActive; }

    protected int volleyShots() { return shooter.getShotCount() - volleyStartCount; }

    protected String volleyResult() { return volleyResult; }

    /** Call every loop during a volley. @return true when it has finished ({@link #volleyResult()} says why). */
    protected boolean updateVolley(double now) {
        if (!volleyActive) return true;
        int count = shooter.getShotCount();
        if (count != lastCount) {
            totalShots += count - lastCount;
            if (ControlExperiments.ADAPTIVE_AUTO_BUDGET && lastCount > volleyStartCount)
                budget.observeShotInterval((now - lastShotAt) / (count - lastCount));
            lastCount = count;
            lastShotAt = now;
            feedingSince = -1;
        }
        boolean feeding = "FEED".equals(shooter.getFeedStage());
        if (!feeding) feedingSince = -1;
        else if (feedingSince < 0) feedingSince = now;

        int shots = volleyShots();
        if (shots >= volleyBalls) {
            shooter.holdFire();   // stop at exactly this many: the next ball stays in the robot
            if (now - lastShotAt >= AutoConfig.AFTER_LAST_SHOT_SEC) return endVolley(shots + " balls shot");
            return false;
        }
        if (volleyStopIfDown && hive.downFor(now, AutoConfig.HIVE_DOWN_ABORT_SEC)) return endVolley("cell went DOWN after " + shots);
        if (feedingSince >= 0 && now - feedingSince >= AutoConfig.NO_SHOT_GIVE_UP_SEC) {
            if (feedRetries >= AutoConfig.FEED_RETRIES) return endVolley("empty after " + shots);
            // No ball came out: restart the feed (ball held at the gate, a count the flywheel dip missed).
            feedRetries++;
            feedingSince = -1;
            shooter.holdFire();
            shooter.start();
            note("No ball for " + AutoConfig.NO_SHOT_GIVE_UP_SEC + " s: feed restarted (" + feedRetries + ")");
        }
        // Pushed off the mark (and not rolling onto it): drive back onto it. The volley carries on.
        Pose p = follower.pose();
        if (recentring) {
            if (driveDone(now, p)) recentring = false;
        } else if (!driving && offMarkSince >= 0 && now - offMarkSince >= AutoConfig.RECENTRE_AFTER_SEC) {
            drive(AutoField.wp("Back onto the shot mark", volleyMarkRed));
            recentring = true;
            offMarkSince = -1;
            note("Off the shot mark: driving back onto it");
        }
        return false;
    }

    private boolean endVolley(String why) {
        volleyActive = false;
        recentring = false;
        volleyResult = why;
        shooter.holdFire();
        return true;
    }

    private boolean volleyPermit(double now, Pose p) {
        if (!volleyActive || volleyShots() >= volleyBalls) return false;
        if (volleyNeedsUp && !hive.confirmedUp(now)) return false;
        if (volleyStopIfDown && hive.confirmedDown(now)) return false;
        // Camera on: give it a moment to find the cell before shooting on odometry alone.
        if (autoShot.isActive() && !hive.everSeen() && now - volleyStarted < AutoConfig.CAMERA_WAIT_SEC) return false;
        if (!turretGate(now)) return false;
        double d = Math.hypot(p.x() - volleyMark.x(), p.y() - volleyMark.y());
        double v = speedInPerSec();
        boolean standing = d <= AutoConfig.ON_MARK_INCHES && v < 4;
        boolean rolling = AutoConfig.SHOOT_WHILE_MOVING && d <= AutoConfig.MOVING_SHOT_RADIUS_IN
                && v <= AutoConfig.MOVING_SHOT_MAX_IN_PER_SEC;
        boolean placed = standing || rolling;
        if (placed || driving) offMarkSince = -1;
        else if (offMarkSince < 0) offMarkSince = now;
        return placed;
    }

    // ---------------- parking

    /** Leave for parking now (entering the zone from our start side). */
    protected void beginPark(Pose p, String why) {
        volleyActive = false;
        shooter.stop();
        intake.stop();
        drive(parkRoute(p));
        mode = Mode.PARK;
        say(why);
    }

    /** Park route from p (Red frame waypoints). */
    protected List<AutoField.Waypoint> parkRoute(Pose p) {
        double[] r = AutoField.toRed(blue(), p.x(), p.y(), p.heading());
        return AutoField.park(side(), r[0], r[1], r[2]);
    }

    /** Estimated seconds to park from p. */
    protected double parkSeconds(Pose p) {
        double[] r = AutoField.toRed(blue(), p.x(), p.y(), p.heading());
        double baseline = AutoField.seconds(r[0], r[1], r[2], AutoField.park(side(), r[0], r[1], r[2]));
        return ControlExperiments.ADAPTIVE_AUTO_BUDGET ? budget.routeSeconds(baseline) : baseline;
    }

    /** Estimated seconds to drive a route from p. */
    protected double routeSeconds(Pose p, List<AutoField.Waypoint> legs) {
        double[] r = AutoField.toRed(blue(), p.x(), p.y(), p.heading());
        double baseline = AutoField.seconds(r[0], r[1], r[2], legs);
        return ControlExperiments.ADAPTIVE_AUTO_BUDGET ? budget.routeSeconds(baseline) : baseline;
    }

    /** Estimated seconds to park from a Red-frame pose. */
    protected double parkSecondsFrom(double[] red) {
        double baseline = AutoField.seconds(red[0], red[1], red[2], AutoField.park(side(), red[0], red[1], red[2]));
        return ControlExperiments.ADAPTIVE_AUTO_BUDGET ? budget.routeSeconds(baseline) : baseline;
    }

    protected double estimatedVolleySeconds(int balls) {
        return ControlExperiments.ADAPTIVE_AUTO_BUDGET
                ? budget.volleySeconds(balls, Math.max(0.65, AutoConfig.BETWEEN_BALLS_SEC + 0.25)) : 0;
    }

    protected int affordableBalls(double now, Pose p, int requested) {
        if (!ControlExperiments.ADAPTIVE_AUTO_BUDGET) return requested;
        double each = estimatedVolleySeconds(1);
        return budget.affordableBalls(now, Math.min(AutoConfig.PARK_BY_SEC, parkAnywayAtSec()),
                parkSeconds(p) + AutoConfig.PARK_MARGIN_SEC + 0.4, requested, each);
    }

    // ---------------- turret and flywheel speed

    /** Field position (odometry inches) of the cell we aim at. */
    private double[] aimCellField() {
        double[] c = AutoField.cell(aimCell == AutoField.cellIndex(AutoField.Side.DOWN) ? AutoField.Side.DOWN
                : AutoField.Side.UP);
        return AutoField.toField(blue(), c[0], c[1], 0);
    }

    /** Odometry distance (inches) from the turret pivot to the aimed cell. */
    private double odometryDistanceIn(Pose p) {
        double[] c = aimCellField();
        return Math.hypot(c[0] - TurretTargeting.pivotX(p.x(), p.heading()),
                c[1] - TurretTargeting.pivotY(p.y(), p.heading()));
    }

    /**
     * Points the turret at our cell. The bearing comes from odometry (the cell positions are known and the robot
     * starts on a known spot), led for the robot's speed so a moving shot is carried onto the cell. When the
     * camera sees THAT cell stable and UP, the turret trims the bearing with it.
     */
    private void aimTurret(Pose p, LLResult frame) {
        if (turret == null || aimCell < 0) return;
        turret.setRemainingReleaseDelaySec(shooter.getRemainingReleaseDelaySec());
        double vx = follower.velocity().vx, vy = follower.velocity().vy;
        double[] c = aimCellField();
        double x = TurretTargeting.pivotX(p.x(), p.heading()), y = TurretTargeting.pivotY(p.y(), p.heading());
        double aimX = c[0], aimY = c[1];
        if (Turret.MOVING_SHOT_LEAD && Turret.BALL_SPEED_IN_PER_SEC > 1 && Double.isFinite(vx + vy)) {
            double flight = Math.hypot(aimX - x, aimY - y) / Turret.BALL_SPEED_IN_PER_SEC;
            aimX -= vx * flight;
            aimY -= vy * flight;
        }
        double bearing = Math.atan2(aimY - y, aimX - x);
        int firstTag = (blue() ? ShotConfig.BLUE_FIRST_TAG : ShotConfig.RED_FIRST_TAG)
                + aimCell * ShotConfig.TAGS_PER_BASKET;
        boolean trim = turret.isStableCell(firstTag);
        if (ControlExperiments.BALLISTIC_INTERCEPT) {
            turret.updateFieldTarget(p, follower.velocity(), frame, blue(), bearing, trim, c[0], c[1], aimHeight());
        } else turret.update(p, follower.velocity(), frame, blue(), true, bearing, trim);
    }

    /** Turret on target; after TURRET_LOOSEN_AFTER_SEC off target, with TURRET_LOOSE_SCALE x the tolerance. */
    private boolean turretGate(double now) {
        if (turretOnTarget(1.0)) {
            turretOffSince = -1;
            return true;
        }
        if (turretOffSince < 0) turretOffSince = now;
        return now - turretOffSince >= AutoConfig.TURRET_LOOSEN_AFTER_SEC && turretOnTarget(AutoConfig.TURRET_LOOSE_SCALE);
    }

    /** Turret is on its bearing within scale x the aim tolerance (not faulted, busy or out of reach). */
    private boolean turretOnTarget(double scale) {
        if (turret == null || !turret.isHomed() || turret.isFaulted() || turret.isBusy() || turret.isOutOfReach())
            return false;
        double target = turret.getTargetDegrees();
        return Double.isFinite(target)
                && Math.abs(target - turret.getAngleDegrees()) <= Turret.AIM_FIRE_TOLERANCE_DEGREES * scale;
    }

    /**
     * Flywheel speed from the ODOMETRY distance whenever the camera has no distance (cell not in view yet): the
     * camera distance (AutoShot) takes over as soon as it sees the cell.
     */
    private double lastAimHeightIn = Double.NaN;

    private void odometrySpeed(Pose p) {
        if (!AutoConfig.USE_DISTANCE_SPEED || !shooter.isAutoTarget()) return;
        TargetTracker tracker = autoShot.getTracker();
        if (tracker.isVisible() && tracker.isCellUp() && Double.isFinite(tracker.getAimHeightInches())) {
            lastAimHeightIn = tracker.getAimHeightInches();
        }
        if (autoShot.isActive() && tracker.isVisible() && tracker.hasDistance()) return;
        ShotCalibration table = autoShot.getTable();
        if (!table.available()) return;
        // Same shot model + shot table as TeleOp, at the odometry distance and the opening's height (last seen by
        // the camera, else worked out from the UP-cell tag height like TargetTracker does).
        double speed = table.speedFor(odometryDistanceIn(p), aimHeight());
        if (!Double.isFinite(speed)) return;
        double step = Math.max(1, ShotConfig.AUTO_SPEED_STEP);
        speed = Math.round(speed / step) * step;
        if (Math.abs(speed - shooter.getAutoBaseSpeed()) >= step) shooter.setAutoTarget(speed);
    }

    private double aimHeight() {
        if (Double.isFinite(lastAimHeightIn)) return lastAimHeightIn;
        double tilt = Math.toRadians(ShotConfig.HIVE_TILT_DEG);
        return LimelightMount.BASKET_UP_TAG_HEIGHT_IN
                + (ShotConfig.CLUSTER_TO_OPENING_IN - ShotConfig.AIM_DEPTH_IN) * Math.sin(tilt)
                + ShotConfig.AIM_HEIGHT_FRACTION * ShotConfig.OPENING_HEIGHT_IN * Math.cos(tilt);
    }

    // =====================================================================
    // Internals
    // =====================================================================

    /** Red-frame (x, y, deg) -> odometry pose for our alliance. */
    protected Pose pose(double[] red) {
        double[] f = AutoField.toField(blue(), red[0], red[1], red[2]);
        return new Pose(f[0], f[1], f[2]);
    }

    private Pose pose(AutoField.Waypoint w) { return pose(new double[] {w.x, w.y, w.deg}); }

    private boolean odometryOk(Pose p) {
        if (p == null || !Double.isFinite(p.x() + p.y() + p.heading())) return false;
        return pinpoint == null || pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private void finish(String why) {
        status = why + String.format(Locale.US, " at %.1f s", clock.seconds());
        mode = Mode.DONE;
        stop();
        report(clock.seconds(), follower.pose());
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private void report(double now, Pose p) {
        telemetry.addData("Auto", "%s %s - %s", blue() ? "BLUE" : "RED", side(), planName());
        telemetry.addData("Status", status);
        if (!detail.isEmpty()) telemetry.addData("Detail", detail);
        telemetry.addData("Clock", "%.1f s", started ? now : 0.0);
        if (driving && leg != null) telemetry.addData("Driving", "%s (%d/%d)", leg.name, routeIndex + 1, route.size());
        telemetry.addData("Hive", hive.text(now));
        telemetry.addData("Turret", turret == null ? "NOT READY: " + turretProblem : String.format(Locale.US,
                "%s  %.1f -> %.1f deg", turret.getStatus(), turret.getAngleDegrees(), turret.getTargetDegrees()));
        telemetry.addData("Flywheel", "%.0f of %.0f t/s %s", shooter.getLastSpeed(), shooter.getTargetLaunchPower(),
                shooter.isReady() ? "READY" : "");
        telemetry.addData("Balls shot (est.)", "%d%s", totalShots,
                volleyActive ? String.format(Locale.US, "  volley %d/%d", volleyShots(), volleyBalls)
                        : volleyResult.isEmpty() ? "" : "  last volley: " + volleyResult);
        if (p != null) {
            double[] r = AutoField.toRed(blue(), p.x(), p.y(), p.heading());
            telemetry.addData("Pose (Red map in)", "%.1f, %.1f  %.0f deg", r[0], r[1], r[2]);
        }
        autoShot.addTelemetry(telemetry);
        telemetry.update();
    }
}
