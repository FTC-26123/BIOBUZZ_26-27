package org.firstinspires.ftc.teamcode.autonomous.turret;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.InSimulator;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.BulkReads;
import org.firstinspires.ftc.teamcode.subsystems.FlowerArm;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.ArrayList;
import java.util.List;

/**
 * Three preloads for the first tip, then two flower-fed volleys at the other cell.
 */
public abstract class TurretTwoTipAuto extends OpMode {
    protected abstract boolean blueAlliance();

    protected boolean loweredStart() {
        return false;
    }

    protected int tipGoal() {
        return 2;
    }

    protected void selectPlanInInit() {
    }

    protected String selectionText() {
        return (blueAlliance() ? "Blue" : "Red") + " | "
                + (loweredStart() ? "Lowered cell" : "Raised cell") + " | "
                + (tipGoal() == 1 ? "1 Tip + Park (No Flowers)" : tipGoal() + " tip(s) + park");
    }

    /** Only the 2-tip route uses the flower ramp; 1 tip = preload volley + park, no flower hardware. */
    private boolean usesFlowers() {
        return tipGoal() == 2;
    }

    private boolean placedBlue, placedLowered, zeroButton;
    private boolean flowerRecoveryUsed, lowSecondAttempt;
    private double lowCellReadyAt = -1;
    private static final double STALL_SECONDS = 3.0;
    private final Deque<Pose> detourRoute = new ArrayDeque<>();
    private Pose motionAnchor, detourGoal;
    private double progressAt;
    private boolean detourTried;
    private int detours;
    private State resumeDriveState;
    private final Deque<Pose> transferRoute = new ArrayDeque<>();
    private int transferDestination;
    private static final int LOW_OPENING = 12, LOW_NEAR_SHOT = 14, LOW_GARDEN_SHOT = 15;
    public static double FLOWER_COLLECT_SECONDS = .90;
    public static double FLOWER_PUSH_POWER = .65;
    public static double FLOWER_PUSH_SECONDS = .9;
    private static final double FLOWER_CONTACT_FORWARD_LIMIT = 58.5;
    private static final double STARTUP_READY_TIMEOUT_SECONDS = 6.0;
    public static double SHOT_BATCH_TIMEOUT_SECONDS = 8.0;
    public static final double NORMAL_TRAVEL_TOLERANCE_INCHES = 3.0;
    public static final double SHOOTER_TARGET_TICKS_PER_SECOND = 1450;
    public static final double SHOT_RECOVERY_WAIT_SECONDS = .16;
    public static final double FLOWER_LINEUP_RIGHT_INCHES = 3.0;
    public static final double SHOT_STANDOFF_EXTRA_INCHES = 1.8;
    // Turret direction, offsets and PID come from Robot Settings > Turret (same values as the Turret Test + Tune OpMode).
    private static final double HIVE_X_IN = .32385 / .0254;
    private static final double HIVE_MOUTH_Y_IN = .392176 / .0254;
    private static final double SHOT_TRIM_PER_INCH = 20;

    private enum State {LOWER_RAMP, DRIVE, SHOOT, PUSH, COLLECT, GARDEN_ARM, RECOVERY_DRIVE, TRANSFER, DETOUR, FALLBACK, DONE}

    private State state = State.DONE;

    private enum Recovery {NONE, GARDEN, FLOWER}

    private Recovery recovery = Recovery.NONE;
    private final Deque<Pose> recoveryRoute = new ArrayDeque<>();
    private boolean gardenTried, flowerRetry, openingMovement, openingConfirmed, returnWithoutVolley;
    private int recoveryStep, openingReleases;
    private double openingReleased = -10, nearStayedUp = -1;
    private String recoveryReport = "Watching for first tip";

    protected int openingShotCount() {
        return 3;
    }

    private final ElapsedTime clock = new ElapsedTime();
    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();
    private BulkReads.FrameCache bulkFrame;
    private final FlowerArm flowerArm = new FlowerArm();
    private final Limelight camera = new Limelight();
    /** LEDs: INIT green/red (ready / setup problem); running yellow, shooting green; parked green, aborted red. */
    private final Leds leds = new Leds();
    private Turret turret;
    private String setupError;
    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private int batchStartShots, batchReleases;
    private Pose target;
    private final Pose[] driveSamples = new Pose[65];
    private int closestSample;
    private double rampWaitBegan;
    private int armReseatLeg = -1;
    private int leg, totalReleases, batches, emergencyPot = -1;
    private double began, stable = -1;
    private double feedTime, previousFeedLoop;
    private LimitedDrive limitedDrive;

    private static final class LimitedDrive implements Drivetrain {
        private final Drivetrain base;
        double cap = 1;

        LimitedDrive(Drivetrain base) {
            this.base = base;
        }

        public void drive(DrivePowers p, boolean manual) {
            double demand = Math.abs(p.forward()) + Math.abs(p.strafe()) + Math.abs(p.turn());
            double scale = demand > cap ? cap / demand : 1;
            base.drive(new DrivePowers(p.forward() * scale, p.strafe() * scale, p.turn() * scale), manual);
        }

        public double maxScaling(DrivePowers a, DrivePowers b) {
            return base.maxScaling(a, b);
        }

        public double interpolateVelocity(double a, double b, double t) {
            return base.interpolateVelocity(a, b, t) * cap;
        }

        public double interpolateAcceleration(double a, double b, double t) {
            return base.interpolateAcceleration(a, b, t) * cap;
        }

        public void stop() {
            base.stop();
        }

        public void stop(boolean brake) {
            base.stop(brake);
        }

        public java.util.Map<String, Object> debug() {
            return base.debug();
        }
    }

    private String abortDetails = "None", lastBatchMode = "None";
    private boolean ready;
    private String result = "Ready", parkingReason = "None";
    private final Deque<Pose> fallback = new ArrayDeque<>();
    private static final double[][] CURVES = {
            {-13.606197000, -61.569252000, -13.625674041, -54.803052186, -13.645151083, -48.036852371, -13.664628124, -41.270652557, 1.570796327, 1.535403000},
            {-13.664628124, -41.270652557, -23.939148416, -41.949464038, -34.213668708, -42.628275519, -44.488189000, -43.307087000, 1.535403000, 1.535403000},
            {-44.488189000, -43.307087000, -44.094488205, -36.669291596, -43.700787409, -30.031496191, -43.307086614, -23.393700787, 1.535403000, 3.141592654},
            {-43.307086614, -23.393700787, -47.316391076, -23.393700787, -51.325695538, -23.393700787, -55.335000000, -23.393700787, 3.141592654, 3.141592654},
            {-55.335000000, -23.393700787, -51.325695538, -23.393700787, -47.316391076, -23.393700787, -46.000000000, -23.393700787, 3.141592654, 3.141592654},
            {-46.000000000, -23.393700787, -45.300000000, -1.160104858, -44.094488205, 21.073491071, -44.488189000, 43.307087000, 3.141592654, 3.141593000},
            {-44.488189000, 43.307087000, -34.213668247, 42.628275535, -23.939147493, 41.949464071, -13.664626740, 41.270652606, 3.141593000, 4.747783000},
            {-13.664626740, 41.270652606, -18.952270845, 42.474398325, -24.239914950, 43.678144045, -29.527559055, 44.881889764, 4.747783000, 0.000000000},
            {-29.527559055, 44.881889764, -27.482939632, 44.356955381, -25.438320210, 43.832020997, -23.393700787, 43.307086614, 0.000000000, 1.570796327},
            {-23.393700787, 43.307086614, -23.393700787, 47.316391076, -23.393700787, 51.325695538, -23.393700787, 55.335000000, 1.570796327, 1.570796327},
            {-23.393700787, 55.335000000, -23.393700787, 51.325695538, -23.393700787, 47.316391076, -23.393700787, 43.307086614, 1.570796327, 1.570796327},
            {-23.393700787, 43.307086614, -25.600000000, 43.307086614, -26.250000000, 42.400000000, -27.000000000, 42.000000000, 1.570796327, 0.000000000}
    };

    private Pose transform(double x, double y, double heading) {
        double sign = blueAlliance() ? -1 : 1;
        return new Pose(sign * x, sign * y, heading + (blueAlliance() ? Math.PI : 0));
    }

    private Pose curvePoint(int i, int xy, double heading) {
        double[] c = CURVES[i];
        double x = c[xy], y = c[xy + 1];
        // In the canonical red frame, right is +Y at the side-wall flower
        // and +X at the end-wall flower. transform() rotates this for blue.
        // Shift entry/exit controls too so adjacent curve endpoints still join.
        if ((i == 2 && xy >= 4) || i == 3 || i == 4 || (i == 5 && xy <= 2))
            y += FLOWER_LINEUP_RIGHT_INCHES;
        if ((i == 8 && xy >= 4) || i == 9 || i == 10 || (i == 11 && xy == 0))
            x += FLOWER_LINEUP_RIGHT_INCHES;
        int shot = -1;
        if ((i == 0 && xy >= 4) || (i == 1 && xy <= 2)) shot = 0;
        if ((i == 6 && xy >= 4) || (i == 7 && xy <= 2)) shot = 6;
        if (shot >= 0) {
            x -= SHOT_STANDOFF_EXTRA_INCHES * Math.cos(CURVES[shot][9]);
            y -= SHOT_STANDOFF_EXTRA_INCHES * Math.sin(CURVES[shot][9]);
        }
        return transform(x, y, heading);
    }

    private Pose nominalEnd(int i) {
        return curvePoint(i, 6, CURVES[i][9]);
    }

    private Pose parkPose() {
        return loweredStart() ? transform(-57.13, 49.48, Math.PI * 1.5)
                : transform(-59.055118, 25.196850, Math.PI * 1.5);
    }

    private Pose startPose() {
        return loweredStart() ? transform(-.245 / .0254, 61.569252, -Math.PI / 2)
                : transform(-13.606197, -61.569252, Math.PI / 2);
    }

    private Pose lowOpeningShot() {
        return transform(-13.67, 43.07, -Math.PI / 2);
    }

    private void placeStart() {
        follower.setPose(startPose());
        follower.update();
        placedBlue = blueAlliance();
        placedLowered = loweredStart();
    }

    @Override
    public void init() {
        try {
            initializeRobot();
        } catch (RuntimeException ex) {
            setupError = ex.getMessage() == null ? ex.getClass().getSimpleName() : ex.getMessage();
        }
        report();
    }

    private void initializeRobot() {
        Follower tuned = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        limitedDrive = new LimitedDrive(tuned.drivetrain);
        follower = new Follower(tuned.localizer, limitedDrive, tuned.algorithm());
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        intake.init(hardwareMap);
        shooter.init(hardwareMap, intake);
        flowerArm.init(hardwareMap);   // optional: OFF unless Robot Settings > Flower ramp > Enabled
        leds.init(hardwareMap);
        ready = true;
        DcMotorEx turretMotor = hardwareMap.tryGet(DcMotorEx.class, "turret");
        if (turretMotor != null) turret = new Turret(hardwareMap);
        // Re-use a zero remembered since power-on (earlier OpMode or a limit switch); otherwise the turret is zeroed
        // here, so it must point straight forward now. Y re-zeros here at any time during INIT.
        if (turret != null) turret.initZero();
        org.firstinspires.ftc.teamcode.subsystems.LimelightMount.teleOpVision = false;   // raised / lowered cell: exactly Basket up tag in
        camera.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
        // A fresh simulator run starts at physical zero. The robot uses the driver's marked zero.
        if (InSimulator.YES && turret != null) turret.setForwardZero();
        bulkFrame = BulkReads.manual(hardwareMap);
        placeStart();
        Pose start = startPose();
        shooter.stop();
        intake.stop();
        telemetry.addLine("1 tip: load the preload pollen. 2 tips: load FOUR, both own-side flower pots full.");
        telemetry.addData("Start visualizer inches", "%.4f, %.4f", start.x() + 70.75, start.y() + 70.75);
        telemetry.addData("Heading degrees", Math.toDegrees(start.heading()));
        telemetry.addData("Flower arm", flowerArm.getStatus());
        telemetry.addLine(FlowerArm.ENABLED ? "2 tips: START lowers the flower ramp before driving."
                : "Flower ramp is OFF: 1 tip runs (preload + park); 2 tips only PARK (Robot Settings > Flower ramp).");
        telemetry.addLine("On the robot, center the turret and press Y before START.");
    }

    @Override
    public void init_loop() {
        if (bulkFrame != null) bulkFrame.beginFrame();
        selectPlanInInit();
        if (setupError == null && follower != null && (placedBlue != blueAlliance() || placedLowered != loweredStart()))
            placeStart();
        if (setupError == null && turret != null && gamepad1.y && !zeroButton)
            turret.setForwardZero();
        zeroButton = gamepad1.y;
        leds.show(setupError == null && follower != null ? Leds.Signal.READY : Leds.Signal.PROBLEM);
        report();
    }

    @Override
    public void start() {
        if (setupError != null || follower == null) {
            finish(setupError);
            return;
        }
        // 1 tip needs no flower ramp. 2 tips need the (optional) ramp: without it this auto only parks.
        int goal = usesFlowers() && !FlowerArm.ENABLED ? 0 : tipGoal();
        if (goal > 0 && (turret == null || !Double.isFinite(turret.getAngleDegrees()) || !camera.isAvailable())) {
            finish(!camera.isAvailable() ? "Limelight unavailable" : "Set turret zero during INIT");
            return;
        }
        if (goal > 0) camera.start();
        if (turret != null) turret.startHoming();   // only with limit switches on and calibrated
        clock.reset();
        leg = totalReleases = batches = 0;
        emergencyPot = -1;
        parkingReason = "None";
        stable = -1;
        armReseatLeg = -1;
        rampWaitBegan = 0;
        follower.stop();
        follower.drivetrain.stop();
        if (goal == 0) {
            if (usesFlowers() && !FlowerArm.ENABLED) result = "Flower ramp OFF: parking only";
            startParkOnly();
            report();
            return;
        }
        if (usesFlowers()) {
            if (!flowerArm.isAvailable()) {
                finish("Flower arm unavailable: " + flowerArm.getStatus());
                return;
            }
            // Apply the requested direction after saved Robot Settings have loaded.
            FlowerArm.DIRECTION = 1;
        }
        shooter.resetShotCount();
        shooter.setAutoTarget(SHOOTER_TARGET_TICKS_PER_SECOND);
        shooter.setMinimumBetweenBallsSeconds(SHOT_RECOVERY_WAIT_SECONDS);
        shooter.resetTrim();
        shooter.spinUp();
        state = State.LOWER_RAMP;
        result = usesFlowers() ? "Lowering the flower ramp" : "Waiting for stable odometry";
        if (usesFlowers()) {
            flowerArm.down();
            flowerArm.update();
        }
        report();
    }

    private void startParkOnly() {
        // Pull off the wall without turning, then follow the regular clearance planner.
        Pose from = follower.pose();
        double sign = blueAlliance() ? -1 : 1;
        fallback.clear();
        Pose clearWall = new Pose(from.x(), sign * (loweredStart() ? 54 : -54), from.heading());
        fallback.add(clearWall);
        fallback.addAll(parkingWaypoints(clearWall));
        state = State.FALLBACK;
        nextFallback();
    }

    private void driveSpecial(Pose destination) {
        state = State.DRIVE;
        target = destination;
        Pose from = follower.pose();
        double turn = Math.atan2(Math.sin(target.heading() - from.heading()), Math.cos(target.heading() - from.heading()));
        target = new Pose(target.x(), target.y(), from.heading() + turn);
        if (!trackCheckedLine(from, target)) {
            park("Special route clearance");
            return;
        }
        began = clock.seconds();
    }

    private boolean trackCheckedLine(Pose from, Pose to) {
        if (from.distance(to) < .08) {
            java.util.Arrays.fill(driveSamples, to);
            closestSample = 0;
            follower.manual(new DrivePowers(0, 0, 0));
            return clear(to);
        }
        Path path = Paths.line(from, to).linear(from, to);
        for (int i = 0; i <= 200; i++) if (!clear(path.get(i / 200.0))) return false;
        beginTracking(path);
        return true;
    }

    private void startTransfer(int destination, Pose... waypoints) {
        transferRoute.clear();
        java.util.Collections.addAll(transferRoute, waypoints);
        transferDestination = destination;
        nextTransfer();
    }

    private void nextTransfer() {
        if (transferRoute.isEmpty()) {
            leg = transferDestination;
            if (leg == LOW_NEAR_SHOT) {
                follower.hold(target);
                beginVolley();
            } else driveLeg();
            return;
        }
        state = State.TRANSFER;
        target = transferRoute.remove();
        Pose from = follower.pose();
        double turn = Math.atan2(Math.sin(target.heading() - from.heading()), Math.cos(target.heading() - from.heading()));
        target = new Pose(target.x(), target.y(), from.heading() + turn);
        if (!trackCheckedLine(from, target)) {
            park("Transfer path clearance");
            return;
        }
        began = clock.seconds();
    }

    private int contactPot() {
        if (emergencyPot >= 0) return emergencyPot;
        return leg == 3 || leg == 4 ? 3 : leg == 9 || leg == 10 ? 0 : -1;
    }

    private boolean flowerContactAllowed(Pose world) {
        int pot = contactPot();
        if (pot != 0 && pot != 3) return false;
        if (state != State.PUSH && state != State.COLLECT
                && !(state == State.DRIVE && (leg == 4 || leg == 10))
                && !(state == State.FALLBACK && emergencyPot >= 0)) return false;
        double sign = blueAlliance() ? -1 : 1, x = sign * world.x(), y = sign * world.y();
        double h = world.heading() - (blueAlliance() ? Math.PI : 0);
        double expected = pot == 3 ? Math.PI : Math.PI / 2;
        double headingError = Math.atan2(Math.sin(h - expected), Math.cos(h - expected));
        double forward = pot == 3 ? -x : y, side = pot == 3 ? y : x;
        // Only the selected flower's straight approach corridor permits ramp contact.
        return forward >= 40.3 - 1e-6 && forward <= FLOWER_CONTACT_FORWARD_LIMIT + 1e-6
                && Math.abs(side + 23.393700787 - FLOWER_LINEUP_RIGHT_INCHES) <= 5.0 + 1e-6
                && Math.abs(headingError) <= Math.toRadians(30) + 1e-9;
    }

    private boolean departureWallContactAllowed(Pose world) {
        if ((state != State.DRIVE && state != State.FALLBACK) || (leg != 0 && leg != LOW_OPENING))
            return false;
        double sign = blueAlliance() ? -1 : 1, x = sign * world.x(), y = sign * world.y();
        double h = world.heading() - (blueAlliance() ? Math.PI : 0) - Math.PI / 2;
        if (loweredStart()) {
            return Math.abs(x + .245 / .0254) <= 2 && y >= 58.5 && y <= 62.1
                    && Math.abs(Math.atan2(Math.sin(h + Math.PI / 2), Math.cos(h + Math.PI / 2))) <= Math.toRadians(3);
        }
        // The nominal start leaves only .016 inches behind the modeled rear.
        // Permit rear-wall contact only while departing that starting corridor.
        return Math.abs(x + 13.606197) <= 3.1 && y >= -62.069252 && y <= -58.569252
                && Math.abs(Math.atan2(Math.sin(h), Math.cos(h))) <= Math.toRadians(3);
    }

    private boolean clear(Pose world) {
        double sign = blueAlliance() ? -1 : 1, x = sign * world.x() * .0254, y = sign * world.y() * .0254;
        double h = world.heading() - (blueAlliance() ? Math.PI : 0), c = Math.cos(h), s = Math.sin(h);
        if (!Double.isFinite(x + y + h)) return false;
        double minX = 10, maxX = -10, minY = 10, maxY = -10, bodyMinX = 10, bodyMaxY = -10;
        for (double forward : new double[]{-.2286, flowerArm.isUp() ? .254 : .381})
            for (double right : new double[]{-.2286, .2286}) {
                double xx = x + forward * c - right * s, yy = y + forward * s + right * c;
                minX = Math.min(minX, xx);
                maxX = Math.max(maxX, xx);
                minY = Math.min(minY, yy);
                maxY = Math.max(maxY, yy);
                // Simulator chassis nose is 9.987 inches from origin. Use a
                // conservative 10-inch nose and 18-inch width for contacted walls.
                double bodyForward = Math.min(forward, .254);
                bodyMinX = Math.min(bodyMinX, x + bodyForward * c - right * s);
                bodyMaxY = Math.max(bodyMaxY, y + bodyForward * s + right * c);
            }
        boolean contact = flowerContactAllowed(world);
        // Requested deeper contact applies only to the selected flower corridor.
        // Include bounded stopping margin; other walls and the hive stay unchanged.
        double wallMinX = contact && contactPot() == 3 ? bodyMinX : minX;
        double wallMaxY = contact && contactPot() == 0 ? bodyMaxY : maxY;
        double maxWallY = 1.792859 + (loweredStart() && departureWallContactAllowed(world) ? .01905 : 0);
        double minWallY = -1.792859 - (departureWallContactAllowed(world) ? .01905 : 0);
        if (maxX > -.005 || wallMinX < -1.792859 || wallMaxY > maxWallY || minY < minWallY)
            return false;
        if (maxX >= -.695 && minX <= .695 && maxY >= -.545 && minY <= .545) return false;
        double[][] pots = {{-.5942, 1.7283}, {1.7283, .5942}, {.5942, -1.7283}, {-1.7283, -.5942}};
        for (int i = 0; i < 4; i++) {
            double dx = pots[i][0] - x, dy = pots[i][1] - y, f = dx * c + dy * s, r = -dx * s + dy * c;
            double a = Math.max(0, Math.max(-.2286 - f, f - .381)), b = Math.max(0, Math.abs(r) - .2286);
            if (Math.hypot(a, b) < .09 && !(contact && i == contactPot())
                    && (i != contactPot() || f < .26 || f > .55 || Math.abs(r) > .025))
                return false;
        }
        return true;
    }

    private void driveLeg() {
        if (leg >= CURVES.length) {
            finish("Parked");
            return;
        }
        double[] c = CURVES[leg];
        Pose expected = curvePoint(leg, 0, c[8]);
        Pose from = follower.pose();
        target = nominalEnd(leg);
        boolean retreat = leg == 4 || leg == 10;
        // A normal leg can finish three inches from its nominal endpoint. Join
        // the next path from that measured pose; flower staging stays tighter.
        double startTolerance = leg == 3 || leg == 9 ? 1.35 : NORMAL_TRAVEL_TOLERANCE_INCHES + .1;
        if (!retreat && Math.hypot(from.x() - expected.x(), from.y() - expected.y()) > startTolerance) {
            park("Missed curve start");
            return;
        }
        if (leg == 3 || leg == 9) {
            if (!flowerArm.isAtDown()) {
                if (armReseatLeg == leg) {
                    finish("Flower ramp did not stay down after reseat");
                    return;
                }
                armReseatLeg = leg;
                follower.stop();
                follower.drivetrain.stop();
                flowerArm.down();
                state = State.LOWER_RAMP;
                stable = -1;
                rampWaitBegan = clock.seconds();
                result = "Reseating ramp before flower push";
                return;
            }
            if (!Double.isFinite(FLOWER_PUSH_POWER) || FLOWER_PUSH_POWER <= 0 || FLOWER_PUSH_POWER > .8
                    || !Double.isFinite(FLOWER_PUSH_SECONDS) || FLOWER_PUSH_SECONDS <= 0 || FLOWER_PUSH_SECONDS > 1.5) {
                finish("Invalid flower push power/time");
                return;
            }
            if (clock.seconds() + FLOWER_PUSH_SECONDS + FLOWER_COLLECT_SECONDS + 1.25 + reserve() >= 29.2) {
                park("Insufficient time for full flower push and collection");
                return;
            }
            follower.stop();
            follower.drivetrain.stop();
            state = State.PUSH;
            began = clock.seconds();
            follower.manual(new DrivePowers(FLOWER_PUSH_POWER, 0, 0));
            collect();
            result = "Timed forward flower push";
            return;
        }
        double sign = blueAlliance() ? -1 : 1;
        Pose c1 = curvePoint(leg, 2, 0), c2 = curvePoint(leg, 4, 0);
        // Join from measured pose without a start-position jump; preserve the learned exit controls.
        c1 = new Pose(c1.x() + from.x() - expected.x(), c1.y() + from.y() - expected.y());
        double turn = Math.atan2(Math.sin(target.heading() - from.heading()), Math.cos(target.heading() - from.heading()));
        target = new Pose(target.x(), target.y(), from.heading() + turn);
        state = State.DRIVE;
        began = clock.seconds();
        stable = -1;
        result = "Driving curve " + (leg + 1);
        if (Math.hypot(target.x() - from.x(), target.y() - from.y()) < .08) {
            java.util.Arrays.fill(driveSamples, target);
            closestSample = 0;
            return;
        }
        // A timed contact may finish short of or beyond the old endpoint. Back
        // straight out from measured pose instead of requiring that endpoint.
        Path path = retreat ? Paths.line(from, target).linear(from, target)
                : Paths.curve(from, c1, c2, target).linear(from, target);
        for (int i = 0; i <= 1000; i++)
            if (!clear(path.get(i / 1000.0))) {
                finish("Curve clearance interlock; inspect placement");
                return;
            }
        beginTracking(path);
    }

    private void beginTracking(Path path) {
        motionAnchor = follower.pose();
        progressAt = clock.seconds();
        if (state != State.DETOUR) detourTried = false;
        for (int i = 0; i < driveSamples.length; i++)
            driveSamples[i] = path.get(i / (driveSamples.length - 1.0));
        closestSample = 0;
        follower.manual(new DrivePowers(0, 0, 0));
    }

    private boolean isTraveling() {
        return state == State.DRIVE || state == State.TRANSFER || state == State.RECOVERY_DRIVE || state == State.FALLBACK;
    }

    private boolean recoverIfStalled(double now) {
        if (!isTraveling() || target == null || contactPot() >= 0) return false;
        Pose pose = follower.pose();
        if (motionAnchor == null || pose.distance(motionAnchor) >= 1.5
                || Math.abs(wrapHeading(pose.heading() - motionAnchor.heading())) >= Math.toRadians(5)) {
            motionAnchor = pose;
            progressAt = now;
            return false;
        }
        if (now - progressAt < STALL_SECONDS || pose.distance(target) < 3) return false;
        if (!detourTried && detours < 2 && now + reserve() + 3.0 < 29.2 && planDetour(pose)) {
            detourTried = true;
            detours++;
            resumeDriveState = state;
            detourGoal = target;
            state = State.DETOUR;
            shooter.setFeedPermit(false);
            shooter.holdFire();
            intake.stop();
            if (turret != null) turret.stop();   // not updated during the detour: do not leave it powered
            result = "Drive stalled; trying a clearance-checked detour";
            nextDetourWaypoint();
            return true;
        }
        stopAfterBlockedDrive();
        return true;
    }

    private static double wrapHeading(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    /**
     * Probe both sides of the blocked direction and pick the shorter geometrically valid bypass.
     */
    private boolean planDetour(Pose start) {
        double dx = target.x() - start.x(), dy = target.y() - start.y();
        double distance = Math.hypot(dx, dy);
        double ux = dx / distance, uy = dy / distance;
        double travel = Math.min(24, Math.max(12, distance * .55));
        double best = Double.POSITIVE_INFINITY;
        detourRoute.clear();
        for (double side : new double[]{-1, 1}) {
            for (double offset : new double[]{10, 15}) {
                double ox = -uy * side * offset, oy = ux * side * offset;
                Pose beside = new Pose(start.x() + ox, start.y() + oy, start.heading());
                Pose ahead = new Pose(beside.x() + ux * travel, beside.y() + uy * travel, start.heading());
                Pose goal = new Pose(target.x(), target.y(), ahead.heading() + wrapHeading(target.heading() - ahead.heading()));
                double length = start.distance(beside) + beside.distance(ahead) + ahead.distance(goal);
                if (length < best && segmentClear(start, beside) && segmentClear(beside, ahead) && segmentClear(ahead, goal)) {
                    best = length;
                    detourRoute.clear();
                    detourRoute.add(beside);
                    detourRoute.add(ahead);
                    detourRoute.add(goal);
                }
            }
        }
        return !detourRoute.isEmpty();
    }

    private boolean segmentClear(Pose from, Pose to) {
        Path line = Paths.line(from, to).linear(from, to);
        for (int i = 0; i <= 60; i++) if (!clear(line.get(i / 60.0))) return false;
        return true;
    }

    private void nextDetourWaypoint() {
        if (detourRoute.isEmpty()) {
            target = detourGoal;
            state = resumeDriveState;
            began = clock.seconds();
            follower.hold(target);
            return;
        }
        Pose from = follower.pose();
        target = detourRoute.remove();
        if (!trackCheckedLine(from, target)) {
            stopAfterBlockedDrive();
            return;
        }
        began = clock.seconds();
    }

    private void stopAfterBlockedDrive() {
        if (turret != null) turret.stop();
        boolean parking = state == State.FALLBACK || state == State.DETOUR && resumeDriveState == State.FALLBACK;
        if (parking) finish("Parking path blocked");
        else park("No safe drive detour");
    }

    /**
     * Track a short lookahead on the Pedro curve with measured-velocity damping.
     */
    private void trackPath() {
        Pose pose = follower.pose();
        int last = driveSamples.length - 1;
        double nearest = pose.distance(driveSamples[closestSample]);
        for (int i = closestSample + 1; i <= last; i++) {
            double distance = pose.distance(driveSamples[i]);
            if (distance < nearest) {
                nearest = distance;
                closestSample = i;
            }
        }
        int lookahead = closestSample;
        while (lookahead < last && driveSamples[lookahead].distance(driveSamples[closestSample]) < 10)
            lookahead++;
        Pose goal = driveSamples[lookahead];
        double dx = goal.x() - pose.x(), dy = goal.y() - pose.y();
        double distance = Math.hypot(dx, dy);
        double maxSpeed = state == State.RECOVERY_DRIVE && recovery == Recovery.GARDEN && recoveryStep >= 2 && recoveryStep <= 4 ? 13 : 46;
        if (state == State.DRIVE) {
            if (leg == 0) maxSpeed = 31;
            if (leg == LOW_OPENING || leg == 6) maxSpeed = 22;
            if (leg == 4 || leg == 10) maxSpeed = 20;
            if (leg == 5) maxSpeed = 54;
        }
        double endDistance = pose.distance(target);
        if (endDistance < 8) maxSpeed = Math.min(maxSpeed, 12 + endDistance);
        double gain = distance > 1e-6 ? Math.min(4.6, maxSpeed / distance) : 0;
        double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
        double vf = (dx * c + dy * s) * gain, vl = (-dx * s + dy * c) * gain;
        double measuredF = follower.velocity().vx * c + follower.velocity().vy * s;
        double measuredL = -follower.velocity().vx * s + follower.velocity().vy * c;
        double forward = vf / 66 + .015 * (vf - measuredF);
        double left = vl / 58 + .015 * (vl - measuredL);
        double h = goal.heading() - pose.heading();
        double turn = Math.max(-.60, Math.min(.60,
                1.8 * Math.atan2(Math.sin(h), Math.cos(h)) - .14 * follower.velocity().omega));
        follower.manual(new DrivePowers(forward, left, turn));
    }

    private boolean at(double inches, double degrees, double speed) {
        Pose p = follower.pose();
        double h = p.heading() - target.heading();
        return Math.hypot(p.x() - target.x(), p.y() - target.y()) < inches
                && Math.abs(Math.atan2(Math.sin(h), Math.cos(h))) < Math.toRadians(degrees)
                && Math.hypot(follower.velocity().vx, follower.velocity().vy) < speed;
    }

    private boolean driveArrived() {
        if (leg == 2 || leg == 8) return at(1.15, 2.0, 2.5);
        return at(NORMAL_TRAVEL_TOLERANCE_INCHES, 3.0, 4.5);
    }

    private void collect() {
        intake.start();
        intake.stopWindmill();
    }

    private void arrived() {
        follower.hold(target);
        stable = -1;
        began = clock.seconds();
        if (leg == LOW_OPENING || leg == LOW_NEAR_SHOT || leg == 0 || leg == 6 || leg == 11) {
            beginVolley();
        } else if (loweredStart() && lowSecondAttempt && leg == 4) {
            startTransfer(LOW_NEAR_SHOT, nominalEnd(1), nominalEnd(0));
        } else if (leg == 1 && !gardenTried && !openingConfirmed && openingReleases < 3) {
            startGarden();
        } else if ((leg == 1 || leg == 2) && !gardenTried && !openingConfirmed && !openingMovement
                && began - openingReleased >= 2.5 && nearStayedUp >= 0 && began - nearStayedUp >= .35) {
            startGarden();
        } else if (leg == 4 && !flowerRecoveryUsed && !openingConfirmed && nearStayedUp >= 0
                && (flowerRetry || (!openingMovement && began - nearStayedUp >= .35))) {
            startFlowerReturn();
        } else {
            leg++;
            driveLeg();
        }
    }

    private void beginVolley() {
        state = State.SHOOT;
        stable = -1;
        began = clock.seconds();
        batchStartShots = shooter.getShotCount();
        batchReleases = 0;
        feedTime = 0;
        previousFeedLoop = began;
        shooter.setFeedPermit(false);
        shooter.start();
    }

    private void startGarden() {
        gardenTried = true;
        recovery = Recovery.GARDEN;
        recoveryReport = "Near cell stayed raised; taking garden detour";
        shooter.holdFire();
        intake.stop();
        flowerArm.up();
        state = State.GARDEN_ARM;
        began = clock.seconds();
    }

    private void gardenRoute() {
        recoveryRoute.clear();
        recoveryRoute.add(transform(-44.5, -46, Math.toRadians(255)));
        recoveryRoute.add(transform(-45.5, -54.8, Math.toRadians(255)));
        recoveryRoute.add(transform(-57.8, -54.8, Math.toRadians(255)));
        recoveryRoute.add(transform(-54, -46, Math.toRadians(255)));
        recoveryRoute.add(transform(-54, -46, Math.PI / 2));
        recoveryRoute.add(nominalEnd(0));
        recoveryStep = 0;
        nextRecoveryLeg();
    }

    private void startFlowerReturn() {
        recovery = Recovery.FLOWER;
        flowerRetry = false;
        flowerRecoveryUsed = true;
        recoveryReport = "Using first flower pollen to retry the opening tip";
        intake.stop();
        recoveryRoute.clear();
        recoveryRoute.add(nominalEnd(1));
        recoveryRoute.add(nominalEnd(0));
        recoveryStep = 0;
        nextRecoveryLeg();
    }

    private void nextRecoveryLeg() {
        if (recoveryRoute.isEmpty()) {
            intake.stop();
            follower.hold(target);
            if (returnWithoutVolley) {
                returnWithoutVolley = false;
                resumeFlowers();
            } else beginVolley();
            return;
        }
        recoveryStep++;
        state = State.RECOVERY_DRIVE;
        Pose from = follower.pose();
        target = recoveryRoute.remove();
        Path path = Paths.line(from, target).linear(from, target);
        for (int i = 0; i <= 100; i++) {
            if (!clear(path.get(i / 100.0))) {
                abandonRecovery("Recovery path clearance");
                return;
            }
        }
        beginTracking(path);
        began = clock.seconds();
    }

    private void abandonRecovery(String reason) {
        if (loweredStart() && leg == LOW_GARDEN_SHOT) {
            park(reason);
            return;
        }
        if (recovery == Recovery.GARDEN) {
            recoveryReport = reason + "; using the first flower";
            flowerRetry = true;
            // Retract from the garden wall with the ramp up before returning to curve 2.
            recoveryRoute.clear();
            double sign = blueAlliance() ? -1 : 1;
            recoveryRoute.add(new Pose(follower.pose().x(), -45 * sign, follower.pose().heading()));
            recoveryRoute.add(transform(-49, -45, Math.PI / 2));
            recoveryRoute.add(nominalEnd(0));
            recovery = Recovery.FLOWER;
            recoveryStep = 0;
            returnWithoutVolley = true;
            // Keep the conservative geometry unless the ramp has actually reached its up switch.
            nextRecoveryLeg();
            return;
        }
        park(reason);
    }

    private void resumeFlowers() {
        shooter.holdFire();
        intake.stop();
        flowerArm.down();
        recovery = Recovery.NONE;
        if (tipGoal() == 1 && openingConfirmed) {
            park("Opening tip verified");
            return;
        }
        leg = 1;
        driveLeg();
    }

    private void finishPush(String why) {
        follower.stop();
        follower.drivetrain.stop();
        state = State.COLLECT;
        began = clock.seconds();
        result = why;
        collect();
    }

    private List<Pose> parkingWaypoints(Pose from) {
        List<Pose> points = new ArrayList<>();
        if (!FrameClearance.clear(from.x() * .0254, from.y() * .0254)) {
            // The live rectangle check can accept a pose inside the parking
            // planner's larger circular margin. Escape outboard without turning
            // before asking that planner for a route; do not throw mid-auton.
            Pose escape = new Pose((blueAlliance() ? 1 : -1) * 44.488189, from.y(), from.heading());
            points.add(escape);
            from = escape;
        }
        points.addAll(FrameClearance.path(from, parkPose(), blueAlliance()));
        return points;
    }

    private double reserve() {
        Pose from = follower.pose();
        double seconds = 1.0;
        if (contactPot() >= 0) {
            Pose stage = nominalEnd(contactPot() == 3 ? 2 : 8);
            seconds += Math.hypot(from.x() - stage.x(), from.y() - stage.y()) * .0254 / .4 + .5;
            from = stage;
        }
        for (Pose p : parkingWaypoints(from)) {
            seconds += Math.hypot(from.x() - p.x(), from.y() - p.y()) * .0254 / 1.0 + .5;
            from = p;
        }
        return seconds;
    }

    private void park(String reason) {
        abortDetails = "curve=" + (leg + 1) + ", batches=" + batches + ", releases=" + batchReleases + ", speed=" + shooter.getCurrentSpeed() + ", " + targetErrors();
        follower.stop();
        follower.drivetrain.stop();
        shooter.stop();
        intake.stop();
        parkingReason = reason;
        result = reason;
        fallback.clear();
        Pose from = follower.pose();
        int pot = contactPot();
        emergencyPot = pot;
        if (pot >= 0) {
            Pose stage = nominalEnd(pot == 3 ? 2 : 8);
            fallback.add(stage);
            from = stage;
        }
        fallback.addAll(parkingWaypoints(from));
        state = State.FALLBACK;
        nextFallback();
    }

    private void nextFallback() {
        if (fallback.isEmpty()) {
            finish("Parked");
            return;
        }
        target = fallback.remove();
        Pose from = follower.pose();
        double turn = Math.atan2(Math.sin(target.heading() - from.heading()), Math.cos(target.heading() - from.heading()));
        target = new Pose(target.x(), target.y(), from.heading() + turn);
        if (!trackCheckedLine(from, target)) {
            finish("Fallback clearance interlock");
            return;
        }
        began = clock.seconds();
    }

    @Override
    public void loop() {
        if (bulkFrame != null) bulkFrame.beginFrame();   // fresh hub data before anything reads it
        if (turret != null)
            turret.tick();   // limit switches: homing, re-zero, never push into a switch; stale-power watchdog
        if (state == State.DONE) return;
        leds.show(state == State.SHOOT ? Leds.Signal.READY : Leds.Signal.WORKING, clock.seconds(), 30);
        if (usesFlowers()) {
            flowerArm.update();
            if (flowerArm.isFaulted()) {
                finish("Flower arm fault: " + flowerArm.getStatus());
                return;
            }
        }
        double now = clock.seconds();
        if (now >= 29.7) {
            finish("Autonomous deadline");
            return;
        }
        if (state == State.LOWER_RAMP) {
            // Keep Pinpoint status and pose fresh while the arm moves. Never
            // launch a path from the one cached odometry reading taken in INIT.
            follower.update();
            // Startup path is clear for the fully extended ramp. Lower it while departing.
            // At either flower the contact move still requires a verified down switch.
            boolean readyToDrive = (leg == 0 || !usesFlowers() || flowerArm.isAtDown())
                    && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            if (!readyToDrive) stable = -1;
            else if (stable < 0) stable = now;
            if (readyToDrive && now - stable >= .15) {
                result = "Odometry ready; starting route";
                if (loweredStart() && leg == 0) {
                    leg = LOW_OPENING;
                    driveSpecial(lowOpeningShot());
                } else driveLeg();
            } else if (now - rampWaitBegan >= (usesFlowers()
                    ? Math.max(STARTUP_READY_TIMEOUT_SECONDS, FlowerArm.MAX_TRAVEL_SEC + 3) : STARTUP_READY_TIMEOUT_SECONDS)) {
                finish("Startup timeout: " + (usesFlowers() ? flowerArm.getStatus() + ", " : "")
                        + "Pinpoint=" + pinpoint.getDeviceStatus());
                return;
            } else
                result = usesFlowers() && !flowerArm.isAtDown() ? "Lowering the flower ramp"
                        : "Waiting for stable odometry";
            report();
            return;
        }
        limitedDrive.cap = state == State.PUSH ? Math.min(1, FLOWER_PUSH_POWER + .25) : 1;
        follower.update();
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            finish("Odometry not ready: " + pinpoint.getDeviceStatus());
            return;
        }
        if (!Double.isFinite(follower.velocity().vx) || !Double.isFinite(follower.velocity().vy)) {
            finish("Invalid odometry velocity");
            return;
        }
        if (!clear(follower.pose())) {
            finish("Geometry clearance interlock");
            return;
        }
        if (state == State.DETOUR) {
            if (at(1.8, 4, 4)) nextDetourWaypoint();
            else if (now - began >= STALL_SECONDS && follower.pose().distance(motionAnchor) < 1.5
                    || now - began >= 5.5 || now + reserve() >= 29.2) stopAfterBlockedDrive();
            else trackPath();
            report();
            return;
        }
        if (recoverIfStalled(now)) {
            report();
            return;
        }
        if (tipGoal() == 0) {
            if (at(NORMAL_TRAVEL_TOLERANCE_INCHES, 3, 3)) nextFallback();
            else if (now - began > 6) finish("Parking waypoint timeout");
            else trackPath();
            report();
            return;
        }
        camera.update();
        Pose pose = follower.pose();
        double sign = blueAlliance() ? -1 : 1;
        boolean near = loweredStart() ? leg == LOW_NEAR_SHOT || leg == LOW_GARDEN_SHOT : leg < 5;
        double aimX = -sign * HIVE_X_IN, aimY = (near ? -sign : sign) * HIVE_MOUTH_Y_IN;
        double shotHeading = Math.atan2(aimY - pose.y(), aimX - pose.x());
        // Center the turret on travel and acquire the expected cell at each shot mark.
        boolean shooting = state == State.SHOOT;
        boolean acquire = shooting || (leg == 11 && state == State.DRIVE)
                || (leg <= 4 && recovery == Recovery.NONE && openingReleased >= 0 && !openingConfirmed);
        turret.update(follower.pose(), follower.velocity(), camera.getLastResult(), blueAlliance(),
                true, acquire ? shotHeading : pose.heading(), shooting);
        if (!loweredStart() && openingReleased >= 0 && !openingConfirmed) {
            int openingCell = expectedCell(blueAlliance(), true);
            openingConfirmed = turret.isStableCell(expectedCell(blueAlliance(), false))
                    || turret.isFreshLoweredCell(openingCell);
            if (openingConfirmed) {
                recoveryReport = "First tip verified from tags";
                flowerRetry = false;
            }
            if (turret.getHiveState() == org.firstinspires.ftc.teamcode.subsystems.HiveMotion.State.TIPPING)
                openingMovement = true;
            if (turret.isStableCell(openingCell)) {
                if (nearStayedUp < 0) nearStayedUp = now;
            } else nearStayedUp = -1;
        }
        if (!loweredStart() && tipGoal() == 1 && openingConfirmed && state != State.FALLBACK
                && state != State.PUSH && state != State.COLLECT) {
            park("Opening tip verified");
            report();
            return;
        }
        if (state != State.FALLBACK && state != State.PUSH && state != State.COLLECT && (leg == 11 ? now >= 27.8 : now + reserve() >= 29.2)) {
            park("Time reserved for parking");
            report();
            return;
        }
        switch (state) {
            case TRANSFER:
                intake.stop();
                shooter.update();
                if (at(1.5, 4, 4)) nextTransfer();
                else if (now - began > 5) park("Transfer timed out");
                else trackPath();
                break;
            case DRIVE:
                intake.stop();
                shooter.update(); // Includes Intake.update(): transfer ramping and jam protection.
                // Let Pedro finish travel/staging before changing states.
                if (driveArrived()) {
                    arrived();
                    break;
                }
                if (now - began > 6) {
                    park("Drive timeout");
                    break;
                }
                trackPath();
                break;
            case PUSH:
                collect();
                shooter.update();
                // The short impact entry ends by time, not the nominal flower
                // coordinate, travel distance, or small contact-induced yaw.
                if (now - began >= FLOWER_PUSH_SECONDS) {
                    finishPush("Timed flower push complete");
                    break;
                }
                double headingError = target.heading() - follower.pose().heading();
                double steer = Math.max(-.25, Math.min(.25, 1.5 * Math.atan2(Math.sin(headingError), Math.cos(headingError))));
                follower.manual(new DrivePowers(FLOWER_PUSH_POWER, 0, steer));
                break;
            case COLLECT:
                collect();
                shooter.update();
                if (now - began >= FLOWER_COLLECT_SECONDS) {
                    intake.stop();
                    leg++;
                    driveLeg();
                }
                break;
            case GARDEN_ARM:
                shooter.update();
                if (openingConfirmed) {
                    recovery = Recovery.NONE;
                    flowerArm.down();
                    leg++;
                    driveLeg();
                    break;
                }
                if (flowerArm.isUp()) {
                    gardenRoute();
                    break;
                }
                if (now - began > 3) abandonRecovery("Garden ramp did not clear");
                break;
            case RECOVERY_DRIVE:
                if (recovery == Recovery.GARDEN && (recoveryStep == 2 || recoveryStep == 3))
                    collect();
                else intake.stop();
                shooter.update();
                if (at(1.8, 5, 4.5)) {
                    nextRecoveryLeg();
                    break;
                }
                if (now - began > 4) {
                    abandonRecovery("Garden pickup or approach timed out");
                    break;
                }
                trackPath();
                break;
            case SHOOT:
                boolean lowGarden = loweredStart() && leg == LOW_GARDEN_SHOT;
                if (!lowGarden && recovery != Recovery.NONE && openingConfirmed) {
                    resumeFlowers();
                    break;
                }
                int expected = expectedCell(blueAlliance(), near);
                double aimError = Math.abs(turret.getTargetDegrees() - turret.getAngleDegrees());
                boolean aimed = at(2.0, 5, 1.8) && aimError <= 1.4 && !turret.isTravelLimited()
                        && turret.isStableCell(expected);
                if (!aimed) stable = -1;
                else if (stable < 0) stable = now;
                boolean permit = aimed && now - stable >= .15;
                double range = Math.hypot(aimX - pose.x(), aimY - pose.y());
                double targetSpeed = SHOOTER_TARGET_TICKS_PER_SECOND + SHOT_TRIM_PER_INCH * (range - (42 - HIVE_MOUTH_Y_IN));
                shooter.setAutoTarget(Math.max(1320, Math.min(1620, targetSpeed)));
                double elapsed = Math.min(.10, Math.max(0, now - previousFeedLoop));
                previousFeedLoop = now;
                if (permit && "FEED".equals(shooter.getFeedStage())) feedTime += elapsed;
                shooter.setFeedPermit(permit);
                shooter.update();
                batchReleases = shooter.getShotCount() - batchStartShots;
                int required = recovery != Recovery.NONE && !lowGarden ? 1
                        : (leg == 0 || tipGoal() == 1) ? openingShotCount() : 4;
                boolean timedFinish = required == 4 && batchReleases >= 3 && feedTime >= 2.1;
                if (batchReleases >= required || timedFinish) {
                    lastBatchMode = timedFinish ? "Three load events plus full feed window" : "Encoder load confirmed releases";
                    totalReleases += batchReleases;
                    batches++;
                    shooter.holdFire();
                    intake.stop();
                    if (tipGoal() == 1) {
                        park("Preload volley complete");
                        break;
                    }
                    if (loweredStart()) {
                        if (leg == LOW_OPENING) {
                            leg = 7;
                            driveLeg();
                            break;
                        }
                        if (leg == 11) {
                            lowSecondAttempt = true;
                            startTransfer(3, transform(-46, 43.3, Math.PI),
                                    transform(-46, -20.393700787, Math.PI), nominalEnd(2));
                            break;
                        }
                        if (leg == LOW_NEAR_SHOT) {
                            leg = LOW_GARDEN_SHOT;
                            startGarden();
                            break;
                        }
                        if (lowGarden) {
                            park("Second tip volley released");
                            break;
                        }
                    }
                    if (recovery != Recovery.NONE) {
                        if (recovery == Recovery.GARDEN) flowerRetry = true;
                        recoveryReport = "Recovery pollen released; checking for first tip";
                        openingMovement = false;
                        openingReleased = now;
                        resumeFlowers();
                        break;
                    }
                    if (leg == 0) {
                        openingReleased = now;
                        openingMovement = false;
                        openingReleases = batchReleases;
                    }
                    if (leg == 11) {
                        park("Final volley released");
                        break;
                    }
                    leg++;
                    driveLeg();
                    break;
                }
                if (!lowGarden && recovery != Recovery.NONE && now - began > 2.4) {
                    if (recovery == Recovery.GARDEN) {
                        flowerRetry = true;
                        recoveryReport = "Garden did not supply a release; using the first flower";
                        resumeFlowers();
                    } else park("Flower retry could not release a ball");
                    break;
                }
                if (leg == 0 && now - began > 6.0) {
                    openingReleased = now;
                    openingReleases = batchReleases;
                    openingMovement = false;
                    totalReleases += batchReleases;
                    shooter.holdFire();
                    intake.stop();
                    if (tipGoal() == 1) {
                        park("Preload volley timed out");
                        break;
                    }
                    leg = 1;
                    driveLeg();
                    break;
                }
                if (leg == LOW_OPENING) {
                    if (lowCellReadyAt < 0 && turret.isStableCell(expected)) lowCellReadyAt = now;
                    if (lowCellReadyAt < 0) {
                        if (now - began > 17.0) park("Teammate tip wait expired");
                        else result = "Waiting for teammate to raise this cell";
                        break;
                    }
                }
                double volleyStarted = leg == LOW_OPENING ? lowCellReadyAt : began;
                if (now - volleyStarted > SHOT_BATCH_TIMEOUT_SECONDS) {
                    park("Shooter readiness/feed timeout: " + batchReleases + " estimated releases");
                    break;
                }
                result = permit ? "Feeding " + required + " pollen" : "Waiting for stable cell " + expected + " and turret aim";
                break;
            case FALLBACK:
                // Backing out does not need pickup-level accuracy. Never wait
                // indefinitely at a parking waypoint for a quarter-inch settle.
                if (at(NORMAL_TRAVEL_TOLERANCE_INCHES, 3, 3)) {
                    if (emergencyPot >= 0) {
                        emergencyPot = -1;
                        fallback.clear();
                        fallback.addAll(parkingWaypoints(follower.pose()));
                    }
                    nextFallback();
                } else if (now - began > 6) {
                    finish("Parking waypoint timeout");
                } else trackPath();
                break;
            default:
                break;
        }
        report();
    }

    public static int expectedCell(boolean blue, boolean near) {
        return blue ? (near ? 42 : 38) : (near ? 34 : 30);
    }

    private String targetErrors() {
        if (target == null || follower == null) return "No target";
        Pose p = follower.pose();
        double h = p.heading() - target.heading();
        return "position error (in)=" + Math.hypot(p.x() - target.x(), p.y() - target.y())
                + ", heading error (deg)=" + Math.toDegrees(Math.atan2(Math.sin(h), Math.cos(h)))
                + ", drive speed (in/s)=" + Math.hypot(follower.velocity().vx, follower.velocity().vy);
    }

    private void report() {
        telemetry.addData("Selected auto", selectionText());
        if (tipGoal() == 1) telemetry.addData("Preload pollen", openingShotCount());
        telemetry.addData("Drive detours", detours);
        telemetry.addData("Tip recovery", recoveryReport);
        telemetry.addData("Setup", setupError == null ? "Ready" : setupError);
        telemetry.addData("Abort details", abortDetails);
        telemetry.addData("Last batch completion", lastBatchMode);
        telemetry.addData("Auto stage", state);
        telemetry.addData("Curve", leg + 1);
        telemetry.addData("Auto result", result);
        telemetry.addData("Parking reason", parkingReason);
        telemetry.addData("Target errors", targetErrors());
        telemetry.addData("Flower arm", flowerArm.getStatus());
        telemetry.addData("Ramp switches", flowerArm.switchText());
        telemetry.addData("Pinpoint status", pinpoint == null ? "Not initialized" : pinpoint.getDeviceStatus());
        telemetry.addData("Flower arm direction", FlowerArm.DIRECTION);
        telemetry.addData("Flower push power / seconds", "%.2f / %.2f", FLOWER_PUSH_POWER, FLOWER_PUSH_SECONDS);
        telemetry.addData("Flower lineup right (in)", FLOWER_LINEUP_RIGHT_INCHES);
        telemetry.addData("Elapsed (s)", clock.seconds());
        telemetry.addData("Completed shot batches", batches);
        telemetry.addData("Estimated releases", totalReleases + (state == State.SHOOT ? batchReleases : 0));
        if (turret != null) {
            telemetry.addData("Hive", turret.getHiveState());
            telemetry.addData("Turret angle / target", "%.1f / %.1f", turret.getAngleDegrees(), turret.getTargetDegrees());
        }
        if (ready) shooter.addTelemetry(telemetry);
        telemetry.update();
    }

    private void finish(String why) {
        if (!"Parked".equals(why) && follower != null)
            abortDetails = "state=" + state + ", curve=" + (leg + 1) + ", pose=" + follower.pose() + ", velocity=" + shooter.getCurrentSpeed() + ", " + targetErrors();
        result = why;
        state = State.DONE;
        leds.show("Parked".equals(why) ? Leds.Signal.READY : Leds.Signal.PROBLEM);
        stop();
        report();
    }

    @Override
    public void stop() {
        if (bulkFrame != null) {
            BulkReads.enable(hardwareMap);
            bulkFrame = null;
        }
        camera.stop();
        if (turret != null) turret.stop();
        if (usesFlowers()) flowerArm.stop();
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        if (ready) {
            shooter.stop();
            intake.stop();
        }
    }
}
