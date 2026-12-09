package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Auton.cycles.LimelightMount;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.CameraMountSolver;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * LIMELIGHT CALIBRATION - NO TAPE MEASURE. Finds the camera pitch and forward offset by itself.
 *
 * <pre>
 * 1. Put the robot about 2.5 ft in front of a CELL, facing its tags (all 4 in view). Leave 4 ft clear BEHIND it.
 * 2. HOLD G1 RIGHT BUMPER. The robot does the rest (about 60 s): turns a little left and right, then backs up in
 *    8 in steps, stopping at each one to look at the tags. Let go of RB at any time = it stops.
 * 3. Read the result. A = SAVE.  B = start over.
 * </pre>
 * Accuracy comes from the Pinpoint odometry (it knows exactly how far the robot moved and turned) and from many
 * views instead of two, so it is as good as or better than the old two-tape method. The camera height and
 * left/right offset are still the measured ones in LimelightMount.
 */
@Disabled
@TeleOp(name = "Limelight Calibration EASY (no tape)", group = "Setup")
public class TeleOp_LimelightEasyCalibration extends OpMode {

    /** Stops: {inches backed up from the start, degrees turned left}. */
    private static final double[][] STOPS = {
            {0, 0}, {0, 18}, {0, -18}, {0, 9}, {0, -9}, {0, 0}, {8, 0}, {16, 0}, {20, 15}, {20, -15},
            {24, 0}, {32, 0}, {40, 0}, {40, 12}, {40, -12}};
    private static final int FRAMES = 25;
    private static final double STILL_SEC = 0.5, CAPTURE_TIMEOUT_SEC = 2.5, MOVE_TIMEOUT_SEC = 6;
    private static final double POS_TOL_IN = 0.6, HEAD_TOL_DEG = 1.0;

    private final Limelight limelight = new Limelight();
    private final MecanumDrive drive = new MecanumDrive();
    private Follower follower;
    private boolean cameraOk, odoOk;
    private String problem = "";

    private enum Phase { READY, MOVE, STILL, CAPTURE, SOLVED, SAVED }
    private Phase phase = Phase.READY;
    private int stop = 0;
    private Pose start;
    private final ElapsedTime timer = new ElapsedTime();
    private final List<CameraMountSolver.Station> stations = new ArrayList<>();
    private final Map<Integer, double[]> sum = new HashMap<>();
    private final Map<Integer, Integer> count = new HashMap<>();
    private int framesSeen;
    private double lastFrameStamp = Double.NaN;
    private CameraMountSolver.Result result;
    private String message = "";

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        cameraOk = limelight.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
        if (cameraOk) limelight.start();
        drive.init(hardwareMap);
        drive.setSpeedMultiplier(1.0);
        try {
            follower = Constants.createTeleOpHold(hardwareMap);
            odoOk = true;
        } catch (RuntimeException e) {
            odoOk = false;
            problem = "Pinpoint not found (" + e.getMessage() + "). Use the old 'Limelight Calibration (pitch + forward)'.";
        }
    }

    @Override
    public void init_loop() { show(null); }

    @Override
    public void loop() {
        if (!cameraOk || !odoOk) { show(null); return; }
        limelight.update();
        follower.localizer.update();
        Pose pose = follower.pose();
        LLResult frame = limelight.getLastResult();

        boolean held = gamepad1.right_bumper;
        switch (phase) {
            case READY:
                drive.stop();
                if (held) {
                    stations.clear();
                    stop = 0;
                    start = pose;
                    beginMove();
                }
                break;
            case MOVE:
                if (!held) { drive.stop(); break; }
                if (driveTo(pose) || timer.seconds() > MOVE_TIMEOUT_SEC) { drive.stop(); phase = Phase.STILL; timer.reset(); }
                break;
            case STILL:
                drive.stop();
                if (held && timer.seconds() >= STILL_SEC) beginCapture();
                break;
            case CAPTURE:
                drive.stop();
                capture(frame);
                if (framesSeen >= FRAMES || timer.seconds() > CAPTURE_TIMEOUT_SEC) finishStation(pose);
                break;
            case SOLVED: case SAVED:
                drive.stop();
                if (gamepad1.aWasPressed() && phase == Phase.SOLVED) save();
                break;
        }
        if (gamepad1.bWasPressed()) { drive.stop(); phase = Phase.READY; result = null; message = "Cleared. Hold RB to start."; }
        show(frame);
    }

    // ------------------------------------------------------------------ driving
    private void beginMove() {
        phase = Phase.MOVE;
        timer.reset();
    }

    /** Drives to the current stop (relative to the start pose). @return true when there. */
    private boolean driveTo(Pose pose) {
        double back = STOPS[stop][0], turn = Math.toRadians(STOPS[stop][1]);
        double tx = start.x() - back * Math.cos(start.heading()), ty = start.y() - back * Math.sin(start.heading());
        double th = start.heading() + turn;
        double ex = tx - pose.x(), ey = ty - pose.y();
        double h = pose.heading();
        double errF = ex * Math.cos(h) + ey * Math.sin(h), errR = ex * Math.sin(h) - ey * Math.cos(h);
        double errH = Math.atan2(Math.sin(th - h), Math.cos(th - h));   // + = turn left (counter-clockwise)
        boolean there = Math.hypot(errF, errR) <= POS_TOL_IN && Math.abs(Math.toDegrees(errH)) <= HEAD_TOL_DEG;
        if (there) return true;
        double f = power(0.05 * errF, 0.30, 0.07, Math.abs(errF) > POS_TOL_IN / 2);
        double r = power(0.07 * errR, 0.30, 0.10, Math.abs(errR) > POS_TOL_IN / 2);
        double t = power(1.2 * errH, 0.30, 0.08, Math.abs(Math.toDegrees(errH)) > HEAD_TOL_DEG / 2);
        drive.drive(-f, r, -t);   // MecanumDrive: y = -forward, x = right, rx = clockwise
        return false;
    }

    private static double power(double v, double max, double min, boolean needMin) {
        double p = Math.max(-max, Math.min(max, v));
        if (needMin && Math.abs(p) < min) p = Math.signum(v) * min;
        return needMin ? p : 0;
    }

    // ------------------------------------------------------------------ capturing
    private void beginCapture() {
        phase = Phase.CAPTURE;
        timer.reset();
        sum.clear();
        count.clear();
        framesSeen = 0;
    }

    private void capture(LLResult frame) {
        if (frame == null || !frame.isValid()) return;
        double stamp = frame.getTimestamp();
        if (stamp == lastFrameStamp) return;   // same frame as last loop
        lastFrameStamp = stamp;
        Map<Integer, double[]> tags = cellTags(frame);
        if (tags.isEmpty()) return;
        framesSeen++;
        for (Map.Entry<Integer, double[]> e : tags.entrySet()) {
            double[] s = sum.get(e.getKey());
            if (s == null) { s = new double[3]; sum.put(e.getKey(), s); }
            for (int k = 0; k < 3; k++) s[k] += e.getValue()[k];
            Integer c = count.get(e.getKey());
            count.put(e.getKey(), c == null ? 1 : c + 1);
        }
    }

    private void finishStation(Pose pose) {
        CameraMountSolver.Station s = new CameraMountSolver.Station(pose.x(), pose.y(), pose.heading());
        for (Map.Entry<Integer, double[]> e : sum.entrySet()) {
            int n = count.get(e.getKey());
            if (n < Math.max(3, framesSeen * 0.6)) continue;   // tag only flickered in: skip it
            double[] v = e.getValue();
            s.tags.put(e.getKey(), new double[] {v[0] / n, v[1] / n, v[2] / n});
        }
        if (!s.tags.isEmpty()) stations.add(s);
        stop++;
        if (stop < STOPS.length) { beginMove(); return; }
        result = CameraMountSolver.solve(stations, LimelightMount.MEASURED_HEIGHT_IN, LimelightMount.MEASURED_RIGHT_IN,
                LimelightMount.FORWARD_METERS / 0.0254);
        phase = result == null ? Phase.READY : Phase.SOLVED;
        message = result == null ? "Not enough views of the tags (" + stations.size() + " stops). Start closer / check aim."
                : "";
    }

    /** Camera-space position (metres) of every tag of ONE cell (the one with most tags in view). */
    private static Map<Integer, double[]> cellTags(LLResult frame) {
        Map<Integer, double[]> best = new HashMap<>();
        List<LLResultTypes.FiducialResult> tags = frame.getFiducialResults();
        if (tags == null) return best;
        int lowest = Math.min(ShotConfig.RED_FIRST_TAG, ShotConfig.BLUE_FIRST_TAG);
        int cells = 2 * ShotConfig.BASKETS_PER_ALLIANCE;
        List<Map<Integer, double[]>> byCell = new ArrayList<>();
        for (int c = 0; c < cells; c++) byCell.add(new HashMap<>());
        for (LLResultTypes.FiducialResult t : tags) {
            int id = t.getFiducialId(), cell = (id - lowest) / ShotConfig.TAGS_PER_BASKET;
            if (id < lowest || cell >= cells) continue;
            Pose3D p3 = t.getTargetPoseCameraSpace();
            if (p3 == null || p3.getPosition() == null) continue;
            Position p = p3.getPosition().toUnit(DistanceUnit.METER);
            if (Double.isNaN(p.x + p.y + p.z) || p.z <= 0.05) continue;
            byCell.get(cell).put(id, new double[] {p.x, p.y, p.z});
        }
        for (Map<Integer, double[]> m : byCell) if (m.size() > best.size()) best = m;
        return best;
    }

    private void save() {
        LimelightMount.PITCH_DEGREES = result.pitchDeg;
        if (result.forwardSolved) LimelightMount.FORWARD_METERS = result.forwardIn * 0.0254;
        LimelightMount.HEIGHT_METERS = LimelightMount.MEASURED_HEIGHT_IN * 0.0254;
        LimelightMount.RIGHT_METERS = LimelightMount.MEASURED_RIGHT_IN * 0.0254;
        message = RobotSettings.save() ? "SAVED to Robot Settings > Camera. Every OpMode uses it now."
                : "SAVE FAILED - type the numbers into Robot Settings > Camera.";
        phase = Phase.SAVED;
    }

    // ------------------------------------------------------------------ screen
    private void show(LLResult frame) {
        telemetry.addLine("=== LIMELIGHT CALIBRATION (no tape) ===");
        if (!cameraOk) telemetry.addLine("Limelight NOT FOUND: check the cable and the \"limelight\" name.");
        if (!problem.isEmpty()) telemetry.addLine(problem);
        switch (phase) {
            case READY:
                telemetry.addLine("1. Robot ~2.5 ft in front of a CELL, facing its tags, 4 ft clear behind.");
                telemetry.addLine("2. HOLD G1 RIGHT BUMPER until it says DONE (let go = stop).");
                if (frame != null) telemetry.addData("Tags in view now", cellTags(frame).size());
                break;
            case MOVE: case STILL: case CAPTURE:
                telemetry.addLine(String.format(Locale.US, "Stop %d of %d: back %.0f in, turn %+.0f deg  (%s)%s",
                        stop + 1, STOPS.length, STOPS[stop][0], STOPS[stop][1], phase,
                        gamepad1.right_bumper ? "" : "  PAUSED - hold RB"));
                telemetry.addData("Views saved", stations.size());
                break;
            case SOLVED: case SAVED:
                telemetry.addLine("DONE.  A = SAVE   B = start over");
                telemetry.addData("Pitch deg", "%.2f   (was %.2f)", result.pitchDeg, LimelightMount.PITCH_DEGREES);
                telemetry.addData("Forward in", result.forwardSolved
                        ? String.format(Locale.US, "%.2f   (was %.2f)", result.forwardIn, LimelightMount.FORWARD_METERS / 0.0254)
                        : "kept (robot could not turn enough to measure it)");
                telemetry.addData("Tag wander", "%.2f in  %s", result.spreadIn,
                        result.spreadIn <= 0.5 ? "- EXCELLENT" : result.spreadIn <= 1.0 ? "- good" : "- POOR: redo (bumped? wheels slipped?)");
                telemetry.addData("Tag height", "%.1f in (wander %.2f in)", result.tagHeightIn, result.heightSpreadIn);
                telemetry.addData("Used", "%d stops, %d tag views, backed %.0f in, turned %.0f deg",
                        result.stationsUsed, result.sightings, result.travelIn, result.turnDeg);
                break;
        }
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        limelight.stop();
    }
}
