package org.firstinspires.ftc.teamcode.teleop.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.LimelightMount;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.TargetTracker;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Locale;

/**
 * LIMELIGHT CHECK: shows exactly what the shooter's camera code sees, so you can prove it is right before a match.
 * Nothing moves. Works in INIT too.
 *
 * <p>What it proves:
 * <ul>
 *   <li>Only OUR alliance's tags are used (the other alliance's are counted and ignored).</li>
 *   <li>The CELL centre comes from each tag on its own: every tag's position minus its known offset along the
 *       sticker (-6.5, -2.75, +2.75, +6.5 in) "votes" for the centre and the votes are averaged. The Limelight's own
 *       target centre is never used, so a tag flickering in or out does not make the centre jump.
 *       "Centre spread" = how far apart the votes are. Small = the camera numbers (pitch, height) are right.</li>
 *   <li>The distance is right: put the turret pivot a measured distance from the cell, set "Tape" to it, and
 *       compare.</li>
 *   <li>It is steady: the last 2 s of readings are checked for drop-outs and jitter.</li>
 * </ul>
 *
 * <p>Gamepad 1: X = blue, B = red. D-pad up/down = tape distance (+/- 6 in), d-pad right/left = +/- 1 in.
 */
@TeleOp(name = "Limelight Check", group = "Setup")
public class TeleOp_LimelightCheck extends OpMode {
    private static final double WINDOW_SEC = 2.0;

    private final Limelight limelight = new Limelight();
    private final Leds leds = new Leds();
    private final TargetTracker tracker = new TargetTracker();
    private final ElapsedTime clock = new ElapsedTime();
    private final Deque<double[]> window = new ArrayDeque<>();   // {time, seen 0/1, distance, aim error}
    private boolean cameraReady, blue = ShotConfig.DEFAULT_ALLIANCE_BLUE;
    private double tapeInches = 48;
    private double lastStamp = Double.NaN;
    private int newFrames;
    private final ElapsedTime fpsTimer = new ElapsedTime();
    private double fps;

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        LimelightMount.teleOpVision = true;   // UP-cell margin on (the turret auto turns it off)
        cameraReady = limelight.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
        leds.init(hardwareMap);
        if (cameraReady) limelight.start();
    }

    @Override
    public void init_loop() { run(); }

    @Override
    public void loop() { run(); }

    private void run() {
        if (gamepad1.xWasPressed()) blue = true;
        if (gamepad1.bWasPressed()) blue = false;
        if (gamepad1.dpadUpWasPressed()) tapeInches += 6;
        if (gamepad1.dpadDownWasPressed()) tapeInches = Math.max(12, tapeInches - 6);
        if (gamepad1.dpadRightWasPressed()) tapeInches += 1;
        if (gamepad1.dpadLeftWasPressed()) tapeInches = Math.max(12, tapeInches - 1);

        telemetry.addLine("=== LIMELIGHT CHECK ===  X blue / B red | D-pad: tape distance");
        if (!cameraReady) {
            leds.show(Leds.Signal.PROBLEM);
            telemetry.addLine("FAIL: no Limelight. Check the robot configuration name \"limelight\" and the cable.");
            return;
        }
        limelight.update();
        LLResult frame = limelight.getLastResult();
        double now = clock.seconds();
        tracker.update(frame, blue, now);
        countFrames(frame);

        int first = blue ? ShotConfig.BLUE_FIRST_TAG : ShotConfig.RED_FIRST_TAG;
        int last = first + ShotConfig.TAGS_PER_BASKET * ShotConfig.BASKETS_PER_ALLIANCE - 1;
        telemetry.addData("Alliance", "%s (uses tags %d-%d only)", blue ? "BLUE" : "RED", first, last);
        telemetry.addData("Camera", "%s  pipeline %d  %.0f frames/s  age %s ms", frame != null && frame.isValid()
                        ? "OK" : "no target", limelight.getPipeline(), fps,
                frame == null ? "-" : String.format(Locale.US, "%.0f", (double) frame.getStaleness()));
        telemetry.addData("Tags in frame", "%d total: %d ours, %d other alliance (ignored)",
                tracker.getFrameTagCount(), tracker.getFrameTagCount() - tracker.getOtherAllianceTagCount(),
                tracker.getOtherAllianceTagCount());

        boolean seen = tracker.isVisible();
        if (seen) showTarget();
        else telemetry.addLine("No tag of ours in view. Point the camera at one of our cells.");
        addToWindow(now, seen);
        boolean steady = showStability();
        // LEDs: RED tags disagree (camera numbers wrong), YELLOW no tag of ours / not steady yet, GREEN all good.
        double spread = tracker.getCentreSpreadInches();
        boolean bad = seen && tracker.getTagIds().length >= 2 && spread > 3;
        leds.show(Leds.pick(bad, seen && steady && !(spread > 1.5), true));

        telemetry.addLine();
        telemetry.addData("Mount", "pitch %.1f deg  height %.2f in  forward %.2f in  right %.2f in",
                LimelightMount.PITCH_DEGREES, LimelightMount.HEIGHT_METERS / 0.0254,
                LimelightMount.FORWARD_METERS / 0.0254, LimelightMount.RIGHT_METERS / 0.0254);
        telemetry.addLine("(change them in Robot Settings > Camera)");
    }

    private void showTarget() {
        int[] ids = tracker.getTagIds();
        double[] f = tracker.getTagForwardMeters(), r = tracker.getTagRightMeters();
        double[] cf = tracker.getTagCentreForwardInches(), cr = tracker.getTagCentreRightInches();
        telemetry.addData("Cell", "tags %d-%d, %s (tag height %.1f in, UP above %.1f)", tracker.getBasketFirstTag(),
                tracker.getBasketFirstTag() + ShotConfig.TAGS_PER_BASKET - 1, tracker.isCellUp() ? "UP" : "DOWN",
                tracker.getTagHeightInches(), LimelightMount.upThreshold(false));
        for (int i = 0; i < ids.length; i++) {
            telemetry.addLine(String.format(Locale.US, "  tag %d at fwd %.1f right %.1f -> says centre fwd %.1f right %.1f",
                    ids[i], f[i] / 0.0254, r[i] / 0.0254, i < cf.length ? cf[i] : Double.NaN,
                    i < cr.length ? cr[i] : Double.NaN));
        }
        double spread = tracker.getCentreSpreadInches();
        telemetry.addData("Centre spread", "%.2f in  %s", spread, ids.length < 2 ? "(need 2+ tags to compare)"
                : spread <= 1.5 ? "GOOD" : spread <= 3 ? "OK" : "BAD: check pitch and height in Robot Settings > Camera");
        double cluster = tracker.getClusterDistanceInches();
        telemetry.addData("Distance to cell centre", "%.1f in   tape %.0f in   error %+.1f in  %s", cluster,
                tapeInches, cluster - tapeInches, Math.abs(cluster - tapeInches) <= 1.5 ? "GOOD" : "CHECK");
        telemetry.addData("Aim point", "%.1f in away, %.1f in high, %+.1f deg %s", tracker.getDistanceInches(),
                tracker.getAimHeightInches(), tracker.getAimErrorDeg(),
                tracker.getAimErrorDeg() > 0 ? "(right)" : "(left)");
    }

    private void countFrames(LLResult frame) {
        if (frame != null && frame.getTimestamp() != lastStamp) {
            lastStamp = frame.getTimestamp();
            newFrames++;
        }
        if (fpsTimer.seconds() >= 1) {
            fps = newFrames / fpsTimer.seconds();
            newFrames = 0;
            fpsTimer.reset();
        }
    }

    private void addToWindow(double now, boolean seen) {
        window.addLast(new double[] {now, seen ? 1 : 0, seen ? tracker.getClusterDistanceInches() : Double.NaN,
                seen ? tracker.getAimErrorDeg() : Double.NaN});
        while (!window.isEmpty() && window.peekFirst()[0] < now - WINDOW_SEC) window.removeFirst();
    }

    /** @return true when the last 2 s were steady. */
    private boolean showStability() {
        int n = 0, seen = 0, dn = 0;
        double ds = 0, dss = 0, as = 0, ass = 0;
        for (double[] w : window) {
            n++;
            if (w[1] > 0) {
                seen++;
                if (Double.isFinite(w[2]) && Double.isFinite(w[3])) {
                    dn++;
                    ds += w[2];
                    dss += w[2] * w[2];
                    as += w[3];
                    ass += w[3] * w[3];
                }
            }
        }
        if (n == 0) return false;
        double seenPct = 100.0 * seen / n;
        double dStd = dn > 1 ? Math.sqrt(Math.max(0, dss / dn - (ds / dn) * (ds / dn))) : 0;
        double aStd = dn > 1 ? Math.sqrt(Math.max(0, ass / dn - (as / dn) * (as / dn))) : 0;
        boolean good = seenPct >= 90 && dStd <= 1 && aStd <= 0.5;
        telemetry.addData("Last 2 s", "seen %.0f%%  distance +/-%.2f in  aim +/-%.2f deg  %s", seenPct, dStd, aStd,
                dn < 2 ? "" : good ? "STEADY" : "JUMPY: hold still, check lighting and tag damage");
        return dn >= 2 && good;
    }

    @Override
    public void stop() {
        if (cameraReady) limelight.stop();
    }
}
