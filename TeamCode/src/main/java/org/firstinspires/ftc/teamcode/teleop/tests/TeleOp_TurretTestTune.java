package org.firstinspires.ftc.teamcode.teleop.tests;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.MotorDirections;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;
import org.firstinspires.ftc.teamcode.subsystems.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * TURRET TEST + TUNE. GAMEPAD 1. Point the turret STRAIGHT FORWARD before pressing INIT: that is its zero.
 *
 * <pre>
 * MOVE screen (starts here)
 *   Right stick left/right   turn the turret (slow). Stick right = clockwise.
 *   Y / X                    jump +90 / -90 degrees (shows how well it is tuned)
 *   Hold LB 1 s              save the LEFT limit here   (it is stored 5 deg inside, for safety)
 *   Hold RB 1 s              save the RIGHT limit here  (same)
 *   Hold B 1 s               set zero here (turret pointing straight forward); also clears a FAULT
 *   Hold START 1 s           AUTO-TUNE: finds every turret gain by itself (~1 min, needs 100 deg room each side)
 *   LT                       tracking ON/OFF: the turret follows our cell; drive with the left stick and
 *                            turn the robot with the right stick to see it hold on
 *   Hold BACK 1 s            LIMIT SWITCHES (only when "Use limit switches" is on): measure where both
 *                            switches click and set the limits just inside them. Zero it forward first.
 *   A                        go to the TUNE screen
 *
 * TUNE screen
 *   D-pad up/down            pick a number
 *   D-pad right/left         change it (hold LB = 10x bigger steps, RB = 10x smaller)
 *   Right stick, Y / X       still turn / jump the turret, so you see the change at once
 *   A                        back to MOVE
 * </pre>
 *
 * Every change is saved straight away (Robot Settings > Turret), so the match TeleOps and autonomous use it too.
 * While kP is 0 the stick drives the turret with plain power (limits still apply) so you can check direction first.
 */
@TeleOp(name = "Turret Test + Tune", group = "Setup")
public final class TeleOp_TurretTestTune extends OpMode {
    private static final String[] TUNABLE = {
            "kP", "kD", "kS", "kS start", "kV", "kI", "Max power", "Voltage comp", "Tolerance deg", "Stick deg per s", "Turret reversed",
            "Left limit deg", "Right limit deg", "Slow zone deg", "Use limit switches", "Home at start",
            "Switch pressed = LOW", "Motor ticks per rev", "Motor gear teeth", "Turret gear teeth"
    };
    private static final double HOLD_SEC = 1.0;

    private Turret turret;
    private Follower follower;
    private com.qualcomm.hardware.gobilda.GoBildaPinpointDriver pinpoint;
    private final Limelight camera = new Limelight();
    private final Leds leds = new Leds();
    private boolean cameraReady, tracking, tuneScreen;
    private boolean blue = ShotConfig.DEFAULT_ALLIANCE_BLUE;
    private int selected;
    private String setupError, message = "";
    private final ElapsedTime holdTimer = new ElapsedTime();
    private String holding = "";
    private boolean lastTrigger, calibrating;

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        org.firstinspires.ftc.teamcode.subsystems.LimelightMount.teleOpVision = true;   // UP-cell margin on (the turret auto turns it off)
        buildTurret();
        try {
            follower = Constants.create(hardwareMap);
            pinpoint = hardwareMap.tryGet(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.class, "pinpoint");
        } catch (RuntimeException e) {
            follower = null;   // tracking needs odometry; turning and tuning still work
        }
        cameraReady = camera.initSafely(hardwareMap, ShotConfig.APRILTAG_PIPELINE);
        leds.init(hardwareMap);
    }

    private void buildTurret() {
        try {
            if (turret != null) turret.stop();
            turret = new Turret(hardwareMap);
            turret.setSearchEnabled(true);   // tracking (LT): step-and-look search until our cell is seen
            turret.initZero();   // remembered from a limit switch, else the turret points forward at INIT
            setupError = null;
        } catch (RuntimeException error) {
            turret = null;
            setupError = error.getMessage() == null ? error.getClass().getSimpleName() : error.getMessage();
        }
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) blue = true;
        if (gamepad1.bWasPressed()) blue = false;
        telemetry.addLine("Turret must point STRAIGHT FORWARD now (this is zero). X = blue, B = red.");
        show();
    }

    @Override
    public void start() {
        if (cameraReady) camera.start();
        if (turret != null) turret.startHoming();
    }

    @Override
    public void loop() {
        if (turret == null) {
            show();
            return;
        }
        boolean wasBusy = turret.isBusy();
        if (gamepad1.aWasPressed()) tuneScreen = !tuneScreen;
        if (wasBusy && (Math.abs(gamepad1.right_stick_x) > 0.5 || Math.abs(gamepad1.left_stick_y) > 0.5)) {
            turret.stop();   // any stick stops homing, calibration or auto-tune
            message = "Stopped";
        }
        if (tuneScreen) editSettings();
        else moveScreenButtons();

        if (follower != null) {
            double drive = tracking ? 0.3 : 0;
            follower.manual(-drive * gamepad1.left_stick_y, -drive * gamepad1.left_stick_x,
                    tracking ? -drive * gamepad1.right_stick_x : 0);
            follower.update();
        }
        if (cameraReady) camera.update();

        if (tracking && !odometryReady()) {
            // No Pinpoint (or not ready): Limelight-only tracking. Turn the robot by hand to test it.
            turret.update(null, 0, 0, 0, cameraReady ? camera.getLastResult() : null, blue, true);
        } else if (tracking) {
            turret.update(follower.pose(), follower.velocity(), cameraReady ? camera.getLastResult() : null,
                    blue, true);
        } else {
            if (gamepad1.yWasPressed()) turret.nudgeDegrees(90);
            if (gamepad1.xWasPressed()) turret.nudgeDegrees(-90);
            double stick = -gamepad1.right_stick_x;   // stick right = clockwise = negative angle
            if (Turret.kP > 0) turret.manual(stick);
            else turret.runPower(stick * Turret.RAW_MAX_POWER, true);
        }
        if (turret.takeAutoTuneSuccess()) {
            message = RobotSettings.save() ? "Auto-tune saved: " + turret.autoTuneText() : RobotSettings.problem();
        }
        if (wasBusy && !turret.isBusy() && Turret.SWITCHES_CALIBRATED && calibrating) {
            message = RobotSettings.save() ? "Switch calibration saved" : RobotSettings.problem();
        }
        if (!turret.isBusy()) calibrating = false;
        show();
    }

    private void moveScreenButtons() {
        boolean trigger = gamepad1.left_trigger > 0.5;
        boolean triggerPressed = trigger && !lastTrigger;
        lastTrigger = trigger;
        if (triggerPressed) {   // tracking on / off
            tracking = !tracking && cameraReady;
            message = !tracking ? (cameraReady ? "Tracking off" : "Tracking needs the Limelight")
                    : odometryReady() ? "TRACKING: drive with the left stick, turn the robot with the right stick"
                    : "TRACKING with the Limelight only (no Pinpoint): turn the robot by hand";
            turret.stop();
        }
        String now = gamepad1.left_bumper ? "LEFT" : gamepad1.right_bumper ? "RIGHT" : gamepad1.b ? "ZERO"
                : gamepad1.back ? "SWITCHES" : gamepad1.start ? "TUNE" : "";
        if (holding.equals("done")) {
            if (!now.isEmpty()) return;   // one action per hold: wait until the button is let go
            holding = "";
        }
        if (!now.equals(holding)) {
            holding = now;
            holdTimer.reset();
        }
        if (holding.isEmpty() || holdTimer.seconds() < HOLD_SEC) return;
        boolean ok;
        switch (holding) {
            case "LEFT":
                ok = turret.setLeftLimitHere();
                message = ok ? String.format("LEFT limit = %.0f deg", Turret.LEFT_LIMIT_DEG)
                        : "Turn LEFT (counter-clockwise) past 10 deg first";
                break;
            case "RIGHT":
                ok = turret.setRightLimitHere();
                message = ok ? String.format("RIGHT limit = %.0f deg", Turret.RIGHT_LIMIT_DEG)
                        : "Turn RIGHT (clockwise) past 10 deg first";
                break;
            case "TUNE":
                tracking = false;
                ok = false;
                message = turret.startAutoTune() ? "AUTO-TUNE running: hands clear. Any stick stops it."
                        : turret.autoTuneText();
                break;
            case "SWITCHES":
                tracking = false;
                calibrating = turret.startSwitchCalibration();
                ok = false;
                message = turret.getSwitchMessage();
                break;
            default:
                boolean wasFault = turret.isFaulted();
                turret.clearFaultAndZeroHere();
                ok = false;
                message = wasFault ? "Fault cleared and zero set here" : "Zero set here";
                break;
        }
        if (ok && !RobotSettings.save()) message = RobotSettings.problem();
        else if (ok) message += " (saved)";
        holding = "done";   // one action per hold
    }

    /** D-pad picks and changes one value, then saves. */
    private void editSettings() {
        if (gamepad1.dpadUpWasPressed()) selected = (selected + TUNABLE.length - 1) % TUNABLE.length;
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % TUNABLE.length;
        int direction = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        if (direction == 0) return;

        RobotSettings.Setting setting = find(selected);
        if (setting == null) return;
        double step = setting.step;
        if (setting.kind == RobotSettings.Kind.NUMBER) {
            if (gamepad1.left_bumper) step *= 10;
            if (gamepad1.right_bumper) step /= 10;
        }
        boolean wasReversed = MotorDirections.TURRET_REVERSED;
        boolean wasUsingSwitches = Turret.USE_LIMIT_SWITCHES;
        setting.set(setting.get() + direction * step);
        message = RobotSettings.save() ? setting.label + " = " + setting.text() + " (saved)" : RobotSettings.problem();
        if (Turret.USE_LIMIT_SWITCHES != wasUsingSwitches) {
            buildTurret();
            if (turret == null) return;
            message += Turret.USE_LIMIT_SWITCHES ? ". Switches: " + turret.switchText() : "";
        }
        if (MotorDirections.TURRET_REVERSED != wasReversed) {
            buildTurret();
            if (turret == null) return;
            message += ". Point the turret forward, then hold B on the MOVE screen.";
        }
    }

    private void show() {
        // LEDs: RED fault / dead zone / auto-tune failed, YELLOW moving or tuning, GREEN still and on target.
        boolean problem = turret == null || turret.isFaulted() || turret.isOutOfReach()
                || turret.autoTuneText().startsWith("FAILED");
        boolean moving = turret != null && (turret.isBusy() || Math.abs(turret.getSpeedDegreesPerSecond()) > 5
                || tracking && !turret.isAimed());
        leds.show(Leds.pick(problem, !moving, moving));
        if (setupError != null) {
            telemetry.addData("Setup", setupError);
            return;
        }
        telemetry.addLine(tuneScreen
                ? "TUNE  | D-pad: pick/change (LB x10, RB /10) | Stick: turn | Y/X: +/-90 | A: back"
                : "MOVE  | Stick: turn | Y/X: +/-90 | hold LB/RB: limit | hold B: zero | hold START: auto-tune"
                + " | LT: track | A: tune"
                + (Turret.USE_LIMIT_SWITCHES ? " | hold BACK: calibrate switches" : ""));
        telemetry.addData("Drive mode", tracking ? (odometryReady() ? "TRACKING (Limelight + odometry)"
                : "TRACKING (Limelight only, no Pinpoint)") : Turret.kP > 0 ? "PID"
                : "PLAIN POWER (kP is 0: tune it on the TUNE screen)");
        telemetry.addData("Status", turret.getStatus());
        if (tracking) telemetry.addData("Camera", turret.cameraText());
        if (tracking && !turret.wrongAllianceWarning().isEmpty()) {
            telemetry.addLine("!! " + turret.wrongAllianceWarning() + " (X = blue, B = red in INIT) !!");
        }
        double angle = turret.getAngleDegrees(), target = turret.getTargetDegrees();
        telemetry.addData("Angle / target", "%.1f / %.1f deg   (+ = left, - = right)", angle, target);
        telemetry.addData("Limits", "LEFT %.0f deg | RIGHT %.0f deg | room left %.0f deg",
                Turret.LEFT_LIMIT_DEG, Turret.RIGHT_LIMIT_DEG, turret.getRoomToLimitDegrees());
        telemetry.addData("Speed / power", "%.0f deg/s / %.2f", turret.getSpeedDegreesPerSecond(), turret.getPower());
        double battery = turret.getBatteryVoltage();
        telemetry.addData("Battery / compensation", Double.isFinite(battery)
                ? String.format(java.util.Locale.US, "%.2f V / %.3fx (%s, 12 V reference)", battery,
                        turret.getVoltageCompensationFactor(), Turret.VOLTAGE_COMPENSATION ? "ON" : "OFF")
                : "Voltage sensor unavailable/invalid");
        if (!Turret.VOLTAGE_COMPENSATION || !org.firstinspires.ftc.teamcode.subsystems.TurretMath.batteryReadyForTune(battery)) {
            telemetry.addLine("Auto-tune requires Voltage comp ON and a valid battery >= 10.0 V.");
        }
        telemetry.addData("Limit switches", turret.switchText());
        if (!turret.autoTuneText().isEmpty()) telemetry.addData("Auto-tune", turret.autoTuneText());
        if (turret.autoTuneText().startsWith("FAILED") && !turret.autoTuneLog().isEmpty()) {
            telemetry.addLine(turret.autoTuneLog());
        }
        if (turret.isFaulted()) telemetry.addLine("!! " + turret.getStatus() + " -> fix it, then hold B !!");
        if (turret.usesRememberedZero()) {
            telemetry.addLine("Zero kept from the last OpMode. Hold B with the turret forward to re-zero.");
        }
        if (!turret.getSwitchMessage().isEmpty()) telemetry.addLine(turret.getSwitchMessage());
        if (!holding.isEmpty() && !holding.equals("done")) {
            telemetry.addLine(String.format("Holding %s ... %.1f s", holding, Math.max(0, HOLD_SEC - holdTimer.seconds())));
        }
        if (tuneScreen) {
            telemetry.addLine();
            for (int i = 0; i < TUNABLE.length; i++) {
                RobotSettings.Setting s = find(i);
                if (s != null) telemetry.addData((i == selected ? ">> " : "   ") + s.label, s.text());
            }
            RobotSettings.Setting current = find(selected);
            if (current != null) telemetry.addLine(current.help);
        }
        if (!message.isEmpty()) telemetry.addLine(message);
    }

    /** Pinpoint present and reporting READY (otherwise tracking uses the Limelight alone). */
    private boolean odometryReady() {
        try {
            return follower != null && pinpoint != null
                    && pinpoint.getDeviceStatus() == com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.READY;
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** "Turret reversed" lives in Motor directions with every other motor; the rest are in Turret. */
    private static RobotSettings.Setting find(int index) {
        String label = TUNABLE[index];
        return RobotSettings.find(label.equals("Turret reversed") ? "Motor directions" : "Turret", label);
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (cameraReady) camera.stop();
        if (follower != null) {
            follower.stop();
            follower.update();
        }
    }
}
