package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.Auton.AutoConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Properties;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * Every number the team tunes on the robot, saved in a file on the Control Hub so it can be changed from the
 * Driver Station (the "Robot Settings" OpMode, or the tuning OpModes) WITHOUT editing code or re-uploading.
 *
 * <p>How it works: the values written in the code (Shooter.kP, AutoConfig.*, ShotConfig.*, ...) are only the
 * defaults. When the Robot Controller app starts, the saved file is read and those static fields are overwritten.
 * Editing a setting changes the field immediately and saves the file, so the next OpMode uses it.
 *
 * <p>To add a new setting: make the field {@code public static} (not final) and add one line in {@link #build()}.
 */
public final class RobotSettings {
    private RobotSettings() { }

    public enum Kind { NUMBER, INT, BOOL }

    /** One editable value. */
    public static final class Setting {
        public final String group, label, help;
        public final Kind kind;
        public final double step, min, max;
        private final DoubleSupplier getter;
        private final DoubleConsumer setter;
        private double codeDefault;

        Setting(String group, String label, Kind kind, double step, double min, double max, String help,
                DoubleSupplier getter, DoubleConsumer setter) {
            this.group = group;
            this.label = label;
            this.kind = kind;
            this.step = step;
            this.min = min;
            this.max = max;
            this.help = help;
            this.getter = getter;
            this.setter = setter;
        }

        public String key() { return (group + "." + label).replace(' ', '_'); }

        public double get() { return getter.getAsDouble(); }

        /** Sets the value, clamped to its range (whole numbers for INT, 0/1 for BOOL). Does not save. */
        public void set(double v) {
            if (Double.isNaN(v)) return;
            v = Math.max(min, Math.min(max, v));
            if (kind == Kind.INT) v = Math.round(v);
            if (kind == Kind.BOOL) v = v >= 0.5 ? 1 : 0;
            setter.accept(v);
        }

        public double codeDefault() { return codeDefault; }

        public boolean isDefault() { return Math.abs(get() - codeDefault) < 1e-12; }

        public String text() { return format(get()); }

        public String format(double v) {
            switch (kind) {
                case BOOL: return v >= 0.5 ? "ON" : "OFF";
                case INT:  return String.format(Locale.US, "%d", Math.round(v));
                default:   return trim(v);
            }
        }
    }

    private static final List<Setting> ALL = new ArrayList<>();
    private static final List<String> GROUPS = new ArrayList<>();
    private static double[][] codeDefaultTable;
    private static boolean loaded = false;
    private static String lastProblem = "";

    static {
        build();
        for (Setting s : ALL) s.codeDefault = s.get();
        codeDefaultTable = copyTable(ShotConfig.SHOT_TABLE);
    }

    // =====================================================================
    // The list of settings. group, label, kind, step, min, max, help, getter, setter
    // =====================================================================
    private static void build() {
        // ---------------- Shooter ----------------
        String g = "Shooter PIDF";
        num(g, "kS", 0.01, 0, 0.5, "Static: power that JUST starts the wheel turning from stopped",
                () -> Shooter.kS, v -> Shooter.kS = v);
        num(g, "kV", 0.00001, 0, 0.01, "Velocity feedforward: power per tick/sec. kS+kV alone gets just under target",
                () -> Shooter.kF, v -> Shooter.kF = v);
        num(g, "kP", 0.0001, 0, 1, "Proportional: fast recovery. Too high = overshoot or humming",
                () -> Shooter.kP, v -> Shooter.kP = v);
        num(g, "kI", 0.00001, 0, 0.01, "Usually 0. Tiny amount only if it always settles a little under target",
                () -> Shooter.kI, v -> Shooter.kI = v);
        num(g, "kD", 0.00001, 0, 0.01, "Usually 0. Tiny amount only if kP overshoots and you cannot lower kP",
                () -> Shooter.kD, v -> Shooter.kD = v);
        bool(g, "Bang-bang", "Full power while far below target (fast spin-up and recovery)",
                () -> Shooter.BANG_BANG, v -> Shooter.BANG_BANG = v);
        num(g, "Bang-bang on below", 25, 0, 2000, "Full power starts when this far under target (ticks/sec)",
                () -> Shooter.BANG_BANG_ON_BELOW, v -> Shooter.BANG_BANG_ON_BELOW = v);
        num(g, "Bang-bang off below", 25, 0, 2000, "PIDF takes over again within this (ticks/sec). Keep below 'on'",
                () -> Shooter.BANG_BANG_OFF_BELOW, v -> Shooter.BANG_BANG_OFF_BELOW = v);
        bool(g, "Voltage comp", "Scale power by 12 V / battery so a low battery shoots the same",
                () -> Shooter.VOLTAGE_COMPENSATION, v -> Shooter.VOLTAGE_COMPENSATION = v);

        g = "Shooter speeds";
        for (int i = 0; i < Shooter.LAUNCHING_POWERS.length; i++) {
            final int k = i;
            num(g, "Preset " + (i + 1), 25, 0, 2400, "Flywheel speed of preset " + (i + 1) + " (ticks/sec)",
                    () -> Shooter.LAUNCHING_POWERS[k], v -> Shooter.LAUNCHING_POWERS[k] = v);
        }
        num(g, "Trim step", 5, 0, 200, "How much one trim button press changes the speed (ticks/sec)",
                () -> Shooter.TRIM_STEP, v -> Shooter.TRIM_STEP = v);

        g = "Shooter gate";
        num(g, "Shot drop", 5, 20, 300, "Speed drop that counts as a ball going through. Lower if balls are missed",
                () -> Shooter.SHOT_DROP, v -> Shooter.SHOT_DROP = v);
        num(g, "Wait between balls s", 0.02, 0, 1, "Extra wait after the speed is back before the next ball",
                () -> Shooter.BETWEEN_BALLS_SEC, v -> Shooter.BETWEEN_BALLS_SEC = v);
        num(g, "Resume below", 5, 0, 300, "Feed reopens once speed >= target - this. Lower if later balls fall short",
                () -> Shooter.RESUME_BELOW_TARGET, v -> Shooter.RESUME_BELOW_TARGET = v);
        num(g, "Resume above", 5, 0, 300, "Feed reopens only while speed <= target + this",
                () -> Shooter.RESUME_ABOVE_TARGET, v -> Shooter.RESUME_ABOVE_TARGET = v);
        num(g, "Pause below", 5, 0, 500, "Feed always pauses when speed < target - this",
                () -> Shooter.PAUSE_BELOW_TARGET, v -> Shooter.PAUSE_BELOW_TARGET = v);
        num(g, "Pause above", 5, 0, 500, "Feed pauses when speed > target + this",
                () -> Shooter.PAUSE_ABOVE_TARGET, v -> Shooter.PAUSE_ABOVE_TARGET = v);
        num(g, "First ball settle s", 0.05, 0, 2, "First ball waits until the flywheel has held speed this long",
                () -> Shooter.FIRST_BALL_SETTLE_SEC, v -> Shooter.FIRST_BALL_SETTLE_SEC = v);
        num(g, "First ball extra speed", 5, -200, 200, "Added to the FIRST ball only. + if ball 1 is short, - if long",
                () -> Shooter.FIRST_BALL_EXTRA_SPEED, v -> Shooter.FIRST_BALL_EXTRA_SPEED = v);

        // ---------------- Intake ----------------
        g = "Intake";
        num(g, "Transfer intake pwr", 0.05, 0, 1, "Transfer power while intaking (1 = 100%). 0 = off",
                () -> Intake.TRANSFER_INTAKE_POWER, v -> Intake.TRANSFER_INTAKE_POWER = v);
        num(g, "Windmill intake reverse", 0.05, 0, 1, "Windmill BACKWARDS power while intaking (holds balls back)",
                () -> Intake.WINDMILL_INTAKE_REVERSE_POWER, v -> Intake.WINDMILL_INTAKE_REVERSE_POWER = v);
        num(g, "Transfer hold pwr", 0.05, 0, 1, "Transfer power between shots (0 = stopped)",
                () -> Intake.TRANSFER_HOLD_POWER, v -> Intake.TRANSFER_HOLD_POWER = v);
        num(g, "Transfer amp limit", 0.5, 0, 20, "Transfer stops briefly above this current. 0 = off",
                () -> Intake.TRANSFER_CURRENT_LIMIT_AMPS, v -> Intake.TRANSFER_CURRENT_LIMIT_AMPS = v);

        // ---------------- Motor directions (ON = REVERSE) ----------------
        g = "Motor directions";
        bool(g, "Front left reversed", "Drive motor frontLeftMotor. Flip if the wheel spins backwards",
                () -> MotorDirections.FRONT_LEFT_REVERSED, v -> MotorDirections.FRONT_LEFT_REVERSED = v);
        bool(g, "Front right reversed", "Drive motor frontRightMotor",
                () -> MotorDirections.FRONT_RIGHT_REVERSED, v -> MotorDirections.FRONT_RIGHT_REVERSED = v);
        bool(g, "Back left reversed", "Drive motor backLeftMotor",
                () -> MotorDirections.BACK_LEFT_REVERSED, v -> MotorDirections.BACK_LEFT_REVERSED = v);
        bool(g, "Back right reversed", "Drive motor backRightMotor",
                () -> MotorDirections.BACK_RIGHT_REVERSED, v -> MotorDirections.BACK_RIGHT_REVERSED = v);
        bool(g, "Intake reversed", "Intake roller motor. Flip if the intake pushes balls out",
                () -> MotorDirections.INTAKE_REVERSED, v -> MotorDirections.INTAKE_REVERSED = v);
        bool(g, "Transfer reversed", "Transfer motor. Flip if it pushes balls away from the shooter",
                () -> MotorDirections.TRANSFER_REVERSED, v -> MotorDirections.TRANSFER_REVERSED = v);
        bool(g, "Windmill reversed", "Windmill servo. Flip if it feeds the wrong way",
                () -> MotorDirections.WINDMILL_REVERSED, v -> MotorDirections.WINDMILL_REVERSED = v);
        bool(g, "Shooter reversed", "Flywheel motor. Flip if balls go backwards",
                () -> MotorDirections.SHOOTER_REVERSED, v -> MotorDirections.SHOOTER_REVERSED = v);
        bool(g, "Turret reversed", "Turret motor. Flip if positive power turns it clockwise (Turret Test + Tune)",
                () -> MotorDirections.TURRET_REVERSED, v -> MotorDirections.TURRET_REVERSED = v);

        // ---------------- Match ----------------
        g = "Match";
        num(g, "Auto length s", 1, 5, 60, "Autonomous stops itself this long after Play",
                () -> MatchTime.AUTO_SEC, v -> MatchTime.AUTO_SEC = v);
        num(g, "TeleOp length s", 5, 0, 600, "TeleOp stops itself this long after Play (0 = never, for practice)",
                () -> MatchTime.TELEOP_SEC, v -> MatchTime.TELEOP_SEC = v);
        num(g, "First warning s left", 1, -1, 120, "Slow white LED pulse (TeleOp), -1 = off",
                () -> MatchTime.FIRST_WARNING_LEFT_SEC, v -> MatchTime.FIRST_WARNING_LEFT_SEC = v);
        num(g, "Last warning s left", 1, -1, 60, "Fast white LED strobe (auto + TeleOp), -1 = off",
                () -> MatchTime.LAST_WARNING_LEFT_SEC, v -> MatchTime.LAST_WARNING_LEFT_SEC = v);

        // ---------------- Camera ----------------
        g = "Camera";
        bool(g, "Camera enabled", "Limelight aim, speed from distance, tip detection",
                () -> ShotConfig.AUTO_SHOT_ENABLED, v -> ShotConfig.AUTO_SHOT_ENABLED = v);
        bool(g, "Auto speed", "Speed from the shot table while AIM is held",
                () -> ShotConfig.AUTO_SPEED_ENABLED, v -> ShotConfig.AUTO_SPEED_ENABLED = v);
        bool(g, "Aim gate", "While AIM is held, feed only when aimed",
                () -> ShotConfig.AIM_GATE_ENABLED, v -> ShotConfig.AIM_GATE_ENABLED = v);
        integer(g, "Pipeline", 0, 9, "Limelight AprilTag pipeline slot",
                () -> ShotConfig.APRILTAG_PIPELINE, v -> ShotConfig.APRILTAG_PIPELINE = (int) v);
        integer(g, "Blue first tag", 0, 600, "Lowest tag id of the blue baskets",
                () -> ShotConfig.BLUE_FIRST_TAG, v -> ShotConfig.BLUE_FIRST_TAG = (int) v);
        integer(g, "Red first tag", 0, 600, "Lowest tag id of the red baskets",
                () -> ShotConfig.RED_FIRST_TAG, v -> ShotConfig.RED_FIRST_TAG = (int) v);
        num(g, "Pitch deg", 0.5, -90, 90, "Camera tilt above level",
                () -> LimelightMount.PITCH_DEGREES, v -> LimelightMount.PITCH_DEGREES = v);
        num(g, "Forward in", 0.25, -30, 30, "Turret pivot forward to the lens (inches, turret pointing forward)",
                () -> LimelightMount.FORWARD_METERS / .0254, v -> LimelightMount.FORWARD_METERS = v * .0254);
        num(g, "Right in", 0.25, -30, 30, "Lens right of the turret pivot (inches, left is negative)",
                () -> LimelightMount.RIGHT_METERS / .0254, v -> LimelightMount.RIGHT_METERS = v * .0254);
        num(g, "Height in", 0.25, 0, 40, "Floor to lens centre (inches)",
                () -> LimelightMount.HEIGHT_METERS / .0254, v -> LimelightMount.HEIGHT_METERS = v * .0254);

        g = "Turret";
        num(g, "Left limit deg", 1, 5, Turret.MAX_LIMIT_DEG,
                "Furthest it may turn LEFT (counter-clockwise) from forward. Set it in Turret Test + Tune",
                () -> Turret.LEFT_LIMIT_DEG, v -> Turret.LEFT_LIMIT_DEG = v);
        num(g, "Right limit deg", 1, 5, Turret.MAX_LIMIT_DEG,
                "Furthest it may turn RIGHT (clockwise) from forward. Set it in Turret Test + Tune",
                () -> Turret.RIGHT_LIMIT_DEG, v -> Turret.RIGHT_LIMIT_DEG = v);
        num(g, "Slow zone deg", 1, 5, 60, "Outward power fades to 0 over this many degrees before a limit",
                () -> Turret.SLOW_ZONE_DEGREES, v -> Turret.SLOW_ZONE_DEGREES = v);
        bool(g, "Fire only when aimed", "Match TeleOp: balls feed only when the turret is on target",
                () -> Turret.FIRE_ONLY_WHEN_AIMED, v -> Turret.FIRE_ONLY_WHEN_AIMED = v);
        bool(g, "Use limit switches", "ON = use the turretCW / turretCCW switches (stop, zero, home). OFF = ignore them",
                () -> Turret.USE_LIMIT_SWITCHES, v -> Turret.USE_LIMIT_SWITCHES = v);
        bool(g, "Home at start", "With switches on and calibrated: drive to the nearer switch at START to zero",
                () -> Turret.HOME_AT_START, v -> Turret.HOME_AT_START = v);
        bool(g, "Switches calibrated", "Set by Turret Test + Tune (hold BACK). Turn OFF to stop zeroing on switches",
                () -> Turret.SWITCHES_CALIBRATED, v -> Turret.SWITCHES_CALIBRATED = v);
        num(g, "CW switch deg", 0.5, -360, 0, "Where the clockwise switch clicks (measured by the calibration)",
                () -> Turret.CW_SWITCH_DEG, v -> Turret.CW_SWITCH_DEG = v);
        num(g, "CCW switch deg", 0.5, 0, 360, "Where the counter-clockwise switch clicks (measured by the calibration)",
                () -> Turret.CCW_SWITCH_DEG, v -> Turret.CCW_SWITCH_DEG = v);
        bool(g, "Switch pressed = LOW", "Only for switches set up as a Digital Device: flip if pressed/open are swapped",
                () -> Turret.SWITCH_PRESSED_LOW, v -> Turret.SWITCH_PRESSED_LOW = v);
        num(g, "Home slow power", 0.01, 0.05, 0.4, "Power while creeping onto a switch",
                () -> Turret.HOME_SLOW_POWER, v -> Turret.HOME_SLOW_POWER = v);
        num(g, "Home fast power", 0.01, 0.05, 0.6, "Power while still far from the switch",
                () -> Turret.HOME_FAST_POWER, v -> Turret.HOME_FAST_POWER = v);
        num(g, "kP", 0.001, 0, 1, "Power per degree of error (Turret Test + Tune: hold START = auto-tune)",
                () -> Turret.kP, v -> Turret.kP = v);
        num(g, "kV", 0.0001, 0, 0.05, "Power per deg/s the aim moves: keeps up while the robot turns (auto-tune)",
                () -> Turret.kV, v -> Turret.kV = v);
        num(g, "kD", 0.0001, 0, 1, "Damping per degree/sec. Add after kP if it overshoots",
                () -> Turret.kD, v -> Turret.kD = v);
        num(g, "kS", 0.01, 0, 0.5, "Friction while turning (auto-tune). Raise if it stops short",
                () -> Turret.kS, v -> Turret.kS = v);
        num(g, "kS start", 0.01, 0, 0.6, "Power to START turning from stopped (auto-tune). 0 = same as kS",
                () -> Turret.kS_START, v -> Turret.kS_START = v);
        num(g, "kI", 0.0001, 0, 1, "Usually 0. Small amount only if it always stops a little short",
                () -> Turret.kI, v -> Turret.kI = v);
        num(g, "Max power", 0.05, 0.05, 1, "Most power the PID uses",
                () -> Turret.MAX_POWER, v -> Turret.MAX_POWER = v);
        num(g, "Tolerance deg", 0.1, 0, 10, "Stops pushing inside this error",
                () -> Turret.TOLERANCE_DEGREES, v -> Turret.TOLERANCE_DEGREES = v);
        num(g, "Stick deg per s", 5, 5, 360, "Joystick speed at full stick",
                () -> Turret.MANUAL_DEGREES_PER_SECOND, v -> Turret.MANUAL_DEGREES_PER_SECOND = v);
        num(g, "Swing confirm s", 0.1, 0, 3, "Stick held into a limit this long swings it round the other way",
                () -> Turret.SWING_CONFIRM_SEC, v -> Turret.SWING_CONFIRM_SEC = v);
        bool(g, "Voltage comp", "Scale turret power by 12 V / battery",
                () -> Turret.VOLTAGE_COMPENSATION, v -> Turret.VOLTAGE_COMPENSATION = v);
        bool(g, "Moving shot lead", "Aim ahead for the robot's speed during the ball's flight",
                () -> Turret.MOVING_SHOT_LEAD, v -> Turret.MOVING_SHOT_LEAD = v);
        num(g, "Ball speed in per s", 10, 50, 1500, "Ball speed along the floor, for the moving shot lead",
                () -> Turret.BALL_SPEED_IN_PER_SEC, v -> Turret.BALL_SPEED_IN_PER_SEC = v);
        bool(g, "Search when lost", "Turn, stop and look, step by step, to find our cell before it has been seen",
                () -> Turret.SEARCH_WHEN_LOST, v -> Turret.SEARCH_WHEN_LOST = v);
        num(g, "Search range deg", 5, 10, 340, "Sweep this far each side of forward (stays inside the limits)",
                () -> Turret.SEARCH_RANGE_DEG, v -> Turret.SEARCH_RANGE_DEG = v);
        num(g, "Search step deg", 5, 5, 90, "Turn this far, then stop and look (camera sees about 50 deg across)",
                () -> Turret.SEARCH_STEP_DEG, v -> Turret.SEARCH_STEP_DEG = v);
        num(g, "Search look s", 0.1, 0.2, 3, "Stop this long at each spot so the camera can read the tags",
                () -> Turret.SEARCH_LOOK_SEC, v -> Turret.SEARCH_LOOK_SEC = v);
        num(g, "Motor ticks per rev", 0.1, 1, 10000, "Encoder counts per motor output turn (117 RPM: 1425.1)",
                () -> Turret.MOTOR_TICKS_PER_REV, v -> Turret.MOTOR_TICKS_PER_REV = v);
        num(g, "Motor gear teeth", 1, 1, 500, "Teeth on the gear on the turret motor",
                () -> Turret.MOTOR_GEAR_TEETH, v -> Turret.MOTOR_GEAR_TEETH = v);
        num(g, "Turret gear teeth", 1, 1, 2000, "Teeth on the turret ring",
                () -> Turret.TURRET_GEAR_TEETH, v -> Turret.TURRET_GEAR_TEETH = v);
        num(g, "Pivot forward in", 0.25, -30, 30, "Robot centre forward to the turret pivot",
                () -> Turret.PIVOT_FORWARD_IN, v -> Turret.PIVOT_FORWARD_IN = v);
        num(g, "Pivot left in", 0.25, -30, 30, "Robot centre left to the turret pivot",
                () -> Turret.PIVOT_LEFT_IN, v -> Turret.PIVOT_LEFT_IN = v);

        g = "Aim";
        num(g, "Aim kP", 0.001, 0, 1, "Tune FIRST with kD = 0: raise until it overshoots, then back off",
                () -> ShotConfig.AIM_KP, v -> ShotConfig.AIM_KP = v);
        num(g, "Aim kD", 0.0001, 0, 1, "Then add tiny steps of damping. Too much = jitter",
                () -> ShotConfig.AIM_KD, v -> ShotConfig.AIM_KD = v);
        num(g, "Aim direction", 2, -1, 1, "+1 or -1. Flip if AIM turns away from the basket",
                () -> ShotConfig.AIM_DIRECTION, v -> ShotConfig.AIM_DIRECTION = v >= 0 ? 1 : -1);
        num(g, "Aim max power", 0.05, 0.05, 1, "Most turn power AIM uses (video: 0.4)",
                () -> ShotConfig.AIM_MAX_POWER, v -> ShotConfig.AIM_MAX_POWER = v);
        num(g, "Aim min power", 0.01, 0, 0.3, "Least turn power outside the stop angle (0 = off). Raise if it stalls short",
                () -> ShotConfig.AIM_MIN_POWER, v -> ShotConfig.AIM_MIN_POWER = v);
        num(g, "Aim stop deg", 0.1, 0, 10, "Stops turning inside this error. Raise if it buzzes",
                () -> ShotConfig.AIM_STOP_DEG, v -> ShotConfig.AIM_STOP_DEG = v);
        num(g, "Fire tolerance deg", 0.25, 0, 20, "Feeds only inside this aim error while AIM is held",
                () -> ShotConfig.AIM_FIRE_TOLERANCE_DEG, v -> ShotConfig.AIM_FIRE_TOLERANCE_DEG = v);
        num(g, "Auto speed step", 5, 1, 200, "Table speed is rounded to this (ticks/sec)",
                () -> ShotConfig.AUTO_SPEED_STEP, v -> ShotConfig.AUTO_SPEED_STEP = v);
        num(g, "Min shot dist in", 1, 0, 200, "LEDs: closer than this = cannot score from here",
                () -> ShotConfig.MIN_SHOT_DISTANCE_IN, v -> ShotConfig.MIN_SHOT_DISTANCE_IN = v);
        num(g, "Max shot dist in", 1, 0, 300, "LEDs: farther than this = cannot score from here",
                () -> ShotConfig.MAX_SHOT_DISTANCE_IN, v -> ShotConfig.MAX_SHOT_DISTANCE_IN = v);

        g = "LEDs";
        bool(g, "LEDs enabled", "Blinkin \"led\" status colours",
                () -> Leds.ENABLED, v -> Leds.ENABLED = v);

        g = "Aim point";
        num(g, "Height in opening", 0.05, 0, 1, "0 = bottom lip, 1 = top of the CELL opening. Tune for our shooter",
                () -> ShotConfig.AIM_HEIGHT_FRACTION, v -> ShotConfig.AIM_HEIGHT_FRACTION = v);
        num(g, "Depth into cell in", 0.5, -12, 12, "Aim this far inside past the opening. Normally 0",
                () -> ShotConfig.AIM_DEPTH_IN, v -> ShotConfig.AIM_DEPTH_IN = v);
        num(g, "Cluster to opening in", 0.1, 0, 20, "Manual: tag cluster centre to opening (7.19). Tape-check",
                () -> ShotConfig.CLUSTER_TO_OPENING_IN, v -> ShotConfig.CLUSTER_TO_OPENING_IN = v);
        num(g, "Opening height in", 0.1, 0, 30, "Manual: opening bottom lip to top (14)",
                () -> ShotConfig.OPENING_HEIGHT_IN, v -> ShotConfig.OPENING_HEIGHT_IN = v);
        num(g, "Hive tilt deg", 0.5, 0, 60, "Manual: HIVE resting tilt (30)",
                () -> ShotConfig.HIVE_TILT_DEG, v -> ShotConfig.HIVE_TILT_DEG = v);

        g = "Shot model";
        bool(g, "Use shot model", "Speed from physics + table rows. OFF = table only",
                () -> ShotConfig.USE_SHOT_MODEL, v -> ShotConfig.USE_SHOT_MODEL = v);
        num(g, "Launch angle deg", 0.5, 5, 85, "MEASURE: ball exit angle above level",
                () -> ShotConfig.LAUNCH_ANGLE_DEG, v -> ShotConfig.LAUNCH_ANGLE_DEG = v);
        num(g, "Exit height in", 0.25, 0, 40, "MEASURE: ball exit point above the floor",
                () -> ShotConfig.EXIT_HEIGHT_IN, v -> ShotConfig.EXIT_HEIGHT_IN = v);
        num(g, "Exit forward in", 0.25, -20, 20, "MEASURE: exit point in front of robot centre",
                () -> ShotConfig.EXIT_FORWARD_IN, v -> ShotConfig.EXIT_FORWARD_IN = v);
        num(g, "Ticks per in/s", 0.1, 0.1, 50, "Scale: flywheel ticks/sec per ball in/s (set by G2 RS in builder)",
                () -> ShotConfig.TICKS_PER_IN_PER_SEC, v -> ShotConfig.TICKS_PER_IN_PER_SEC = v);

        g = "Control experiments";
        bool(g, "Ballistic intercept", "Experimental: jointly solve aim and flywheel speed; calibrate first",
                () -> ControlExperiments.BALLISTIC_INTERCEPT, v -> ControlExperiments.BALLISTIC_INTERCEPT = v);
        bool(g, "Weighted vision", "Confidence-weight AprilTag corrections (tag count, agreement, age, motion)",
                () -> ControlExperiments.WEIGHTED_VISION, v -> ControlExperiments.WEIGHTED_VISION = v);
        bool(g, "Predictive recovery", "Experimental timed bounded feedforward when feeder opens",
                () -> ControlExperiments.PREDICTIVE_RECOVERY, v -> ControlExperiments.PREDICTIVE_RECOVERY = v);
        bool(g, "Gain scheduling", "Experimental smooth P gain reduction near target",
                () -> ControlExperiments.GAIN_SCHEDULING, v -> ControlExperiments.GAIN_SCHEDULING = v);
        bool(g, "Adaptive auto budget", "Conservative observed timing updates; retain parking deadline",
                () -> ControlExperiments.ADAPTIVE_AUTO_BUDGET, v -> ControlExperiments.ADAPTIVE_AUTO_BUDGET = v);
        bool(g, "CSV log", "Record at 20 Hz in RAM, save after stop to FIRST/control-logs",
                () -> ControlExperiments.CSV_LOG, v -> ControlExperiments.CSV_LOG = v);
        bool(g, "Camera latency compensation", "ON for matches; OFF for controlled ablation trials",
                () -> ControlExperiments.COMPENSATE_CAMERA_LATENCY, v -> ControlExperiments.COMPENSATE_CAMERA_LATENCY = v);
        bool(g, "Odometry fallback", "ON for matches; OFF tests fresh-vision-only tracking in TeleOp",
                () -> ControlExperiments.ODOMETRY_FALLBACK, v -> ControlExperiments.ODOMETRY_FALLBACK = v);
        bool(g, "Turret rate feedforward", "ON for matches; OFF tests tracking without kV target-rate feedforward",
                () -> ControlExperiments.TURRET_RATE_FEEDFORWARD, v -> ControlExperiments.TURRET_RATE_FEEDFORWARD = v);
        num(g, "Release delay s", 0.01, 0, 0.35, "Measure feeder-to-release delay",
                () -> ControlExperiments.RELEASE_DELAY_SEC, v -> ControlExperiments.RELEASE_DELAY_SEC = v);
        num(g, "Contact delay s", 0.01, 0.04, 0.30, "Measure feeder-to-wheel load delay",
                () -> ControlExperiments.RECOVERY_CONTACT_SEC, v -> ControlExperiments.RECOVERY_CONTACT_SEC = v);
        num(g, "Extra recovery duty", 0.01, 0, 0.15, "Max temporary extra feedforward power",
                () -> ControlExperiments.RECOVERY_EXTRA_DUTY, v -> ControlExperiments.RECOVERY_EXTRA_DUTY = v);
        num(g, "Near target P scale", 0.05, 0.5, 1, "Multiplier near target; smoothly becomes 1 farther away",
                () -> ControlExperiments.NEAR_TARGET_KP_SCALE, v -> ControlExperiments.NEAR_TARGET_KP_SCALE = v);

        // ---------------- Position hold ----------------
        g = "Position hold";
        num(g, "Stiffness", 0.25, 0, 20, "How hard the robot resists pushes. Lower if it shakes",
                () -> Constants.TELEOP_HOLD_STIFFNESS, v -> Constants.TELEOP_HOLD_STIFFNESS = v);
        num(g, "Integral KI", 0.25, 0, 20, "Walks the robot back to its spot",
                () -> TeleOpPositionHold.HOLD_KI, v -> TeleOpPositionHold.HOLD_KI = v);
        num(g, "Damping KD s", 0.01, 0, 1, "Calms shaking from the stiff gains",
                () -> TeleOpPositionHold.HOLD_KD_SECONDS, v -> TeleOpPositionHold.HOLD_KD_SECONDS = v);
        num(g, "Max hold power", 0.05, 0, 1, "Most power the hold may use",
                () -> TeleOpPositionHold.MAX_HOLD_POWER, v -> TeleOpPositionHold.MAX_HOLD_POWER = v);

        // ---------------- Autonomous ----------------
        g = "Auto shooting";
        integer(g, "Balls", 0, 10, "Balls loaded before the match",
                () -> AutoConfig.BALLS, v -> AutoConfig.BALLS = (int) v);
        num(g, "Fallback speed", 25, 0, 2400, "Flywheel speed until the camera/odometry distance gives one",
                () -> AutoConfig.FALLBACK_SHOOTER_SPEED, v -> AutoConfig.FALLBACK_SHOOTER_SPEED = v);
        bool(g, "Distance speed", "ON = flywheel speed from the distance (shot model + table), like TeleOp",
                () -> AutoConfig.USE_DISTANCE_SPEED, v -> AutoConfig.USE_DISTANCE_SPEED = v);
        num(g, "Wait between balls s", 0.05, 0, 3, "Auto only: wait at speed after each ball before the next",
                () -> AutoConfig.BETWEEN_BALLS_SEC, v -> AutoConfig.BETWEEN_BALLS_SEC = v);
        num(g, "No shot retry s", 0.25, 0.5, 10, "Feed open this long with no ball: restart the feed",
                () -> AutoConfig.NO_SHOT_GIVE_UP_SEC, v -> AutoConfig.NO_SHOT_GIVE_UP_SEC = v);
        integer(g, "Feed retries", 0, 5, "Feed restarts before the robot counts as empty",
                () -> AutoConfig.FEED_RETRIES, v -> AutoConfig.FEED_RETRIES = (int) v);
        num(g, "Re-centre after s", 0.25, 0.25, 5, "Pushed off the shot mark this long: drive back onto it",
                () -> AutoConfig.RECENTRE_AFTER_SEC, v -> AutoConfig.RECENTRE_AFTER_SEC = v);
        num(g, "Turret loosen after s", 0.25, 0, 5, "Turret not on target this long: wider aim tolerance",
                () -> AutoConfig.TURRET_LOOSEN_AFTER_SEC, v -> AutoConfig.TURRET_LOOSEN_AFTER_SEC = v);
        num(g, "Turret loose x", 0.25, 1, 4, "...this many times the normal aim tolerance",
                () -> AutoConfig.TURRET_LOOSE_SCALE, v -> AutoConfig.TURRET_LOOSE_SCALE = v);
        num(g, "After last shot s", 0.05, 0, 3, "Flywheel keeps running after the last ball",
                () -> AutoConfig.AFTER_LAST_SHOT_SEC, v -> AutoConfig.AFTER_LAST_SHOT_SEC = v);
        num(g, "On mark in", 0.25, 0, 24, "Standing shots: feed within this distance of the shot mark",
                () -> AutoConfig.ON_MARK_INCHES, v -> AutoConfig.ON_MARK_INCHES = v);
        bool(g, "Shoot while moving", "ON = start feeding while still rolling onto the shot mark",
                () -> AutoConfig.SHOOT_WHILE_MOVING, v -> AutoConfig.SHOOT_WHILE_MOVING = v);
        num(g, "Moving shot radius in", 0.5, 0, 48, "Moving shots only this close to the mark",
                () -> AutoConfig.MOVING_SHOT_RADIUS_IN, v -> AutoConfig.MOVING_SHOT_RADIUS_IN = v);
        num(g, "Moving shot max in/s", 1, 0, 80, "...and slower than this",
                () -> AutoConfig.MOVING_SHOT_MAX_IN_PER_SEC, v -> AutoConfig.MOVING_SHOT_MAX_IN_PER_SEC = v);

        g = "Auto camera";
        num(g, "Basket up tag in", 0.5, 0, 100, "Tags higher than this = cell is UP (auto; TeleOp subtracts the margin)",
                () -> LimelightMount.BASKET_UP_TAG_HEIGHT_IN, v -> LimelightMount.BASKET_UP_TAG_HEIGHT_IN = v);
        num(g, "Up cell margin in", 0.5, 0, 20, "Turret tracking: a cell counts as UP this much below Basket up tag in",
                () -> LimelightMount.UP_MARGIN_IN, v -> LimelightMount.UP_MARGIN_IN = v);
        bool(g, "Use camera", "OFF = autonomous never uses the Limelight",
                () -> AutoConfig.USE_CAMERA, v -> AutoConfig.USE_CAMERA = v);
        num(g, "Camera wait s", 0.25, 0, 5, "Wait for the camera at the mark before shooting on odometry",
                () -> AutoConfig.CAMERA_WAIT_SEC, v -> AutoConfig.CAMERA_WAIT_SEC = v);
        num(g, "Tip confirm s", 0.05, 0, 3, "Cell must look UP this long",
                () -> AutoConfig.TIP_CONFIRM_SEC, v -> AutoConfig.TIP_CONFIRM_SEC = v);
        num(g, "Down confirm s", 0.05, 0, 3, "Cell must look DOWN this long",
                () -> AutoConfig.DOWN_CONFIRM_SEC, v -> AutoConfig.DOWN_CONFIRM_SEC = v);
        num(g, "Hive check s", 0.25, 0, 5, "Garden autons: look this long at the mark before deciding",
                () -> AutoConfig.HIVE_CHECK_SEC, v -> AutoConfig.HIVE_CHECK_SEC = v);

        g = "Auto DOWN side";
        bool(g, "Spin while waiting", "Keep the flywheel spinning while waiting for the tip",
                () -> AutoConfig.DOWN_SPIN_FLYWHEEL_WHILE_WAITING, v -> AutoConfig.DOWN_SPIN_FLYWHEEL_WHILE_WAITING = v);
        num(g, "Park anyway at s", 0.5, 0, 30, "From this time: stop waiting/shooting and park",
                () -> AutoConfig.DOWN_PARK_ANYWAY_AT_SEC, v -> AutoConfig.DOWN_PARK_ANYWAY_AT_SEC = v);

        g = "Auto garden";
        integer(g, "First volley", 0, 4, "Balls shot before going to the garden",
                () -> AutoConfig.GARDEN_FIRST_VOLLEY, v -> AutoConfig.GARDEN_FIRST_VOLLEY = (int) v);
        integer(g, "Garden balls", 1, 4, "Balls taken from the garden",
                () -> AutoConfig.GARDEN_BALLS, v -> AutoConfig.GARDEN_BALLS = (int) v);
        num(g, "Intake mouth in", 0.25, 4, 18, "Width of the intake opening",
                () -> AutoConfig.INTAKE_MOUTH_WIDTH_IN, v -> AutoConfig.INTAKE_MOUTH_WIDTH_IN = v);
        num(g, "Intake reach in", 0.25, 0, 8, "Rollers reach this far in front of the bumper",
                () -> AutoConfig.INTAKE_REACH_IN, v -> AutoConfig.INTAKE_REACH_IN = v);
        num(g, "Pass speed in/s", 0.5, 2, 30, "Speed of the slow pass over the garden",
                () -> AutoConfig.GARDEN_SWEEP_IN_PER_SEC, v -> AutoConfig.GARDEN_SWEEP_IN_PER_SEC = v);
        num(g, "Dwell s", 0.1, 0, 3, "Intake keeps running this long after the pass",
                () -> AutoConfig.GARDEN_DWELL_SEC, v -> AutoConfig.GARDEN_DWELL_SEC = v);

        g = "Auto parking";
        num(g, "Robot length in", 0.25, 12, 18.5, "Front bumper to back bumper",
                () -> AutoConfig.ROBOT_LENGTH_IN, v -> AutoConfig.ROBOT_LENGTH_IN = v);
        num(g, "Robot width in", 0.25, 12, 18.5, "Side to side",
                () -> AutoConfig.ROBOT_WIDTH_IN, v -> AutoConfig.ROBOT_WIDTH_IN = v);
        num(g, "Wall gap in", 0.25, 0.5, 12, "Robot side to the side wall when parked (zone is 9.75 in wide)",
                () -> AutoConfig.PARK_WALL_GAP_IN, v -> AutoConfig.PARK_WALL_GAP_IN = v);
        num(g, "Depth in zone in", 0.25, 0.5, 12, "Bumper this far past the zone edge (just barely in)",
                () -> AutoConfig.PARK_DEPTH_IN, v -> AutoConfig.PARK_DEPTH_IN = v);
        num(g, "Slide speed in/s", 1, 3, 40, "Speed of the slow straight slide into the zone",
                () -> AutoConfig.PARK_SLIDE_IN_PER_SEC, v -> AutoConfig.PARK_SLIDE_IN_PER_SEC = v);

        g = "Auto timing";
        num(g, "Park by s", 0.1, 0, 30, "Must be parked by this time",
                () -> AutoConfig.PARK_BY_SEC, v -> AutoConfig.PARK_BY_SEC = v);
        num(g, "Hard stop s", 0.1, 0, 30, "Everything off at this time",
                () -> AutoConfig.HARD_STOP_SEC, v -> AutoConfig.HARD_STOP_SEC = v);
        num(g, "Park margin s", 0.1, 0, 5, "Extra time on top of the drive to the zone",
                () -> AutoConfig.PARK_MARGIN_SEC, v -> AutoConfig.PARK_MARGIN_SEC = v);
        num(g, "Leg late s", 0.5, 0, 15, "A slow drive leg accepts a wider arrival window after this",
                () -> AutoConfig.LEG_LATE_SEC, v -> AutoConfig.LEG_LATE_SEC = v);
        num(g, "Stall s", 0.1, 0.3, 5, "Drive leg not getting closer this long: start it again",
                () -> AutoConfig.STALL_SEC, v -> AutoConfig.STALL_SEC = v);
        integer(g, "Stall retries", 0, 10, "Restarts before taking the spot reached and going on",
                () -> AutoConfig.STALL_RETRIES, v -> AutoConfig.STALL_RETRIES = (int) v);
    }

    private interface BoolGet { boolean get(); }
    private interface BoolSet { void set(boolean v); }

    private static void num(String g, String label, double step, double min, double max, String help,
                            DoubleSupplier get, DoubleConsumer set) {
        add(new Setting(g, label, Kind.NUMBER, step, min, max, help, get, set));
    }

    private static void integer(String g, String label, double min, double max, String help,
                                DoubleSupplier get, DoubleConsumer set) {
        add(new Setting(g, label, Kind.INT, 1, min, max, help, get, set));
    }

    private static void bool(String g, String label, String help, BoolGet get, BoolSet set) {
        add(new Setting(g, label, Kind.BOOL, 1, 0, 1, help, () -> get.get() ? 1 : 0, v -> set.set(v >= 0.5)));
    }

    private static void add(Setting s) {
        ALL.add(s);
        if (!GROUPS.contains(s.group)) GROUPS.add(s.group);
    }

    // =====================================================================
    // Public API
    // =====================================================================

    public static List<String> groups() { return Collections.unmodifiableList(GROUPS); }

    public static List<Setting> inGroup(String group) {
        List<Setting> out = new ArrayList<>();
        for (Setting s : ALL) if (s.group.equals(group)) out.add(s);
        return out;
    }

    public static Setting find(String group, String label) {
        for (Setting s : ALL) if (s.group.equals(group) && s.label.equals(label)) return s;
        return null;
    }

    /** Reads the saved file once per app run. Every subsystem init calls this; only the first call does work. */
    public static synchronized void ensureLoaded() {
        if (!loaded) reload();
    }

    /** Puts every setting back to the code default, then applies the saved file (drops unsaved changes). */
    public static synchronized void reload() {
        loaded = true;
        for (Setting s : ALL) s.set(s.codeDefault);
        ShotConfig.SHOT_TABLE = copyTable(codeDefaultTable);
        File f = file();
        File tmp = new File(f.getPath() + ".tmp");
        if (!f.exists() && tmp.exists()) f = tmp;   // a save was cut off after writing the new copy
        if (f.exists()) {
            Properties p = new Properties();
            try (InputStream in = new FileInputStream(f)) {
                p.load(in);
                for (Setting s : ALL) {
                    String v = p.getProperty(s.key());
                    if (v == null) continue;
                    try { s.set(Double.parseDouble(v.trim())); } catch (NumberFormatException ignored) { }
                }
                String table = p.getProperty(TABLE_KEY);
                if (table != null) ShotConfig.SHOT_TABLE = parseTable(table);
                lastProblem = "";
            } catch (Exception e) {
                lastProblem = "could not read " + f + ": " + e.getMessage();
            }
        }
        // The simulator always runs with the optional parts on.
        if (InSimulator.YES) {
            ShotConfig.AUTO_SHOT_ENABLED = true;
        }
    }

    /** Writes every setting to the file. @return true if saved. */
    public static synchronized boolean save() {
        Properties p = new Properties();
        for (Setting s : ALL) p.setProperty(s.key(), Double.toString(s.get()));
        p.setProperty(TABLE_KEY, tableText(ShotConfig.SHOT_TABLE));
        File f = file();
        try {
            File dir = f.getParentFile();
            if (dir != null && !dir.exists()) dir.mkdirs();
            // Write a temporary file first, then swap it in: stopping the OpMode or a crash in the middle of a save
            // can never leave a half-written (empty) settings file.
            File tmp = new File(f.getPath() + ".tmp");
            try (FileOutputStream out = new FileOutputStream(tmp)) {
                p.store(out, "BIOBuzz robot settings. Edit with the Robot Settings OpMode.");
                out.getFD().sync();
            }
            if (!tmp.renameTo(f)) {
                if (f.exists() && !f.delete()) throw new java.io.IOException("cannot replace " + f);
                if (!tmp.renameTo(f)) throw new java.io.IOException("cannot rename " + tmp);
            }
            lastProblem = "";
            return true;
        } catch (Exception e) {
            lastProblem = "could not save " + f + ": " + e.getMessage();
            return false;
        }
    }

    /** Puts every setting and the shot table back to the code defaults and saves. */
    public static synchronized boolean resetAllToCode() {
        for (Setting s : ALL) s.set(s.codeDefault);
        ShotConfig.SHOT_TABLE = copyTable(codeDefaultTable);
        return save();
    }

    public static String problem() { return lastProblem; }

    public static File file() {
        File robot = new File("/sdcard/FIRST");
        File dir = robot.isDirectory() ? robot : new File(System.getProperty("user.home", "."));
        return new File(dir, "biobuzz-settings.properties");
    }

    // =====================================================================
    // Shot table (distance inches -> flywheel ticks/sec)
    // =====================================================================
    private static final String TABLE_KEY = "ShotTable.rows";

    /** Adds a row, replacing any row within 1 inch of the same distance, and saves. */
    public static synchronized boolean addShotRow(double distanceIn, double speed) {
        List<double[]> rows = new ArrayList<>();
        for (double[] r : ShotConfig.SHOT_TABLE) if (Math.abs(r[0] - distanceIn) >= 1.0) rows.add(r);
        rows.add(new double[]{Math.round(distanceIn * 10) / 10.0, Math.round(speed)});
        rows.sort((a, b) -> Double.compare(a[0], b[0]));
        ShotConfig.SHOT_TABLE = rows.toArray(new double[0][]);
        return save();
    }

    /** Removes the row nearest to this distance and saves. @return the removed row, or null if the table is empty. */
    public static synchronized double[] removeNearestShotRow(double distanceIn) {
        double[][] t = ShotConfig.SHOT_TABLE;
        if (t.length == 0) return null;
        int best = 0;
        if (!Double.isNaN(distanceIn)) {
            for (int i = 1; i < t.length; i++) {
                if (Math.abs(t[i][0] - distanceIn) < Math.abs(t[best][0] - distanceIn)) best = i;
            }
        } else {
            best = t.length - 1;
        }
        double[] removed = t[best];
        List<double[]> rows = new ArrayList<>();
        for (int i = 0; i < t.length; i++) if (i != best) rows.add(t[i]);
        ShotConfig.SHOT_TABLE = rows.toArray(new double[0][]);
        save();
        return removed;
    }

    public static synchronized void clearShotTable() {
        ShotConfig.SHOT_TABLE = new double[0][];
        save();
    }

    public static String tableText(double[][] t) {
        StringBuilder b = new StringBuilder();
        for (double[] r : t) {
            if (r == null || r.length < 2) continue;
            if (b.length() > 0) b.append(';');
            b.append(trim(r[0])).append(':').append(trim(r[1]));
        }
        return b.toString();
    }

    private static double[][] parseTable(String text) {
        List<double[]> rows = new ArrayList<>();
        for (String part : text.split(";")) {
            String[] dv = part.trim().split(":");
            if (dv.length != 2) continue;
            try {
                rows.add(new double[]{Double.parseDouble(dv[0].trim()), Double.parseDouble(dv[1].trim())});
            } catch (NumberFormatException ignored) { }
        }
        rows.sort((a, b) -> Double.compare(a[0], b[0]));
        return rows.toArray(new double[0][]);
    }

    private static double[][] copyTable(double[][] t) {
        if (t == null) return new double[0][];
        double[][] c = new double[t.length][];
        for (int i = 0; i < t.length; i++) c[i] = t[i] == null ? new double[0] : t[i].clone();
        return c;
    }

    /** Short number text without trailing zeros: 0.000480, 1500, 0.35. */
    public static String trim(double v) {
        if (v == Math.rint(v) && Math.abs(v) < 1e9) return String.format(Locale.US, "%d", (long) v);
        String s = String.format(Locale.US, "%.7f", v);
        s = s.replaceAll("0+$", "");
        return s.endsWith(".") ? s.substring(0, s.length() - 1) : s;
    }
}
