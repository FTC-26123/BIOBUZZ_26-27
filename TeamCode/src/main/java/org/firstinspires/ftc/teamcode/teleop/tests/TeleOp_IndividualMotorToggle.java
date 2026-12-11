package org.firstinspires.ftc.teamcode.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.MotorDirections;
import org.firstinspires.ftc.teamcode.subsystems.RobotSettings;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Motor / servo tester: every motor and servo on the robot in one menu.
 *
 * <pre>
 * G1 D-pad UP / DOWN     pick a motor or servo
 * G1 A                   turn the selected one ON / OFF
 * G1 D-pad RIGHT / LEFT  power up / down by the step
 * G1 X                   change the step (0.01, 0.05, 0.10, 0.25)
 * G1 B                   flip the direction (SAVED to Robot Settings > Motor directions, used everywhere)
 * G1 Y                   turn EVERYTHING off
 * </pre>
 *
 * Each device runs exactly the way the robot code runs it (same power sign), so if it moves the right way here it
 * moves the right way in TeleOp and autonomous, and B fixes both at once.
 * Motors run open loop (plain power, no PID) so the number shown is exactly what is sent. Devices missing from the
 * robot configuration are listed as "not in config" instead of crashing.
 *
 * <p>The turret is not here on purpose: this menu has no travel limits. Use "Turret Test + Tune" to turn it and to
 * flip its direction.
 */
@TeleOp(name = "Motor / Servo Tester", group = "Setup")
public class TeleOp_IndividualMotorToggle extends OpMode {

    private static final double[] STEPS = {0.01, 0.05, 0.10, 0.25};

    /** One motor or servo in the menu. */
    private static final class Device {
        final String name;
        final String settingLabel;   // label in Robot Settings > Motor directions
        String meaning = "";         // what ON does on the robot, e.g. "pulls balls IN"
        DcMotorSimple hw;            // null = not in config
        DcMotorEx encoder;           // non-null for motors (encoder speed shown)
        double powerScale = 1.0;
        boolean on = false;
        double power;

        Device(String name, String settingLabel, double power) {
            this.name = name;
            this.settingLabel = settingLabel;
            this.power = power;
        }
    }

    private final List<Device> devices = new ArrayList<>();
    private final Leds leds = new Leds();
    private int selected = 0;
    private int stepIndex = 1;
    private String message = "";

    @Override
    public void init() {
        RobotSettings.ensureLoaded();
        leds.init(hardwareMap);
        devices.clear();
        // Each device is run with the SAME sign the robot code uses, so "ON" here turns it exactly the way TeleOp
        // and autonomous do (the intake and transfer go "in" with negative power in the robot code).
        addMotor("Front left drive", "frontLeftMotor", "Front left reversed", 0.5, MotorDirections.frontLeft(),
                1, "wheel drives the robot FORWARD");
        addMotor("Front right drive", "frontRightMotor", "Front right reversed", 0.5, MotorDirections.frontRight(),
                1, "wheel drives the robot FORWARD");
        addMotor("Back left drive", "backLeftMotor", "Back left reversed", 0.5, MotorDirections.backLeft(),
                1, "wheel drives the robot FORWARD");
        addMotor("Back right drive", "backRightMotor", "Back right reversed", 0.5, MotorDirections.backRight(),
                1, "wheel drives the robot FORWARD");
        addMotor("Intake roller", "intake", "Intake reversed", Intake.INTAKE_POWER, MotorDirections.intake(),
                Math.signum(Intake.INTAKE_IN), "pulls balls IN");
        addMotor("Transfer", "transfer", "Transfer reversed", 0.5, MotorDirections.transfer(),
                Math.signum(Intake.TRANSFER_VELOCITY), "moves balls TOWARD the shooter");

        Device windmill = new Device("Windmill (servo)", "Windmill reversed", Intake.WINDMILL_FEED_POWER);
        windmill.meaning = "FEEDS balls into the shooter (while intaking TeleOp runs it backwards at 80%)";
        try {
            windmill.hw = Intake.findWindmill(hardwareMap);
            windmill.hw.setDirection(MotorDirections.windmill());
            windmill.hw.setPower(0);
        } catch (RuntimeException e) {
            windmill.hw = null;
        }
        devices.add(windmill);

        addMotor("Shooter flywheel", "shooter", "Shooter reversed", 0.5, MotorDirections.shooter(),
                1, "spins the way that SHOOTS balls out");


        telemetry.addLine("Motor / Servo Tester ready. Press Play.");
        telemetry.update();
    }

    private void addMotor(String name, String configName, String settingLabel, double power,
                          DcMotorSimple.Direction direction, double robotSign, String meaning) {
        Device d = new Device(name, settingLabel, power);
        d.powerScale = robotSign;
        d.meaning = meaning;
        try {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, configName);
            m.setDirection(direction);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
            d.hw = m;
            d.encoder = m;
        } catch (RuntimeException e) {
            d.hw = null;
        }
        devices.add(d);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) selected = (selected - 1 + devices.size()) % devices.size();
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % devices.size();
        Device cur = devices.get(selected);
        double step = STEPS[stepIndex];

        if (gamepad1.aWasPressed()) cur.on = !cur.on;
        if (gamepad1.dpadRightWasPressed()) cur.power = round(Math.min(1.0, cur.power + step));
        if (gamepad1.dpadLeftWasPressed()) cur.power = round(Math.max(0.0, cur.power - step));
        if (gamepad1.xWasPressed()) stepIndex = (stepIndex + 1) % STEPS.length;
        if (gamepad1.bWasPressed()) flipDirection(cur);
        if (gamepad1.yWasPressed()) {
            for (Device d : devices) d.on = false;
            message = "Everything off";
        }

        boolean anyOn = false;
        for (Device d : devices) {
            if (d.hw != null) d.hw.setPower(d.on ? d.power * d.powerScale : 0.0);
            anyOn |= d.hw != null && d.on;
        }
        // LEDs: RED the selected device is not in the configuration, YELLOW something is running, else off.
        leds.show(Leds.pick(cur.hw == null, false, anyOn));

        telemetry.addLine("UP/DOWN pick | A on/off | RIGHT/LEFT power | X step | B flip dir | Y all off");
        telemetry.addData("Step", "%.2f", STEPS[stepIndex]);
        telemetry.addLine("--------------------------------------------");
        for (int i = 0; i < devices.size(); i++) {
            Device d = devices.get(i);
            String cursor = i == selected ? ">> " : "   ";
            if (d.hw == null) {
                telemetry.addLine(cursor + d.name + ": not in config");
                continue;
            }
            String line = String.format(Locale.US, "%s%s: %s  pwr %.2f  %s",
                    cursor, d.name, d.on ? "ON " : "OFF", d.power,
                    d.hw.getDirection() == DcMotorSimple.Direction.REVERSE ? "REVERSE" : "FORWARD");
            if (d.encoder != null) line += String.format(Locale.US, "  %.0f t/s", d.encoder.getVelocity());
            telemetry.addLine(line);
        }
        if (!cur.meaning.isEmpty()) {
            telemetry.addLine("ON should: " + cur.meaning + ". If not, press B (it changes TeleOp too).");
        }
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.setMsTransmissionInterval(50);
        telemetry.update();
    }

    /** Flips the direction now and saves it, so TeleOp and autonomous use it too. */
    private void flipDirection(Device d) {
        if (d.hw == null) return;
        RobotSettings.Setting s = RobotSettings.find("Motor directions", d.settingLabel);
        if (s == null) { message = "No setting for " + d.name; return; }
        s.set(s.get() >= 0.5 ? 0 : 1);
        boolean reversed = s.get() >= 0.5;
        d.hw.setDirection(MotorDirections.of(reversed));
        boolean saved = RobotSettings.save();
        message = d.name + " now " + (reversed ? "REVERSE" : "FORWARD")
                + (saved ? " (saved)" : " (NOT saved: " + RobotSettings.problem() + ")");
    }

    private static double round(double v) { return Math.round(v * 100) / 100.0; }

    @Override
    public void stop() {
        for (Device d : devices) if (d.hw != null) d.hw.setPower(0);
    }
}
