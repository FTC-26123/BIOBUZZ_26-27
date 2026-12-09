package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Direction of every motor and servo on the robot, in ONE place. Each one can be flipped from the Driver Station:
 * Robot Settings OpMode > "Motor directions" (or the Motor/Servo Tester OpMode, B button). TeleOp, autonomous,
 * the Pedro follower and the test OpModes all read these, so one flip fixes it everywhere.
 *
 * <p>true = REVERSE, false = FORWARD. The values below are the code defaults.
 */
public final class MotorDirections {
    private MotorDirections() { }

    public static boolean FRONT_LEFT_REVERSED = true;
    public static boolean FRONT_RIGHT_REVERSED = false;
    public static boolean BACK_LEFT_REVERSED = true;
    public static boolean BACK_RIGHT_REVERSED = false;
    public static boolean INTAKE_REVERSED = true;
    public static boolean TRANSFER_REVERSED = false;
    public static boolean WINDMILL_REVERSED = false;
    public static boolean SHOOTER_REVERSED = false;
    /** Turret motor: true if positive power turns it clockwise. */
    public static boolean TURRET_REVERSED = false;

    public static DcMotorSimple.Direction of(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    public static DcMotorSimple.Direction frontLeft()  { RobotSettings.ensureLoaded(); return of(FRONT_LEFT_REVERSED); }
    public static DcMotorSimple.Direction frontRight() { RobotSettings.ensureLoaded(); return of(FRONT_RIGHT_REVERSED); }
    public static DcMotorSimple.Direction backLeft()   { RobotSettings.ensureLoaded(); return of(BACK_LEFT_REVERSED); }
    public static DcMotorSimple.Direction backRight()  { RobotSettings.ensureLoaded(); return of(BACK_RIGHT_REVERSED); }
    public static DcMotorSimple.Direction intake()     { RobotSettings.ensureLoaded(); return of(INTAKE_REVERSED); }
    public static DcMotorSimple.Direction transfer()   { RobotSettings.ensureLoaded(); return of(TRANSFER_REVERSED); }
    public static DcMotorSimple.Direction windmill()   { RobotSettings.ensureLoaded(); return of(WINDMILL_REVERSED); }
    public static DcMotorSimple.Direction shooter()    { RobotSettings.ensureLoaded(); return of(SHOOTER_REVERSED); }
    public static DcMotorSimple.Direction turret()     { RobotSettings.ensureLoaded(); return of(TURRET_REVERSED); }

    /** Sets the four drive motors' directions (order: front left, front right, back left, back right). */
    public static void applyDrive(DcMotorSimple fl, DcMotorSimple fr, DcMotorSimple bl, DcMotorSimple br) {
        fl.setDirection(frontLeft());
        fr.setDirection(frontRight());
        bl.setDirection(backLeft());
        br.setDirection(backRight());
    }
}
