package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.ParkOnlyAuto;

@Autonomous(name = "Blue UP: Park Only", group = "26123 Blue")
public final class BlueUpParkOnly extends ParkOnlyAuto {
    @Override protected boolean blue() { return true; }
    @Override protected org.firstinspires.ftc.teamcode.Auton.AutoField.Side side() { return org.firstinspires.ftc.teamcode.Auton.AutoField.Side.UP; }
}
