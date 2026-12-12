package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.ParkOnlyAuto;

@Autonomous(name = "Blue DOWN: Park Only", group = "26123 Blue")
public final class BlueDownParkOnly extends ParkOnlyAuto {
    @Override protected boolean blue() { return true; }
    @Override protected org.firstinspires.ftc.teamcode.Auton.AutoField.Side side() { return org.firstinspires.ftc.teamcode.Auton.AutoField.Side.DOWN; }
}
