package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.ParkOnlyAuto;

@Autonomous(name = "Red DOWN: Park Only", group = "26123 Red")
public final class RedDownParkOnly extends ParkOnlyAuto {
    @Override protected boolean blue() { return false; }
    @Override protected org.firstinspires.ftc.teamcode.Auton.AutoField.Side side() { return org.firstinspires.ftc.teamcode.Auton.AutoField.Side.DOWN; }
}
