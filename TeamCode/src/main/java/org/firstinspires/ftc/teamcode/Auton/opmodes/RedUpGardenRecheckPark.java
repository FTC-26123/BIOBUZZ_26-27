package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.UpGardenAuto;

@Autonomous(name = "Red UP: Shoot 3 + Garden + Shoot if UP + Park", group = "26123 Red")
public final class RedUpGardenRecheckPark extends UpGardenAuto {
    @Override protected boolean blue() { return false; }
    @Override protected boolean otherSide() { return false; }
}
