package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.UpGardenAuto;

@Autonomous(name = "Blue UP: Shoot 3 + Garden + Shoot if UP + Park", group = "26123 Blue")
public final class BlueUpGardenRecheckPark extends UpGardenAuto {
    @Override protected boolean blue() { return true; }
    @Override protected boolean otherSide() { return false; }
}
