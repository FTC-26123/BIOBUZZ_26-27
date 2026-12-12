package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.UpGardenAuto;

@Autonomous(name = "Red UP: Shoot 3 + Garden + UP or Other Cell + Park", group = "26123 Red")
public final class RedUpGardenOtherCell extends UpGardenAuto {
    @Override protected boolean blue() { return false; }
    @Override protected boolean otherSide() { return true; }
}
