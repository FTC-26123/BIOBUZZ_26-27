package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.UpShootFourParkAuto;

@Autonomous(name = "Red UP: Shoot 4 + Park", group = "26123 Red")
public final class RedUpShoot4Park extends UpShootFourParkAuto {
    @Override protected boolean blue() { return false; }
}
