package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.UpShootFourParkAuto;

@Autonomous(name = "Blue UP: Shoot 4 + Park", group = "26123 Blue")
public final class BlueUpShoot4Park extends UpShootFourParkAuto {
    @Override protected boolean blue() { return true; }
}
