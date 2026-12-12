package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.DownWaitForTipAuto;

@Autonomous(name = "Blue DOWN: Wait for Tip, Shoot + Park", group = "26123 Blue")
public final class BlueDownWaitTipShootPark extends DownWaitForTipAuto {
    @Override protected boolean blue() { return true; }
}
