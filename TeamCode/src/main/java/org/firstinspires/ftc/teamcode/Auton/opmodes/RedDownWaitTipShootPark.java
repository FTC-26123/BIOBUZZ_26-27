package org.firstinspires.ftc.teamcode.Auton.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Auton.DownWaitForTipAuto;

@Autonomous(name = "Red DOWN: Wait for Tip, Shoot + Park", group = "26123 Red")
public final class RedDownWaitTipShootPark extends DownWaitForTipAuto {
    @Override protected boolean blue() { return false; }
}
