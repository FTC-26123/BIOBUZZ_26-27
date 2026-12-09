package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED alliance version of {@link TeleOp_BaseCodeOneControllerSpeedAdjust}. */
@Disabled
@TeleOp(name = "Red TeleOp One Controller Speed Adjust", group = "26123 Red")
public class TeleOp_Red_BaseCodeOneControllerSpeedAdjust extends TeleOp_BaseCodeOneControllerSpeedAdjust {
    @Override protected boolean blueAlliance() { return false; }
}
