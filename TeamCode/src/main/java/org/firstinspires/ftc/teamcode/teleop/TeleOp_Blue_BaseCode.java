package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** BLUE alliance version of {@link TeleOp_BaseCode}. */
@Disabled
@TeleOp(name = "Blue TeleOp", group = "26123 Blue")
public class TeleOp_Blue_BaseCode extends TeleOp_BaseCode {
    @Override protected boolean blueAlliance() { return true; }
}
