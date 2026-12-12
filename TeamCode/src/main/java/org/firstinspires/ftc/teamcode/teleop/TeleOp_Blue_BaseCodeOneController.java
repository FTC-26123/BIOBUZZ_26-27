package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** BLUE alliance version of {@link TeleOp_BaseCodeOneController}. */
@Disabled
@TeleOp(name = "Blue TeleOp One Controller", group = "26123 Blue")
public class TeleOp_Blue_BaseCodeOneController extends TeleOp_BaseCodeOneController {
    @Override protected boolean blueAlliance() { return true; }
}
