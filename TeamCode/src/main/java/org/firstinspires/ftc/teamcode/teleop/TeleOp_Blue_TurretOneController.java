package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** BLUE alliance version of {@link TeleOp_TurretOneController}. */
@Disabled
@TeleOp(name = "Blue Turret TeleOp One Controller", group = "26123 Blue")
public class TeleOp_Blue_TurretOneController extends TeleOp_TurretOneController {
    @Override protected boolean blueAlliance() { return true; }
}
