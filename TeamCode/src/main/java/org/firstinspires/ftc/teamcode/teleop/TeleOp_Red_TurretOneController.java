package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED alliance version of {@link TeleOp_TurretOneController}. */
@Disabled
@TeleOp(name = "Red Turret TeleOp One Controller", group = "26123 Red")
public class TeleOp_Red_TurretOneController extends TeleOp_TurretOneController {
    @Override protected boolean blueAlliance() { return false; }
}
