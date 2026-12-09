package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** BLUE alliance version of {@link TeleOp_TurretBaseCode}. */
@Disabled
@TeleOp(name = "Blue Turret TeleOp", group = "26123 Blue")
public class TeleOp_Blue_Turret extends TeleOp_TurretBaseCode {
    @Override protected boolean blueAlliance() { return true; }
}
