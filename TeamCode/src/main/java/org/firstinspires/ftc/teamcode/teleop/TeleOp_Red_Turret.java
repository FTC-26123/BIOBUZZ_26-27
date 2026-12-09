package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** RED alliance version of {@link TeleOp_TurretBaseCode}. */
@Disabled
@TeleOp(name = "Red Turret TeleOp", group = "26123 Red")
public class TeleOp_Red_Turret extends TeleOp_TurretBaseCode {
    @Override protected boolean blueAlliance() { return false; }
}
