package org.firstinspires.ftc.teamcode.autonomous.turret;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Waits for the lowered starting cell to rise, then shoots the preload and parks. */
@Autonomous(name = "Lowered Hive - Preload + Park", group = "26123 Turret")
public final class LoweredHivePreloadPark extends TurretTwoTipAuto {
    private boolean blue;

    @Override protected boolean blueAlliance() { return blue; }
    @Override protected boolean loweredStart() { return true; }
    @Override protected int tipGoal() { return 1; }

    @Override
    protected void selectPlanInInit() {
        if (gamepad1.x) blue = true;
        if (gamepad1.b) blue = false;
        telemetry.addLine("X: Blue | B: Red | Y: Set forward turret zero");
        telemetry.addLine("Start on the lowered-hive side with 3 preload pollen.");
    }
}
