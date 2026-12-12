package org.firstinspires.ftc.teamcode.autonomous.turret;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Driver Station options are sampled only during INIT and latch when START is pressed. */
@Autonomous(name = "Turret Auto Menu", group = "26123 Turret")
public final class TurretAutoMenu extends TurretTwoTipAuto {
    private boolean blue, lowered;
    private int goal = 1;
    private boolean up, down;

    @Override protected boolean blueAlliance() { return blue; }
    @Override protected boolean loweredStart() { return lowered; }
    @Override protected int tipGoal() { return goal; }

    @Override protected void selectPlanInInit() {
        if (gamepad1.x) blue = true;
        if (gamepad1.b) blue = false;
        if (gamepad1.dpad_left) lowered = false;
        if (gamepad1.dpad_right) lowered = true;
        if (gamepad1.dpad_up && !up) goal = Math.min(1, goal + 1);
        if (gamepad1.dpad_down && !down) goal = Math.max(0, goal - 1);
        up = gamepad1.dpad_up;
        down = gamepad1.dpad_down;
        telemetry.addLine("X Blue / B Red | Left Raised / Right Lowered");
        telemetry.addLine("Up: 1 Tip + Park | Down: Park Only | Y: Set turret zero");
    }
}
