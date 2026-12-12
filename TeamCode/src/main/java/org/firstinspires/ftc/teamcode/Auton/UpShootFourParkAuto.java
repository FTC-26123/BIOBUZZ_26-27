package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.math.Pose;

/**
 * UP side: drive straight forward to the shot mark (flywheel spinning, turret tracking our raised cell), shoot all
 * the preloaded balls (starting while still rolling onto the mark if SHOOT_WHILE_MOVING), then park, entering the
 * zone from the UP side.
 */
public abstract class UpShootFourParkAuto extends BioBuzzAutoBase {
    private boolean onMark, shooting;

    @Override protected AutoField.Side side() { return AutoField.Side.UP; }

    @Override protected String planName() { return "Shoot 4 + Park"; }

    @Override
    protected void begin() {
        aimAt(AutoField.Side.UP);
        spinUp();
        onMark = true;   // shoots from the start spot: no drive first
        shooting = false;
        say("Shooting from the start spot");
    }

    @Override
    protected void step(double now, Pose p) {
        if (!onMark) onMark = driveDone(now, p);
        if (!shooting && (onMark || nearMark(p, AutoField.UP_SHOT))) {
            beginVolley(AutoConfig.BALLS, AutoField.UP_SHOT, false);
            shooting = true;
            say("Shooting " + AutoConfig.BALLS);
        }
        if (shooting && updateVolley(now)) beginPark(p, "Volley done (" + volleyResult() + "): parking");
    }
}
