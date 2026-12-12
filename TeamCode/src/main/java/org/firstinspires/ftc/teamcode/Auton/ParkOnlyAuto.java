package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.math.Pose;

/** Drive only: from this side's start straight round the frame and just into the zone from our side. */
public abstract class ParkOnlyAuto extends BioBuzzAutoBase {
    @Override protected String planName() { return "Park only"; }

    @Override
    protected void begin() {
        aimAt(side());
        beginPark(follower.pose(), "Parking");
    }

    @Override
    protected void step(double now, Pose p) { }
}
