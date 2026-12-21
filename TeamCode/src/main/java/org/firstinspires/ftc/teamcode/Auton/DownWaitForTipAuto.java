package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.math.Pose;

/**
 * DOWN side: drive forward to the shot mark and watch our (lowered) cell with the Limelight. Balls are ONLY fed
 * while the camera has confirmed the cell UP (TIP_CONFIRM_SEC without a break). If it never tips, or the clock
 * reaches {@link AutoConfig#DOWN_PARK_ANYWAY_AT_SEC} (the last 5 seconds), it parks - even in the middle of a
 * volley.
 *
 * <p>Edge cases: the "park anyway" time is checked by the base class BEFORE this plan runs each loop (">=", so
 * exactly 25.000 s parks), so a tip confirmed in the same loop as - or after - that moment is never shot at. If the
 * cell swings back DOWN during the volley, feeding stops at once and the robot goes back to waiting with the balls
 * it still has.
 */
public abstract class DownWaitForTipAuto extends BioBuzzAutoBase {
    private enum S { TO_MARK, WAIT, SHOOT }
    private S s;
    private boolean onMark;
    private int ballsLeft;

    @Override protected AutoField.Side side() { return AutoField.Side.DOWN; }

    @Override protected String planName() { return "Wait for tip, shoot only if UP, park"; }

    @Override protected double parkAnywayAtSec() { return AutoConfig.DOWN_PARK_ANYWAY_AT_SEC; }

    @Override
    protected void begin() {
        aimAt(AutoField.Side.DOWN);
        if (AutoConfig.DOWN_SPIN_FLYWHEEL_WHILE_WAITING) spinUp();
        onMark = true;   // waits and shoots from the start spot; it only drives forward to park
        ballsLeft = AutoConfig.BALLS;
        s = S.WAIT;
        say("Waiting on the start spot for our cell to tip UP");
    }

    @Override
    protected void step(double now, Pose p) {
        if (!onMark) {
            onMark = driveDone(now, p);
            if (onMark && s == S.TO_MARK) {
                s = S.WAIT;
                say("Waiting for our cell to tip UP");
            }
        }
        switch (s) {
            case TO_MARK:
            case WAIT:
                note(String.format(java.util.Locale.US, "parks at %.1f s if it never tips", parkAnywayAtSec()));
                if (hive.confirmedUp(now) && (onMark || nearMark(p, AutoField.DOWN_SHOT)) && ballsLeft > 0) {
                    int affordable = affordableBalls(now, p, ballsLeft);
                    if (affordable == 0) { beginPark(p, "No time for another ball: parking"); break; }
                    spinUp();
                    beginVolley(affordable, AutoField.DOWN_SHOT, true);
                    s = S.SHOOT;
                    say("Cell is UP: shooting");
                }
                break;
            case SHOOT:
                if (!updateVolley(now)) break;
                ballsLeft -= volleyShots();
                if (ballsLeft > 0 && volleyResult().startsWith("cell went DOWN")) {
                    s = onMark ? S.WAIT : S.TO_MARK;
                    say("Cell went back DOWN: waiting again (" + ballsLeft + " left)");
                } else {
                    beginPark(p, "Volley done (" + volleyResult() + "): parking");
                }
                break;
        }
    }
}
