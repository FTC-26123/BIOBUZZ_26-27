package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/**
 * UP side, with our garden:
 * <ol>
 *   <li>Forward to the UP shot mark, shoot {@link AutoConfig#GARDEN_FIRST_VOLLEY} (3) balls, keep the last one.</li>
 *   <li>Turn round, line up on the garden, slow pass with the intake running that takes only
 *       {@link AutoConfig#GARDEN_BALLS} (3) of the 4 balls (it stops before the one in the corner).</li>
 *   <li>Back to the UP shot mark while the Limelight looks at our UP cell.
 *       <ul>
 *         <li>Still UP: shoot everything we hold, then park.</li>
 *         <li>Not UP: {@code otherSide() == false} -> park. {@code otherSide() == true} -> drive up the left lane to
 *             the DOWN-side shot mark, check that cell is UP (it should be, now that ours tipped) and shoot
 *             there, then park.</li>
 *       </ul></li>
 * </ol>
 * Parking always enters the zone from the UP side (where this robot started). Every step is cut short by the
 * parking rule if time runs low.
 */
public abstract class UpGardenAuto extends BioBuzzAutoBase {
    /** true = when our UP cell has tipped, go and shoot into the other cell instead of parking. */
    protected abstract boolean otherSide();

    private enum S { FIRST_VOLLEY, TO_GARDEN, SWEEP, DWELL, RETURN, CHECK, SECOND_VOLLEY, TO_OTHER, CHECK_OTHER, OTHER_VOLLEY }
    private S s;
    private boolean onMark, shooting;
    private double since;

    @Override protected AutoField.Side side() { return AutoField.Side.UP; }

    @Override
    protected String planName() {
        return otherSide() ? "Shoot 3, garden, shoot UP cell (else other cell), park"
                : "Shoot 3, garden, shoot if still UP, park";
    }

    @Override
    protected void begin() {
        aimAt(AutoField.Side.UP);
        spinUp();
        onMark = true;   // shoots from the start spot: no drive first
        shooting = false;
        s = S.FIRST_VOLLEY;
        say("Shooting from the start spot");
    }

    @Override
    protected void step(double now, Pose p) {
        switch (s) {
            case FIRST_VOLLEY:
                if (!onMark) onMark = driveDone(now, p);
                if (!shooting && (onMark || nearMark(p, AutoField.UP_SHOT))) {
                    beginVolley(AutoConfig.GARDEN_FIRST_VOLLEY, AutoField.UP_SHOT, false);
                    shooting = true;
                    say("Shooting the first " + AutoConfig.GARDEN_FIRST_VOLLEY);
                }
                if (shooting && updateVolley(now)) {
                    if (now + gardenRoundTripSeconds(p) + AutoConfig.HIVE_CHECK_SEC + AutoConfig.PARK_MARGIN_SEC
                            + estimatedVolleySeconds(AutoConfig.BALLS)
                            >= AutoConfig.PARK_BY_SEC) {
                        beginPark(p, "No time for the garden: parking");
                    } else {
                        // Flywheel off for the garden: the intake must never push the kept ball into a spinning wheel.
                        shooter.stop();
                        drive(AutoField.toGarden());
                        s = S.TO_GARDEN;
                        say("To our garden");
                    }
                }
                break;

            case TO_GARDEN:
                if (driveDone(now, p)) {
                    intake.start();
                    drive(AutoField.gardenSweep());
                    s = S.SWEEP;
                    say("Slow pass: taking " + AutoConfig.GARDEN_BALLS + " balls");
                }
                break;

            case SWEEP:
                if (driveDone(now, p)) {
                    since = now;
                    s = S.DWELL;
                }
                break;

            case DWELL:
                if (now - since >= AutoConfig.GARDEN_DWELL_SEC) {
                    intake.stop();
                    spinUp();   // back up to speed on the way to the mark
                    aimAt(AutoField.Side.UP);
                    drive(AutoField.gardenToUpShot());
                    onMark = shooting = false;
                    s = S.RETURN;
                    say("Back to the shot mark, checking our UP cell");
                }
                break;

            case RETURN:
                if (!onMark) onMark = driveDone(now, p);
                if (hive.confirmedUp(now) && (onMark || nearMark(p, AutoField.UP_RETURN_SHOT))) {
                    startSecond(true, "Still UP: shooting");
                } else if (hive.confirmedDown(now)) {
                    notUp(now, p, "Our cell tipped DOWN");
                } else if (onMark) {
                    since = now;
                    s = S.CHECK;
                }
                break;

            case CHECK:
                if (hive.confirmedUp(now)) {
                    startSecond(true, "Still UP: shooting");
                } else if (hive.confirmedDown(now)) {
                    notUp(now, p, "Our cell tipped DOWN");
                } else if (now - since >= 2 * AutoConfig.HIVE_CHECK_SEC) {
                    // Not seen (ball in front of the lens, camera glitch): go by what was last seen this match.
                    // Never seen at all = still UP, as at the start. A cell seen DOWN stops the volley.
                    if (hive.lastConfirmed(now) < 0) notUp(now, p, "Our cell was last seen DOWN");
                    else startSecond(false, "Cell not in view: last seen UP, shooting (stops if it shows DOWN)");
                } else if (now - since >= AutoConfig.HIVE_CHECK_SEC) {
                    note("Cell not in view yet: still looking");
                }
                break;

            case SECOND_VOLLEY:
                if (!onMark) onMark = driveDone(now, p);
                if (updateVolley(now)) {
                    if (otherSide() && volleyResult().startsWith("cell went DOWN")) notUp(now, p, "Cell tipped mid-volley");
                    else beginPark(p, "Volley done (" + volleyResult() + "): parking");
                }
                break;

            case TO_OTHER:
                if (!onMark) onMark = driveDone(now, p);
                if (hive.confirmedUp(now) && (onMark || nearMark(p, AutoField.DOWN_RETURN_SHOT))) {
                    beginVolley(AutoConfig.BALLS, AutoField.DOWN_RETURN_SHOT, true);
                    s = S.OTHER_VOLLEY;
                    say("Other cell is UP: shooting");
                } else if (onMark) {
                    since = now;
                    s = S.CHECK_OTHER;
                }
                break;

            case CHECK_OTHER:
                if (hive.confirmedUp(now)) {
                    beginVolley(AutoConfig.BALLS, AutoField.DOWN_RETURN_SHOT, true);
                    s = S.OTHER_VOLLEY;
                    say("Other cell is UP: shooting");
                } else if (hive.confirmedDown(now)) {
                    beginPark(p, "Other cell is DOWN too: parking");
                } else if (now - since >= 2 * AutoConfig.HIVE_CHECK_SEC) {
                    // Not seen: ours tipped DOWN, so this one went UP. Shoot; it stops if this cell shows DOWN.
                    beginVolley(AutoConfig.BALLS, AutoField.DOWN_RETURN_SHOT, false, true);
                    s = S.OTHER_VOLLEY;
                    say("Other cell not in view (ours tipped, so it is UP): shooting");
                }
                break;

            case OTHER_VOLLEY:
                if (!onMark) onMark = driveDone(now, p);
                if (updateVolley(now)) beginPark(p, "Volley done (" + volleyResult() + "): parking");
                break;
        }
    }

    private void startSecond(boolean needUp, String why) {
        spinUp();
        beginVolley(AutoConfig.BALLS, AutoField.UP_RETURN_SHOT, needUp, true);
        s = S.SECOND_VOLLEY;
        say(why);
    }

    /** Our UP cell is not up (or could not be seen). */
    private void notUp(double now, Pose p, String why) {
        if (!otherSide()) {
            beginPark(p, why + ": parking");
            return;
        }
        List<AutoField.Waypoint> trip = AutoField.upShotToDownShot();
        double need = routeSeconds(p, trip) + AutoConfig.HIVE_CHECK_SEC + Math.max(3.0, estimatedVolleySeconds(AutoConfig.BALLS))
                + parkSecondsFrom(AutoField.DOWN_RETURN_SHOT) + AutoConfig.PARK_MARGIN_SEC;
        if (now + need >= AutoConfig.PARK_BY_SEC) {
            beginPark(p, why + ", no time for the other cell: parking");
            return;
        }
        aimAt(AutoField.Side.DOWN);
        spinUp();
        drive(trip);
        onMark = false;
        s = S.TO_OTHER;
        say(why + ": going to the other cell");
    }

    /** Garden trip + slow pass + dwell + back to the mark + park from the mark (seconds). */
    private double gardenRoundTripSeconds(Pose p) {
        List<AutoField.Waypoint> trip = new ArrayList<>(AutoField.toGarden());
        trip.add(AutoField.gardenSweep());
        trip.addAll(AutoField.gardenToUpShot());
        return routeSeconds(p, trip) + AutoConfig.GARDEN_DWELL_SEC + parkSecondsFrom(AutoField.UP_RETURN_SHOT);
    }
}
