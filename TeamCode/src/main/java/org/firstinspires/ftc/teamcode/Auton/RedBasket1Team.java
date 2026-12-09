package org.firstinspires.ftc.teamcode.Auton;

import org.firstinspires.ftc.teamcode.Auton.cycles.CycleRoute;
import org.firstinspires.ftc.teamcode.Auton.cycles.ThirtySecondAuto;


public final class RedBasket1Team extends ThirtySecondAuto {
    @Override protected CycleRoute.Start startingPoint() { return CycleRoute.Start.RED_EAST; }
    @Override protected CycleRoute.Strategy strategy() { return CycleRoute.Strategy.NO_FLOWERS; }
    @Override protected CycleRoute.Lineup lineup() { return CycleRoute.Lineup.BASKET_ONE_TEAM; }
}
