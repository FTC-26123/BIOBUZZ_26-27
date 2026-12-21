import org.firstinspires.ftc.teamcode.subsystems.BallisticIntercept;
import org.firstinspires.ftc.teamcode.subsystems.ControlExperiments;
import org.firstinspires.ftc.teamcode.subsystems.FeedRecovery;
import org.firstinspires.ftc.teamcode.Auton.AutoTimeBudget;
import java.util.Random;

public class ControlChecks {
    private static int checks;
    private static void require(boolean ok, String message) {
        checks++;
        if (!ok) throw new AssertionError(message);
    }
    private static void near(double got, double expected, double tolerance, String message) {
        require(Math.abs(got - expected) <= tolerance, message + " got=" + got + " expected=" + expected);
    }
    public static void main(String[] args) {
        double a = Math.toRadians(60), g = 386.09;
        BallisticIntercept.Solution stationary = BallisticIntercept.solve(80, 0, 0, 0, 20, 4, a);
        require(stationary != null, "stationary valid");
        near(stationary.bearingRad, 0, 1e-8, "stationary bearing");
        near(stationary.ballSpeedInPerSec,
                Math.sqrt(g * 76 * 76 / (2 * Math.pow(Math.cos(a), 2) * (76 * Math.tan(a) - 20))),
                1e-5, "stationary formula");
        require(BallisticIntercept.solve(10, 0, 0, 0, 100, 4, a) == null, "impossible height");
        require(BallisticIntercept.solve(80, 0, Double.NaN, 0, 20, 4, a) == null, "invalid velocity");
        Random random = new Random(26123);
        int solved = 0;
        double sumMiss = 0;
        for (int i = 0; i < 1000; i++) {
            double dx = 35 + random.nextDouble() * 85, dy = random.nextDouble() * 50 - 25;
            double vx = random.nextDouble() * 70 - 35, vy = random.nextDouble() * 70 - 35;
            double height = 15 + random.nextDouble() * 10, off = random.nextDouble() * 6;
            BallisticIntercept.Solution s = BallisticIntercept.solve(dx, dy, vx, vy, height, off, a);
            if (s == null) continue;
            solved++;
            double horizontal = s.ballSpeedInPerSec * Math.cos(a);
            double x = (off + horizontal * s.flightSec) * Math.cos(s.bearingRad) + vx * s.flightSec;
            double y = (off + horizontal * s.flightSec) * Math.sin(s.bearingRad) + vy * s.flightSec;
            double z = s.ballSpeedInPerSec * Math.sin(a) * s.flightSec - g * s.flightSec * s.flightSec / 2;
            double miss = Math.sqrt(Math.pow(x-dx,2)+Math.pow(y-dy,2)+Math.pow(z-height,2));
            near(miss, 0, 1e-5, "intercept residual");
            sumMiss += miss;
        }
        require(solved >= 980, "typical geometry solved: " + solved);
        require(ControlExperiments.visionWeight(4, 0.5, 0.02, 0) >
                ControlExperiments.visionWeight(1, 9, 0.2, 3), "good data weighted higher");
        near(ControlExperiments.visionWeight(0, 0, 0, 0), 0, 0, "no tag rejected");
        near(ControlExperiments.gainScale(0,0.75),0.75,1e-8,"near gain");
        near(ControlExperiments.gainScale(90,0.75),1,1e-8,"far gain");
        FeedRecovery r = new FeedRecovery();
        near(r.remainingReleaseSec(1.0, 0.10), 0.10, 1e-8, "closed gate predicts full delay");
        r.open(1);
        near(r.remainingReleaseSec(1.04, 0.10), 0.06, 1e-8, "remaining feed flight decreases");
        near(r.remainingReleaseSec(1.10, 0.10), 0, 1e-8, "release deadline reached");
        near(r.remainingReleaseSec(1.30, 0.10), 0, 0, "delay never negative");
        near(r.extraDuty(1.10,0.10,0.06,0,30),0.06,1e-8,"pulse at contact");
        near(r.extraDuty(1.10,0.10,0.06,-31,30),0,0,"overspeed inhibits");
        near(r.extraDuty(1.30,0.10,0.06,0,30),0,0,"pulse expires");
        r.clear();
        near(r.remainingReleaseSec(1.30,0.10),0.10,1e-8,"reset restores full delay");
        near(r.extraDuty(1.10,0.10,0.06,0,30),0,0,"closed gate cancels pulse");
        AutoTimeBudget budget = new AutoTimeBudget();
        budget.observeRoute(2,4);
        require(budget.routeSeconds(3)>3,"slow route raises reserve");
        budget.observeShotInterval(1.5);
        require(budget.volleySeconds(3,1)>3,"slow shots raise reserve");
        require(budget.affordableBalls(24,29.5,3,4,1)==2,"budget caps balls");
        require(budget.affordableBalls(29,29.5,3,4,1)==0,"park deadline dominates");
        System.out.printf(java.util.Locale.US,"PASS: %d checks, %d/1000 typical geometries solved; mean model residual %.9f in%n",checks,solved,sumMiss/solved);
        System.out.println("Synthetic model only; no claim of robot accuracy or comparative match results.");
    }
}
