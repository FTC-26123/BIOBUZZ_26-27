import org.firstinspires.ftc.teamcode.subsystems.TurretAutoTune;
import org.firstinspires.ftc.teamcode.subsystems.TurretMath;
import org.firstinspires.ftc.teamcode.subsystems.TurretPid;
import org.firstinspires.ftc.teamcode.subsystems.TurretSafety;
import org.firstinspires.ftc.teamcode.subsystems.TurretSwitchLogic;

import java.util.Random;

/**
 * Laptop checks for the turret logic: the REAL TurretMath / TurretPid / TurretSafety / TurretSwitchLogic /
 * TurretAutoTune classes driving a simulated turret (inertia, friction, braking, a hard stop).
 * Run tools/turret/check-turret.ps1. Exits non-zero on the first failure.
 */
public final class TurretChecks {
    private static int checks;

    private static void check(boolean ok, String what) {
        checks++;
        if (!ok) throw new AssertionError(what);
    }

    private static TurretPid.Gains gains(double kP, double kD, double kS, double kV) {
        TurretPid.Gains g = new TurretPid.Gains();
        g.kP = kP;
        g.kD = kD;
        g.kS = kS;
        g.kV = kV;
        return g;
    }

    public static void main(String[] args) {
        travel();
        limitsNeverCrossed();
        feedforwardHelpsTracking();
        safetyFaults();
        noFalseFaults();
        switchHomingAndCalibration();
        autoTune();
        voltageCompensatedTune();
        System.out.println("PASS " + checks + " turret checks");
    }

    private static double R(double deg) { return Math.toRadians(deg); }

    private static double D(double rad) { return Math.toDegrees(rad); }

    private static void travel() {
        double lo = R(-270), hi = R(270);
        check(Math.abs(D(TurretMath.closestInTravel(R(20), 0, Double.NaN, lo, hi)) - 20) < 1e-9, "+20 not -340");
        check(Math.abs(D(TurretMath.closestInTravel(R(190), R(170), Double.NaN, lo, hi)) - 190) < 1e-9,
                "170 -> 190 goes the short way when allowed");
        check(Math.abs(D(TurretMath.closestInTravel(R(280), R(260), Double.NaN, lo, hi)) + 80) < 1e-9,
                "260 -> 280 past a 270 limit goes the long way to -80");
        check(Math.abs(D(TurretMath.closestInTravel(R(180), 0, Double.NaN, R(-90), R(90))) - 90) < 1e-9,
                "unreachable target waits at a limit");
        // Target near directly behind: once going one way, a 10 deg wobble must not flip it the other way.
        double first = TurretMath.closestInTravel(R(181), 0, Double.NaN, lo, hi);
        // Turret still near 0 (+2), target wobbles to 179: going round +179 would now be 6 deg shorter.
        double then = TurretMath.closestInTravel(R(179), R(2), first, lo, hi);
        check(Math.signum(first) == Math.signum(then), "sticks with the chosen way round");
        check(Math.abs(D(TurretMath.wrapPastLimit(R(285), lo, hi)) + 75) < 1e-9, "wrap past limit 285 -> -75");
        // Dead zone: limits 150 / 150 leave 150..210 (= -210..-150) out of reach.
        check(!TurretMath.reachable(R(180), R(-150), R(150)), "180 is in the dead zone of +/-150 limits");
        check(TurretMath.reachable(R(140), R(-150), R(150)), "140 is reachable with +/-150 limits");
        check(TurretMath.reachable(R(180), lo, hi), "no dead zone with +/-270 limits");
        check(TurretMath.guardPower(0.5, 270, 0, -270, 270, 20, 0.5) == 0, "no outward power at the limit");
        check(TurretMath.guardPower(-0.5, 275, 0, -270, 270, 20, 0.5) == -0.5, "inward power allowed past it");
        check(TurretMath.guardPower(0.5, 260, 200, -270, 270, 20, 0.5) == 0, "brakes early when too fast to stop");
        check(TurretMath.guardPower(Double.NaN, 0, 0, -270, 270, 20, 0.5) == 0, "NaN power -> 0");
        check(TurretMath.guardPower(0.4, Double.NaN, 0, -270, 270, 20, 0.5) == 0, "unknown angle -> 0");
    }

    /** Full chain (shortest legal target -> PID -> guard) with random gains and targets never passes a limit. */
    private static void limitsNeverCrossed() {
        double worst = 0;
        for (int trial = 0; trial < 400; trial++) {
            Random r = new Random(trial);
            double left = 40 + r.nextDouble() * 300, right = 40 + r.nextDouble() * 300;
            TurretPid pid = new TurretPid();
            TurretPid.Gains g = gains(0.005 + r.nextDouble() * 0.08, r.nextDouble() * 0.003, r.nextDouble() * 0.12,
                    r.nextDouble() * 0.004);
            double maxPower = 0.3 + r.nextDouble() * 0.7;
            TurretSim sim = new TurretSim();
            double target = Double.NaN, maxSeen = 0, minSeen = 0;
            for (int move = 0; move < 40; move++) {
                double direction = -720 + r.nextDouble() * 1440;
                int loops = 5 + r.nextInt(80);
                for (int i = 0; i < loops; i++) {
                    target = D(TurretMath.closestInTravel(R(direction), R(sim.angle), R(target), R(-right), R(left)));
                    double p = pid.update(target - sim.angle, sim.speed, 0, 0.02, g);
                    p = Math.max(-maxPower, Math.min(maxPower, p));
                    p = TurretMath.guardPower(p, sim.angle, sim.speed, -right, left, 20, maxPower);
                    sim.step(p, 0.02);
                    maxSeen = Math.max(maxSeen, sim.angle - left);
                    minSeen = Math.max(minSeen, -right - sim.angle);
                }
            }
            worst = Math.max(worst, Math.max(maxSeen, minSeen));
        }
        System.out.printf("  worst overrun past a limit in 400 random runs: %.3f deg%n", worst);
        check(worst <= 0.5, "never more than 0.5 deg past a limit");
    }

    /** Robot spinning at 90 deg/s: kV feedforward must cut the tracking error. */
    private static void feedforwardHelpsTracking() {
        double[] error = new double[2];
        for (int withKv = 0; withKv < 2; withKv++) {
            TurretSim sim = new TurretSim();
            TurretPid pid = new TurretPid();
            TurretPid.Gains g = gains(0.02, 0.0008, 0.06, withKv == 1 ? 1.0 / 400 : 0);
            double sum = 0;
            int n = 0;
            for (int i = 0; i < 300; i++) {
                double t = i * 0.02;
                double target = 90 * t - 135;   // sweeping target, inside +/-270
                double p = pid.update(target - sim.angle, sim.speed, 90, 0.02, g);
                sim.step(Math.max(-1, Math.min(1, p)), 0.02);
                if (i > 100) {
                    sum += Math.abs(target - sim.angle);
                    n++;
                }
            }
            error[withKv] = sum / n;
        }
        System.out.printf("  tracking a 90 deg/s target: error %.2f deg without kV, %.2f deg with kV%n",
                error[0], error[1]);
        check(error[1] < error[0] * 0.6, "kV feedforward cuts the tracking error");
    }

    private static void safetyFaults() {
        // Motor wired backwards: PID drives it the wrong way -> fault quickly, before reaching a 270 limit from 0.
        TurretSim sim = new TurretSim();
        sim.sign = -1;
        TurretPid pid = new TurretPid();
        TurretSafety safety = new TurretSafety();
        TurretPid.Gains g = gains(0.02, 0.0005, 0.05, 0);
        double last = 0;
        String fault = null;
        double t = 0;
        for (int i = 0; i < 200 && fault == null; i++) {
            t = i * 0.02;
            fault = safety.check(last, sim.readSpeed(), t, false, 0.3);
            double p = Math.max(-0.4, Math.min(0.4, pid.update(90 - sim.readAngle(), sim.readSpeed(), 0, 0.02, g)));
            last = TurretMath.guardPower(p, sim.readAngle(), sim.readSpeed(), -270, 270, 20, 0.4);
            sim.step(last, 0.02);
        }
        check(fault != null && fault.contains("WRONG WAY"), "wrong-way motor is caught");
        System.out.printf("  wrong-way motor stopped after %.2f s at %.0f deg (limit 270)%n", t, sim.angle);
        check(Math.abs(sim.angle) < 200, "caught well before a limit");

        // Dead encoder: angle reads 0 forever while the turret really turns -> fault.
        sim = new TurretSim();
        sim.encoderDead = true;
        safety = new TurretSafety();
        pid = new TurretPid();
        fault = null;
        last = 0;
        for (int i = 0; i < 200 && fault == null; i++) {
            fault = safety.check(last, sim.readSpeed(), i * 0.02, false, 0.3);
            double p = Math.max(-0.4, Math.min(0.4, pid.update(90 - sim.readAngle(), sim.readSpeed(), 0, 0.02, g)));
            last = TurretMath.guardPower(p, sim.readAngle(), sim.readSpeed(), -270, 270, 20, 0.4);
            sim.step(last, 0.02);
        }
        check(fault != null && fault.contains("not turning"), "dead encoder is caught");
        System.out.printf("  dead encoder caught after the turret moved %.0f deg%n", sim.angle);
    }

    /** Hundreds of ordinary moves (steps, reversals, braking) must never raise a fault. */
    private static void noFalseFaults() {
        for (int trial = 0; trial < 200; trial++) {
            Random r = new Random(1000 + trial);
            TurretSim sim = new TurretSim();
            sim.kineticFriction = sim.staticFriction = 0.03 + r.nextDouble() * 0.1;
            TurretPid pid = new TurretPid();
            TurretPid.Gains g = gains(0.01 + r.nextDouble() * 0.04, r.nextDouble() * 0.002, sim.kineticFriction, 0);
            TurretSafety safety = new TurretSafety();
            double last = 0, target = 0, maxPower = 0.4, error = 0;
            for (int i = 0; i < 1500; i++) {
                if (i % 60 == 0) target = -200 + r.nextDouble() * 400;
                boolean exempt = Math.abs(error) < 5;
                String fault = safety.check(last, sim.speed, i * 0.02, exempt, Math.max(0.15,
                        Math.max(1.5 * g.kS, 0.75 * maxPower)));
                check(fault == null, "no false fault in normal driving (trial " + trial + ")");
                error = target - sim.angle;
                double p = Math.max(-maxPower, Math.min(maxPower, pid.update(error, sim.speed, 0, 0.02, g)));
                last = TurretMath.guardPower(p, sim.angle, sim.speed, -270, 270, 20, maxPower);
                sim.step(last, 0.02);
            }
        }
    }

    private static void switchHomingAndCalibration() {
        // Physical switches at -277 and +283 deg; the INIT zero estimate is 12 deg off.
        double cwAt = -277, ccwAt = 283, initError = 12;
        // Calibration: starts with the INIT zero (true forward), measures both switches.
        TurretSim sim = new TurretSim();
        sim.hardStop = 300;
        TurretSwitchLogic logic = new TurretSwitchLogic();
        logic.startCalibration(0);
        double last = 0;
        for (int i = 0; i < 3000 && logic.busy(); i++) {
            boolean cw = sim.angle <= cwAt, ccw = sim.angle >= ccwAt;
            double p = logic.step(sim.angle, sim.speed, cw, ccw, i * 0.02, last, -280, 280, 0.15, 0.35, 350);
            if (cw && p < 0) p = 0;
            if (ccw && p > 0) p = 0;
            last = p;
            sim.step(p, 0.02);
        }
        check(!logic.busy() && Math.abs(sim.angle) <= 4, "calibration finishes back at forward: " + logic.message());
        check(Math.abs(logic.cwSwitchDeg - cwAt) < 3 && Math.abs(logic.ccwSwitchDeg - ccwAt) < 3,
                "calibration measures both switches");
        System.out.printf("  calibration: switches measured at %.1f / %.1f (true %.0f / %.0f), limits %.0f / %.0f%n",
                logic.cwSwitchDeg, logic.ccwSwitchDeg, cwAt, ccwAt, logic.leftLimitDeg, logic.rightLimitDeg);

        // Homing with a 12 deg wrong INIT zero: the zero it reports makes the angle right.
        sim = new TurretSim();
        sim.hardStop = 300;
        sim.angle = 30;
        double offset = initError;   // reading = true - offset
        logic = new TurretSwitchLogic();
        logic.startHoming(true, 0);
        last = 0;
        double zero = Double.NaN;
        for (int i = 0; i < 1000 && logic.busy(); i++) {
            boolean cw = sim.angle <= cwAt, ccw = sim.angle >= ccwAt;
            double p = logic.step(sim.angle - offset, sim.speed, cw, ccw, i * 0.02, last, cwAt, ccwAt, 0.15, 0.35, 350);
            if (Double.isFinite(logic.zeroAtDeg())) zero = logic.zeroAtDeg();
            if (cw && p < 0) p = 0;
            if (ccw && p > 0) p = 0;
            last = p;
            sim.step(p, 0.02);
        }
        check(Double.isFinite(zero) && Math.abs(zero - ccwAt) < 1e-9, "homing reports the switch angle as the zero");
        check(Math.abs(sim.angle - ccwAt) < 6, "homing stops at the switch");

        // Broken switch: never clicks. Homing must stop by itself before the hard stop hurts anything.
        sim = new TurretSim();
        sim.hardStop = 300;
        logic = new TurretSwitchLogic();
        logic.startHoming(true, 0);
        last = 0;
        double t = 0;
        for (int i = 0; i < 1000 && logic.busy(); i++) {
            t = i * 0.02;
            double p = logic.step(sim.angle, sim.speed, false, false, t, last, cwAt, ccwAt, 0.15, 0.35, 350);
            last = p;
            sim.step(p, 0.02);
        }
        check(!logic.busy() && t < 13, "a broken switch stops homing: " + logic.message());
        System.out.printf("  broken switch: homing gave up after %.1f s (%s)%n", t, logic.message());
    }

    private static void voltageCompensatedTune() {
        for (double volts : new double[] {10.0, 11.0, 12.0, 13.0, 14.5}) {
            check(TurretMath.batteryReadyForTune(volts), "valid tuning voltage " + volts);
            for (double p : new double[] {-0.5, -0.2, 0, 0.2, 0.5}) {
                double duty = TurretMath.voltageCompensatedPower(p, volts);
                check(Math.abs(TurretMath.nominalPower(duty, volts) - p) < 1e-9,
                        "same delivered voltage at " + volts);
            }
        }
        check(TurretMath.voltageCompensatedPower(1, 10) == 1, "low battery saturation bounded");
        check(TurretMath.voltageCompensatedPower(0.5, Double.NaN) == 0, "invalid voltage cannot command power");
        check(!TurretMath.batteryReadyForTune(9.9), "low battery rejects tune");
        check(!TurretMath.batteryReadyForTune(Double.NaN), "invalid voltage rejects tune");
        check(!TurretMath.batteryReadyForTune(15), "implausible voltage rejects tune");
        for (double startV : new double[] {13.6, 12.0, 10.8}) {
            TurretAutoTune tune = new TurretAutoTune();
            TurretSim sim = new TurretSim();
            check(tune.start(0, -270, 270, 0), "voltage-aware tune starts");
            double duty = 0;
            for (int i = 0; i < 12000 && tune.running(); i++) {
                double t = i * 0.02;
                double volts = Math.max(10.0, startV - 0.005 * t - 0.15 * Math.abs(duty));
                double p = tune.update(sim.angle, sim.speed, t, TurretMath.nominalPower(duty, volts), 0.4);
                duty = TurretMath.guardPower(TurretMath.voltageCompensatedPower(p, volts),
                        sim.angle, sim.speed, -270, 270, 20, 0.4);
                sim.step(TurretMath.nominalPower(duty, volts), 0.02);
            }
            check(tune.phase() == TurretAutoTune.Phase.DONE, "voltage-aware tune finishes: " + tune.message());
            check(Math.abs(tune.kS - 0.06) < 0.018, "voltage-aware kS close");
            check(Math.abs(tune.kV - 1 / 400.0) / (1 / 400.0) < 0.12, "voltage-aware kV close");
        }
        TurretAutoTune aborted = new TurretAutoTune();
        aborted.start(0, -270, 270, 0);
        aborted.abort("battery below threshold");
        check(aborted.phase() == TurretAutoTune.Phase.FAILED && !aborted.running(), "fault cannot publish tuned gains");
    }

    private static void autoTune() {
        TurretSim sim = new TurretSim();
        TurretAutoTune tune = new TurretAutoTune();
        check(tune.start(0, -270, 270, 0), "auto-tune starts");
        double t = 0;
        for (int i = 0; i < 12000 && tune.running(); i++) {
            t = i * 0.02;
            double p = tune.update(sim.angle, sim.speed, t);
            p = TurretMath.guardPower(p, sim.angle, sim.speed, -270, 270, 20, 1);
            sim.step(p, 0.02);
        }
        check(tune.phase() == TurretAutoTune.Phase.DONE, "auto-tune finishes: " + tune.message());
        System.out.printf("  auto-tune in %.1f s: kS %.3f (true 0.06), kV %.5f (true %.5f), kP %.3f, kD %.4f%n",
                t, tune.kS, tune.kV, 1 / 400.0, tune.kP, tune.kD);
        check(Math.abs(tune.kS - 0.06) < 0.015, "kS close to the real friction");
        check(Math.abs(tune.kV - 1 / 400.0) / (1 / 400.0) < 0.1, "kV within 10% of the real value");
        // Use the tuned gains for a 90 deg move.
        TurretPid pid = new TurretPid();
        TurretPid.Gains g = gains(tune.kP, tune.kD, tune.kS, tune.kV);
        g.kStatic = tune.kStatic;
        sim.speed = 0;
        double start = sim.angle, target = start + 90, overshoot = 0, settled = Double.NaN;
        for (int i = 0; i < 200; i++) {
            double p = Math.max(-0.6, Math.min(0.6, pid.update(target - sim.angle, sim.speed, 0, 0.02, g)));
            sim.step(p, 0.02);
            overshoot = Math.max(overshoot, sim.angle - target);
            if (Math.abs(target - sim.angle) < 1 && Double.isNaN(settled)) settled = i * 0.02;
            if (Math.abs(target - sim.angle) >= 1) settled = Double.NaN;
        }
        System.out.printf("  tuned 90 deg move: within 1 deg after %.2f s, overshoot %.2f deg%n", settled, overshoot);
        check(Double.isFinite(settled) && settled < 1.5 && overshoot < 2, "tuned gains move cleanly");
    }
}
