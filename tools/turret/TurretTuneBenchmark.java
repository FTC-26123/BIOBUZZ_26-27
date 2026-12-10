import org.firstinspires.ftc.teamcode.subsystems.TurretAutoTune;
import org.firstinspires.ftc.teamcode.subsystems.TurretMath;
import org.firstinspires.ftc.teamcode.subsystems.TurretPid;

import java.util.Arrays;
import java.util.Locale;
import java.util.Random;

/**
 * How accurate is the turret auto-tune? Runs it on many random realistic turrets (different friction, speed,
 * inertia, cable pull, encoder steps, speed noise, uneven loop times) and reports:
 * kS and kV error against the true values, and how the tuned gains actually move the turret.
 * Run: tools/turret/check-turret.ps1 -Benchmark
 */
public final class TurretTuneBenchmark {
    public static void main(String[] args) {
        int runs = args.length > 0 ? Integer.parseInt(args[0]) : 60;
        double[] ksErr = new double[runs], kvErr = new double[runs], big = new double[runs], small = new double[runs],
                over = new double[runs], track = new double[runs], tuneTime = new double[runs];
        int done = 0;
        for (int i = 0; i < runs; i++) {
            TurretSim sim = TurretSim.realistic(500 + i);
            Random jitter = new Random(900 + i);
            TurretAutoTune tune = new TurretAutoTune();
            tune.start(sim.readAngle(), -270, 270, 0);
            double t = 0;
            while (tune.running() && t < 180) {
                double dt = 0.015 + jitter.nextDouble() * 0.012;
                t += dt;
                double p = tune.update(sim.readAngle(), sim.readSpeed(), t);
                p = TurretMath.guardPower(p, sim.readAngle(), sim.readSpeed(), -270, 270, 20, 1);
                sim.step(p, dt);
            }
            tuneTime[i] = t;
            if (tune.phase() != TurretAutoTune.Phase.DONE) {
                ksErr[i] = kvErr[i] = big[i] = small[i] = over[i] = track[i] = Double.NaN;
                TurretSim d = TurretSim.realistic(500 + i);
                System.out.printf(Locale.US, "  run %d: %s | static %.3f kinetic %.3f spring %.5f tau %.2f top %.0f%n", i,
                        tune.message(), d.staticFriction, d.kineticFriction, d.cableSpring, d.tau, d.top);
                continue;
            }
            done++;
            ksErr[i] = 100 * (tune.kS - sim.kineticFriction) / sim.kineticFriction;
            kvErr[i] = 100 * (tune.kV - sim.trueKv()) / sim.trueKv();
            TurretPid.Gains g = new TurretPid.Gains();
            g.kP = tune.kP;
            g.kD = tune.kD;
            g.kS = tune.kS;
            g.kV = tune.kV;
            g.kStatic = tune.kStatic;
            double[] r90 = step(TurretSim.realistic(500 + i), g, 90);
            double[] r10 = step(TurretSim.realistic(500 + i), g, 10);
            big[i] = r90[0];
            small[i] = r10[0];
            over[i] = Math.max(r90[1], r10[1]);
            track[i] = tracking(TurretSim.realistic(500 + i), g);
        }
        System.out.printf(Locale.US, "Auto-tune finished on %d of %d random realistic turrets%n", done, runs);
        report("kS error vs real (moving) friction, %", ksErr, true);
        report("kV error vs real, %", kvErr, true);
        report("90 deg move: time to within 1 deg, s", big, false);
        report("10 deg move: time to within 1 deg, s", small, false);
        report("overshoot, deg", over, false);
        report("tracking a 90 deg/s target: average error, deg", track, false);
        report("time to tune, s", tuneTime, false);
    }

    /** {time to settle within 1 deg (and stay), overshoot} for a step from 0. */
    static double[] step(TurretSim sim, TurretPid.Gains g, double size) {
        TurretPid pid = new TurretPid();
        double overshoot = 0, settled = Double.NaN;
        for (int i = 0; i < 200; i++) {
            double t = i * 0.02;
            double a = sim.readAngle();
            double p = Math.max(-0.6, Math.min(0.6, pid.update(size - a, sim.readSpeed(), 0, 0.02, g)));
            sim.step(p, 0.02);
            overshoot = Math.max(overshoot, sim.angle - size);
            if (Math.abs(size - sim.angle) < 1) {
                if (Double.isNaN(settled)) settled = t;
            } else {
                settled = Double.NaN;
            }
        }
        return new double[] {Double.isNaN(settled) ? 4 : settled, overshoot};
    }

    static double tracking(TurretSim sim, TurretPid.Gains g) {
        TurretPid pid = new TurretPid();
        sim.angle = -135;
        double sum = 0;
        int n = 0;
        for (int i = 0; i < 300; i++) {
            double target = -135 + 90 * i * 0.02;
            double p = Math.max(-1, Math.min(1, pid.update(target - sim.readAngle(), sim.readSpeed(), 90, 0.02, g)));
            sim.step(p, 0.02);
            if (i > 100) {
                sum += Math.abs(target - sim.angle);
                n++;
            }
        }
        return sum / n;
    }

    static void report(String name, double[] values, boolean signed) {
        double[] v = Arrays.stream(values).filter(Double::isFinite).sorted().toArray();
        if (v.length == 0) return;
        double mean = Arrays.stream(v).map(x -> signed ? Math.abs(x) : x).average().orElse(Double.NaN);
        System.out.printf(Locale.US, "  %-48s typical %7.2f   median %7.2f   worst %7.2f%n", name, mean,
                v[v.length / 2], signed ? Math.max(Math.abs(v[0]), Math.abs(v[v.length - 1])) : v[v.length - 1]);
    }
}
