import java.util.Random;

/**
 * Simulated turret for the laptop checks: degrees, power -1..1. Inertia (time constant), friction (higher to start
 * than to keep moving), braking, a hard stop, and optionally the things a real turret adds: encoder steps, speed
 * noise, a cable that pulls back like a spring, and a backwards motor or dead encoder for fault tests.
 */
final class TurretSim {
    double angle, speed;
    double top = 400, tau = 0.08;
    double kineticFriction = 0.06, staticFriction = 0.06;
    double cableSpring = 0;          // power pulling back toward 0 per degree
    double hardStop = 1e9;
    double ticksPerDeg = 0;          // 0 = perfect encoder
    double speedNoise = 0;           // deg/s, random each read
    double sign = 1;                 // -1 = motor wired backwards
    boolean encoderDead;
    private final Random random;

    TurretSim() { this(0); }

    TurretSim(long seed) { random = new Random(seed); }

    double readAngle() {
        if (encoderDead) return 0;
        return ticksPerDeg > 0 ? Math.round(angle * ticksPerDeg) / ticksPerDeg : angle;
    }

    double readSpeed() {
        if (encoderDead) return 0;
        return speed + (speedNoise > 0 ? random.nextGaussian() * speedNoise : 0);
    }

    void step(double power, double dt) {
        double p = power * sign - cableSpring * angle;
        double effective;
        if (Math.abs(speed) < 1) {
            effective = Math.abs(p) > staticFriction ? p - Math.copySign(kineticFriction, p) : 0;
        } else {
            effective = p - Math.copySign(kineticFriction, speed);
        }
        double timeConstant = power == 0 ? tau / 2 : tau;
        double next = speed + (top * effective - speed) * dt / timeConstant;
        // Friction can stop the turret but never push it backwards: it sticks at zero speed.
        boolean reversed = speed != 0 && Math.signum(next) != Math.signum(speed);
        speed = reversed && Math.abs(p) <= staticFriction ? 0 : next;
        if (power == 0 && Math.abs(speed) < 1 && Math.abs(p) <= staticFriction) speed = 0;
        angle += speed * dt;
        if (Math.abs(angle) > hardStop) {
            angle = Math.copySign(hardStop, angle);
            speed = 0;
        }
    }

    /** A random but believable turret, with all the real-world mess turned on. */
    static TurretSim realistic(long seed) {
        Random r = new Random(seed);
        TurretSim s = new TurretSim(seed);
        s.top = 200 + r.nextDouble() * 400;
        s.tau = 0.04 + r.nextDouble() * 0.12;
        s.kineticFriction = 0.03 + r.nextDouble() * 0.12;
        s.staticFriction = s.kineticFriction * (1 + r.nextDouble() * 0.6);
        s.cableSpring = r.nextDouble() * 0.0002;
        s.ticksPerDeg = 1425.1 * 176 / 64 / 360.0;
        s.speedNoise = 1 + r.nextDouble() * 3;
        return s;
    }

    /** The true kV of this turret: power per deg/s. */
    double trueKv() { return 1 / top; }
}
