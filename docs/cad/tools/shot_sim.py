"""Spec 14.2 shot simulation (pure Python, no Fusion): hood angle + flywheel rpm for every distance.

Model: point mass with quadratic drag, RK4 in the vertical plane. POLLEN 71 mm / 26 g (team simulator profile
`pollenMass`), Cd 0.5, air 1.204 kg/m^3. Exit speed = EFF x flywheel surface speed (82 mm wheel), EFF 0.5 until the
shooter rig measures it (14.4). The ball leaves tangent to the flywheel at launch angle a, its centre
R_EXIT = FLY_D/2 + BALL_D/2 - HOOD_SQUEEZE/2 from the flywheel axis, i.e. at height AXIS_Z + R_EXIT cos(a) and
R_EXIT sin(a) behind the axis.

Target: HIVE upward CELL opening, bottom 30.6 in, 14 in tall, 20 in wide (spec 14.2). Distance = horizontal distance from
the flywheel axis to the opening plane. A shot scores when the ball centre crosses the plane between bottom + r and
top - r. Aim = middle.

Per distance (24..120 in, 6 in steps) the script picks, over hood angles 45..75 deg (1 deg steps), the angle whose
scoring rpm band is widest, then reports the rpm hitting the middle and the band as +/- % of it. Pass (14.2): every
distance has a solution in 45..75 deg, <= 5000 rpm, band >= +/-3 %, and it still scores at +/-1 hood step and +/-50 rpm.

Run: python shot_sim.py [axis_z_mm] [eff]      -> markdown table on stdout, JSON next to this file.
"""
import json, math, os, sys

G = 9.81
RHO = 1.204
CD = 0.5
BALL_D = 0.071
BALL_M = 0.026
FLY_D = 0.082
HOOD_SQUEEZE = 0.006
R_EXIT = FLY_D / 2 + BALL_D / 2 - HOOD_SQUEEZE / 2
IN = 0.0254
BOTTOM, HEIGHT = 30.6 * IN, 14 * IN
TOP = BOTTOM + HEIGHT
MID = BOTTOM + HEIGHT / 2
K = 0.5 * RHO * CD * math.pi * (BALL_D / 2) ** 2 / BALL_M


def fly(v, a_deg, axis_z, dist, dt=0.0005):
    """Height (m) of the ball centre when it crosses x = dist, or None if it never gets there."""
    a = math.radians(a_deg)
    x, z = -R_EXIT * math.sin(a), axis_z + R_EXIT * math.cos(a)
    vx, vz = v * math.cos(a), v * math.sin(a)

    def acc(vx, vz):
        s = math.hypot(vx, vz)
        return -K * s * vx, -G - K * s * vz
    t = 0
    while t < 4:
        if x >= dist:
            return z
        k1 = (vx, vz) + acc(vx, vz)
        k2v = (vx + k1[2] * dt / 2, vz + k1[3] * dt / 2); k2 = k2v + acc(*k2v)
        k3v = (vx + k2[2] * dt / 2, vz + k2[3] * dt / 2); k3 = k3v + acc(*k3v)
        k4v = (vx + k3[2] * dt, vz + k3[3] * dt); k4 = k4v + acc(*k4v)
        xn = x + dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        zn = z + dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        vx += dt / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
        vz += dt / 6 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3])
        if xn >= dist:   # interpolate the crossing
            f = (dist - x) / (xn - x)
            return z + f * (zn - z)
        x, z = xn, zn
        t += dt
        if z < 0:
            return None
    return None


def rpm_to_v(rpm, eff):
    return eff * rpm * 2 * math.pi / 60 * FLY_D / 2


def scores(h):
    return h is not None and BOTTOM + BALL_D / 2 <= h <= TOP - BALL_D / 2


def solve(dist, a, axis_z, eff, lo=500, hi=8000):
    """rpm hitting the middle (bisection on height; height rises with speed for these lobs), and the scoring band."""
    f = lambda r: (fly(rpm_to_v(r, eff), a, axis_z, dist) or -1) - MID
    if f(hi) < 0:
        return None
    a_, b_ = lo, hi
    if f(a_) > 0:
        return None
    for _ in range(40):
        m = (a_ + b_) / 2
        if f(m) < 0:
            a_ = m
        else:
            b_ = m
    rpm = (a_ + b_) / 2
    # band: walk down / up in 5 rpm steps while it still scores
    d_lo = rpm
    while d_lo > lo and scores(fly(rpm_to_v(d_lo - 5, eff), a, axis_z, dist)):
        d_lo -= 5
    d_hi = rpm
    while d_hi < hi and scores(fly(rpm_to_v(d_hi + 5, eff), a, axis_z, dist)):
        d_hi += 5
    return rpm, d_lo, d_hi


def table(axis_z=0.318, eff=0.5, a_min=45, a_max=75, rpm_max=5000):
    rows = []
    for d_in in range(24, 121, 6):
        dist = d_in * IN
        best = None
        for a in range(a_min, a_max + 1):
            s = solve(dist, a, axis_z, eff)
            if not s or s[0] > rpm_max:
                continue
            rpm, lo, hi = s
            band = min(rpm - lo, hi - rpm) / rpm * 100
            if best is None or band > best[2]:
                best = (a, rpm, band, lo, hi)
        if best is None:
            rows.append({'in': d_in, 'ok': False}); continue
        a, rpm, band, lo, hi = best
        robust = all(scores(fly(rpm_to_v(rpm + dr, eff), a + da, axis_z, dist)) for da in (-1, 0, 1) for dr in (-50, 0, 50)
                     if a_min <= a + da <= a_max)
        rows.append({'in': d_in, 'm': round(dist, 3), 'hood_deg': a, 'rpm': round(rpm), 'band_pct': round(band, 1),
                     'rpm_lo': lo, 'rpm_hi': hi, 'exit_mps': round(rpm_to_v(rpm, eff), 2), 'robust_1deg_50rpm': robust,
                     'ok': band >= 3 and robust})
    return rows


if __name__ == '__main__':
    z = float(sys.argv[1]) / 1000 if len(sys.argv) > 1 else 0.318
    e = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
    rows = table(z, e)
    print('axis Z %.3f m, eff %.2f, POLLEN %g g, Cd %g' % (z, e, BALL_M * 1000, CD))
    print('| in | hood deg | rpm | exit m/s | band +/-%% | +/-1 deg & 50 rpm | pass |')
    print('|---|---|---|---|---|---|---|')
    for r in rows:
        if not r['ok'] and 'rpm' not in r:
            print('| %d | - | - | - | - | - | FAIL |' % r['in']); continue
        print('| %d | %d | %d | %.2f | %.1f | %s | %s |' % (r['in'], r['hood_deg'], r['rpm'], r['exit_mps'], r['band_pct'],
                                                         'yes' if r['robust_1deg_50rpm'] else 'no', 'pass' if r['ok'] else 'FAIL'))
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'shot_table.json')
    json.dump({'axis_z_m': z, 'eff': e, 'rows': rows}, open(out, 'w'), indent=1)
