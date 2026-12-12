"""Phase G shooter + hood (decisions #45-#50). Load: fusion_helpers, geom_check, fasteners, turret, turret_f, then this.

Frame: everything is modelled in the robot frame with the turret at 0 deg (shot direction +Y). "y" below is turret-local
(world Y = TURRET_Y + y), Z is world height, X is world X. Parts are inserted into 50_Turret at identity (or at a
placement matrix for vendor parts) and held by as-built joints to TurretPlate, so they turn with the turret.

Layout (#46/#47):
  Flywheel shaft 2106-4008-1680 along X at A = (SH_FLY_Y, SH_FLY_Z) in 1611 bearings in both side plates: two Gecko 72
  (3613) at X +/-14, two goBILDA 3628 steel flywheels at +/-29, 1309 hubs at +/-37, 2 x 1522-0010-0080 to the bearings.
  Both flywheel motors (YJ 6000, 5203-2402-0001) face the LEFT side plate; one serpentine 107T HTD belt
  (3412-0009-0535, modelled #14) wraps the flywheel pulley and both motor pulleys in plane SH_BP (left, outside).
  Hood: 6 passive rollers (56-HoodRoller, PETG core + TPU skin, 2 x 1611 each) on R = SH_ROLL_R round A, from HOOD_MIN
  every SH_ROLL_PITCH; the 6th (rearmost, lowest) roller sits on the PIVOT shaft (2106-4008-1440, in 1611 bearings in
  both side plates). Hood arms 56-HoodArm-R/-L clamp the pivot shaft (hex) and hold the 5 roller shafts (2106-4008-0960,
  fixed in the arms' hex holes). Closed (delta 0) every roller squeezes the ball HOOD_SQUEEZE against the Gecko; the hood
  opens by up to SH_HOOD_OPEN about the pivot (front rollers lift away -> earlier release, steeper shot).
  Servo 2 (2000-0025-0003) outside the right plate in 56-ServoMount: 1906-0025-0032 hub + 2302-0014-0048 pinion meshes
  the printed 56-HoodSector (pitch R SH_SECTOR_R = 3 x pinion) clamped to the pivot shaft by a 1309 hub. Hard stops:
  two bosses on 55-SidePlate-R's outer face stop the sector at delta 0 and SH_HOOD_OPEN + 0.5 deg.
  3 x 55-Tie (printed, M4 + nylock in side traps) tie the side plates; the plates' foot pads take the 4 ring-gear screws.
"""
import math, json, os
import adsk.core, adsk.fusion

VARS_G = [
    ('HOOD_MIN', '40 deg', '#45 flattest launch angle = front hood roller (hood closed)'),
    ('HOOD_MAX', '60 deg', '#45 steepest launch angle (hood opened SH_HOOD_OPEN), to be calibrated on the rig'),
    ('SH_FLY_Y', '68.5 mm', '#46 flywheel axis, turret-local Y (ahead of the turret axis)'),
    ('SH_FLY_Z', 'TURRET_ORIGIN_Z + TP_T + 45 mm', '#46 flywheel axis height (steel flywheel 4 mm over the turret plate)'),
    ('SH_PL_X', '56 mm', '#46 side plate inner faces at X +/-'),
    ('SH_PL_T', '6 mm', '#46 side plate thickness (PETG-CF)'),
    ('SH_ROLL_D', '22 mm', '#47 hood roller OD (PETG core + 2 mm TPU skin)'),
    ('SH_ROLL_R', 'GECKO_D / 2 + BALL_D - HOOD_SQUEEZE + SH_ROLL_D / 2', '#47 hood roller centres from the flywheel axis'),
    ('SH_ROLL_PITCH', '12.8 deg', '#47 hood roller spacing (>= 3 mm between the spinning rollers)'),
    ('SH_HOOD_OPEN', '8 deg', '#47 hood travel about the pivot roller'),
    ('SH_ARM_X', '40 mm', '#47 hood arm inner faces at X +/-'),
    ('SH_SECTOR_R', '57.6 mm', '#47 hood sector pitch radius (MOD 0.8, 3:1 to the 48T servo pinion)'),
    ('SH_M1_Y', '-93.5 mm', '#46 flywheel motor 1 axis, turret-local Y'),
    ('SH_M1_Z', 'SH_FLY_Z - 13 mm', '#46 flywheel motor 1 axis height (can 3.8 mm over the stop-post top band)'),
    ('SH_M2_Z', 'SH_FLY_Z + 42 mm', '#46 flywheel motor 2 axis height'),
    ('SH_BELT_TEETH', '107', '#46 serpentine flywheel belt 3412-0009-0535 (A, M1, M2 on 24T)'),
]
XO = 6.0           # side plate thickness (SH_PL_T)
ROLL_X = 35.0      # roller tube half length
ARM_T = 6.0
BRG = (0.0, 4.8)   # 1611 local y: body from 0, flange face 4.8
HUB_C = (-3.93, 17.67, -14.38, -4.37)   # 1309: axis Z through (x, y); bottom z, face z
SH_AX = (6.967, -43.354)                # 2106: axis local Y through (z, x) -> (q_i, q_j) for k = 1
SH_Y0, SH_CLIP = 23.21, (26.71, 27.43)  # 2106: shaft end, e-clip faces (local y)
P24 = (9.96, 21.381, 28.792)            # 3414-4008-0024: mid plane x, axis (y, z)
MOT = (92.855, -11.08, -37.17)          # 5203: face y, axis (z -> q_i, x -> q_j)
UM = None          # set to 00_Variables' unitsManager to build a part in a fresh document (no param sync)
CACHE = os.path.join(os.environ.get('TEMP', '.'), 'shooter_clock.json')


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def solve_m2(um):
    """SH_M2_Y (turret-local) so that A-M1-M2 + 120 mm wrap = 5 x SH_BELT_TEETH (24T pulleys, convex hull)."""
    E = _E(um)
    A = (E('SH_FLY_Y'), E('SH_FLY_Z')); M1 = (E('SH_M1_Y'), E('SH_M1_Z')); z2 = E('SH_M2_Z')
    L = 5 * um.evaluateExpression('SH_BELT_TEETH', '') - 24 * 5
    f = lambda y: math.dist(A, M1) + math.dist(M1, (y, z2)) + math.dist((y, z2), A) - L
    lo, hi = -160.0, -60.0
    for _ in range(60):
        m = (lo + hi) / 2
        if f(m) > 0:
            lo = m
        else:
            hi = m
    return (lo + hi) / 2


def geo(um):
    E = _E(um); rad = lambda e: um.evaluateExpression(e, 'rad')
    TY = E('TURRET_Y'); A = (E('SH_FLY_Y'), E('SH_FLY_Z')); R = E('SH_ROLL_R')
    th = [rad('HOOD_MIN') + k * rad('SH_ROLL_PITCH') for k in range(6)]
    rolls = [(A[0] - R * math.sin(t), A[1] + R * math.cos(t)) for t in th]
    P = rolls[5]
    M1 = (E('SH_M1_Y'), E('SH_M1_Z')); M2 = M1
    pin = (P[0], P[1] + E('SH_SECTOR_R') + 19.2)
    XI = E('SH_PL_X'); XA = E('SH_ARM_X'); ZP = E('TURRET_ORIGIN_Z') + E('TP_T')
    return dict(TY=TY, A=A, R=R, th=th, rolls=rolls, P=P, M1=M1, M2=M2, pin=pin, XI=XI, XO=XI + XO, XA=XA, ZP=ZP,
                BP=-(XI + XO + 1.0 + 4.0 + 12.1 / 2), SR=E('SH_SECTOR_R'), open=rad('SH_HOOD_OPEN'))


# ------------------------------------------------------------------ temporary-BRep helpers (mm in, cm inside)
TB = lambda: adsk.fusion.TemporaryBRepManager.get()
U_, D_, I_ = (adsk.fusion.BooleanTypes.UnionBooleanType, adsk.fusion.BooleanTypes.DifferenceBooleanType,
              adsk.fusion.BooleanTypes.IntersectionBooleanType)


def P3(x, y, z):
    return adsk.core.Point3D.create(x / 10, y / 10, z / 10)


def cylx(x0, x1, y, z, r):
    return TB().createCylinderOrCone(P3(x0, y, z), r / 10, P3(x1, y, z), r / 10)


def boxyz(x0, x1, yc, zc, L, W, ang=0.0):
    """Box X x0..x1; in the YZ plane length L along angle ang (rad from +Y toward +Z), width W."""
    c, s = math.cos(ang), math.sin(ang)
    V = adsk.core.Vector3D.create
    return TB().createBox(adsk.core.OrientedBoundingBox3D.create(P3((x0 + x1) / 2, yc, zc), V(0, c, s), V(0, -s, c),
                                                                 L / 10, W / 10, abs(x1 - x0) / 10))


def rect(x0, x1, y0, y1, z0, z1):
    return boxyz(x0, x1, (y0 + y1) / 2, (z0 + z1) / 2, y1 - y0, z1 - z0)


def stadium(x0, x1, p, q, r):
    a = math.atan2(q[1] - p[1], q[0] - p[0]); L = math.dist(p, q)
    b = boxyz(x0, x1, (p[0] + q[0]) / 2, (p[1] + q[1]) / 2, L, 2 * r, a)
    for c in (p, q):
        TB().booleanOperation(b, cylx(x0, x1, c[0], c[1], r), U_)
    return b


def wedge(x0, x1, c, r0, r1, f0, f1):
    """Annular sector about c (y, z), radii r0..r1, angles f0..f1 (rad from +Y toward +Z, f1 - f0 < pi)."""
    w = cylx(x0, x1, c[0], c[1], r1)
    if r0 > 0:
        TB().booleanOperation(w, cylx(x0 - 1, x1 + 1, c[0], c[1], r0), D_)
    big = 4 * r1 + 50
    for f, sgn in ((f0, 1), (f1, -1)):
        n = (-math.sin(f) * sgn, math.cos(f) * sgn)        # normal into the kept side
        h = boxyz(x0 - 1, x1 + 1, c[0] + n[0] * big / 2, c[1] + n[1] * big / 2, 2 * big, big, f)
        TB().booleanOperation(w, h, I_)
    return w


def hexx(x0, x1, yc, zc, af=7.15, rr=4.1, ang=0.0):
    """REX bore along X: hex (flat normal at ang) intersected with a circle rr."""
    w = af / math.sqrt(3)
    h = None
    for k in range(3):
        b = boxyz(x0, x1, yc, zc, af, w, ang + k * math.pi / 3)
        if h is None:
            h = b
        else:
            TB().booleanOperation(h, b, U_)
    TB().booleanOperation(h, cylx(x0, x1, yc, zc, rr), I_)
    return h


def nut_trap_x(xc, yc, zc, down=True, af=7.2, t=5.0, slot=12.0):
    """Hex nylock trap (axis X) + slot to -Z (assembly from below)."""
    h = None
    w = af / math.sqrt(3)
    for k in range(3):
        b = boxyz(xc - t / 2, xc + t / 2, yc, zc, af, w, math.pi / 2 + k * math.pi / 3)
        h = b if h is None else (TB().booleanOperation(h, b, U_) and h)
    TB().booleanOperation(h, rect(xc - t / 2, xc + t / 2, yc - af / 2, yc + af / 2, zc - slot, zc), U_)
    return h


def finish(root, bodies, part_no, desc, mats):
    bf = root.features.baseFeatures.add(); bf.startEdit()
    for b, n in bodies:
        root.bRepBodies.add(b, bf).name = n
    bf.finishEdit()
    for i, m in enumerate(mats):
        _mat(root.bRepBodies.item(i), m)
    root.partNumber = part_no; root.description = desc
    return root.bRepBodies.item(0)


PETG = ('PETG', 'Plastic', 'ABS Plastic'); TPU = ('Rubber', 'Rubber, Neoprene', 'Plastic')


# ------------------------------------------------------------------ printed parts
def ring_holes(um):
    """Ring-gear tapped holes (world X, turret-local y) that the side plate feet clamp: X +/-56.57, y +/-33.94."""
    a = um.evaluateExpression('TURRET_ANG', 'rad')
    pts = []
    for lx, ly in [(sx * p, sy * q) for p, q in ((64.0, 16.0), (16.0, 64.0)) for sx in (1, -1) for sy in (1, -1)]:
        pts.append((lx * math.cos(a) - ly * math.sin(a), lx * math.sin(a) + ly * math.cos(a)))
    return [p for p in pts if abs(abs(p[0]) - 56.57) < 0.1]


TIES = [(-129.0, 265.0), (-125.0, 382.0), (-60.0, 388.0)]     # turret-local y, Z of the 3 tie axes
TIE_R = 7.0
EAR_T = 4.43       # 2000-0025-0003 ear block thickness (servo z 0 .. 4.43)
PAD_TOP = 261.0    # foot pad top: 0.6 mm under the left pivot bearing flange
HUB_GAP = 0.25     # 1309 clamp collar reaches 0.23 past its bottom face
MOUNT_WALLS = ((-70.0, -64.0), (-16.0, -10.0))                  # servo mount walls (turret-local y)
MOUNT_BOLTS = [(-77.0, 340.0), (-77.0, 384.0), (-3.0, 340.0), (-3.0, 384.0)]


def build_side_plate(design, side):
    """55-SidePlate-R (side +1) / -L (-1): 6 mm PETG-CF, outline y -137..92 (Z 257..320) + y -137..-8 (Z 300..396),
    foot pads on the 2 ring-gear holes, bearings at A and P, ties; left: both motor faces; right: servo-mount bolts and
    the two hood stop bosses on the outer face."""
    root = design.rootComponent; um = design.unitsManager; g = geo(um); TY = g['TY']; tb = TB()
    s = side; XI, XOo = g['XI'], g['XO']
    x0, x1 = (XI, XOo) if s > 0 else (-XOo, -XI)
    Y = lambda y: TY + y
    b = rect(x0, x1, Y(-137), Y(92), 257.0, 320.0)
    tb.booleanOperation(b, rect(x0, x1, Y(-137), Y(-8), 300.0, 396.0), U_)
    for (hx, hy) in ring_holes(um):
        if hx * s < 0:
            continue
        px0, px1 = (49.0, XOo) if s > 0 else (-XOo, -49.0)
        tb.booleanOperation(b, rect(px0, px1, Y(hy - 7), Y(hy + 7), g['ZP'], PAD_TOP), U_)
    if s > 0:   # hood stop bosses on the outer face (sector plane), radial contact faces
        P = (Y(g['P'][0]), g['P'][1]); op = math.degrees(g['open'])
        for f0, f1 in ((44.0, 64.0), (108.0 + op + 0.5, 134.0)):
            tb.booleanOperation(b, wedge(XOo - 0.01, XOo + 17.0, P, 25.0, 50.0, math.radians(f0), math.radians(f1)), U_)
    # holes
    A = (Y(g['A'][0]), g['A'][1]); P = (Y(g['P'][0]), g['P'][1])
    for c, flange_in in ((A, False), (P, s < 0)):
        if not flange_in:      # flange on the outer face: Ø14 pocket in the outer 4 mm, Ø16 clearance inside
            xa, xb = (XI + 2, XOo + 1) if s > 0 else (-XOo - 1, -XI - 2)
            tb.booleanOperation(b, cylx(xa, xb, c[0], c[1], 7.05), D_)
            xa, xb = (XI - 1, XI + 2.01) if s > 0 else (-XI - 2.01, -XI + 1)
            tb.booleanOperation(b, cylx(xa, xb, c[0], c[1], 8.0), D_)
        else:                  # left pivot: flange on the inner face, Ø14 pocket -60..-56, Ø10 lip
            tb.booleanOperation(b, cylx(-XI - 4, -XI + 1, c[0], c[1], 7.05), D_)
            tb.booleanOperation(b, cylx(-XOo - 1, -XI - 3.9, c[0], c[1], 5.0), D_)
    for (hx, hy) in ring_holes(um):
        if hx * s < 0:
            continue
        tb.booleanOperation(b, TB().createCylinderOrCone(P3(hx, Y(hy), g['ZP'] - 1), 0.215, P3(hx, Y(hy), PAD_TOP + 1), 0.215), D_)
        tb.booleanOperation(b, TB().createCylinderOrCone(P3(hx, Y(hy), g['ZP'] + 6.0), 0.425, P3(hx, Y(hy), PAD_TOP + 1), 0.425), D_)
    for ty, tz in TIES + [(-104.0, 380.0), (-92.0, 390.0)]:      # ties + Limelight mount cheeks (#50)
        tb.booleanOperation(b, cylx(x0 - 1, x1 + 1, Y(ty), tz, 2.15), D_)
    if s < 0:
        for k, (my, mz) in enumerate((g['M1'],)):
            k = 1      # #53 one motor: its face holes are slotted for belt tension
            tb.booleanOperation(b, cylx(x0 - 1, x1 + 1, Y(my), mz, 9.0), D_)        # gearbox pilot / shaft
            pts = [(8, 8), (8, -8), (-8, 8), (-8, -8), (0, 12), (0, -12)]
            for dy, dz in pts:
                if k == 1:     # M2: slots +/-1.5 along Y tension the serpentine belt (#46)
                    tb.booleanOperation(b, stadium(x0 - 1, x1 + 1, (Y(my + dy - 1.5), mz + dz), (Y(my + dy + 1.5), mz + dz), 2.15), D_)
                    tb.booleanOperation(b, stadium(x0 - 1, x0 + 0.5, (Y(my + dy - 1.5), mz + dz), (Y(my + dy + 1.5), mz + dz), 4.25), D_)
                else:
                    tb.booleanOperation(b, cylx(x0 - 1, x1 + 1, Y(my + dy), mz + dz, 2.15), D_)
                    tb.booleanOperation(b, cylx(x0 - 1, x0 + 0.5, Y(my + dy), mz + dz, 4.25), D_)   # head recess 0.5
    else:
        for by, bz in MOUNT_BOLTS + [(15.0, 295.0), (45.0, 295.0)]:     # servo mount + gate mount (#54)
            tb.booleanOperation(b, cylx(x0 - 1, x1 + 1, Y(by), bz, 2.15), D_)
        tb.booleanOperation(b, rect(x0 - 1, x1 + 1, Y(-8.2), Y(8.2), 261.8, 266.2), D_)   # gate slider window (#54)
    nm = '55-SidePlate-' + ('R' if s > 0 else 'L')
    desc = ('#46 PETG-CF 6 mm, 100 % infill round the bearings: flywheel + pivot bearings, foot pads on 2 ring-gear '
            'screws (2802-0004-0020), 3 ties; ' + ('servo mount + hood stop bosses' if s > 0 else 'both YJ 6000 faces (M2 slotted for belt tension)'))
    return finish(root, [(b, nm)], '26123-55-0' + ('1' if s > 0 else '2'), desc, [PETG])


def build_arm(design, side):
    """56-HoodArm-R/-L: 6 mm PETG-CF strip along the roller arc (closed), hex clamp on the pivot shaft, hex holes for
    the 5 roller shafts (right arm: blind pockets, 1 mm skin; left arm: through)."""
    root = design.rootComponent; g = geo(design.unitsManager); TY = g['TY']; tb = TB()
    s = side; XA = g['XA']
    x0, x1 = (XA, XA + ARM_T) if s > 0 else (-XA - ARM_T, -XA)
    pts = [(TY + y, z) for y, z in g['rolls']]
    b = None
    for p, q in zip(pts[:-1], pts[1:]):
        st = stadium(x0, x1, p, q, 12.0)
        b = st if b is None else (tb.booleanOperation(b, st, U_) and b)
    tb.booleanOperation(b, hexx(x0 - 1, x1 + 1, pts[5][0], pts[5][1]), D_)
    for p in pts[:5]:
        if s > 0:
            tb.booleanOperation(b, hexx(XA - 1, XA + ARM_T - 1.0, p[0], p[1]), D_)
        else:
            tb.booleanOperation(b, hexx(x0 - 1, x1 + 1, p[0], p[1]), D_)
    nm = '56-HoodArm-' + ('R' if s > 0 else 'L')
    return finish(root, [(b, nm)], '26123-56-0' + ('1' if s > 0 else '2'),
                  '#47 PETG-CF 100 %: hood arm, hex-clamped on the pivot shaft (2106-4008-1440); holds the 5 roller shafts (2106-4008-0960)', [PETG])


def build_roller(design):
    """56-HoodRoller (local: axis X, centred): PETG-CF core Ø14/Ø17 + 1 mm TPU skin to Ø19 (SH_ROLL_D, #56: 4.5 mm
    squeeze), 70 long; 1611 bearings pressed in both ends (Ø14 bore = bearing seat; the fixed shaft runs 3 mm clear)."""
    root = design.rootComponent; tb = TB()
    core = cylx(-ROLL_X, ROLL_X, 0, 0, 8.5); tb.booleanOperation(core, cylx(-ROLL_X - 1, ROLL_X + 1, 0, 0, 7.0), D_)
    skin = cylx(-ROLL_X + 1, ROLL_X - 1, 0, 0, 9.5); tb.booleanOperation(skin, cylx(-ROLL_X, ROLL_X, 0, 0, 8.5), D_)
    return finish(root, [(core, '56-HoodRoller'), (skin, 'Skin-TPU')], '26123-56-03',
                  '#47/#56 passive hood roller x6: PETG-CF core + 1 mm TPU 85A skin, OD 19 (4.5 mm ball squeeze), 2 x 1611-0514-4008 pressed in the ends', [PETG, TPU])


def build_tie(design):
    """55-Tie (local: axis X, centred): Ø14 x 112 printed tie between the side plates; M4 screw from each plate,
    nylock in a side trap 8 mm in from each end (slot opens to -Z)."""
    root = design.rootComponent; tb = TB(); um = design.unitsManager
    L = _E(um)('SH_PL_X')
    b = cylx(-L, L, 0, 0, TIE_R)
    for sg in (1, -1):
        e = sg * L
        tb.booleanOperation(b, cylx(e - sg * 16, e + sg * 1, 0, 0, 2.2), D_)
        tb.booleanOperation(b, nut_trap_x(e - sg * 10.5, 0, 0), D_)
    return finish(root, [(b, '55-Tie')], '26123-55-03', '#46 PETG-CF 100 %: side plate tie x3, 2802-0004-0020 + 2812 nylock each end', [PETG])


def build_belt3(design, A, M1, M2, xp, name, ri=18.527, ro=20.067, w=9.0):
    """3412-0009-0535: HTD 5M band (BELT_R_IN..BELT_R_OUT, BELT_W) round three equal 24T pulleys (world Y, Z), plane X xp."""
    root = design.rootComponent; tb = TB()
    C = [A, M1, M2]
    cy = sum(c[0] for c in C) / 3; cz = sum(c[1] for c in C) / 3

    def hull(r):
        h = None
        for i in range(3):
            p, q = C[i], C[(i + 1) % 3]
            st = stadium(xp - w / 2, xp + w / 2, p, q, r)
            h = st if h is None else (tb.booleanOperation(h, st, U_) and h)
        tri = cylx(xp - w / 2, xp + w / 2, cy, cz, 260)
        for i in range(3):
            p, q = C[i], C[(i + 1) % 3]
            a = math.atan2(q[1] - p[1], q[0] - p[0]); n = (-math.sin(a), math.cos(a))
            if (cy - p[0]) * n[0] + (cz - p[1]) * n[1] < 0:
                n = (-n[0], -n[1])
            hb = boxyz(xp - w, xp + w, p[0] + n[0] * 300, p[1] + n[1] * 300, 1200, 600, a)
            tb.booleanOperation(tri, hb, I_)
        tb.booleanOperation(h, tri, U_)
        return h
    band = hull(ro)
    tb.booleanOperation(band, hull(ri), D_)
    return finish(root, [(band, name)], name, '#14/#46 goBILDA 3412-0009-0535 (107T HTD 5M 9 mm) modelled from catalog size: serpentine round the flywheel and both motor pulleys', [TPU])


def build_sector(design, hub_holes):
    """56-HoodSector in X 73..79 (on the pivot 1309 hub face): disc r 22 + fan R 53 (64..108 deg about P) + teeth
    (MOD 0.8, pitch R SH_SECTOR_R) over 70..102 deg; Ø9 shaft hole, 4 x Ø4.3 on the hub's tapped pattern."""
    root = design.rootComponent; g = geo(UM or design.unitsManager); tb = TB()
    P = (g['TY'] + g['P'][0], g['P'][1]); x0, x1 = 73.0 + HUB_GAP, 79.0 + HUB_GAP; SR = g['SR']; m = 0.8
    b = cylx(x0, x1, P[0], P[1], 17.0)        # bottom 0.9 mm over the turret plate (round: static as it turns)
    tb.booleanOperation(b, wedge(x0, x1, P, 0, 53.0, math.radians(64), math.radians(108)), U_)
    tb.booleanOperation(b, wedge(x0, x1, P, 52.0, SR - 1.0, math.radians(70), math.radians(102)), U_)
    pitch = 2 * math.pi / (2 * SR / m)            # tooth angular pitch
    f = math.radians(86.0) - 9 * pitch
    while f <= math.radians(102.0):
        if f >= math.radians(70.0):
            r = SR - 1.0 + 0.9
            tb.booleanOperation(b, boxyz(x0, x1, P[0] + r * math.cos(f), P[1] + r * math.sin(f), 1.8 + 0.2, 1.1, f), U_)
        f += pitch
    tb.booleanOperation(b, cylx(x0 - 1, x1 + 1, P[0], P[1], 4.5), D_)
    for hy, hz in hub_holes:
        tb.booleanOperation(b, cylx(x0 - 1, x1 + 1, hy, hz, 2.15), D_)
    return finish(root, [(b, '56-HoodSector')], '26123-56-04',
                  '#47 PETG-CF 100 %: hood sector, 3:1 to the 48T servo pinion; 4 x 2802-0004-0010 into the 1309 hub on the pivot shaft; its edges hit the stop bosses on 55-SidePlate-R', [PETG])


def servo_frame(g):
    """World placement of the hood servo: spline axis along -X at the pinion, long axis along +Z (x0 = X of servo z 0)."""
    X0 = 98.0
    return X0, (g['TY'] + g['pin'][0], g['pin'][1])


def build_mount(design):
    """56-ServoMount: ear plate (X 89.25..95.25) with the topcase window and 4 ear holes, two walls back to the right
    plate, foot flanges on the plate's outer face with 2 x M4 each."""
    root = design.rootComponent; g = geo(UM or design.unitsManager); tb = TB(); TY = g['TY']
    X0, (Ys, Zp) = servo_frame(g); Zs = Zp + 10.0
    XOo = g['XO']; xe0, xe1 = X0 - EAR_T - 6.0, X0 - EAR_T
    Y = lambda y: TY + y
    b = rect(xe0, xe1, Y(-70), Y(-10), 324.0, 392.0)
    for w0, w1 in MOUNT_WALLS:
        tb.booleanOperation(b, rect(XOo, xe0 + 0.01, Y(w0), Y(w1), 324.0, 392.0), U_)
    tb.booleanOperation(b, rect(XOo, XOo + 6.0, Y(-83), Y(-64), 324.0, 392.0), U_)
    tb.booleanOperation(b, rect(XOo, XOo + 6.0, Y(-16), Y(3), 324.0, 392.0), U_)
    tb.booleanOperation(b, rect(xe0 - 1, xe1 + 1, Ys - 10.5, Ys + 10.5, Zp - 10.5, Zp + 30.5), D_)   # topcase x -20..20
    for dx in (24.0, -24.0):
        for dy in (5.0, -5.0):
            tb.booleanOperation(b, cylx(xe0 - 1, xe1 + 1, Ys + dy, Zs + dx, 2.25), D_)
            if dx < 0:      # near the 1906 hub: heads counterbored 2.5 mm
                tb.booleanOperation(b, cylx(xe0 - 1, xe0 + 2.5, Ys + dy, Zs + dx, 4.25), D_)
    for by, bz in MOUNT_BOLTS:
        tb.booleanOperation(b, cylx(XOo - 1, XOo + 7, Y(by), bz, 2.15), D_)
    return finish(root, [(b, '56-ServoMount')], '26123-56-05',
                  '#47 PETG-CF: hood servo (2000-0025-0003) mount on 55-SidePlate-R, 4 x 2802-0004-0014 + nylock in the ears, 4 x 2802-0004-0018 + nylock to the plate', [PETG])


# ------------------------------------------------------------------ placement
def ax_M(k, qi, qj, s, ref, Xt, Yw, Zw):
    """Vendor part whose local axis k (0 x, 1 y, 2 z) goes along s * world X; local axis (k+1)%3 -> world +Y,
    (k+2)%3 -> s * world Z. The local point (q_k = ref, q_i, q_j) lands on (Xt, Yw, Zw)."""
    e = [None] * 3
    i, j = (k + 1) % 3, (k + 2) % 3
    e[k] = (s, 0, 0); e[i] = (0, 1, 0); e[j] = (0, 0, s)
    q = [0.0] * 3; q[k] = ref; q[i] = qi; q[j] = qj
    O = [(Xt, Yw, Zw)[c] - sum(q[m] * e[m][c] for m in range(3)) for c in range(3)]
    M = adsk.core.Matrix3D.create()
    V = adsk.core.Vector3D.create
    M.setWithCoordinateSystem(P3(*O), V(*e[0]), V(*e[1]), V(*e[2]))
    return M


def turn_x(M, ang_deg, Yw, Zw):
    R = adsk.core.Matrix3D.create()
    R.setToRotation(math.radians(ang_deg), adsk.core.Vector3D.create(1, 0, 0), P3(0, Yw, Zw))
    Q = M.copy(); Q.transformBy(R); return Q


def jobs(um):
    """(name, sku, matrix, seat) for every shooter vendor part. seat = (fixed joint name, axis Y, Z) for a REX clock
    scan, or None. Custom parts are inserted at identity separately."""
    g = geo(um); TY = g['TY']; Y = lambda y: TY + y
    A = (Y(g['A'][0]), g['A'][1]); P = (Y(g['P'][0]), g['P'][1])
    XI = g['XI']; out = []
    sh = lambda L: '2106-4008-%04d' % L
    # flywheel shaft: e-clip inner face on the left pulley's outer face (-79.1)
    out.append(('ShFlyShaft', sh(1680), ax_M(1, SH_AX[0], SH_AX[1], 1, SH_CLIP[1], -79.1, *A), None))
    for s, t in ((1, 'R'), (-1, 'L')):
        out.append(('ShGecko' + t, '3626-0014-0072', ax_M(1, 0, 0, s, 0.0, s * (14.0 - HUB_GAP), *A), None))
        out.append(('ShSteel' + t, '3628-0032-0082', ax_M(1, 0, 0, s, 0.0, s * (32.0 - HUB_GAP), *A), None))
        out.append(('ShFlyHub' + t, '1309-0016-4008', ax_M(2, HUB_C[0], HUB_C[1], -s, HUB_C[3], s * (32.0 - HUB_GAP), *A), ('ShFlyShaft',) + A))
        for n, c in ((1, 46.0), (2, 54.0)):
            out.append(('ShFlySp%d%s' % (n, t), '1522-0010-0080', ax_M(1, 0, 0, s, 0.0, s * c, *A), ('ShFlyShaft',) + A))
        out.append(('ShFlyBrg' + t, '1611-0514-4008', ax_M(1, 0, 0, s, BRG[0], s * (XI + 2.0), *A), ('ShFlyShaft',) + A))
    out.append(('ShFlySpO', '1522-0010-0040', ax_M(1, 0, 0, -1, 0.0, -65.0, *A), ('ShFlyShaft',) + A))
    out.append(('ShFlyPul', '3414-4008-0024', ax_M(0, P24[1], P24[2], -1, P24[0], g['BP'], *A), ('ShFlyShaft',) + A))
    # motors (both face the left plate), pulleys in the belt plane
    for n, M in ((1, g['M1']),):
        out.append(('ShMotor%d' % n, '5203-2402-0001', ax_M(1, MOT[1], MOT[2], -1, MOT[0], -XI, Y(M[0]), M[1]), None))
        out.append(('ShMotPul%d' % n, '3414-4008-0024', ax_M(0, P24[1], P24[2], -1, P24[0], g['BP'], Y(M[0]), M[1]), ('ShMotor%d' % n, Y(M[0]), M[1])))
    # pivot shaft: e-clip outer face on the left plate bearing's inner race (-55)
    out.append(('ShPivShaft', sh(1440), ax_M(1, SH_AX[0], SH_AX[1], 1, SH_CLIP[0], -XI + 1.0, *P), None))
    out.append(('ShPivBrgR', '1611-0514-4008', ax_M(1, 0, 0, 1, BRG[0], XI + 2.0, *P), ('ShPivShaft',) + P))
    out.append(('ShPivBrgL', '1611-0514-4008', ax_M(1, 0, 0, 1, BRG[0], -XI - 4.0, *P), ('ShPivShaft',) + P))
    out.append(('ShPivSpR1', '1522-0010-0080', ax_M(1, 0, 0, 1, 0.0, 50.0, *P), ('ShPivShaft',) + P))
    out.append(('ShPivSpR2', '1522-0010-0040', ax_M(1, 0, 0, 1, 0.0, 56.0, *P), ('ShPivShaft',) + P))
    out.append(('ShPivSpL', '1522-0010-0080', ax_M(1, 0, 0, 1, 0.0, -50.28, *P), ('ShPivShaft',) + P))
    out.append(('ShPivHub', '1309-0016-4008', ax_M(2, HUB_C[0], HUB_C[1], 1, HUB_C[3], XI + XO + 1.0 + 10.0 + HUB_GAP, *P), ('ShPivShaft',) + P))
    # roller shafts (5) + bearings / spacers on all 6 rollers
    for k, (ry, rz) in enumerate(g['rolls']):
        C = (Y(ry), rz)
        host = 'ShPivShaft' if k == 5 else 'ShRollShaft%d' % k
        if k < 5:
            out.append(('ShRollShaft%d' % k, sh(960), ax_M(1, SH_AX[0], SH_AX[1], 1, SH_Y0 + 96.42, g['XA'] + 5.0, *C), None))
        for s, t in ((1, 'R'), (-1, 'L')):
            out.append(('ShRollBrg%d%s' % (k, t), '1611-0514-4008', ax_M(1, 0, 0, s, BRG[0], s * (ROLL_X - 4.0), *C), (host,) + C))
            out.append(('ShRollSp%d%s' % (k, t), '1522-0010-0040', ax_M(1, 0, 0, s, 0.0, s * (g['XA'] - 2.0), *C), (host,) + C))
    return out


def customs(um):
    """(name, folder, file, matrix) for printed / modelled parts (identity unless a local-frame part)."""
    g = geo(um); TY = g['TY']; I = adsk.core.Matrix3D.create()
    out = [('ShPlateR', '02_Printed', '55-SidePlate-R', I), ('ShPlateL', '02_Printed', '55-SidePlate-L', I),
           ('ShArmR', '02_Printed', '56-HoodArm-R', I), ('ShArmL', '02_Printed', '56-HoodArm-L', I),
           ('ShBelt', '01_Vendor/goBILDA', '3412-0009-0485', I), ('ShSector', '02_Printed', '56-HoodSector', I),
           ('ShMount', '02_Printed', '56-ServoMount', I)]
    for k, (ry, rz) in enumerate(g['rolls']):
        M = adsk.core.Matrix3D.create(); M.translation = adsk.core.Vector3D.create(0, (TY + ry) / 10, rz / 10)
        out.append(('ShRoller%d' % k, '02_Printed', '56-HoodRoller', M))
    for k, (ty, tz) in enumerate(TIES):
        M = adsk.core.Matrix3D.create(); M.translation = adsk.core.Vector3D.create(0, (TY + ty) / 10, tz / 10)
        out.append(('ShTie%d' % k, '02_Printed', '55-Tie', M))
    return out


def host_of(name):
    """Joint host for a placed part: hood parts follow the pivot shaft, the rest the turret plate."""
    if name.startswith(('ShArm', 'ShRoller', 'ShRollShaft', 'ShRollBrg', 'ShRollSp', 'ShSector')):
        return 'ShPivShaft'
    if name.startswith('ShMount'):
        return 'ShPlateR'
    if name.startswith('ShLL') and name != 'ShLLMount':
        return 'ShLLMount'
    if name.startswith('ShMotPul'):
        return 'ShMotor' + name[-1]
    return 'TurretPlate'


def load_cache():
    try:
        return json.load(open(CACHE))
    except Exception:
        return {}


def save_cache(c):
    json.dump(c, open(CACHE, 'w'))


def place_jobs(app, des, robot, names=None, limit=8, budget=40.0):
    """Insert the vendor jobs not yet present. REX parts are clocked by a scan once per (sku, sign of X axis, host
    shaft) and the angle is cached for the others. Returns placed names."""
    import time
    t0 = time.time()
    root = des.rootComponent; um = des.unitsManager
    occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    cache = load_cache(); out = []
    for name, sku, M, seat in jobs(um):
        if name in occ or (names and not any(name.startswith(n) for n in names)):
            continue
        if len(out) >= limit or time.time() - t0 > budget:
            break
        f = vendor(app, sku, robot)
        if seat is None:
            place_matrix(root, f, name, M, occ[host_of(name)])
        else:
            a = M.asArray()
            key = '%s|%d|%s' % (sku, 1 if a[0] + a[1] + a[2] > 0 else -1, 'mot' if seat[0].startswith('ShMotor') else 'rex')
            if key in cache:
                place_matrix(root, f, name, turn_x(M, cache[key], seat[1], seat[2]), occ[host_of(name)])
            else:
                ang, v = _seat(app, root, f, name, M, (0, seat[1] / 10, seat[2] / 10), occ[seat[0]], occ[host_of(name)], step=2.0)[:2]
                if not seat[0].startswith('ShMotor'):
                    cache[key] = ang; save_cache(cache)
                out.append((name, ang, round(v, 3)))
                occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
                continue
        out.append(name)
        occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    return out


def place_customs(app, des, robot, names=None):
    root = des.rootComponent
    occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    out = []
    for name, folder, fname, M in customs(des.unitsManager):
        if name in occ or (names and not any(name.startswith(n) for n in names)):
            continue
        f = robot
        for p in folder.split('/'):
            f = _sub(f, p)
        place_matrix(root, _sub(f, fname, True), name, M, occ[host_of(name)])
        occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
        out.append(name)
    return out


def rebuild(app, folder, name, builder):
    """Open a printed part top-level, drop its base-feature bodies, rebuild with builder(design), save."""
    d = open_top(app, name, folder)
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    root = des.rootComponent
    for bf in list(root.features.baseFeatures):
        bf.deleteMe()
    for b in list(root.bRepBodies):
        b.deleteMe()
    body = builder(des)
    d.save('rebuilt by shooter.py')
    bb = body.boundingBox
    return [round(v * 10, 2) for v in bb.minPoint.asArray()], [round(v * 10, 2) for v in bb.maxPoint.asArray()]


def servo_jobs(um):
    """(name, sku, matrix, host) for the hood servo, its 1906 hub and the 48T pinion (pinion clock set later)."""
    g = geo(um); X0, (Ys, Zp) = servo_frame(g)
    V = adsk.core.Vector3D.create
    M = adsk.core.Matrix3D.create()
    M.setWithCoordinateSystem(P3(X0, Ys, Zp + 10.0), V(0, 0, 1), V(0, 1, 0), V(-1, 0, 0))
    xg = 79.0 + HUB_GAP
    return [('ShServo', '2000-0025-0003', M, 'ShMount'),
            ('ShServoHub', '1906-0025-0032', ax_M(1, 0, 0, -1, 4.61, xg, Ys, Zp), 'ShServo'),
            ('ShPinion', '2302-0014-0048', ax_M(0, 0, 0, -1, -1.5, xg, Ys, Zp), 'ShServo')]


def new_doc_part(app, folder, name, builder, desc):
    """Build in a fresh document without the parameter sync (geo from UM) and save into folder."""
    nd = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(nd.products.itemByProductType('DesignProductType'))
    body = builder(des)
    f = robot_folder(app)
    for p in folder.split('/'):
        f = _sub(f, p)
    nd.saveAs(name, f, desc, '')
    bb = body.boundingBox
    return [round(v * 10, 2) for v in bb.minPoint.asArray()], [round(v * 10, 2) for v in bb.maxPoint.asArray()], round(body.volume * 1000, 1)


def hub_holes(hub_occ, wbodies):
    """World (Y, Z) of the small threaded/clearance holes parallel to X in a placed 1309 hub (16 mm pattern)."""
    out = []
    for b in wbodies(hub_occ):
        for f in b.faces:
            gg = f.geometry
            if gg.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and abs(abs(gg.axis.x) - 1) < 1e-6 and 1.4 < gg.radius * 10 < 2.4:
                p = (round(gg.origin.y * 10, 2), round(gg.origin.z * 10, 2))
                if p not in out:
                    out.append(p)
    return out


def fastener_items_g(des, wbodies):
    """(sku, host, kind, point, dir, name, flats) for the shooter (rule 4): foot screws into the ring gear, motor faces,
    ties, servo mount, servo ears, sector -> pivot hub, pinion -> 1906 hub."""
    um = des.unitsManager; g = geo(um); TY = g['TY']; Y = lambda y: TY + y
    r = des.rootComponent
    occ = {j.name: j.occurrenceOne for j in list(r.joints) + list(r.asBuiltJoints)}
    XI, XOo = g['XI'], g['XO']; out = []
    for i, (hx, hy) in enumerate(ring_holes(um)):
        out.append(('2802-0004-0020', 'TurretPlate', 'S', (hx, Y(hy), g['ZP'] + 6.0), (0, 0, -1), 'ShFootScr%d' % (i + 1), None))
    for n, (my, mz) in ((1, g['M1']),):
        for i, (dy, dz) in enumerate(((8, 8), (8, -8), (-8, 8), (-8, -8), (0, 12), (0, -12))):
            out.append(('2802-0004-0012', 'ShMotor%d' % n, 'S', (-XOo + 0.5, Y(my + dy), mz + dz), (1, 0, 0), 'ShMotScr%d-%d' % (n, i + 1), None))
    for k, (ty, tz) in enumerate(TIES):
        for sg, t in ((1, 'R'), (-1, 'L')):
            out.append(('2802-0004-0020', 'ShTie%d' % k, 'S', (sg * XOo, Y(ty), tz), (-sg, 0, 0), 'ShTieScr%d%s' % (k, t), None))
            out.append(('2812-0004-0007', 'ShTie%d' % k, 'N', (sg * (XI - 8.0), Y(ty), tz), (-sg, 0, 0), 'ShTieNut%d%s' % (k, t), (0, 0, 1)))
    for i, (by, bz) in enumerate(MOUNT_BOLTS):
        out.append(('2802-0004-0018', 'ShMount', 'S', (XOo + 6.0, Y(by), bz), (-1, 0, 0), 'ShMntScr%d' % (i + 1), None))
        out.append(('2812-0004-0007', 'ShMount', 'N', (XI, Y(by), bz), (-1, 0, 0), 'ShMntNut%d' % (i + 1), None))
    X0, (Ys, Zp) = servo_frame(g)
    for i, (dx, dy) in enumerate(((24, 5), (24, -5), (-24, 5), (-24, -5))):
        xh = X0 - EAR_T - 6.0 + (2.5 if dx < 0 else 0.0)
        out.append(('2802-0004-0014' if dx < 0 else '2802-0004-0016', 'ShMount', 'S', (xh, Ys + dy, Zp + 10.0 + dx), (1, 0, 0), 'ShEarScr%d' % (i + 1), None))
        out.append(('2812-0004-0007', 'ShServo', 'N', (X0, Ys + dy, Zp + 10.0 + dx), (1, 0, 0), 'ShEarNut%d' % (i + 1), (0, 0, 1)))
    for i, (hy, hz) in enumerate(hub_holes(occ['ShPivHub'], wbodies)):
        out.append(('2802-0004-0010', 'ShSector', 'S', (79.0 + HUB_GAP, hy, hz), (-1, 0, 0), 'ShSecScr%d' % (i + 1), None))
    for i, (hy, hz) in enumerate(hub_holes(occ['ShServoHub'], wbodies)[:4]):
        out.append(('2802-0004-0010', 'ShPinion', 'S', (73.0 + HUB_GAP, hy, hz), (1, 0, 0), 'ShPinScr%d' % (i + 1), None))
    return out


HOOD_GROUP = ('ShArm', 'ShRoller', 'ShRollShaft', 'ShRollBrg', 'ShRollSp', 'ShSector', 'ShSecScr', 'ShPivHub')
HOOD_SKIP = ('ShPinion', 'ShPinScr', 'ShServoHub', 'ShPivShaft', 'ShPivSp', 'ShPivBrg')


def hood_sweep(app, des, angles, clear=3.0, budget=40.0, key='hood'):
    """Hood parts turned about the pivot axis by each angle (deg) vs every other part (pinion / pivot stack skipped:
    they turn with it). Reports overlaps and gaps < clear. Resumable through _bb_cache."""
    import sys, time
    C = sys.modules.setdefault('_bb_cache', type(sys)('_bb_cache'))
    t0 = time.time(); root = des.rootComponent; g = geo(des.unitsManager)
    nm = {j.occurrenceOne.name: j.name for j in list(root.joints) + list(root.asBuiltJoints)}
    st = getattr(C, 'hs_' + key, None)
    if st is None:
        hood = [o for o in root.occurrences if nm.get(o.name, '').startswith(HOOD_GROUP)]
        rest = [o for o in root.occurrences if not nm.get(o.name, '').startswith(HOOD_GROUP + HOOD_SKIP)]
        HB = [b for o in hood for b in world_bodies(o)]
        st = {'H': HB, 'R': [(nm.get(o.name, o.name), world_bodies(o)) for o in rest], 'jobs': [(a, k) for a in angles for k in range(len(rest))],
              'i': 0, 'out': []}
        setattr(C, 'hs_' + key, st)
    tb = adsk.fusion.TemporaryBRepManager.get()
    P = (g['TY'] + g['P'][0], g['P'][1]); cur = None
    while st['i'] < len(st['jobs']) and time.time() - t0 < budget:
        a, k = st['jobs'][st['i']]; st['i'] += 1
        if cur is None or cur[0] != a:
            R = adsk.core.Matrix3D.create(); R.setToRotation(math.radians(a), adsk.core.Vector3D.create(1, 0, 0), P3(0, *P))
            hb = []
            for b in st['H']:
                x = tb.copy(b); tb.transform(x, R); hb.append(x)
            cur = (a, hb, bbox(hb))
        name, B = st['R'][k]
        if not B or not _boxes_near(cur[2], bbox(B), clear):
            continue
        v, w = overlap(cur[1], B)
        if v > 1e-3:
            st['out'].append((a, name, 'overlap', round(v, 2))); continue
        gp = gap(app, cur[1], B, clear + 0.5)
        if gp is not None and gp < clear:
            st['out'].append((a, name, 'gap', round(gp, 2)))
    return st['i'], len(st['jobs']), st['out']
