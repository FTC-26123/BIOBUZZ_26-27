# Compact REX 8 mm lever collar (York quick-access style): 3 print-in-place bodies, no screws.
#   jaw A  - owns the main hinge pin and a latch peg
#   jaw B  - hinged to A at the top; carries the lever pivot at the bottom
#   lever  - over-center hook: swing it shut and its hook wall pulls the peg toward the pivot by SQUEEZE,
#            goes LOCK_DEG past dead center and rests on the peg (stop). Lift the tab to release.
# All dims mm (Fusion internal cm). Shaft: Ø8 round ∩ 7 mm hex (goBILDA 2106 STEP).
import adsk.core, adsk.fusion, math, struct
tb = adsk.fusion.TemporaryBRepManager.get()
S = 0.1
H = 6.0
ZA = (1.8, 4.2)            # cut band for outer knuckles
ZB = (2.2, 3.8)            # middle knuckle
G = 0.3                    # print-in-place clearance
BORE_D, BORE_AF = 8.2, 7.2
RO = 6.6
PM = (0.0, 7.0)            # main hinge
RK, RP = 2.6, 1.1          # knuckle / pin radius (both hinges)
SPLIT_TOP, SPLIT_BOT = 0.3, 1.0
PA = (-3.0, -7.8); R_PEG = 1.4      # latch peg on jaw A
PL = (3.6, -8.6)                    # lever pivot on jaw B
SQUEEZE = 1.0              # how far the hook pulls the peg toward the pivot at dead center (variant parameter)
LOCK_DEG = 5.0             # lever rests this far past dead center (bar on peg)
TB_BAR = 1.8               # lever bar thickness
TW = 1.6                   # hook wall thickness
T_TIP = -1.4               # hook wall reaches this far past the peg center line (toward the collar)
TAB = 2.2                  # thumb tab length past the hook
ID_DOTS = 0                # version dots on the tab
OPEN_PRINT = 50.0          # lever printed this far open


def P(x, y, z=0.0): return adsk.core.Point3D.create(x * S, y * S, z * S)
def V(x, y, z): return adsk.core.Vector3D.create(x, y, z)
def cyl(cx, cy, r, z0=0.0, z1=H): return tb.createCylinderOrCone(P(cx, cy, z0), r * S, P(cx, cy, z1), r * S)
def rbox(cx, cy, ang, lx, ly, z0=0.0, z1=H):
    a = math.radians(ang)
    o = adsk.core.OrientedBoundingBox3D.create(P(cx, cy, (z0 + z1) / 2), V(math.cos(a), math.sin(a), 0),
                                               V(-math.sin(a), math.cos(a), 0), lx * S, ly * S, (z1 - z0) * S)
    return tb.createBox(o)
def box(x0, x1, y0, y1, z0=0.0, z1=H): return rbox((x0 + x1) / 2, (y0 + y1) / 2, 0, x1 - x0, y1 - y0, z0, z1)
def cp(b): return tb.copy(b)
def U(a, b): tb.booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType); return a
def D(a, b): tb.booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType); return a
def I(a, b): tb.booleanOperation(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType); return a
def rot(b, ang, cx, cy):
    m = adsk.core.Matrix3D.create(); m.setToRotation(math.radians(ang), V(0, 0, 1), P(cx, cy)); tb.transform(b, m); return b
def move(b, dx, dy):
    m = adsk.core.Matrix3D.create(); m.translation = V(dx * S, dy * S, 0); tb.transform(b, m); return b
def vol(b): return b.volume * 1000.0 if b else 0.0
def inter_vol(a, b):
    c = cp(a)
    try:
        I(c, cp(b)); return vol(c)
    except Exception:
        return 0.0


def axis():
    ux, uy = PA[0] - PL[0], PA[1] - PL[1]
    return math.degrees(math.atan2(uy, ux)), math.hypot(ux, uy)


def bore():
    b = cyl(0, 0, BORE_D / 2, -1, H + 1)
    for ang in (0, 60, 120):
        I(b, rbox(0, 0, ang, 40, BORE_AF, -1, H + 1))
    return b


def hinge(Xout, Yout, c, rp, rk):
    """X owns the outer knuckles + pin, Y the middle knuckle."""
    cx, cy = c
    X = U(cp(Xout), cyl(cx, cy, rk))
    D(X, cyl(cx, cy, rk + G, ZA[0], ZA[1]))
    U(X, cyl(cx, cy, rp))
    Y = U(cp(Yout), cyl(cx, cy, rk, ZB[0], ZB[1]))
    D(Y, cyl(cx, cy, rk + G, -1, ZB[0]))
    D(Y, cyl(cx, cy, rk + G, ZB[1], H + 1))
    D(Y, cyl(cx, cy, rp + G, -1, H + 1))
    return X, Y


def lever_local():
    """Local frame: origin at pivot, +x toward the peg (at dead center), +y away from the collar."""
    ang, d = axis()
    L = d + R_PEG - SQUEEZE                                  # hook wall face
    t_in = R_PEG + d * math.sin(math.radians(LOCK_DEG))      # bar inner face: touches the peg at LOCK_DEG
    lv = box(-1.5, 2.0, 0, t_in + TB_BAR)                    # web to the knuckle
    U(lv, box(0, L + TW + TAB, t_in, t_in + TB_BAR))         # bar
    U(lv, box(L, L + TW, T_TIP + 0.6, t_in + 0.01))          # hook wall
    U(lv, box(L + 0.6, L + TW, T_TIP, T_TIP + 0.6))
    U(lv, cyl(L + 0.6, T_TIP + 0.6, 0.6))                    # rounded lead-in corner
    U(lv, box(L + TW, L + TW + TAB, t_in, t_in + TB_BAR + 0.8))   # thumb tab
    for k in range(ID_DOTS):
        D(lv, cyl(L + TW + 0.8 + 1.0 * k, t_in + TB_BAR * 0.5 + 0.4, 0.35, H - 0.4, H + 1))
    return lv


def lever_world(theta):
    """Lever at angle theta from dead center (+ = open, - = past center/locked)."""
    ang, _ = axis()
    lv = lever_local()
    rot(lv, ang, 0, 0); move(lv, PL[0], PL[1])
    if theta:
        rot(lv, theta, PL[0], PL[1])
    return lv


def build(theta=None):
    """Returns (A, B, lever). Lever at -LOCK_DEG (closed) unless theta given."""
    if theta is None:
        theta = -LOCK_DEG
    outline = U(cyl(0, 0, RO), box(-RK, RK, 0, PM[1]))
    U(outline, cyl(PM[0], PM[1], RK))
    A = cp(outline); D(A, box(-SPLIT_TOP / 2, 30, 0, 30)); D(A, box(-SPLIT_BOT / 2, 30, -30, 0.001))
    B = cp(outline); D(B, box(-30, SPLIT_TOP / 2, 0, 30)); D(B, box(-30, SPLIT_BOT / 2, -30, 0.001))
    U(A, box(PA[0], -SPLIT_BOT / 2, PA[1], -3.0)); U(A, cyl(PA[0], PA[1], R_PEG))
    U(B, box(SPLIT_BOT / 2, PL[0], PL[1], -3.0))
    br = bore(); D(A, cp(br)); D(B, cp(br))
    A, B = hinge(A, B, PM, RP, RK)
    LV = lever_world(0.0)
    LV, B = hinge(LV, B, PL, RP, RK)
    if theta:
        rot(LV, theta, PL[0], PL[1])
    return A, B, LV


def write_stl(bodies, path):
    tris = []
    for b in bodies:
        mc = b.meshManager.createMeshCalculator()
        mc.setQuality(adsk.fusion.TriangleMeshQualityOptions.VeryHighQualityTriangleMesh)
        m = mc.calculate()
        c = m.nodeCoordinatesAsDouble; idx = m.nodeIndices
        for k in range(0, len(idx), 3):
            tris.append([(c[3 * i] * 10, c[3 * i + 1] * 10, c[3 * i + 2] * 10) for i in idx[k:k + 3]])
    with open(path, 'wb') as f:
        f.write(b'REX 8mm lever collar'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for a, b2, c2 in tris:
            ux, uy, uz = b2[0] - a[0], b2[1] - a[1], b2[2] - a[2]
            vx, vy, vz = c2[0] - a[0], c2[1] - a[1], c2[2] - a[2]
            n = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)
            l = math.sqrt(sum(q * q for q in n)) or 1.0
            f.write(struct.pack('<12fH', n[0] / l, n[1] / l, n[2] / l, *a, *b2, *c2, 0))
    return len(tris)
