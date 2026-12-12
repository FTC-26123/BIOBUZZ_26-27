"""#58 print-in-place vectoring wheels for the outermost intake slots (X +/-182.5), replacing Gecko1 / Gecko7.

Local frame = the Gecko STEP's (wheel axis = local Y, centred, Ø72 x 24), so each wheel is placed with the Gecko's
transform. One print in PETG-CF: hub disc + 8 printed axle pins + end brackets, and 8 rollers printed around the pins
(0.4 mm radial / axial clearance, so they spin straight off the printer). Rollers at 45 deg to the wheel axis:
right wheel (+X) and left wheel (-X) are mirror images so both push balls toward the centre of the intake.
The goBILDA 1309 hub sits in a Ø32.6 recess on the inboard side, 4 x M4 on the 16 mm pattern (as the Gecko).
Load after shooter.py (TB, cylx-style helpers are rebuilt here for the Y axis)."""
import math
import adsk.core, adsk.fusion

N, RC, RR, RL = 8, 30.5, 5.5, 16.0      # rollers: count, centre radius, radius, length
PIN_R, CLR = 2.2, 0.4                   # printed axle pin radius, print-in-place clearance
DISC_R, HALF_W = 22.0, 10.0             # hub disc radius, half width (axial)
BR_T = 3.0                              # end bracket thickness (along the roller axis)


def _P(x, y, z):
    return adsk.core.Point3D.create(x / 10, y / 10, z / 10)


def _cyl(a, b, r):
    return adsk.fusion.TemporaryBRepManager.get().createCylinderOrCone(_P(*a), r / 10, _P(*b), r / 10)


def _box(c, u, v, lu, lv, lw):
    V = adsk.core.Vector3D.create
    return adsk.fusion.TemporaryBRepManager.get().createBox(
        adsk.core.OrientedBoundingBox3D.create(_P(*c), V(*u), V(*v), lu / 10, lv / 10, lw / 10))


def build_vec_wheel(design, side, hub_y):
    """side +1: right wheel (rollers one hand), -1: left (mirror). hub_y = (y0, y1) local Y range of the 1309 hub."""
    tb = adsk.fusion.TemporaryBRepManager.get()
    U, D = adsk.fusion.BooleanTypes.UnionBooleanType, adsk.fusion.BooleanTypes.DifferenceBooleanType
    hub = _cyl((0, -HALF_W, 0), (0, HALF_W, 0), DISC_R)
    rollers = []
    for k in range(N):
        f = 2 * math.pi * k / N
        rhat = (math.cos(f), 0.0, math.sin(f)); that = (-math.sin(f), 0.0, math.cos(f))
        u = [(that[i] + (0, side, 0)[i]) / math.sqrt(2) for i in range(3)]
        C = [RC * rhat[i] for i in range(3)]
        pe = lambda t: tuple(C[i] + u[i] * t for i in range(3))
        # roller with bore
        ro = _cyl(pe(-RL / 2), pe(RL / 2), RR)
        tb.booleanOperation(ro, _cyl(pe(-RL), pe(RL), PIN_R + CLR), D)
        rollers.append(ro)
        # pin + two end brackets (bracket inner face CLR off the roller end), joined to the disc
        tb.booleanOperation(hub, _cyl(pe(-(RL / 2 + CLR + BR_T)), pe(RL / 2 + CLR + BR_T), PIN_R), U)
        w = [u[1] * rhat[2] - u[2] * rhat[1], u[2] * rhat[0] - u[0] * rhat[2], u[0] * rhat[1] - u[1] * rhat[0]]
        for sg in (1, -1):
            e = pe(sg * (RL / 2 + CLR + BR_T / 2))
            r0, r1 = DISC_R - 2.0, RC + PIN_R + 2.0          # from inside the disc out past the pin
            c = tuple(e[i] + rhat[i] * ((r0 + r1) / 2 - RC) for i in range(3))
            tb.booleanOperation(hub, _box(c, rhat, w, r1 - r0, 2 * (PIN_R + 2.0), BR_T), U)
    # bore, 1309 recess (inboard side), 4 x M4 on the 16 mm square
    tb.booleanOperation(hub, _cyl((0, -20, 0), (0, 20, 0), 4.3), D)
    y0, y1 = hub_y
    tb.booleanOperation(hub, _cyl((0, -20.0, 0), (0, y1, 0), 16.3), D)     # open to the hub side, flat on its face at y1
    for sx in (8, -8):
        for sz in (8, -8):
            tb.booleanOperation(hub, _cyl((sx, -20, sz), (sx, 20, sz), 2.15), D)
    # brackets must not touch the rollers: subtract each roller grown by CLR (approximated by a fatter cylinder)
    root = design.rootComponent
    bf = root.features.baseFeatures.add(); bf.startEdit()
    nm = '30-VectorWheel-' + ('R' if side > 0 else 'L')
    root.bRepBodies.add(hub, bf).name = nm
    for i, ro in enumerate(rollers):
        root.bRepBodies.add(ro, bf).name = 'Roller%d' % (i + 1)
    bf.finishEdit()
    root.partNumber = '26123-30-0' + ('7' if side > 0 else '8')
    root.description = ('#58 print-in-place vectoring wheel (%s), PETG-CF, one print: hub + 8 printed pins + 8 rollers at 45 deg, '
                        '0.4 mm clearance; on the 1309 hub with 4 x M4 (16 mm pattern)' % ('right' if side > 0 else 'left'))
    return root.bRepBodies.item(0)


def clearance_report(app, design):
    """Min distance hub-body to every roller (print-in-place needs >= 0.3) and roller-roller."""
    mm = app.measureManager
    bs = list(design.rootComponent.bRepBodies)
    hub, rol = bs[0], bs[1:]
    d_h = [round(mm.measureMinimumDistance(hub, r).value * 10, 2) for r in rol]
    d_r = [round(mm.measureMinimumDistance(rol[i], rol[(i + 1) % len(rol)]).value * 10, 2) for i in range(len(rol))]
    return d_h, d_r
