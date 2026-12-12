"""G4 (#50-#52): Limelight 3A mount, cable keep-outs (turret + fixed ring), Control Hub placement.
Load after shooter.py (uses its helpers and UM)."""
import math
import adsk.core, adsk.fusion

LL_PITCH_DEG = 50.0
LL_C = (79.53, 0.35, 21.2)            # Limelight-3A STEP: body centre, lens on +y, long axis x, USB-C at +x end
LL_HOLES = [(47.53, 13.2), (47.53, 29.2), (111.53, 13.2), (111.53, 29.2)]   # M4 threaded, back face y -8.05
LL_BACK_Y, LL_PORT = -8.05, (115.58, -0.8, 21.2)
LL_POS = (-70.0, 424.5)               # body centre: turret-local y, Z (top 446.3, bottom 402.7)
LL_CHEEK_BOLTS = [(-104.0, 380.0), (-92.0, 390.0)]
CABLE_R = 5.0                         # 10 mm corridor (spec 0D)
RING = (128.0, 158.0, 231.2, 251.0)   # fixed cable ring: r in / out, Z bottom (0.6 over the front-top splice screws) / top
EXIT = (-88.0, -110.0)                # turret cable exit, turret-local (X, y)


def ll_frame(g):
    p = math.radians(LL_PITCH_DEG); n = (0.0, math.cos(p), math.sin(p)); x = (-1.0, 0.0, 0.0)
    z = (x[1] * n[2] - x[2] * n[1], x[2] * n[0] - x[0] * n[2], x[0] * n[1] - x[1] * n[0])
    W = (0.0, g['TY'] + LL_POS[0], LL_POS[1])
    O = [W[i] - (LL_C[0] * x[i] + LL_C[1] * n[i] + LL_C[2] * z[i]) for i in range(3)]
    M = adsk.core.Matrix3D.create(); V = adsk.core.Vector3D.create
    M.setWithCoordinateSystem(P3(*O), V(*x), V(*n), V(*z))
    return M, x, n, z


def ll_pt(g, p):
    M = ll_frame(g)[0]; q = P3(*p); q.transformBy(M)
    return (q.x * 10, q.y * 10, q.z * 10)


def build_ll_mount(design):
    root = design.rootComponent; g = geo(UM or design.unitsManager); tb = TB(); TY = g['TY']
    Y = lambda y: TY + y
    XOo = g['XO']
    b = rect(-XOo - 6, XOo + 6, Y(-110), Y(-40), 396.0, 402.0)
    for s in (1, -1):
        x0, x1 = (XOo, XOo + 6) if s > 0 else (-XOo - 6, -XOo)
        tb.booleanOperation(b, rect(x0, x1, Y(-110), Y(-86), 372.0, 402.0), U_)
        for by, bz in LL_CHEEK_BOLTS:
            tb.booleanOperation(b, cylx(x0 - 1, x1 + 1, Y(by), bz, 2.15), D_)
    M, x, n, z = ll_frame(g)
    V = adsk.core.Vector3D.create
    c = ll_pt(g, (LL_C[0], LL_BACK_Y - 2.5, LL_C[2]))
    tb.booleanOperation(b, tb.createBox(adsk.core.OrientedBoundingBox3D.create(P3(*c), V(1, 0, 0), V(*z), 8.4, 5.2, 0.5)), U_)
    pb = ll_pt(g, (LL_C[0], LL_BACK_Y - 5.0, LL_C[2]))
    for s in (1, -1):
        slab = rect(s * 36.5, s * 41.5, Y(-110), Y(-40), 401.0, 447.0)
        hc = [pb[i] - n[i] * 100 for i in range(3)]
        tb.booleanOperation(slab, tb.createBox(adsk.core.OrientedBoundingBox3D.create(P3(*hc), V(1, 0, 0), V(*z), 20.0, 40.0, 20.0)), I_)
        tb.booleanOperation(b, slab, U_)
    for hx, hz in LL_HOLES:
        p0 = ll_pt(g, (hx, LL_BACK_Y - 8.0, hz)); p1 = ll_pt(g, (hx, LL_BACK_Y + 0.5, hz))
        tb.booleanOperation(b, TB().createCylinderOrCone(P3(*p0), 0.215, P3(*p1), 0.215), D_)
    return finish(root, [(b, '55-LimelightMount')], '26123-55-04',
                  '#50 PETG-CF: Limelight 3A at 50 deg pitch on top of the shooter; 4 x 2802-0004-0010 into its M4 threads, 4 x 2802-0004-0018 + nylock through the side plates', [PETG])


def tube(pts, r=CABLE_R):
    tb = TB(); b = None
    for p in pts:
        s = tb.createSphere(P3(*p), r / 10)
        if b is None:
            b = s
        else:
            tb.booleanOperation(b, s, U_)
    for p, q in zip(pts[:-1], pts[1:]):
        tb.booleanOperation(b, tb.createCylinderOrCone(P3(*p), r / 10, P3(*q), r / 10), U_)
    return b


def turret_cable_pts(g):
    TY = g['TY']; Y = lambda y: TY + y
    port = ll_pt(g, LL_PORT)
    plug = (port[0] - 25.0, port[1], port[2])
    return [port, plug, (EXIT[0], port[1], port[2]), (EXIT[0], Y(-70), 262.0), (EXIT[0], Y(EXIT[1]), 262.0),
            (EXIT[0], Y(EXIT[1]), RING[3] - 6.0)]


def hub_matrix():
    """REV-31-1595 (x 103 ports at x -50, y 0..29.6, z 143, USB-A at z -32.05 / -12.65): x -> -Z, y -> -X, z -> +Y."""
    M = adsk.core.Matrix3D.create(); V = adsk.core.Vector3D.create
    M.setWithCoordinateSystem(P3(93.6, 52.5, 127.5), V(0, 0, -1), V(-1, 0, 0), V(0, 1, 0))
    return M


def fixed_cable_pts(g):
    a = math.atan2(EXIT[1], EXIT[0]) + math.pi
    r = 130.0
    hx, hy = r * math.cos(a), g['TY'] + r * math.sin(a)
    port = (75.6, 52.5 - 12.65, 179.0)
    return [(hx, hy, RING[2] + 6.0), (hx, hy, 207.0), (port[0], port[1], 207.0)], (hx, hy), port


def build_ko_turret(design):
    g = geo(UM or design.unitsManager)
    return finish(design.rootComponent, [(tube(turret_cable_pts(g)), 'KO-LimelightCable')], 'KO-50',
                  '#51 keep-out (not a part): 10 mm corridor for the Limelight USB-C to USB-A cable (and shooter leads) to the turret exit', [TPU])


def build_ko_fixed(design):
    g = geo(UM or design.unitsManager); tb = TB(); P = adsk.core.Point3D.create
    r0, r1, z0, z1 = RING; ty = g['TY'] / 10
    ring = tb.createCylinderOrCone(P(0, ty, z0 / 10), r1 / 10, P(0, ty, z1 / 10), r1 / 10)
    tb.booleanOperation(ring, tb.createCylinderOrCone(P(0, ty, z0 / 10 - 1), r0 / 10, P(0, ty, z1 / 10 + 1), r0 / 10), D_)
    pts, hole, port = fixed_cable_pts(g)
    tb.booleanOperation(ring, tube(pts), U_)
    plug = TB().createBox(adsk.core.OrientedBoundingBox3D.create(P(port[0] / 10, port[1] / 10, (port[2] + 11) / 10),
                          adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), 1.4, 3.0, 2.2))
    tb.booleanOperation(ring, plug, U_)
    return finish(design.rootComponent, [(ring, 'KO-CableRing')], 'KO-70',
                  '#51 keep-out (not a part): fixed cable ring (r 128-158, Z 231.2-251), anchor %.0f / %.0f, deck hole, right-angle USB-A plug on the Control Hub USB 3.0 port' % hole, [TPU])


def ll_fastener_items(des):
    g = geo(des.unitsManager); TY = g['TY']; XI, XOo = g['XI'], g['XO']
    n = ll_frame(g)[2]; out = []
    for i, (hx, hz) in enumerate(LL_HOLES):
        out.append(('2802-0004-0010', 'ShLLMount', 'S', ll_pt(g, (hx, LL_BACK_Y - 5.0, hz)), n, 'ShLLScr%d' % (i + 1), None))
    k = 0
    for s in (1, -1):
        for by, bz in LL_CHEEK_BOLTS:
            k += 1
            out.append(('2802-0004-0018', 'ShLLMount', 'S', (s * (XOo + 6.0), TY + by, bz), (-s, 0, 0), 'ShLLChkScr%d' % k, None))
            out.append(('2812-0004-0007', 'ShLLMount', 'N', (s * XI, TY + by, bz), (-s, 0, 0), 'ShLLChkNut%d' % k, None))
    return out


def place_ll_screws(app, des, robot, sku='2802-0004-0008'):
    """The 4 Limelight screws run along the tilted lens normal: screw_matrix assumes axis-aligned shanks, so build it here."""
    root = des.rootComponent; g = geo(des.unitsManager); n = ll_frame(g)[2]
    occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    Z = tuple(-c for c in n); X = (1.0, 0.0, 0.0)
    Yv = (Z[1] * X[2] - Z[2] * X[1], Z[2] * X[0] - Z[0] * X[2], Z[0] * X[1] - Z[1] * X[0])
    V = adsk.core.Vector3D.create; out = []
    for i, (hx, hz) in enumerate(LL_HOLES):
        nm = 'ShLLScr%d' % (i + 1)
        if nm in occ:
            continue
        p = ll_pt(g, (hx, LL_BACK_Y - 5.0, hz))
        o = [p[k] - 2.2 * n[k] for k in range(3)]
        M = adsk.core.Matrix3D.create(); M.setWithCoordinateSystem(P3(*o), V(*X), V(*Yv), V(*Z))
        place_matrix(root, vendor(app, sku, robot), nm, M, occ['ShLLMount']); out.append(nm)
    return out


# ------------------------------------------------------------------ #53 one flywheel motor, #54 gate (servo 3)
GATE_Z = (262.0, 266.0)               # printed PETG-CF slider, 4 mm (ball held with centre <= 226.5)
GATE_W = 8.0                          # slider half width (y)
GATE_SPL = (99.0, 14.0)               # servo spline (X, turret-local y), spline down
GATE_R = 27.0                         # crank radius: tip X 0 (closed) -> 54 (open, bar end 10.5 mm clear of the ball column)
CRANK_Z = (269.0, 275.0)              # 6 mm, hub screw heads counterbored 2.4 from below (3 mm over the slider)
GATE_NOTCH = (8.2, 261.8, 266.2)      # right side plate window: half width y, Z bottom, Z top (slider guide)
GATE_MOUNT_BOLTS = [(15.0, 295.0), (45.0, 295.0)]      # heads above the servo shelf


def build_belt2(design, A, M, xp, name, ri=18.527, ro=20.067, w=9.0):
    tb = TB()
    band = stadium(xp - w / 2, xp + w / 2, A, M, ro)
    tb.booleanOperation(band, stadium(xp - w, xp + w, A, M, ri), D_)
    return finish(design.rootComponent, [(band, name)], name, '#14/#53 goBILDA %s HTD 5M 9 mm modelled from catalog size (flywheel 24T : motor 24T)' % name, [TPU])


def gate_x(closed=True):
    """Slider tip-centre X and crank pin X."""
    t = 0.0 if closed else 2 * GATE_R
    return t, GATE_SPL[0] - GATE_R + t


def build_gate_slider(design):
    """55-GateSlider (3.175 mm 5052) closed position: bar y +/-8 from the round tip (X 0) out through the side plate
    window to a yoke with a slot along y for the crank pin."""
    g = geo(UM or design.unitsManager); tb = TB(); TY = g['TY']
    z0, z1 = GATE_Z; tip, pin = gate_x(True)
    b = rect(tip, pin, TY - GATE_W, TY + GATE_W, z0, z1)
    tb.booleanOperation(b, TB().createCylinderOrCone(P3(tip, TY, z0), GATE_W / 10, P3(tip, TY, z1), GATE_W / 10), U_)
    ys = GATE_SPL[1]
    tb.booleanOperation(b, rect(pin - 6, pin + 6, TY + ys - GATE_R - 5.7, TY + ys + GATE_R + 5.7, z0, z1), U_)
    sl = rect(pin - 2.3, pin + 2.3, TY + ys - GATE_R - 2.4, TY + ys + GATE_R + 2.4, z0 - 1, z1 + 1)
    tb.booleanOperation(b, sl, D_)
    return finish(design.rootComponent, [(b, '55-GateSlider')], '26123-55-05', '#54 PETG-CF 100 %, 4 mm gate slider (small printed part): caps the ball column (closed), slides 45.6 mm out through the right side plate window (open); scotch-yoke slot for the crank pin', [PETG])


def build_gate_crank(design, hub_holes):
    """55-GateCrank (printed): disc on the 1906 hub face + arm to r GATE_R + Ø4.4 pin down into the slider slot."""
    g = geo(UM or design.unitsManager); tb = TB(); TY = g['TY']
    X, Ys = GATE_SPL[0], TY + GATE_SPL[1]; z0, z1 = CRANK_Z
    P = lambda x, y, z: P3(x, y, z)
    b = TB().createCylinderOrCone(P(X, Ys, z0), 1.7, P(X, Ys, z1), 1.7)
    px = X - GATE_R
    tb.booleanOperation(b, rect(px, X, Ys - 6, Ys + 6, z0, z1), U_)
    tb.booleanOperation(b, TB().createCylinderOrCone(P(px, Ys, z0), 0.6, P(px, Ys, z1), 0.6), U_)
    tb.booleanOperation(b, TB().createCylinderOrCone(P(px, Ys, GATE_Z[0] + 0.5), 0.22, P(px, Ys, z0 + 0.01), 0.22), U_)
    for hy, hx in hub_holes:
        tb.booleanOperation(b, TB().createCylinderOrCone(P(hx, hy, z0 - 1), 0.215, P(hx, hy, z1 + 1), 0.215), D_)
        tb.booleanOperation(b, TB().createCylinderOrCone(P(hx, hy, z0 - 1), 0.425, P(hx, hy, z0 + 2.4), 0.425), D_)
    return finish(design.rootComponent, [(b, '55-GateCrank')], '26123-55-06', '#54 PETG-CF 100 %: gate crank on the 1906 hub (4 x 2802-0004-0008), printed pin in the slider yoke', [PETG])


def gate_servo_frame(g):
    """Gate servo: spline down at GATE_SPL, long axis along +y. Returns (matrix, z0 world Z)."""
    TY = g['TY']; X, Ys = GATE_SPL[0], TY + GATE_SPL[1]
    hub_top = CRANK_Z[1] + 5.73
    Z0 = hub_top + 0.2 + 12.81
    V = adsk.core.Vector3D.create; M = adsk.core.Matrix3D.create()
    M.setWithCoordinateSystem(P3(X, Ys + 10.0, Z0), V(0, 1, 0), V(1, 0, 0), V(0, 0, -1))
    return M, Z0


def build_gate_mount(design):
    """55-GateMount (printed): wall on the right side plate outer face (2 x M4 + nylock) + shelf under the servo ears
    (window for the topcase, 4 ear holes)."""
    g = geo(UM or design.unitsManager); tb = TB(); TY = g['TY']; XOo = g['XO']
    M, Z0 = gate_servo_frame(g); ze = Z0 - EAR_T
    X, Ys = GATE_SPL[0], TY + GATE_SPL[1]
    b = rect(XOo, XOo + 6, TY - 3.5, TY + 56, CRANK_Z[1] + 3.0, 300.0)
    tb.booleanOperation(b, rect(XOo + 5.99, 116.0, TY - 3.5, TY + 56, ze - 6, ze), U_)
    tb.booleanOperation(b, rect(X - 10.5, X + 10.5, Ys + 10 - 20.5, Ys + 10 + 20.5, ze - 7, ze + 1), D_)
    for dx in (24.0, -24.0):
        for dy in (5.0, -5.0):
            tb.booleanOperation(b, TB().createCylinderOrCone(P3(X + dy, Ys + 10 + dx, ze - 7), 0.225, P3(X + dy, Ys + 10 + dx, ze + 1), 0.225), D_)
            if True:     # all 4: screw heads counterbored into the shelf underside (crank sweeps under it)
                tb.booleanOperation(b, TB().createCylinderOrCone(P3(X + dy, Ys + 10 + dx, ze - 7), 0.425, P3(X + dy, Ys + 10 + dx, ze - 6 + 2.4), 0.425), D_)
    for by, bz in GATE_MOUNT_BOLTS:
        tb.booleanOperation(b, cylx(XOo - 1, XOo + 7, TY + by, bz, 2.15), D_)
    return finish(design.rootComponent, [(b, '55-GateMount')], '26123-55-07', '#54 PETG-CF: gate servo (2000-0025-0003) shelf on 55-SidePlate-R; 2 x 2802-0004-0018 + nylock to the plate, 4 x 2802-0004-0016 + nylock in the ears', [PETG])


def gate_jobs(g):
    M, Z0 = gate_servo_frame(g); TY = g['TY']
    X, Ys = GATE_SPL[0], TY + GATE_SPL[1]
    return [('ShGateServo', '2000-0025-0003', M, 'ShGateMount'),
            ('ShGateHub', '1906-0025-0032', ax_M_z(X, Ys, CRANK_Z[1]), 'ShGateServo')]


def ax_M_z(X, Y, zface):
    """1906 hub (axis local y, face y 4.61) with its face down on the crank top at zface: local y -> -Z."""
    V = adsk.core.Vector3D.create; M = adsk.core.Matrix3D.create()
    M.setWithCoordinateSystem(P3(X, Y, zface + 4.61), V(1, 0, 0), V(0, 0, -1), V(0, 1, 0))
    return M


def gate_fastener_items(des, wbodies):
    g = geo(des.unitsManager); TY = g['TY']; XI, XOo = g['XI'], g['XO']
    r = des.rootComponent
    occ = {j.name: j.occurrenceOne for j in list(r.joints) + list(r.asBuiltJoints)}
    M, Z0 = gate_servo_frame(g); X, Ys = GATE_SPL[0], TY + GATE_SPL[1]; out = []
    ze = Z0 - EAR_T
    for i, (dx, dy) in enumerate(((24, 5), (24, -5), (-24, 5), (-24, -5))):
        p = (X + dy, Ys + 10 + dx)
        if False:    # (old) head on the ear, nylock under the shelf
            out.append(('2802-0004-0016', 'ShGateServo', 'S', p + (Z0,), (0, 0, -1), 'ShGEarScr%d' % (i + 1), None))
            out.append(('2812-0004-0007', 'ShGateMount', 'N', p + (ze - 6,), (0, 0, -1), 'ShGEarNut%d' % (i + 1), (0, 1, 0)))
        else:        # beside the hub: head counterbored under the shelf, nylock on the ear (flats along the servo)
            out.append(('2802-0004-0014', 'ShGateMount', 'S', p + (ze - 6 + 2.4,), (0, 0, 1), 'ShGEarScr%d' % (i + 1), None))
            out.append(('2812-0004-0007', 'ShGateServo', 'N', p + (Z0,), (0, 0, 1), 'ShGEarNut%d' % (i + 1), (0, 1, 0)))
    for i, (by, bz) in enumerate(GATE_MOUNT_BOLTS):
        out.append(('2802-0004-0018', 'ShGateMount', 'S', (XOo + 6.0, TY + by, bz), (-1, 0, 0), 'ShGMntScr%d' % (i + 1), None))
        out.append(('2812-0004-0007', 'ShGateMount', 'N', (XI, TY + by, bz), (-1, 0, 0), 'ShGMntNut%d' % (i + 1), None))
    return out


def crank_screws(hub_holes):
    return [('2802-0004-0008', 'ShGateCrank', 'S', (hx, hy, CRANK_Z[0] + 2.4), (0, 0, 1), 'ShGCrScr%d' % (i + 1), None)
            for i, (hy, hx) in enumerate(hub_holes)]
