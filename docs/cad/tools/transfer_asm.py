"""40_Transfer assembly (decision #29). Load: fusion_helpers, geom_check, fasteners, transfer, then this file.

Run in the open, saved 40_Transfer document (parameters synced first):
    stage1(app, des, robot)   walls, brackets, frame, chimney front, bearings, shafts, spacers, shims, motor (place())
    stage2(app, des, robot)   REX parts seated by an overlap scan: 3 x 24T + 16T pulleys, 8 tubing hubs
    stage3(app, des, robot)   45T and 104T belts (matrix + as-built joint to their driving pulley)
    fastener_items(des)       screws / nuts -> place_items(app, des, robot, items)
Layout (X): walls +/-(42 .. 45.175), bearing flanges outboard, A-C belt plane -TR_BELT_X (left), motor belt plane
-INT_BELT_X (left intake tower). Shaft frames (2106 STEP): axis local Y at (-43.354, 6.967), y 23.419 .. 23.419 + L,
e-clip at the y 23.419 end (placed on the right, outboard of the right wall bearing).
"""
import math
import adsk.core, adsk.fusion

SH_AX = (-43.354, 6.967)
P24 = (9.96, 21.381, 28.792)       # 3414-4008-0024: mid plane x, axis (y, z)
P16 = (9.1975, 13.628, 17.667)     # 3414-4008-0016
HUB_X = (-30.0, -10.0, 10.0, 30.0)
XW = 'CH_INNER / 2 + PLATE_T'
LUG_SCREW = '2802-0004-0018'


def _names(root):
    return {j.name for j in list(root.joints) + list(root.asBuiltJoints)}


def _occ(root):
    return {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}


def stage1(app, des, robot, face_y=92.855):
    root = des.rootComponent
    gb = lambda n: vendor(app, n, robot)
    have = _names(root)
    sheet = _sub(robot, '03_Sheet'); pr = _sub(robot, '02_Printed')
    out = []

    def put(f, name, ex, ey, ez, ref, tx, ty, tz):
        if name not in have:
            place(root, f, name, ex, ey, ez, ref, tx, ty, tz); out.append(name)
    wall = _sub(sheet, '40-ChannelWall', True); br = _sub(sheet, '40-WallBracket', True)
    put(wall, 'Wall-R', '+Y', '+Z', '+X', (0, 0, 0), 'CH_INNER / 2', '0 mm', '0 mm')
    put(wall, 'Wall-L', '+Y', '+Z', '+X', (0, 0, 0), '-(%s)' % XW, '0 mm', '0 mm')
    put(_sub(pr, '40-InclineFrame', True), 'InclineFrame', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm')
    put(_sub(pr, '40-ChimneyFront', True), 'ChimneyFront', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm')
    for i, yb in enumerate(DECK_BRKT_Y):
        put(br, 'BrktDeck%d-R' % (i + 1), '+X', '+Z', '-Y', (0, 0, 0), XW, '%g mm' % yb, 'DECK_Z - PLATE_T')
        put(br, 'BrktDeck%d-L' % (i + 1), '-X', '+Z', '+Y', (0, 0, 0), '-(%s)' % XW, '%g mm' % yb, 'DECK_Z - PLATE_T')
    put(br, 'BrktFront-R', '+X', '+Y', '+Z', (0, 0, 0), XW, 'FB_Y_F - PLATE_T', '(FB_Z0 + FB_Z1) / 2')
    put(br, 'BrktFront-L', '-X', '+Y', '-Z', (0, 0, 0), '-(%s)' % XW, 'FB_Y_F - PLATE_T', '(FB_Z0 + FB_Z1) / 2')
    brg = gb('1611-0514-4008')
    for s, (ty, tz) in (('A', ('TR_A_Y', 'TR_A_Z')), ('C', ('TR_C_Y', 'TR_C_Z'))):
        put(brg, 'Brg%s-R' % s, '+Y', '+X', '-Z', (0, 4.0, 0), XW, ty, tz)                  # flange outboard
        put(brg, 'Brg%s-L' % s, '+Y', '-X', '+Z', (0, 4.0, 0), '-(%s)' % XW, ty, tz)
        put(gb('2807-0811-0500'), 'PulleyShim%s' % s, '+Y', '-X', '+Z', (0, 0, 0), '-(%s + BRG_FLANGE_T)' % XW, ty, tz)
        for k, x in enumerate((-24, -4, 16)):
            put(gb('1520-4012-0080'), 'HubSpacer%s%d' % (s, k + 1), '+Y', '+X', '-Z', (0, 0, 0), '%g mm' % x, ty, tz)
        put(gb('1522-0010-0040'), 'EndSpacer%s-R' % s, '+Y', '+X', '-Z', (0, 0, 0), '38 mm', ty, tz)
        put(gb('1522-0010-0040'), 'EndSpacer%s-L' % s, '+Y', '+X', '-Z', (0, 0, 0), '-38 mm', ty, tz)
        put(gb('2807-0811-1000'), 'EndShim%s-R' % s, '+Y', '+X', '-Z', (0, 0, 0), '40 mm', ty, tz)
        put(gb('2807-0811-1000'), 'EndShim%s-L' % s, '+Y', '+X', '-Z', (0, 0, 0), '-41 mm', ty, tz)
    put(brg, 'BrgA-T', '+Y', '+X', '-Z', (0, 4.0, 0), '-IP_X_IN', 'TR_A_Y', 'TR_A_Z')       # in the left intake tower
    put(gb('1522-0010-0060'), 'TowerSpacer6', '+Y', '+X', '-Z', (0, 0, 0), '-(IP_X_IN + BRG_L - BRG_FLANGE_T + 3 mm)', 'TR_A_Y', 'TR_A_Z')
    put(gb('2807-0811-0500'), 'TowerShim', '+Y', '-X', '+Z', (0, 0, 0), '-(IP_X_IN + BRG_L - BRG_FLANGE_T + 6 mm)', 'TR_A_Y', 'TR_A_Z')
    put(gb('2106-4008-2400'), 'ShaftA', '+Y', '-X', '+Z', (SH_AX[0], 263.419, SH_AX[1]), '-(INT_BELT_X + PULLEY_W / 2)', 'TR_A_Y', 'TR_A_Z')
    put(gb('2106-4008-1120'), 'ShaftC', '+Y', '-X', '+Z', (SH_AX[0], 135.419, SH_AX[1]), '-(TR_BELT_X + PULLEY_W / 2)', 'TR_C_Y', 'TR_C_Z')
    put(gb('5203-2402-0005'), 'TransferMotor', '+Z', '-X', '-Y', (-37.17, face_y, -11.08), '-IP_X_IN', 'INT_MOTOR_Y', 'INT_MOTOR_Z')
    return out


def _seat(app, root, dfile, name, M0, axis_pt_cm, fixed_occ, host, step=1.0):
    """Insert dfile at M0 turned about X through axis_pt_cm by the angle (0..60 deg) of least overlap with fixed_occ
    (a REX shaft); the middle of the best plateau is used. As-built joint to host. Returns (angle, overlap mm^3)."""
    tb = adsk.fusion.TemporaryBRepManager.get()
    o = root.occurrences.addByInsert(dfile, M0, True)
    o.isGroundToParent = False
    o = root.occurrences.item(root.occurrences.count - 1)
    o.transform2 = M0
    W = world_bodies(o); F = world_bodies(fixed_occ)
    pt = adsk.core.Point3D.create(*axis_pt_cm); ax = adsk.core.Vector3D.create(1, 0, 0)
    res = []
    a = 0.0
    while a < 60.0 - 1e-9:
        R = adsk.core.Matrix3D.create(); R.setToRotation(math.radians(a), ax, pt)
        cp = []
        for b in W:
            x = tb.copy(b); tb.transform(x, R); cp.append(x)
        res.append((a, overlap(cp, F)[0])); a += step
    vmin = min(v for _, v in res)
    ok = [i for i, (_, v) in enumerate(res) if v <= vmin + 0.05]
    # longest cyclic run of near-minimum angles -> its middle
    n = len(res); best = (0, ok[0])
    for i in ok:
        k = 0
        while k < n and ((i + k) % n) in ok:
            k += 1
        if k > best[0]:
            best = (k, i)
    ang = (res[best[1]][0] + (best[0] - 1) * step / 2.0) % 60.0
    R = adsk.core.Matrix3D.create(); R.setToRotation(math.radians(ang), ax, pt)
    M = M0.copy(); M.transformBy(R)
    o.deleteMe()          # a second transform2 on the scanned occurrence does not hold: insert again at the final matrix
    place_matrix(root, dfile, name, M, host)
    return round(ang, 2), round(vmin, 3), best[0]


def _cs(origin_mm, X, Y, Z):
    m = adsk.core.Matrix3D.create()
    V = lambda v: adsk.core.Vector3D.create(*v)
    m.setWithCoordinateSystem(adsk.core.Point3D.create(*[c / 10 for c in origin_mm]), V(X), V(Y), V(Z))
    return m


def _pulley_M(ref, x, y, z):
    """Pulley local X -> world -X, local Y -> -Z, local Z -> -Y (as in 30_Intake); ref point lands on (x, y, z) mm."""
    X, Y, Z = (-1, 0, 0), (0, 0, -1), (0, -1, 0)
    o = [(x, y, z)[i] - (ref[0] * X[i] + ref[1] * Y[i] + ref[2] * Z[i]) for i in range(3)]
    return _cs(o, X, Y, Z)


def stage2(app, des, robot, only=None):
    root = des.rootComponent; um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    gb = lambda n: vendor(app, n, robot)
    have = _names(root); occ = _occ(root)
    A = (E('TR_A_Y'), E('TR_A_Z')); C = (E('TR_C_Y'), E('TR_C_Z')); Mo = (E('INT_MOTOR_Y'), E('INT_MOTOR_Z'))
    xb, xi = -E('TR_BELT_X'), -E('INT_BELT_X')
    jobs = [('PulleyA-In', '3414-4008-0024', P24, xb, A, 'ShaftA'), ('PulleyC', '3414-4008-0024', P24, xb, C, 'ShaftC'),
            ('PulleyA-Out', '3414-4008-0024', P24, xi, A, 'ShaftA'), ('MotorPulley', '3414-4008-0016', P16, xi, Mo, 'TransferMotor')]
    out = []
    for name, sku, ref, x, (y, z), host in jobs:
        if name in have or (only and name not in only):
            continue
        out.append((name,) + _seat(app, root, gb(sku), name, _pulley_M(ref, x, y, z), (x / 10, y / 10, z / 10), occ[host], occ[host]))
    hub = _sub(_sub(robot, '02_Printed'), '40-TubingHub', True)
    for s, (y, z), host in (('A', A, 'ShaftA'), ('C', C, 'ShaftC')):
        for k, x in enumerate(HUB_X):
            name = 'Hub%s%d' % (s, k + 1)
            if name in have or (only and name not in only):
                continue
            # hub local Y -> world +X; alternate hubs are turned 45 deg by the scan start (finger stagger)
            M0 = _cs((x, y, z), (0, 1, 0), (1, 0, 0), (0, 0, -1))
            out.append((name,) + _seat(app, root, hub, name, M0, (x / 10, y / 10, z / 10), occ[host], occ[host]))
    return out


def stage3(app, des, robot):
    root = des.rootComponent; um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    gb = lambda n: vendor(app, n, robot)
    have = _names(root); occ = _occ(root)
    A = (E('TR_A_Y'), E('TR_A_Z')); C = (E('TR_C_Y'), E('TR_C_Z')); Mo = (E('INT_MOTOR_Y'), E('INT_MOTOR_Z'))
    out = []
    for name, sku, x, p1, p2, host in (('MotorBelt', '3412-0009-0225', -E('INT_BELT_X'), Mo, A, 'MotorPulley'),
                                       ('StageBelt', '3412-0009-0520', -E('TR_BELT_X'), A, C, 'PulleyA-In')):
        if name in have:
            continue
        d = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        ux = (0.0, (p2[0] - p1[0]) / d, (p2[1] - p1[1]) / d)
        uz = (1.0, 0.0, 0.0)
        uy = (uz[1] * ux[2] - uz[2] * ux[1], uz[2] * ux[0] - uz[0] * ux[2], uz[0] * ux[1] - uz[1] * ux[0])
        place_matrix(root, gb(sku), name, _cs((x, p1[0], p1[1]), ux, uy, uz), occ[host])
        out.append((name, round(d, 3)))
    return out


def fastener_items(des):
    """(sku, host joint name, 'S'/'N', point mm, direction, joint name)."""
    um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    T = E('PLATE_T'); xw = E('CH_INNER') / 2 + T; xi = E('CH_INNER') / 2
    hw, rail, dr = E('FRAME_HW'), E('FRAME_RAIL'), E('WALL_DROP')
    out = []
    lugs = [(y, zf(um, y) - dr * 2 / 3) for y in FRAME_LUGS_Y] + [(FRAME_LUG_FLAT, E('CHIM_Z') - dr * 2 / 3)]
    yc = E('CF_Y0') + E('CF_T') / 2
    front = [(yc, E('CF_HOLE_ZA')), (yc, E('WALL_Z_TOP') - 10)]
    zl = E('DECK_Z') - T - E('WB_HOLE')
    yl = E('FB_Y_F') - T - E('WB_HOLE'); zc = (E('FB_Z0') + E('FB_Z1')) / 2
    for side, s in (('R', 1), ('L', -1)):
        inb = (-s, 0, 0); outb = (s, 0, 0)
        for i, (y, z) in enumerate(lugs):
            out.append((LUG_SCREW, 'Wall-' + side, 'S', (s * xw, y, z), inb, 'LugScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'InclineFrame', 'N', (s * (hw - rail), y, z), inb, 'LugNut%d-%s' % (i + 1, side)))
        for i, (y, z) in enumerate(front):
            out.append((LUG_SCREW, 'Wall-' + side, 'S', (s * xw, y, z), inb, 'CfScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'ChimneyFront', 'NY', (s * (hw - E('CF_NUT_IN')), y, z), inb, 'CfNut%d-%s' % (i + 1, side)))
        legs = [('BrktDeck%d-%s' % (k + 1, side), yb + dy, zl) for k, yb in enumerate(DECK_BRKT_Y) for dy in (-8, 8)]
        legs += [('BrktFront-' + side, yl, zc + dz) for dz in (-8, 8)]
        for i, (host, y, z) in enumerate(legs):       # heads inside the channel (2.2 mm), nylocks outboard on the leg
            out.append(('2802-0004-0012', host, 'S', (s * xi, y, z), outb, 'LegScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', host, 'N', (s * (xw + T), y, z), outb, 'LegNut%d-%s' % (i + 1, side)))
        fx = s * E('WALL_BRKT_X')
        out.append(('2802-0004-0012', 'BrktFront-' + side, 'S', (fx, E('FB_Y_F'), zc), (0, -1, 0), 'FootScr-' + side))
        out.append(('2812-0004-0007', 'BrktFront-' + side, 'N', (fx, E('FB_Y_F') - 2 * T, zc), (0, -1, 0), 'FootNut-' + side))
    my, mz = E('INT_MOTOR_Y'), E('INT_MOTOR_Z'); xo = -(E('IP_X_IN') + T)
    for i, (a, b) in enumerate(((8, 8), (8, -8), (-8, 8), (-8, -8), (0, 12), (0, -12))):
        out.append(('2802-0004-0008', 'TransferMotor', 'S', (xo, my + a, mz + b), (1, 0, 0), 'TrMotScr%d' % (i + 1)))
    return out


def place_items(app, des, robot, items, limit=20):
    root = des.rootComponent
    have = _names(root); occ = _occ(root)
    comp = {}
    n = 0
    for sku, host, kind, P, d, name in items:
        if name in have:
            continue
        if n >= limit:
            break
        if sku not in comp:
            comp[sku] = vendor(app, sku, robot)
        M = screw_matrix(P, d) if kind == 'S' else nut_matrix(P, d, (0, 1, 0) if kind == 'NY' else None)
        place_matrix(root, comp[sku], name, M, occ[host]); n += 1
    left = len([i for i in items if i[5] not in _names(root)])
    return n, left
