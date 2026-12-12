"""U2 (decision #25): wheel guards, one printed PETG-CF part per wheel (02_Printed/10-WheelGuard-FR/-FL/-RR/-RL),
modelled in the robot frame. Load after fusion_helpers. Values come from 00_Variables (synced): re-run build_guard
after a variable change (same rule as the web pockets).

Shell: GUARD_T thick, inner radius GUARD_R_IN (= WHEEL_D/2 + MOVE_CLEAR) about the axle, covering the wheel's outward
face from GUARD_A0 (below the axle) to GUARD_A1 (front) / GUARD_A1_R (rear, clear of the upper rear-brace bolt head) (angles from the outward horizontal toward +Z), spanning the pod gap
with SHELL_GAP to each plate. Ears (GUARD_T) lie on the plates:
  inside ear  - clamped under the two existing front / rear brace bolts (2802-0004-0018, head on the ear)
  outside ear - 2 new holes on radius GUARD_Q_R at GUARD_Q_A1 / GUARD_Q_A2, 2802-0004-0012 from outside + nylock on the ear
Both ears clear the standoff STO_Y_F (front) by SHELL_GAP and stay >= MOVE_CLEAR outside the rollers where they overlap
the wheel width (outside ear).
"""
import math
import adsk.core, adsk.fusion


def _clip(poly, a, b, c):
    """Keep the half-plane a*y + b*z <= c (Sutherland-Hodgman)."""
    out = []
    n = len(poly)
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]
        fp, fq = a * p[0] + b * p[1] - c, a * q[0] + b * q[1] - c
        if fp <= 0:
            out.append(p)
        if fp * fq < 0:
            t = fp / (fp - fq)
            out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    return out


def _sector(cy, cz, dirn, r0, r1, t0, t1, step=3.0):
    """Polygon (y, z) of an annular sector about (cy, cz); angle t from the outward horizontal (dirn = +1 front,
    -1 rear) toward +Z, degrees."""
    pts = []
    n = max(2, int(abs(t1 - t0) / step) + 1)
    for k in range(n + 1):
        t = math.radians(t0 + (t1 - t0) * k / n)
        pts.append((cy + dirn * r1 * math.cos(t), cz + r1 * math.sin(t)))
    for k in range(n + 1):
        t = math.radians(t1 - (t1 - t0) * k / n)
        pts.append((cy + dirn * r0 * math.cos(t), cz + r0 * math.sin(t)))
    return pts


SRC = None   # set to the 00_Variables design: the part files' own parameter copies can be stale


def guard_geometry(design, end):
    """Robot-frame (right side) geometry in mm: dict with shell polygon, ear polygons, hole lists."""
    dz = SRC or design
    P = lambda n: dz.userParameters.itemByName(n).value * 10
    A = lambda n: math.degrees(dz.userParameters.itemByName(n).value)
    cy = P('WHEEL_Y_F') if end == 'F' else P('WHEEL_Y_R'); cz = P('WHEEL_Z'); d = 1 if end == 'F' else -1
    r0, t = P('GUARD_R_IN'), P('GUARD_T'); r1 = r0 + t
    gap = P('SHELL_GAP')
    # #57: flat vertical wall instead of the curved shell: Y cy + d*(r0 .. r1), from the old bottom corner up to the
    # old top corner (front: capped 3 mm clear of the outer intake Gecko)
    a0, a1 = math.radians(A('GUARD_A0')), math.radians(A('GUARD_A1') if end == 'F' else A('GUARD_A1_R'))
    zb, zt = cz + r1 * math.sin(a0), cz + r1 * math.sin(a1)
    if end == 'F':
        gy, gz, gr = P('ROLLER_Y'), P('ROLLER_Z'), P('GECKO_D') / 2 + 3.0
        dy = gy - (cy + r1)
        if dy < gr:
            zt = min(zt, gz - math.sqrt(gr * gr - dy * dy))
    shell = [(cy + d * r0, zb), (cy + d * r1, zb), (cy + d * r1, zt), (cy + d * r0, zt)]
    # inside ear: brace bolts
    if end == 'F':
        pin = [(P('FB_HOLE_Y'), P('FB_Z0') + 10), (P('FB_HOLE_Y'), P('FB_Z1') - 10)]
        pin += [(P('IP_BOLT_Y'), z) for z in (68.0, 84.0, 118.0)]     # #34 intake-plate bolts (= intake.IP_BOLT_Z) pass through
    else:
        pin = [(P('RB_HOLE_Y'), P('RB_Z0') + 10), (P('RB_HOLE_Y'), P('RB_Z1') - 10)]
    qr = P('GUARD_Q_R')
    pout = [(cy + d * qr * math.cos(math.radians(a)), cz + qr * math.sin(math.radians(a))) for a in (A('GUARD_Q_A1'), A('GUARD_Q_A2'))]
    ein = _sector(cy, cz, d, 38.0, 84.0 if end == 'F' else 77.0, 15.0, 82.0)   # #29: front brace bolts now at Z 110 / 125
    eout = _sector(cy, cz, d, r0 + 0.5, qr + 7.0, 15.0, 92.0)
    yend = P('POD_Y_F') - gap if end == 'F' else P('POD_Y_R_OUT') + gap
    for poly_name in ('ein', 'eout'):
        poly = ein if poly_name == 'ein' else eout
        ztop = (P('POD_Z_T_IN') if poly_name == 'ein' else P('POD_Z_T_OUT')) - gap
        if poly_name == 'ein' and end == 'R':      # stay under the rear upright's bolt heads (Z UPRIGHT_Z0 + 8)
            ztop = P('UPRIGHT_Z0') + 8 - 3.8 - gap
        poly = _clip(poly, 0, 1, ztop)
        poly = _clip(poly, d, 0, d * cy + r1)        # no further out than the shell
        if poly_name == 'ein' and end == 'F':     # #28: stop at the plate end (the intake belt runs ahead of it)
            poly = _clip(poly, d, 0, d * P('POD_Y_F'))
        if poly_name == 'eout' and end == 'R':    # rear: keep the outside ear off the shell's rear corner
            poly = _clip(poly, d, 0, d * (yend - 6.0))
        if poly_name == 'ein':
            ein = poly
        else:
            eout = poly
    keep = [(P('STO_Y_F'), P('STO_Z_T'), 4.5)] if end == 'F' else [(P('STO_Y_R'), P('STO_Z_T'), 4.5)]
    return dict(shell=shell, ein=ein, eout=eout, pin=pin, pout=pout, keep=keep,
                xin=P('POD_IN_X'), xout=P('POD_OUT_X'), t=t, gap=gap, d=P('M4_CLEAR_D'))


def _plane_x(root, x_mm):
    ci = root.constructionPlanes.createInput()
    ci.setByOffset(root.yZConstructionPlane, adsk.core.ValueInput.createByReal(x_mm / 10))
    return root.constructionPlanes.add(ci)


def _slab(root, x0, x1, poly, holes, keepouts, hole_d, op, name):
    """Extrude polygon (y, z) between world X x0..x1 (mm); cut holes; leave keep-out circles open."""
    pl = _plane_x(root, x0)
    sk = root.sketches.add(pl); sk.name = name
    sk.isComputeDeferred = True
    L = sk.sketchCurves.sketchLines
    m = lambda y, z: sk.modelToSketchSpace(adsk.core.Point3D.create(x0 / 10, y / 10, z / 10))
    pts = [m(y, z) for y, z in poly]
    pts = [adsk.core.Point3D.create(p.x, p.y, 0) for p in pts]
    lines = []
    for i in range(len(pts)):
        a = lines[-1].endSketchPoint if lines else pts[0]
        b = lines[0].startSketchPoint if i == len(pts) - 1 else pts[i + 1]
        lines.append(L.addByTwoPoints(a, b))
    circles = [(y, z, hole_d / 2) for y, z in holes] + [(y, z, r) for y, z, r in keepouts]
    for y, z, r in circles:
        c = m(y, z)
        sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(c.x, c.y, 0), r / 10)
    sk.isComputeDeferred = False
    prof = max(sk.profiles, key=lambda p: p.areaProperties().area)
    ef = root.features.extrudeFeatures
    ei = ef.createInput(prof, op)
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByReal((x1 - x0) / 10)),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    f = ef.add(ei); f.name = name
    return f


def build_guard(design, end, side):
    """Right side built directly; left side = the same geometry at -X (X mirrored, ears swap faces)."""
    root = design.rootComponent
    G = guard_geometry(design, end)
    s = 1 if side == 'R' else -1
    xin, xout, t, gap = G['xin'], G['xout'], G['t'], G['gap']
    X = lambda a, b: (min(s * a, s * b), max(s * a, s * b))
    NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
    a, b = X(xin + gap, xout - gap)
    f = _slab(root, a, b, G['shell'], [], [], G['d'], NEW, 'Shell')
    a, b = X(xin, xin + t)
    _slab(root, a, b, G['ein'], G['pin'], G['keep'], G['d'], JOIN, 'EarIn')
    a, b = X(xout - t, xout)
    _slab(root, a, b, G['eout'], G['pout'], G['keep'], G['d'], JOIN, 'EarOut')
    # #57 bridges from the flat wall to the ear that does not reach it (front: inside ear, rear: outside ear)
    (y0, zw0), (y1, _), (_, zw1), _ = G['shell']
    cy = y0 - (1 if end == 'F' else -1) * (y0 - y1 + 0)  # unused
    d = 1 if end == 'F' else -1
    yr1 = max(y0, y1) if d > 0 else min(y0, y1)
    if end == 'F':
        off0, za, zb, ex = 15.0, zw1 - 6.0, zw1, X(xin, xin + t)
    else:
        off0, za, zb, ex = 7.5, zw1 - 8.0, zw1, X(xout - t, xout)
    yb = yr1 - d * off0
    poly = [(min(yb, yr1), za), (max(yb, yr1), za), (max(yb, yr1), zb), (min(yb, yr1), zb)]
    _slab(root, ex[0], ex[1], poly, [], [], G['d'], JOIN, 'Bridge')
    bodies = list(root.bRepBodies)
    if len(bodies) > 1:     # combine whatever is left separate into the first body
        ci = root.features.combineFeatures.createInput(bodies[0], adsk.core.ObjectCollection.createWithArray(bodies[1:]))
        ci.operation = JOIN
        root.features.combineFeatures.add(ci)
    body = root.bRepBodies.item(0)
    body.name = '10-WheelGuard-%s%s' % (end, side)
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in ('PETG', 'Plastic', 'ABS Plastic'):
        mat = lib.materials.itemByName(n) if lib else None
        if mat:
            body.material = mat
            break
    root.partNumber = '26123-10-10%s%s' % (end, side)
    root.description = 'Wheel guard %s%s, printed PETG-CF: flat wall 3 mm off the wheel (#57), ears bolted to both pod plates (#25)' % (end, side)
    return body, G


def fastener_list(design):
    """#25 outside-ear bolts: 2802-0004-0012 from the outside plate's outer face + 2812 nylock on the ear's inner face."""
    out = []
    for end in ('F', 'R'):
        G = guard_geometry(design, end)
        for side, s in (('R', 1), ('L', -1)):
            tag = end + side
            for i, (y, z) in enumerate(G['pout']):
                out.append(('2802-0004-0012', 'Guard-' + tag, 'S', (s * (G['xout'] + design.userParameters.itemByName('PLATE_T').value * 10), y, z),
                            (-s, 0, 0), 'GdScr%d-%s' % (i + 1, tag)))
                out.append(('2812-0004-0007', 'Guard-' + tag, 'N', (s * (G['xout'] - G['t']), y, z), (-s, 0, 0), 'GdNut%d-%s' % (i + 1, tag)))
    return out


def place_guards(app, root, robot):
    pr = _sub(robot, '02_Printed')
    out = []
    for tag in ('FR', 'FL', 'RR', 'RL'):
        out.append(place(root, _sub(pr, '10-WheelGuard-' + tag, True), 'Guard-' + tag, '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm'))
    return out


def rebuild_guard(design, end, side):
    """Clear the part's timeline (bodies, features, sketches, planes) and build it again."""
    tl = design.timeline
    for i in range(tl.count - 1, -1, -1):
        try:
            tl.item(i).entity.deleteMe()
        except Exception:
            pass
    for b in list(design.rootComponent.bRepBodies):
        b.deleteMe()
    return build_guard(design, end, side)
