"""Phase E transfer (decision #29). Load: fusion_helpers, web, then this file (uses pockets / cut_pockets).

40-ChannelWall (03_Sheet, 3.175 6061, webbed, ONE file used L and R): the channel side from the intake to the chimney
back, inner faces at X +/-CH_INNER/2. It carries the two tubing-shaft bearings (A incline, C chimney), the printed
incline frame, the chimney front block, and hangs on three 40-WallBracket (formed 5052 L): one on the front brace web,
two under the deck on the turret outer-race screws.
Part-local frames: wall x = world Y, y = world Z, thickness +z (-> world +X on the right, mirrored by placement).
"""
import math
import adsk.core, adsk.fusion

VARS = [
    ('INC_Y0', '134.6 mm', '#29 incline plane passes (INC_Y0, INC_Z0)'),
    ('INC_Z0', '7.6 mm', '#29 incline plane passes (INC_Y0, INC_Z0)'),
    ('CHIM_Z', '100.3 mm', '#29 chimney floor top'),
    ('WALL_Y_F', '127 mm', '#29 channel wall front edge'),
    ('WALL_Y_R', '-128 mm', '#29 channel wall rear edge (part is 255 long)'),
    ('WALL_Z_BOT', '10 mm', '#29 channel wall lowest edge'),
    ('WALL_Z_TOP', '215 mm', '#29 channel wall top'),
    ('WALL_DROP', '16 mm', '#29 wall bottom edge / frame rail depth below the floor plane (lug hole at 2/3: a nylock clears the 4 mm skin)'),
    ('WALL_RISE', '135 mm', '#29 wall top above the floor plane on the incline'),
    ('WALL_NOTCH_Y', '116 mm', '#29 wall is low ahead of this Y (passes under the front brace)'),
    ('WALL_NOTCH_Z', 'FB_Z0 - 0.5 mm', '#29 wall top under the front brace'),
    ('TR_A_Y', '79.2 mm', '#29 incline tubing shaft A'),
    ('TR_A_Z', '164.1 mm', '#29 incline tubing shaft A (45T belt, 16T:24T from the transfer motor, CD 62.2)'),
    ('TR_C_Y', '-115.5 mm', '#29 chimney tubing shaft C'),
    ('TR_C_Z', '118.4 mm', '#29 chimney tubing shaft C (104T belt from A, CD 200)'),
    ('TR_BELT_X', 'CH_INNER / 2 + PLATE_T + BRG_FLANGE_T + 0.5 mm + PULLEY_W / 2', '#29 A-C belt plane (left side, -X)'),
    ('TRANSFER_RATIO', '1.5', '#29 16T motor pulley : 24T shaft pulley (goBILDA REX HTD pulleys are 16T / 24T only)'),
    ('HUBS_PER_SHAFT', '4', '#29 hubs at X +/-10, +/-30'),
    ('HUB_D', '22 mm', '#29 tubing hub diameter'),
    ('HUB_W', '12 mm', '#29 tubing hub width'),
    ('FRAME_Y_F', '134 mm', '#29 incline frame front edge'),
    ('FRAME_Y_R', '-78 mm', '#29 chimney floor rear edge (clear of the shaft C fingers)'),
    ('FRAME_HW', 'CH_INNER / 2 - 0.5 mm', '#29 incline frame half width'),
    ('FRAME_SKIN', '4 mm', '#29 incline frame skin'),
    ('FRAME_RAIL', '8 mm', '#29 incline frame side rail width'),
    ('CF_Y0', '-14 mm', '#29 chimney front block face'),
    ('CF_T', '10 mm', '#29 chimney front block thickness'),
    ('CF_Z0', '175 mm', '#29 chimney front block bottom (a POLLEN on the floor tops out at 171.3: 3.7 mm under it)'),
    ('CF_HOLE_ZA', '182 mm', '#29 chimney front lower bolt (upper = WALL_Z_TOP - 10)'),
    ('CF_NUT_IN', '8 mm', '#29 chimney front: plastic between the side face and the captive nylock'),
    ('WB_W', '30 mm', '#29 wall bracket width'),
    ('WB_LEG', '16 mm', '#29 wall bracket leg'),
    ('WB_FOOT', '30 mm', '#29 wall bracket foot'),
    ('WB_HOLE', '10 mm', '#29 wall bracket leg holes from the bend face'),
]
UNITLESS = ('TRANSFER_RATIO', 'HUBS_PER_SHAFT')
FRAME_LUGS_Y = (100.0, 40.0)      # on the incline (hole WALL_DROP * 2/3 under the plane)
FRAME_LUG_FLAT = -60.0            # on the chimney floor
DECK_BRKT_Y = (-32.4, -94.6)      # = turret race holes at X 65.05 (chassis_ek)


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def zf(um, y):
    E = _E(um)
    return E('INC_Z0') + (E('INC_Y0') - y) * math.tan(um.evaluateExpression('INCLINE_DEG', 'rad'))


def y_at(um, z):
    E = _E(um)
    return E('INC_Y0') - (z - E('INC_Z0')) / math.tan(um.evaluateExpression('INCLINE_DEG', 'rad'))


def wall_outline(um):
    E = _E(um)
    yf, yr, zb, zt, dr, ri = E('WALL_Y_F'), E('WALL_Y_R'), E('WALL_Z_BOT'), E('WALL_Z_TOP'), E('WALL_DROP'), E('WALL_RISE')
    ny, nz, cz = E('WALL_NOTCH_Y'), E('WALL_NOTCH_Z'), E('CHIM_Z')
    return [(yf, zb), (y_at(um, zb + dr), zb), (y_at(um, cz), cz - dr), (yr, cz - dr), (yr, zt), (y_at(um, zt - ri), zt),
            (ny, zf(um, ny) + ri), (ny, nz), (yf, nz)]


def wall_holes(um):
    """[(y, z, d)]: bearings, frame lugs, chimney front block, bracket legs."""
    E = _E(um)
    d = E('M4_CLEAR_D'); dr = E('WALL_DROP')
    h = [(E('TR_A_Y'), E('TR_A_Z'), E('BRG_OD')), (E('TR_C_Y'), E('TR_C_Z'), E('BRG_OD'))]
    h += [(y, zf(um, y) - dr * 2 / 3, d) for y in FRAME_LUGS_Y] + [(FRAME_LUG_FLAT, E('CHIM_Z') - dr * 2 / 3, d)]
    yc = E('CF_Y0') + E('CF_T') / 2
    h += [(yc, E('CF_HOLE_ZA'), d), (yc, E('WALL_Z_TOP') - 10, d)]
    zl = E('DECK_Z') - E('PLATE_T') - E('WB_HOLE')
    for yb in DECK_BRKT_Y:
        h += [(yb - 8, zl, d), (yb + 8, zl, d)]
    yl = E('FB_Y_F') - E('PLATE_T') - E('WB_HOLE'); zc = (E('FB_Z0') + E('FB_Z1')) / 2
    h += [(yl, zc - 8, d), (yl, zc + 8, d)]
    return h


def _poly(root, plane, pts_model, name):
    """Closed polygon sketch from model points (cm Point3D list), lines fixed."""
    sk = root.sketches.add(plane); sk.name = name
    P = adsk.core.Point3D.create
    ps = [sk.modelToSketchSpace(p) for p in pts_model]
    L = sk.sketchCurves.sketchLines
    n = len(ps)
    first = prev = None
    for i in range(n):
        a = prev.endSketchPoint if prev else P(ps[i].x, ps[i].y, 0)
        b = first.startSketchPoint if i == n - 1 else P(ps[i + 1].x, ps[i + 1].y, 0)
        ln = L.addByTwoPoints(a, b)
        first = first or ln; prev = ln
    for ln in L:
        ln.isFixed = True
    return sk


def _circles(root, plane, pts_model_r, name):
    sk = root.sketches.add(plane); sk.name = name
    P = adsk.core.Point3D.create
    for p, r in pts_model_r:
        q = sk.modelToSketchSpace(p)
        c = sk.sketchCurves.sketchCircles.addByCenterRadius(P(q.x, q.y, 0), r)
        c.isFixed = True
    return sk


def _ext(root, sk, a_expr, b_expr, op):
    """Extrude every sketch profile between two signed offsets (expressions) along the sketch normal."""
    ef = root.features.extrudeFeatures
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ei = ef.createInput(profs, op)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByString(a_expr))
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('(%s) - (%s)' % (b_expr, a_expr))),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    return ef.add(ei)


NEWB = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOINB = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUTB = adsk.fusion.FeatureOperations.CutFeatureOperation


def _mat(body, names):
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in names:
        m = lib.materials.itemByName(n) if lib else None
        if m:
            body.material = m
            return


def _inside_poly(out, p, F):
    x, y = p; n = len(out); c = False
    for i in range(n):
        (x1, y1), (x2, y2) = out[i], out[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    if not c:
        return False
    for i in range(n):      # keep the frame width to every edge
        (x1, y1), (x2, y2) = out[i], out[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
        if math.hypot(x - x1 - t * dx, y - y1 - t * dy) < F:
            return False
    return True


def build_wall(design):
    """Plate-local: x = world Y, y = world Z, sketched on XY, thickness 0..PLATE_T along +z."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    out = wall_outline(um)
    sk = _poly(root, root.xYConstructionPlane, [P(y / 10, z / 10, 0) for y, z in out], 'Outline')
    _ext(root, sk, '0 mm', 'PLATE_T', NEWB)
    H = wall_holes(um)
    sk = _circles(root, root.xYConstructionPlane, [(P(y / 10, z / 10, 0), d / 20) for y, z, d in H], 'Holes')
    _ext(root, sk, '-1 mm', 'PLATE_T + 1 mm', CUTB)
    B = E('WEB_BOSS')
    circ = [(y, z, d / 2 + (10 if d > 10 else B)) for y, z, d in H]
    ys = [p[0] for p in out]; zs = [p[1] for p in out]
    tris = pockets((min(ys), max(ys), min(zs), max(zs)), circ, [], E('WEB_PITCH'), E('WEB_RIB'), E('WEB_FRAME'))
    F = E('WEB_FRAME')
    tris = [t for t in tris if all(_inside_poly(out, v, F) for v in t)]
    _, n = cut_pockets(root, root.xYConstructionPlane, root.bRepBodies.item(0), tris, 'PLATE_T',
                       adsk.fusion.ExtentDirections.PositiveExtentDirection, 'WEB_FILLET')
    body = root.bRepBodies.item(0); body.name = '40-ChannelWall'
    _mat(body, ('Aluminum 6061',))
    root.partNumber = '26123-40-01'
    root.description = 'Transfer channel wall (#29), 3.175 mm 6061, webbed, used L and R: shaft A / C bearings, frame lugs, chimney front, 3 brackets'
    return body, n


def build_bracket(design):
    """40-WallBracket, formed 5052 L. Local: leg slab x 0..PLATE_T (wall-side face x = 0) from y 0 down to -WB_LEG;
    foot slab y -PLATE_T..0 from x 0 to WB_FOOT; width along z (+/-WB_W/2)."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    T, LG, FT, WH = E('PLATE_T'), E('WB_LEG'), E('WB_FOOT'), E('WB_HOLE')
    pts = [(0, -LG), (T, -LG), (T, -T), (FT, -T), (FT, 0), (0, 0)]
    sk = _poly(root, root.xYConstructionPlane, [P(x / 10, y / 10, 0) for x, y in pts], 'L')
    _ext(root, sk, '-WB_W / 2', 'WB_W / 2', NEWB)
    fil = root.features.filletFeatures
    for (ex, ey), r in (((T, -T), 'PLATE_T / 2'), ((0, 0), 'PLATE_T * 1.5')):
        col = adsk.core.ObjectCollection.create()
        for e in root.bRepBodies.item(0).edges:
            g = e.geometry
            if g.curveType == adsk.core.Curve3DTypes.Line3DCurveType:
                a, b = g.startPoint, g.endPoint
                if all(abs(v) < 1e-4 for v in (a.x * 10 - ex, b.x * 10 - ex, a.y * 10 - ey, b.y * 10 - ey)):
                    col.add(e)
        fi = fil.createInput(); fi.addConstantRadiusEdgeSet(col, adsk.core.ValueInput.createByString(r), False); fil.add(fi)
    sk = _circles(root, root.yZConstructionPlane, [(P(0, -WH / 10, s * 0.8), E('M4_CLEAR_D') / 20) for s in (1, -1)], 'LegHoles')
    ef = root.features.extrudeFeatures
    for sk_, in ((sk,),):
        ei = ef.createInput(sk_.profiles.item(0), CUTB)
        profs = adsk.core.ObjectCollection.create()
        for p in sk_.profiles:
            profs.add(p)
        ei = ef.createInput(profs, CUTB)
        d = adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('PLATE_T + 1 mm'))
        d2 = adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('PLATE_T + 1 mm'))
        ei.setTwoSidesExtent(d, d2)
        ef.add(ei)
    fx = E('WALL_BRKT_X') - (E('CH_INNER') / 2 + T)
    sk = _circles(root, root.xZConstructionPlane, [(P(fx / 10, 0, 0), E('M4_CLEAR_D') / 20)], 'FootHole')
    ei = ef.createInput(sk.profiles.item(0), CUTB)
    d = adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('PLATE_T + 1 mm'))
    d2 = adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('PLATE_T + 1 mm'))
    ei.setTwoSidesExtent(d, d2)
    ef.add(ei)
    body = root.bRepBodies.item(0); body.name = '40-WallBracket'
    _mat(body, ('Aluminum 5052', 'Aluminum 6061'))
    root.partNumber = '26123-40-02'
    root.description = 'Transfer wall bracket (#29), 3.175 mm 5052 formed L: 2 x M4 to the wall, 1 x M4 foot (deck: turret race screw; front brace: web)'
    return body


def build_frame(design):
    """02_Printed/40-InclineFrame, robot frame: skin on the incline plane + chimney floor, two side rails with the lug
    holes (M4 through the wall into a captive nylock)."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    yf, yr, cz, st, dr = E('FRAME_Y_F'), E('FRAME_Y_R'), E('CHIM_Z'), E('FRAME_SKIN'), E('WALL_DROP')
    yk = y_at(um, cz)
    ta = math.tan(um.evaluateExpression('INCLINE_DEG', 'rad'))
    vs = st * math.sqrt(1 + ta * ta)          # vertical drop that gives a perpendicular skin thickness st
    skin = [(yf, zf(um, yf)), (yk, cz), (yr, cz), (yr, cz - st), (yk, cz - st), (yf, zf(um, yf) - vs)]
    zmin = 5.0
    rail = [(yf, zf(um, yf)), (yk, cz), (yr, cz), (yr, cz - dr), (yk, cz - dr), (y_at(um, zmin + dr), zmin), (yf, zmin)]
    s1 = _poly(root, root.yZConstructionPlane, [P(0, y / 10, z / 10) for y, z in skin], 'Skin')
    _ext(root, s1, '-FRAME_HW', 'FRAME_HW', NEWB)
    s2 = _poly(root, root.yZConstructionPlane, [P(0, y / 10, z / 10) for y, z in rail], 'Rail')
    _ext(root, s2, 'FRAME_HW - FRAME_RAIL', 'FRAME_HW', JOINB)
    _ext(root, s2, '-FRAME_HW', '-(FRAME_HW - FRAME_RAIL)', JOINB)
    lugs = [(y, zf(um, y) - dr * 2 / 3) for y in FRAME_LUGS_Y] + [(FRAME_LUG_FLAT, cz - dr * 2 / 3)]
    s3 = _circles(root, root.yZConstructionPlane, [(P(0, y / 10, z / 10), E('M4_CLEAR_D') / 20) for y, z in lugs], 'LugHoles')
    _ext(root, s3, '-(FRAME_HW + 1 mm)', 'FRAME_HW + 1 mm', CUTB)
    body = root.bRepBodies.item(0); body.name = '40-InclineFrame'
    _mat(body, ('PETG', 'Plastic', 'ABS Plastic'))
    root.partNumber = '26123-40-03'
    root.description = 'Incline + chimney floor (#29), PETG: 4 mm skin with grip mat, side rails, 3 x M4 per side through the channel walls'
    return body


def build_front(design):
    """02_Printed/40-ChimneyFront, robot frame: block between the walls above the chimney entrance, grip mat on -Y."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    y0, t, z0, z1 = E('CF_Y0'), E('CF_T'), E('CF_Z0'), E('WALL_Z_TOP')
    s1 = _poly(root, root.yZConstructionPlane, [P(0, y / 10, z / 10) for y, z in ((y0, z0), (y0 + t, z0), (y0 + t, z1), (y0, z1))], 'Block')
    _ext(root, s1, '-FRAME_HW', 'FRAME_HW', NEWB)
    yc = y0 + t / 2
    s2 = _circles(root, root.yZConstructionPlane, [(P(0, yc / 10, z / 10), E('M4_CLEAR_D') / 20) for z in (E('CF_HOLE_ZA'), z1 - 10)], 'Holes')
    _ext(root, s2, '-(FRAME_HW + 1 mm)', 'FRAME_HW + 1 mm', CUTB)
    # captive nylock slots (2812-0004-0007, 7 AF / 8.08 AC x 4.85): CF_NUT_IN from each side face, open to the +Y
    # (intake) face; a flat sits on the slot end (flats across Y), corners across the 8.3 slot width
    for z in (E('CF_HOLE_ZA'), z1 - 10):
        s3 = _poly(root, root.yZConstructionPlane, [P(0, y / 10, zz / 10) for y, zz in
                   ((yc - 3.6, z - 4.15), (y0 + t, z - 4.15), (y0 + t, z + 4.15), (yc - 3.6, z + 4.15))], 'NutSlot')
        _ext(root, s3, 'FRAME_HW - CF_NUT_IN - 5.2 mm', 'FRAME_HW - CF_NUT_IN', CUTB)
        _ext(root, s3, '-(FRAME_HW - CF_NUT_IN)', '-(FRAME_HW - CF_NUT_IN - 5.2 mm)', CUTB)
    body = root.bRepBodies.item(0); body.name = '40-ChimneyFront'
    _mat(body, ('PETG', 'Plastic', 'ABS Plastic'))
    root.partNumber = '26123-40-04'
    root.description = 'Chimney front wall (#29), PETG block with grip mat, 2 x M4 per side through the channel walls into captive nylocks'
    return body


def build_hub(design, flen='FINGER_LEN', name='40-TubingHub'):
    """02_Printed/40-TubingHub: axis local Y, centred. PETG hub HUB_D x HUB_W with printed REX bore and 4 radial
    sockets; the 4 surgical-tubing fingers (P29, dia TUBING_OD, tip radius HUB_D/2 + FINGER_LEN) are bodies in the file."""
    root = design.rootComponent; um = design.unitsManager
    ev = lambda e: um.evaluateExpression(e, 'cm')
    tb = adsk.fusion.TemporaryBRepManager.get()
    P = adsk.core.Point3D.create; V = adsk.core.Vector3D.create
    R, W, rt = ev('HUB_D') / 2, ev('HUB_W'), ev('TUBING_OD') / 2
    tip = R + ev(flen); af = ev('REX_AF'); rd = ev('REX_D') / 2
    hub = tb.createCylinderOrCone(P(0, -W / 2, 0), R, P(0, W / 2, 0), R)
    hexb = None
    c = af / math.sqrt(3)
    for k in range(3):
        a = math.radians(60 * k)
        b = tb.createBox(adsk.core.OrientedBoundingBox3D.create(P(0, 0, 0), V(math.cos(a), 0, math.sin(a)), V(0, 1, 0), 2 * c, W * 1.2, af))
        if hexb is None:
            hexb = b
        else:
            tb.booleanOperation(hexb, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)
    tb.booleanOperation(hexb, tb.createCylinderOrCone(P(0, -W, 0), rd, P(0, W, 0), rd), adsk.fusion.BooleanTypes.IntersectionBooleanType)
    tb.booleanOperation(hub, hexb, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    fingers = []
    r0 = rd + 0.15
    for k in range(4):
        a = math.radians(45 + 90 * k)
        d = (math.cos(a), 0.0, math.sin(a))
        f = tb.createCylinderOrCone(P(d[0] * r0, 0, d[2] * r0), rt, P(d[0] * tip, 0, d[2] * tip), rt)
        sock = tb.createCylinderOrCone(P(d[0] * r0, 0, d[2] * r0), rt + 0.005, P(d[0] * (R + 0.1), 0, d[2] * (R + 0.1)), rt + 0.005)
        tb.booleanOperation(hub, sock, adsk.fusion.BooleanTypes.DifferenceBooleanType)
        fingers.append(f)
    bf = root.features.baseFeatures.add(); bf.startEdit()
    root.bRepBodies.add(hub, bf).name = name
    for k, f in enumerate(fingers):
        root.bRepBodies.add(f, bf).name = 'Finger%d-tubing' % (k + 1)
    bf.finishEdit()
    root.partNumber = '26123-40-05' + ('L' if flen != 'FINGER_LEN' else '')
    root.description = 'Tubing hub (#29), PETG 100 %: REX bore, 4 sockets; 4 x 3/8 in surgical tubing fingers (P29) shown as bodies'
    return root.bRepBodies.item(0)


def build_belt2(design, t1, t2, cd_mm, name):
    """HTD 5M belt on pulleys of t1 teeth at the origin and t2 teeth at (cd, 0); same rules as htd_belt (#14).
    Built from TemporaryBRep-free sketch arcs + lines (fixed): re-run after changing the centre distance."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    pld, bt = E('HTD_PLD'), E('BELT_BACK_T')
    ri = [t * 5.0 / math.pi / 2 - pld for t in (t1, t2)]
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = name
    Q = lambda p: P(p[0] / 10, p[1] / 10, 0)
    L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
    for r1, r2 in ((ri[0] + bt, ri[1] + bt), (ri[0], ri[1])):
        b = math.asin((r1 - r2) / cd_mm)
        up = (math.sin(b), math.cos(b)); dn = (math.sin(b), -math.cos(b))
        T1u, T1d = (r1 * up[0], r1 * up[1]), (r1 * dn[0], r1 * dn[1])
        T2u, T2d = (cd_mm + r2 * up[0], r2 * up[1]), (cd_mm + r2 * dn[0], r2 * dn[1])
        L.addByTwoPoints(Q(T1u), Q(T2u))
        L.addByTwoPoints(Q(T1d), Q(T2d))
        A.addByThreePoints(Q(T2u), Q((cd_mm + r2, 0.0)), Q(T2d))
        A.addByThreePoints(Q(T1d), Q((-r1, 0.0)), Q(T1u))
    for c in sk.sketchCurves:
        c.isFixed = True
    band = min(sk.profiles, key=lambda p: p.areaProperties().area)   # ring between the two loops is the smaller profile
    ei = root.features.extrudeFeatures.createInput(band, NEWB)
    ei.setSymmetricExtent(adsk.core.ValueInput.createByString('BELT_W'), True)
    f = root.features.extrudeFeatures.add(ei)
    body = f.bodies.item(0); body.name = name
    _mat(body, ('Rubber, Neoprene', 'Rubber'))
    root.partNumber = name
    root.description = 'goBILDA %s HTD 5M 9 mm belt, modelled from the published size (#14): %dT : %dT at CD %.2f' % (name, t1, t2, cd_mm)
    return body, ri
