"""Belly, rear brace, front brace and deck split at X = 0 (decision #23, 256 mm limit) and webbed (#22).
Load after fusion_helpers, web, brace (box, holes_x, bends, build_*). All parts are modelled in the robot frame.

Seam joints: a flat 3.175 mm 6061 splice plate (its own 03_Sheet file) bolted across the seam with goBILDA
2802 button heads + 2812 nylocks, 2 columns at X = +/-SPLICE_BX:
  belly   - 10-BellySplice on top of the web, Y SPL_BELLY_Y0..Y1 (clear of the battery bay), 4 rows
  braces  - 10-BraceSplice on the inner face of the rear brace web and the rear face of the front brace web, 2 rows
  deck    - 10-DeckSplice under the deck in front of and behind the turret bore, 2 rows each
"""
import adsk.core, adsk.fusion

SPLICE_BX = 10.0           # mm, bolt columns either side of the seam
BELLY_SPL = (-112.0, 18.0)  # belly splice Y range (battery bay is Y -178 .. -126)
BELLY_ROWS = (-100.0, -66.0, -32.0, 2.0)
DECK_SPL = ((15.0, 55.0), (-180.0, -140.0))  # front (#38: moved 10 mm forward, clear of tubing shaft S3) / rear deck splice Y ranges


def _ev(um, e):
    return um.evaluateExpression(e, 'mm') * 10


def _cut_half(root, um, side, lo_rest=None, hi_rest=None, axes=None):
    """Remove the other half: keep X > SEAM_GAP/2 for side 'R', X < -SEAM_GAP/2 for 'L'. Split at a signed offset
    construction plane (a sketch distance dimension near the origin can solve to the wrong side)."""
    ci = root.constructionPlanes.createInput()
    ci.setByOffset(root.yZConstructionPlane, adsk.core.ValueInput.createByString(('' if side == 'R' else '-') + 'SEAM_GAP / 2'))
    pl = root.constructionPlanes.add(ci); pl.name = 'Seam'
    body = root.bRepBodies.item(0)
    sf = root.features.splitBodyFeatures
    sf.add(sf.createInput(body, pl, True))
    for b in list(root.bRepBodies):
        c = (b.boundingBox.minPoint.x + b.boundingBox.maxPoint.x) / 2
        if (c < 0) == (side == 'R'):
            root.features.removeFeatures.add(b)


def _holes(root, um, plane, pts_model, d_expr, name):
    """Through-all M4 clearance holes on an origin plane; pts_model = [(x, y, z) mm]."""
    sk = root.sketches.add(plane); sk.name = name
    P = adsk.core.Point3D.create
    r = um.evaluateExpression(d_expr, 'cm') / 2
    for x, y, z in pts_model:
        c = sk.modelToSketchSpace(P(x / 10, y / 10, z / 10))
        circ = sk.sketchCurves.sketchCircles.addByCenterRadius(P(c.x, c.y, 0), r)
        circ.centerSketchPoint.isFixed = True
        sk.sketchDimensions.addDiameterDimension(circ, P(c.x + r, c.y + r, 0)).parameter.expression = d_expr
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ef = root.features.extrudeFeatures
    ei = ef.createInput(profs, CUT)
    ei.setTwoSidesExtent(adsk.fusion.ThroughAllExtentDefinition.create(), adsk.fusion.ThroughAllExtentDefinition.create())
    f = ef.add(ei); f.name = name
    return f


def _web_cut(root, plane, tris, to_model):
    """Two-sided through-all pocket cut (formed parts: the pockets stay inside the web footprint)."""
    sk = root.sketches.add(plane); sk.name = 'Web'
    sk.isComputeDeferred = True
    L = sk.sketchCurves.sketchLines
    for t in tris:
        pts = [sk.modelToSketchSpace(to_model(x, y)) for x, y in t]
        pts = [adsk.core.Point3D.create(p.x, p.y, 0) for p in pts]
        l1 = L.addByTwoPoints(pts[0], pts[1]); l2 = L.addByTwoPoints(l1.endSketchPoint, pts[2])
        l3 = L.addByTwoPoints(l2.endSketchPoint, l1.startSketchPoint)
        for ln in (l1, l2, l3):
            ln.startSketchPoint.isFixed = True; ln.endSketchPoint.isFixed = True
    sk.isComputeDeferred = False
    if not tris:
        return 0
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        if p.areaProperties().area < 5:      # cm^2: pockets only
            profs.add(p)
    ef = root.features.extrudeFeatures
    ei = ef.createInput(profs, CUT)
    ei.setTwoSidesExtent(adsk.fusion.ThroughAllExtentDefinition.create(), adsk.fusion.ThroughAllExtentDefinition.create())
    cut = ef.add(ei); cut.name = 'Web'
    n = sk.xDirection.crossProduct(sk.yDirection)
    col = adsk.core.ObjectCollection.create(); seen = set()
    for f in cut.sideFaces:
        for e in f.edges:
            g = e.geometry
            if g.curveType != adsk.core.Curve3DTypes.Line3DCurveType:
                continue
            v = g.startPoint.vectorTo(g.endPoint); v.normalize()
            if abs(abs(v.dotProduct(n)) - 1) < 1e-6 and e.tempId not in seen:
                seen.add(e.tempId); col.add(e)
    if col.count:
        fi = root.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(col, adsk.core.ValueInput.createByString('WEB_FILLET'), False)
        root.features.filletFeatures.add(fi)
    return len(tris)


def _mirror_x(items, s):
    return [(s * a, s * b) + tuple(r) for a, b, *r in items] if False else items


def belly_half(design, side):
    root = design.rootComponent; um = design.unitsManager
    build_belly(design)
    s = 1 if side == 'R' else -1
    _cut_half(root, um, side)
    pts = [(s * SPLICE_BX, y, 16) for y in BELLY_ROWS]
    _holes(root, um, root.xYConstructionPlane, pts, 'M4_CLEAR_D', 'SpliceHoles')
    E = lambda e: _ev(um, e)
    B, F = E('WEB_BOSS'), E('WEB_FRAME')
    xin = E('SEAM_GAP') / 2; xout = E('BRACE_HW') - E('PLATE_T') - E('BEND_R')
    rect = (xin, xout, E('BELLY_Y_R'), E('BELLY_Y_F'))
    circ = [(SPLICE_BX, y, E('M4_CLEAR_D') / 2 + B) for y in BELLY_ROWS]
    if 'belly_extra' in globals():   # #27 holes: solid rings (nut AC 8.08 fits inside M4/2 + WEB_BOSS)
        circ += [(abs(x), y, E('M4_CLEAR_D') / 2 + B) for x, y in belly_extra(um) if x * s > 0]
    # flange bolts sit at the plate; keep the bend zone + splice footprint + odometry windows solid
    rects = [(0, 20 + B, BELLY_SPL[0] - B, BELLY_SPL[1] + B)]
    for cx, cy, w, l in ((E('POD_FWD_X'), E('POD_FWD_Y'), E('POD_CUT_W'), E('POD_CUT_L')),
                         (E('POD_STR_X'), E('POD_STR_Y'), E('POD_CUT_L'), E('POD_CUT_W'))):
        if cx * s > 0:
            rects.append((abs(cx) - w / 2 - F, abs(cx) + w / 2 + F, cy - l / 2 - F, cy + l / 2 + F))
    tris = pockets(rect, circ, rects, E('WEB_PITCH'), E('WEB_RIB'), F)
    zc = (E('BELLY_Z_B') + E('BELLY_TOP_Z')) / 2
    n = _web_cut(root, root.xYConstructionPlane, tris, lambda x, y: adsk.core.Point3D.create(s * x / 10, y / 10, zc / 10))
    return _finish_half(design, '10-BellyPlate-' + side, '26123-10-01' + side,
                        'Belly brace %s half, 5052 formed U (#16), webbed (#22), split at X 0 (#23)' % side), n


def brace_half(design, which, side):
    root = design.rootComponent; um = design.unitsManager
    E = lambda e: _ev(um, e)
    s = 1 if side == 'R' else -1
    if which == 'Rear':
        build_rear(design)
        y0, y1, z0, z1, yw = 'POD_Y_R_IN - 1 mm', 'POD_Y_R_IN + RB_FL_L + 1 mm', 'RB_Z0 - 1 mm', 'RB_Z1 + 1 mm', E('POD_Y_R_IN') + E('PLATE_T') / 2
        zc = (E('RB_Z0') + E('RB_Z1')) / 2; za, zb = E('RB_Z0'), E('RB_Z1')
        pn, desc = '26123-10-05' + side, 'Rear cross brace %s half, 5052 formed U (#17), webbed (#22), split at X 0 (#23)'
    else:
        build_front(design)
        y0, y1, z0, z1, yw = 'FB_Y_F - FB_FL_L - 1 mm', 'FB_Y_F + 1 mm', 'FB_Z0 - 1 mm', 'FB_Z1 + 1 mm', E('FB_Y_F') - E('PLATE_T') / 2
        zc = (E('FB_Z0') + E('FB_Z1')) / 2; za, zb = E('FB_Z0'), E('FB_Z1')
        pn, desc = '26123-10-06' + side, 'Front cross brace %s half, 5052 formed U (#17), webbed (#22), split at X 0 (#23)'
    _cut_half(root, um, side)
    front = which == 'Front'
    # #32: the front splice bolts sit high (FSPL_HOLE_ZA / ZB) so a POLLEN climbing the incline clears the nuts
    hz = (E('FSPL_HOLE_ZA'), E('FSPL_HOLE_ZB')) if front else (zc - 10, zc + 10)
    pts = [(s * SPLICE_BX, yw, z) for z in hz]
    ext = brace_extra(um) if (front and 'brace_extra' in globals()) else []
    pts += [(s * x, yw, z) for x, z in ext]
    _holes(root, um, root.xZConstructionPlane, pts, 'M4_CLEAR_D', 'SpliceHoles')
    B, F = E('WEB_BOSS'), E('WEB_FRAME')
    rect = (E('SEAM_GAP') / 2, E('BRACE_HW') - E('PLATE_T') - E('BEND_R'), za, zb)
    rects = [(0, 20 + B, za - 1, zb + 1)]
    if front:
        hw, zr = E('FB_RELIEF_HW'), E('FB_RELIEF_Z')
        _relief(root, s, yw, hw, za - 1, zr, 3.0)
        rects.append((0, hw + F, za - 1, zr + F))
    tris = pockets(rect, [(x, z, E('M4_CLEAR_D') / 2 + B) for x, z in ext], rects, E('WEB_PITCH'), E('WEB_RIB'), F)
    n = _web_cut(root, root.xZConstructionPlane, tris, lambda x, y: adsk.core.Point3D.create(s * x / 10, yw / 10, y / 10))
    name = '10-%sBrace-%s' % (which, side)
    return _finish_half(design, name, pn, desc % side), n


def _relief(root, s, yw, hw, z0, zr, r):
    """#32 ball relief in the front brace web: cut X 0..hw (side s), Z z0..zr through the web, inner corner radius r."""
    import math
    sk = root.sketches.add(root.xZConstructionPlane); sk.name = 'BallRelief'
    P = adsk.core.Point3D.create
    S = lambda x, z: (lambda q: P(q.x, q.y, 0))(sk.modelToSketchSpace(P(s * x / 10, yw / 10, z / 10)))
    L = sk.sketchCurves.sketchLines
    k = r * math.sqrt(0.5)
    L.addByTwoPoints(S(-1, z0), S(hw, z0)); L.addByTwoPoints(S(hw, z0), S(hw, zr - r))
    sk.sketchCurves.sketchArcs.addByThreePoints(S(hw, zr - r), S(hw - r + k, zr - r + k), S(hw - r, zr))
    L.addByTwoPoints(S(hw - r, zr), S(-1, zr)); L.addByTwoPoints(S(-1, zr), S(-1, z0))
    for c in sk.sketchCurves:
        c.isFixed = True
    assert sk.profiles.count == 1, 'relief profile count %d' % sk.profiles.count
    ef = root.features.extrudeFeatures
    ei = ef.createInput(sk.profiles.item(0), CUT)
    ei.setTwoSidesExtent(adsk.fusion.ThroughAllExtentDefinition.create(), adsk.fusion.ThroughAllExtentDefinition.create())
    ef.add(ei).name = 'BallRelief'


def _finish_half(design, name, pn, desc):
    root = design.rootComponent
    body = root.bRepBodies.item(0)
    body.name = name
    root.partNumber = pn; root.description = desc
    return body


def splice(design, kind):
    """Flat splice plates, robot frame, centred on X 0. kind: 'Belly', 'Brace' (rear-brace position), 'Deck' (front)."""
    root = design.rootComponent; um = design.unitsManager
    E = lambda e: _ev(um, e)
    T = E('PLATE_T')
    if kind == 'Belly':
        lo = ('-SPLICE_W / 2', '%g mm' % BELLY_SPL[0], 'BELLY_TOP_Z'); hi = ('SPLICE_W / 2', '%g mm' % BELLY_SPL[1], 'BELLY_TOP_Z + PLATE_T')
        box(root, um, lo, hi, 'XY', NEW, 'Plate')
        pts = [(sx * SPLICE_BX, y, E('BELLY_TOP_Z') + T / 2) for y in BELLY_ROWS for sx in (1, -1)]
        _holes(root, um, root.xYConstructionPlane, pts, 'M4_CLEAR_D', 'Holes')
        pn = '26123-10-07'
    elif kind == 'Brace':
        lo = ('-SPLICE_W / 2', 'POD_Y_R_IN + PLATE_T', 'RB_Z0'); hi = ('SPLICE_W / 2', 'POD_Y_R_IN + 2 * PLATE_T', 'RB_Z1')
        box(root, um, lo, hi, 'XZ', NEW, 'Plate')
        zc = (E('RB_Z0') + E('RB_Z1')) / 2
        pts = [(sx * SPLICE_BX, E('POD_Y_R_IN') + 1.5 * T, zc + dz) for dz in (-10, 10) for sx in (1, -1)]
        _holes(root, um, root.xZConstructionPlane, pts, 'M4_CLEAR_D', 'Holes')
        pn = '26123-10-08'
    elif kind == 'Front':     # #32: short splice on the rear face of the front brace web, above the ball envelope
        lo = ('-SPLICE_W / 2', 'FB_Y_F - 2 * PLATE_T', 'FSPL_Z0'); hi = ('SPLICE_W / 2', 'FB_Y_F - PLATE_T', 'FB_Z1')
        box(root, um, lo, hi, 'XZ', NEW, 'Plate')
        pts = [(sx * SPLICE_BX, E('FB_Y_F') - 1.5 * T, E(z)) for z in ('FSPL_HOLE_ZA', 'FSPL_HOLE_ZB') for sx in (1, -1)]
        _holes(root, um, root.xZConstructionPlane, pts, 'M4_CLEAR_D', 'Holes')
        pn = '26123-10-10'
    else:
        y0, y1 = DECK_SPL[0]
        lo = ('-SPLICE_W / 2', '%g mm' % y0, 'DECK_Z - 2 * PLATE_T'); hi = ('SPLICE_W / 2', '%g mm' % y1, 'DECK_Z - PLATE_T')
        box(root, um, lo, hi, 'XY', NEW, 'Plate')
        pts = [(sx * SPLICE_BX, y, E('DECK_Z') - 1.5 * T) for y in (y0 + 10, y1 - 10) for sx in (1, -1)]
        _holes(root, um, root.xYConstructionPlane, pts, 'M4_CLEAR_D', 'Holes')
        pn = '26123-10-09'
    body = root.bRepBodies.item(0)
    body.name = '10-%sSplice' % kind
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    m = lib.materials.itemByName('Aluminum 6061') if lib else None
    if m:
        body.material = m
    root.partNumber = pn
    root.description = '%s seam splice plate, 3.175 mm 6061 (#23)' % kind
    return body


def deck_half(design):
    """Right deck half (X > SEAM_GAP/2), robot frame; the left half is the same part turned 180 deg about Y.
    Outline Y DECK_Y_R..DECK_Y_F, top DECK_Z; half bore; quad-block holes; splice holes; webbing."""
    root = design.rootComponent; um = design.unitsManager
    E = lambda e: _ev(um, e)
    box(root, um, ('-10 mm', 'DECK_Y_R', 'DECK_Z - PLATE_T'), ('DECK_W / 2', 'DECK_Y_F', 'DECK_Z'), 'XY', NEW, 'Plate')
    _cut_half(root, um, 'R')
    # turret bore (half): circle centred on X 0 cut through
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'Bore'
    P = adsk.core.Point3D.create
    c = sk.sketchCurves.sketchCircles.addByCenterRadius(P(0, E('TURRET_Y') / 10, 0), E('DECK_BORE_D') / 20)
    c.centerSketchPoint.isFixed = True
    sk.sketchDimensions.addDiameterDimension(c, P(1, 1, 0)).parameter.expression = 'DECK_BORE_D'
    ef = root.features.extrudeFeatures
    ei = ef.createInput(sk.profiles.item(0), CUT)
    ei.setTwoSidesExtent(adsk.fusion.ThroughAllExtentDefinition.create(), adsk.fusion.ThroughAllExtentDefinition.create())
    ef.add(ei)
    zc = E('DECK_Z') - E('PLATE_T') / 2
    r = E('QB_HOLE_R'); ux = E('UPRIGHT_X')
    blk = []
    for uy in (E('UPRIGHT_Y_F'), E('UPRIGHT_Y_R')):
        blk += [(ux + r, uy), (ux - r, uy), (ux, uy + r), (ux, uy - r)]
    spl = [(SPLICE_BX, y) for a, b in DECK_SPL for y in (a + 10, b - 10)]
    X = deck_extra(um) if 'deck_extra' in globals() else {'holes': [], 'big': [], 'cut': None}
    _holes(root, um, root.xYConstructionPlane, [(x, y, zc) for x, y in blk + spl + X['holes']], 'M4_CLEAR_D', 'Holes')
    B, F = E('WEB_BOSS'), E('WEB_FRAME')
    circ = [(x, y, E('M4_CLEAR_D') / 2 + B) for x, y in blk + spl + X['holes']]
    for x, y, d in X['big']:
        _holes(root, um, root.xYConstructionPlane, [(x, y, zc)], '%g mm' % d, 'Grommet')
        circ.append((x, y, d / 2 + B))
    if X['cut']:
        import math
        cx, cy, L, W, a = X['cut']
        sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'ServoCut'
        u = (math.cos(a), math.sin(a)); v = (-u[1], u[0])
        cs = [(cx + sa * L / 2 * u[0] + sb * W / 2 * v[0], cy + sa * L / 2 * u[1] + sb * W / 2 * v[1]) for sa, sb in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
        ps = [sk.modelToSketchSpace(P(x / 10, y / 10, zc / 10)) for x, y in cs]
        for i in range(4):
            ln = sk.sketchCurves.sketchLines.addByTwoPoints(P(ps[i].x, ps[i].y, 0), P(ps[(i + 1) % 4].x, ps[(i + 1) % 4].y, 0))
            ln.isFixed = True
        ei = ef.createInput(sk.profiles.item(0), CUT)
        ei.setTwoSidesExtent(adsk.fusion.ThroughAllExtentDefinition.create(), adsk.fusion.ThroughAllExtentDefinition.create())
        ef.add(ei).name = 'ServoCut'
        circ.append((cx, cy, math.hypot(L, W) / 2 + F))
    circ.append((0, E('TURRET_Y'), E('DECK_BORE_D') / 2 + 20))      # solid ring for the turret bearing (F1)
    rects = [(0, 20 + B, a - B, b + B) for a, b in DECK_SPL]
    rects += [(ux - 24 - B, ux + 24 + B, uy - 24 - B, uy + 24 + B) for uy in (E('UPRIGHT_Y_F'), E('UPRIGHT_Y_R'))]
    rect = (E('SEAM_GAP') / 2, E('DECK_W') / 2, E('DECK_Y_R'), E('DECK_Y_F'))
    tris = pockets(rect, circ, rects, E('WEB_PITCH'), E('WEB_RIB'), F)
    n = _web_cut(root, root.xYConstructionPlane, tris, lambda x, y: P(x / 10, y / 10, zc / 10))
    body = root.bRepBodies.item(0)
    body.name = '10-DeckPlate-Half'
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    m = lib.materials.itemByName('Aluminum 6061') if lib else None
    if m:
        body.material = m
    root.partNumber = '26123-10-02H'
    root.description = 'Deck half (used twice, left turned 180 deg about Y), 3.175 mm 6061, webbed (#22), split (#23)'
    return body, n


def rebuild(app, d, fn, *args):
    """Empty an open part document's timeline and rebuild it with fn(design, *args)."""
    d.activate()
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    sync_params(app, des)
    des.timeline.markerPosition = 0
    des.timeline.deleteAllAfterMarker()
    return des, fn(des, *args)


def new_doc(app):
    d = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    des.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
    sync_params(app, des)
    return d, des


def save_to_sheet(d, robot, name):
    d.saveAs(name, _sub(robot, '03_Sheet'), 'Split / webbed sheet part (#22, #23)', '')


def size_mm(body):
    bb = body.boundingBox
    return [round((bb.maxPoint.asArray()[i] - bb.minPoint.asArray()[i]) * 10, 2) for i in range(3)]
