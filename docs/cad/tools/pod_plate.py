"""Parametric pod-plate builder (decision #9-#12).

Plate-local frame: sketch X = world Y, sketch Y = world Z, thickness +Z (PLATE_T).
Every position is a user-parameter expression, so the plate follows 00_Variables.
Load with exec(open(path).read(), g); then g['build_plate'](design, kind) with kind 'In' or 'Out'.
"""
import adsk.core, adsk.fusion

JIT = 0.0137  # cm; draw slightly off so a new driving dimension is never redundant
# Distance dimensions are unsigned: points are drawn on the correct side and dimensioned with abs(expr).
# If a variable changes sign later, rebuild the plate.


def _pt(sk, um, xe, ye):
    P = adsk.core.Point3D.create
    x = um.evaluateExpression(xe, 'cm'); y = um.evaluateExpression(ye, 'cm')
    p = sk.sketchPoints.add(P(x + JIT, y + JIT, 0))
    dims = sk.sketchDimensions
    H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation
    Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation
    o = sk.originPoint
    d1 = dims.addDistanceDimension(o, p, H, P(x / 2, y - 0.5, 0)); d1.parameter.expression = 'abs(%s)' % xe
    d2 = dims.addDistanceDimension(o, p, Vt, P(x + 0.5, y / 2, 0)); d2.parameter.expression = 'abs(%s)' % ye
    return p


def _circle(sk, um, p, de):
    r = um.evaluateExpression(de, 'cm') / 2
    c = sk.sketchCurves.sketchCircles.addByCenterRadius(p, r + JIT / 3)
    d = sk.sketchDimensions.addDiameterDimension(c, adsk.core.Point3D.create(p.geometry.x + r, p.geometry.y + r, 0))
    d.parameter.expression = de
    return c


def _hole(sk, um, xe, ye, de):
    return _circle(sk, um, _pt(sk, um, xe, ye), de)


def _slot(sk, um, xe, ye, de, he):
    """Stadium slot along sketch X: centres at xe +/- he, width de."""
    c1 = _hole(sk, um, '(%s) - (%s)' % (xe, he), ye, de)
    c2 = _hole(sk, um, '(%s) + (%s)' % (xe, he), ye, de)
    r = c1.radius
    cons = sk.geometricConstraints
    P = adsk.core.Point3D.create
    a, b = c1.centerSketchPoint.geometry, c2.centerSketchPoint.geometry
    for s in (1, -1):
        ln = sk.sketchCurves.sketchLines.addByTwoPoints(P(a.x, a.y + s * r, 0), P(b.x, b.y + s * r, 0))
        cons.addCoincident(ln.startSketchPoint, c1)
        cons.addCoincident(ln.endSketchPoint, c2)
        cons.addTangent(ln, c1)
        cons.addTangent(ln, c2)


def _rect(sk, um, x0, x1, y0, y1):
    P = adsk.core.Point3D.create
    ev = lambda e: um.evaluateExpression(e, 'cm')
    ls = sk.sketchCurves.sketchLines.addTwoPointRectangle(P(ev(x0) + JIT, ev(y0) + JIT, 0), P(ev(x1) - JIT, ev(y1) - JIT, 0))
    cons = sk.geometricConstraints
    for i, ln in enumerate(ls):
        (cons.addHorizontal if i % 2 == 0 else cons.addVertical)(ln)
    dims = sk.sketchDimensions
    H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation
    Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation
    o = sk.originPoint
    p0 = ls[0].startSketchPoint
    p2 = ls[2].startSketchPoint
    pts = sorted([p0, p2], key=lambda q: q.geometry.x)
    lo, hi = pts
    dims.addDistanceDimension(o, lo, H, P(lo.geometry.x / 2, lo.geometry.y - 1, 0)).parameter.expression = 'abs(%s)' % x0
    dims.addDistanceDimension(o, lo, Vt, P(lo.geometry.x - 1, lo.geometry.y / 2, 0)).parameter.expression = 'abs(%s)' % y0
    dims.addDistanceDimension(o, hi, H, P(hi.geometry.x / 2, hi.geometry.y + 1, 0)).parameter.expression = 'abs(%s)' % x1
    dims.addDistanceDimension(o, hi, Vt, P(hi.geometry.x + 1, hi.geometry.y / 2, 0)).parameter.expression = 'abs(%s)' % y1


# Standoffs (#23): (Y, Z) expressions, shared with chassis.py and fasteners.py. Middle and bottom pairs straddle the
# inside-plate seam, the upright-row pair straddles the outside-plate seam, so the uncut plate splices each seam.
STANDOFFS = [('STO_Y_F', 'STO_Z_T'),
             ('STO_Y_M + STO_DY_T', 'STO_Z_M'), ('STO_Y_M - STO_DY_T', 'STO_Z_M'), ('STO_Y_R', 'STO_Z_T'),
             ('UPRIGHT_Y_F - STO_DY_U', 'STO_Z_U'), ('UPRIGHT_Y_F + STO_DY_U', 'STO_Z_U'),
             ('STO_Y_M - STO_DY_B', 'STO_Z_B'), ('STO_Y_M + STO_DY_B', 'STO_Z_B')]
# Upright bolts with a nylock (#20/#23): front upright -> the two (+/-16, 8) holes take the upright-row standoffs,
# so only (+/-8, 16) get nuts; rear upright keeps the 4-hole checkerboard (a standoff there would hit the rear wheel)
UPRIGHT_NUT_BOLTS = {'UPRIGHT_Y_F': (('- 8 mm', '16 mm'), ('+ 8 mm', '16 mm')),
                     'UPRIGHT_Y_R': (('- 16 mm', '8 mm'), ('- 8 mm', '16 mm'), ('+ 8 mm', '8 mm'), ('+ 16 mm', '16 mm'))}
# #24: L-channel leg B bolts (world dY, dZ above the YJ face): bottom row +/-16, top row +/-8 (nylocks 8.08 AC)
LCH_BOLTS = (('- 16 mm', '5.5 mm'), ('+ 16 mm', '5.5 mm'), ('- 8 mm', '37.5 mm'), ('+ 8 mm', '37.5 mm'))
PIECES = {('In', 'R'): ('POD_Y_R_IN', 'SEAM_Y_IN - SEAM_GAP / 2'), ('In', 'F'): ('SEAM_Y_IN + SEAM_GAP / 2', 'POD_Y_F'),
          ('Out', 'R'): ('POD_Y_R_OUT', 'SEAM_Y_OUT - SEAM_GAP / 2'), ('Out', 'F'): ('SEAM_Y_OUT + SEAM_GAP / 2', 'POD_Y_F')}
PART_NO = {('In', 'F'): '26123-10-03F', ('In', 'R'): '26123-10-03R', ('Out', 'F'): '26123-10-04F', ('Out', 'R'): '26123-10-04R'}


def features(kind, piece, um):
    """(outline, holes, slots) expression tuples for plate kind 'In'/'Out', piece 'F'/'R' (#23 split)."""
    ylo, yhi = PIECES[(kind, piece)]
    outline = (ylo, yhi, 'POD_Z_B', 'POD_Z_T_IN' if kind == 'In' else 'POD_Z_T_OUT')
    holes = [('WHEEL_Y_F', 'WHEEL_Z', 'BRG_OD'), ('WHEEL_Y_R', 'WHEEL_Z', 'BRG_OD')]
    holes += [(y, z, 'M4_CLEAR_D') for y, z in STANDOFFS]
    slots = []
    if kind == 'In':
        for uy, pat in UPRIGHT_NUT_BOLTS.items():
            for dy, dz in pat:
                holes.append(('%s %s' % (uy, dy), 'UPRIGHT_Z0 + %s' % dz, 'M4_CLEAR_D'))
        # brace bolts (#16, #17): belly flange, rear brace, front brace
        for y in ('BELLY_HOLE_Y1', 'BELLY_HOLE_Y2'):
            holes.append((y, 'STO_Z_B', 'M4_CLEAR_D'))
        for z in ('RB_Z0 + 10 mm', 'RB_Z1 - 10 mm'):
            holes.append(('RB_HOLE_Y', z, 'M4_CLEAR_D'))
        for z in ('FB_Z0 + 10 mm', 'FB_Z1 - 10 mm'):
            holes.append(('FB_HOLE_Y', z, 'M4_CLEAR_D'))
        # #28: intake plate bolts (front piece)
        for z in ('68 mm', '84 mm', '118 mm'):
            holes.append(('IP_BOLT_Y', z, 'M4_CLEAR_D'))
        # #24: cross-shaft bearing + 4 bolts of the goBILDA 1113 L-channel motor mount (leg B holes)
        for my in ('MOTOR_Y_F', 'MOTOR_Y_R'):
            holes.append((my, 'MOTOR_Z', 'BRG_OD'))
            for dy, dz in LCH_BOLTS:
                holes.append(('%s %s' % (my, dy), 'MOTOR_FACE_Z + %s' % dz, 'M4_CLEAR_D'))
    else:
        for my in ('MOTOR_Y_F', 'MOTOR_Y_R'):
            holes.append((my, 'MOTOR_Z', 'BRG_OD'))
        # #25: wheel-guard outside-ear bolts on radius GUARD_Q_R about each axle (front: +Y side, rear: -Y side)
        for wy, sg in (('WHEEL_Y_F', '+'), ('WHEEL_Y_R', '-')):
            for a in ('GUARD_Q_A1', 'GUARD_Q_A2'):
                holes.append(('%s %s GUARD_Q_R * cos(%s)' % (wy, sg, a), 'WHEEL_Z + GUARD_Q_R * sin(%s)' % a, 'M4_CLEAR_D'))
    ev = lambda e: um.evaluateExpression(e, 'mm') * 10   # API returns cm
    lo, hi = ev(ylo), ev(yhi)
    keep = lambda y, r: lo + r < ev(y) < hi - r
    holes = [h for h in holes if keep(h[0], ev(h[2]) / 2 + 2)]
    slots = [s for s in slots if keep(s[0], ev(s[2]) / 2 + ev(s[3]) + 2)]
    return outline, holes, slots


def web_keepouts(kind, piece, um):
    """Keep-out circles (Y, Z, R mm) for the truss pockets: every hole + WEB_BOSS, bearings + 10 mm,
    motor face (shaft + 22 mm: the whole YJ face pattern stays solid)."""
    ev = lambda e: um.evaluateExpression(e, 'mm') * 10   # API returns cm
    outline, holes, slots = features(kind, piece, um)
    B = ev('WEB_BOSS')
    circ = []
    for y, z, d in holes:
        circ.append((ev(y), ev(z), ev(d) / 2 + (10 if d == 'BRG_OD' else B)))
    for y, z, d, h in slots:
        for sg in (-1, 1):
            circ.append((ev(y) + sg * ev(h), ev(z), ev(d) / 2 + B))
    rects = []
    if kind == 'In':
        for my in ('MOTOR_Y_F', 'MOTOR_Y_R'):     # #24: the L-channel leg B footprint stays solid
            rects.append((ev(my) - 24 - B, ev(my) + 24 + B, ev('MOTOR_FACE_Z') - 2.5 - B, ev('MOTOR_FACE_Z') + 45.5 + B))
    return circ, rects


def build_plate(design, kind, piece='F', web=True):
    um = design.unitsManager
    root = design.rootComponent
    sk = root.sketches.add(root.xYConstructionPlane)
    sk.name = 'Plate'
    sk.isComputeDeferred = True
    outline, holes, slots = features(kind, piece, um)
    _rect(sk, um, *outline)
    for h in holes:
        _hole(sk, um, *h)
    for s in slots:
        _slot(sk, um, *s)
    sk.isComputeDeferred = False
    prof = max(sk.profiles, key=lambda p: p.areaProperties().area)
    ext = root.features.extrudeFeatures.addSimple(prof, adsk.core.ValueInput.createByString('PLATE_T'),
                                                  adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    body = ext.bodies.item(0)
    n = 0
    if web:
        ev = lambda e: um.evaluateExpression(e, 'mm') * 10   # API returns cm
        circ, rects = web_keepouts(kind, piece, um)
        tris = pockets(tuple(ev(e) for e in outline), circ, rects, ev('WEB_PITCH'), ev('WEB_RIB'), ev('WEB_FRAME'))
        _, n = cut_pockets(root, root.xYConstructionPlane, root.bRepBodies.item(0), tris, 'PLATE_T',
                           adsk.fusion.ExtentDirections.PositiveExtentDirection, 'WEB_FILLET')
    body = root.bRepBodies.item(0)
    body.name = '10-PodPlate-%s-%s' % (kind, piece)
    root.partNumber = PART_NO[(kind, piece)]
    root.description = 'Pod %s plate, %s piece: 3.175 mm 6061, webbed (#22), split for the 256 mm limit (#23)' % (
        'inside' if kind == 'In' else 'outside', 'front' if piece == 'F' else 'rear')
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    mat = lib.materials.itemByName('Aluminum 6061') if lib else None
    if mat:
        body.material = mat
    return sk, body, n


def make_piece_file(app, kind, piece, robot, doc=None):
    """New (or given) design document -> synced parameters -> plate piece -> saveAs 03_Sheet/10-PodPlate-<kind>-<piece>.
    Needs fusion_helpers (sync_params, _sub) and web in the same globals."""
    d = doc or app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    des.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
    errs = sync_params(app, des)
    des.timeline.markerPosition = 0
    des.timeline.deleteAllAfterMarker()
    sk, body, n = build_plate(des, kind, piece)
    body = des.rootComponent.bRepBodies.item(0)
    bb = body.boundingBox
    size = [round((bb.maxPoint.asArray()[i] - bb.minPoint.asArray()[i]) * 10, 2) for i in range(3)]
    name = '10-PodPlate-%s-%s' % (kind, piece)
    d.saveAs(name, _sub(robot, '03_Sheet'), 'Pod plate piece (#22 webbed, #23 split)', '')
    return d, errs, n, size, round(body.physicalProperties.mass * 1000, 1)
