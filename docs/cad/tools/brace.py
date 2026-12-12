"""Formed-sheet U braces between the pod inside plates (decisions #16, #17).
Each part file is modelled in the robot frame (insert at identity), every size is a 00_Variables expression.
Boxes are sketched on an origin plane and extruded along the third axis; bends are fillets
(inside BEND_R, outside BEND_R + PLATE_T). Load after fusion_helpers; build_belly / build_rear / build_front."""
import adsk.core, adsk.fusion

JIT = 0.0137
AXI = {'X': 0, 'Y': 1, 'Z': 2}


def _plane(root, axes):
    return {'XY': root.xYConstructionPlane, 'XZ': root.xZConstructionPlane, 'YZ': root.yZConstructionPlane}[axes]


def _frame(sk):
    """world axis index for sketch x and y, and world axis/sign of the normal."""
    xd = sk.xDirection.asArray(); yd = sk.yDirection.asArray()
    xi = max(range(3), key=lambda i: abs(xd[i])); yi = max(range(3), key=lambda i: abs(yd[i]))
    n = sk.xDirection.crossProduct(sk.yDirection).asArray()
    ni = max(range(3), key=lambda i: abs(n[i]))
    return xi, yi, ni, (1 if n[ni] > 0 else -1)


def _pt(sk, um, w):
    """sketch point at world expressions w = (ex, ey, ez) (only the in-plane two matter)."""
    P = adsk.core.Point3D.create
    xi, yi, ni, sn = _frame(sk)
    wv = [um.evaluateExpression(e, 'cm') if e else 0 for e in w]
    sp = sk.modelToSketchSpace(P(*wv))
    p = sk.sketchPoints.add(P(sp.x + JIT, sp.y + JIT, 0))
    d = sk.sketchDimensions
    H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation
    Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation
    d.addDistanceDimension(sk.originPoint, p, H, P(sp.x / 2, sp.y + 0.7, 0)).parameter.expression = 'abs(%s)' % w[xi]
    d.addDistanceDimension(sk.originPoint, p, Vt, P(sp.x + 0.7, sp.y / 2, 0)).parameter.expression = 'abs(%s)' % w[yi]
    return p


def box(root, um, lo, hi, axes, op, name):
    """Axis-aligned box from world corner lo to hi (expression triples); sketched on plane `axes`."""
    sk = root.sketches.add(_plane(root, axes)); sk.name = name
    xi, yi, ni, sn = _frame(sk)
    P = adsk.core.Point3D.create
    ev = lambda e: um.evaluateExpression(e, 'cm')
    a = [ev(e) for e in lo]; b = [ev(e) for e in hi]
    pa = sk.modelToSketchSpace(P(*a)); pb = sk.modelToSketchSpace(P(*b))
    ls = sk.sketchCurves.sketchLines.addTwoPointRectangle(P(pa.x + JIT, pa.y + JIT, 0), P(pb.x - JIT, pb.y - JIT, 0))
    for i, ln in enumerate(ls):
        (sk.geometricConstraints.addHorizontal if i % 2 == 0 else sk.geometricConstraints.addVertical)(ln)
    d = sk.sketchDimensions
    H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation
    Vt = adsk.fusion.DimensionOrientations.VerticalDimensionOrientation
    for q, w in ((ls[0].startSketchPoint, lo), (ls[2].startSketchPoint, hi)):
        g = q.geometry
        d.addDistanceDimension(sk.originPoint, q, H, P(g.x / 2, g.y + 0.6, 0)).parameter.expression = 'abs(%s)' % w[xi]
        d.addDistanceDimension(sk.originPoint, q, Vt, P(g.x + 0.6, g.y / 2, 0)).parameter.expression = 'abs(%s)' % w[yi]
    return _extrude(root, sk.profiles.item(0), lo[ni], hi[ni], sn, op), sk


def _extrude(root, prof, lo_e, hi_e, sn, op):
    ef = root.features.extrudeFeatures
    ei = ef.createInput(prof, op)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByString('%d * (%s)' % (sn, lo_e)))
    dirn = adsk.fusion.ExtentDirections.PositiveExtentDirection if sn > 0 else adsk.fusion.ExtentDirections.NegativeExtentDirection
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('(%s) - (%s)' % (hi_e, lo_e))), dirn)
    return ef.add(ei)


def holes_x(root, um, pts, name):
    """M4 clearance holes along world X through both flanges, centres (Y, Z) expression pairs."""
    sk = root.sketches.add(root.yZConstructionPlane); sk.name = name
    xi, yi, ni, sn = _frame(sk)
    for y, z in pts:
        p = _pt(sk, um, (None, y, z))
        r = um.evaluateExpression('M4_CLEAR_D', 'cm') / 2
        c = sk.sketchCurves.sketchCircles.addByCenterRadius(p, r * 1.01)
        sk.sketchDimensions.addDiameterDimension(c, adsk.core.Point3D.create(p.geometry.x + r, p.geometry.y + r, 0)).parameter.expression = 'M4_CLEAR_D'
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    return _extrude(root, profs, '-(BRACE_HW + 1 mm)', 'BRACE_HW + 1 mm', sn, adsk.fusion.FeatureOperations.CutFeatureOperation)


def bends(root, um, body, axis, inner, outer):
    """Fillet line edges parallel to `axis` at given (coord pairs) for inner and outer bend radii.
    inner/outer: list of {axis_index: expr} positions the edge must lie on."""
    fil = root.features.filletFeatures
    for spots, rexpr in ((inner, 'BEND_R'), (outer, 'BEND_R + PLATE_T')):
        col = adsk.core.ObjectCollection.create()
        for spot in spots:
            want = {k: um.evaluateExpression(v, 'cm') for k, v in spot.items()}
            for e in body.edges:
                g = e.geometry
                if g.curveType != adsk.core.Curve3DTypes.Line3DCurveType:
                    continue
                v = g.startPoint.vectorTo(g.endPoint).asArray()
                if abs(abs(v[AXI[axis]]) - (sum(c * c for c in v) ** 0.5)) > 1e-6:
                    continue
                m = [(g.startPoint.asArray()[i] + g.endPoint.asArray()[i]) / 2 for i in range(3)]
                if all(abs(m[k] - w) < 1e-4 for k, w in want.items()):
                    col.add(e)
        fi = fil.createInput()
        fi.addConstantRadiusEdgeSet(col, adsk.core.ValueInput.createByString(rexpr), False)
        fil.add(fi)
        body = root.bRepBodies.item(0)
    return body


def _finish(design, name, pn, desc):
    root = design.rootComponent
    body = root.bRepBodies.item(0)
    body.name = name
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in ('Aluminum 5052', 'Aluminum 6061'):
        m = lib.materials.itemByName(n) if lib else None
        if m:
            body.material = m
            break
    root.partNumber = pn
    root.description = desc
    return body


NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def _u(design, web_lo, web_hi, fl_lo, fl_hi, axes):
    root = design.rootComponent; um = design.unitsManager
    box(root, um, web_lo, web_hi, axes, NEW, 'Web')
    box(root, um, fl_lo, fl_hi, axes, JOIN, 'FlangeR')
    box(root, um, ('-(%s)' % fl_hi[0], fl_lo[1], fl_lo[2]), ('-(%s)' % fl_lo[0], fl_hi[1], fl_hi[2]), axes, JOIN, 'FlangeL')
    return root, um


def build_belly(design):
    root, um = _u(design, ('-BRACE_HW', 'BELLY_Y_R', 'BELLY_Z_B'), ('BRACE_HW', 'BELLY_Y_F', 'BELLY_TOP_Z'),
                  ('BRACE_HW - PLATE_T', 'BELLY_Y_R', 'BELLY_Z_B'), ('BRACE_HW', 'BELLY_Y_F', 'BELLY_FL_TOP'), 'XY')
    body = root.bRepBodies.item(0)
    body = bends(root, um, body, 'Y',
                 [{0: 'BRACE_HW - PLATE_T', 2: 'BELLY_TOP_Z'}, {0: '-(BRACE_HW - PLATE_T)', 2: 'BELLY_TOP_Z'}],
                 [{0: 'BRACE_HW', 2: 'BELLY_Z_B'}, {0: '-BRACE_HW', 2: 'BELLY_Z_B'}])
    # (#24: motors now stand on L-channels above the belly; the old YJ notches are gone)
    # odometry pod windows (spec 5: forward pod at POD_FWD, strafe pod at POD_STR)
    box(root, um, ('POD_FWD_X - POD_CUT_W / 2', 'POD_FWD_Y - POD_CUT_L / 2', 'BELLY_Z_B - 1 mm'),
        ('POD_FWD_X + POD_CUT_W / 2', 'POD_FWD_Y + POD_CUT_L / 2', 'BELLY_TOP_Z + 1 mm'), 'XY', CUT, 'PodFwd')
    box(root, um, ('POD_STR_X - POD_CUT_L / 2', 'POD_STR_Y - POD_CUT_W / 2', 'BELLY_Z_B - 1 mm'),
        ('POD_STR_X + POD_CUT_L / 2', 'POD_STR_Y + POD_CUT_W / 2', 'BELLY_TOP_Z + 1 mm'), 'XY', CUT, 'PodStr')
    if 'belly_extra' in globals():   # #27: pod brackets, Pinpoint, battery cradle (c4.py)
        _holes(root, um, root.xYConstructionPlane, [(x, y, 16) for x, y in belly_extra(um)], 'M4_CLEAR_D', 'C4Holes')
    holes_x(root, um, [('BELLY_HOLE_Y1', 'STO_Z_B'), ('BELLY_HOLE_Y2', 'STO_Z_B'),
                       ('STO_Y_M - STO_DY_B', 'STO_Z_B'), ('STO_Y_M + STO_DY_B', 'STO_Z_B')], 'Holes')
    return _finish(design, '10-BellyPlate', '26123-10-01',
                   'Belly brace, 3.175 mm 5052 formed U (#16): web Z 14.825-18, flanges bolted to both inside plates')


def build_rear(design):
    root, um = _u(design, ('-BRACE_HW', 'POD_Y_R_IN', 'RB_Z0'), ('BRACE_HW', 'POD_Y_R_IN + PLATE_T', 'RB_Z1'),
                  ('BRACE_HW - PLATE_T', 'POD_Y_R_IN', 'RB_Z0'), ('BRACE_HW', 'POD_Y_R_IN + RB_FL_L', 'RB_Z1'), 'XZ')
    body = root.bRepBodies.item(0)
    bends(root, um, body, 'Z',
          [{0: 'BRACE_HW - PLATE_T', 1: 'POD_Y_R_IN + PLATE_T'}, {0: '-(BRACE_HW - PLATE_T)', 1: 'POD_Y_R_IN + PLATE_T'}],
          [{0: 'BRACE_HW', 1: 'POD_Y_R_IN'}, {0: '-BRACE_HW', 1: 'POD_Y_R_IN'}])
    holes_x(root, um, [('RB_HOLE_Y', 'RB_Z0 + 10 mm'), ('RB_HOLE_Y', 'RB_Z1 - 10 mm')], 'Holes')
    return _finish(design, '10-RearBrace', '26123-10-05', 'Rear cross brace, 3.175 mm 5052 formed U (#17), above the battery path')


def build_front(design):
    root, um = _u(design, ('-BRACE_HW', 'FB_Y_F - PLATE_T', 'FB_Z0'), ('BRACE_HW', 'FB_Y_F', 'FB_Z1'),
                  ('BRACE_HW - PLATE_T', 'FB_Y_F - FB_FL_L', 'FB_Z0'), ('BRACE_HW', 'FB_Y_F', 'FB_Z1'), 'XZ')
    body = root.bRepBodies.item(0)
    bends(root, um, body, 'Z',
          [{0: 'BRACE_HW - PLATE_T', 1: 'FB_Y_F - PLATE_T'}, {0: '-(BRACE_HW - PLATE_T)', 1: 'FB_Y_F - PLATE_T'}],
          [{0: 'BRACE_HW', 1: 'FB_Y_F'}, {0: '-BRACE_HW', 1: 'FB_Y_F'}])
    holes_x(root, um, [('FB_HOLE_Y', 'FB_Z0 + 10 mm'), ('FB_HOLE_Y', 'FB_Z1 - 10 mm')], 'Holes')
    return _finish(design, '10-FrontBrace', '26123-10-06', 'Front cross brace, 3.175 mm 5052 formed U (#17), above the ball path')
