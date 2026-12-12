"""Intake funnel (decision #34). Load: fusion_helpers, then this file.

Two printed guides 02_Printed/30-Funnel-R / -L, modelled in the robot frame (insert at identity). Plan view (right side):
the ball-side face runs from (FUN_XM, FUN_Y1) at the mouth, just outside the roller span, diagonally to
(FUN_XA, FUN_Y0) = the channel wall inner face, 1 mm ahead of the walls. A ball the roller pushes back anywhere across
the roller hits this slant while the Geckos still drive it and slides inward into the 84 mm channel, where the incline
and the tubing take it up. The guide is a hollow triangular tray (FUN_T walls, Z FUN_Z0..FUN_Z1: under the Gecko /
vectoring envelope, Z 56), with its outer wall raised into a tab bolted 2 x M4 to the intake plate.
"""
import adsk.core, adsk.fusion

VARS = [
    ('FUN_Y0', '128 mm', '#34 funnel rear edge (1 mm ahead of the channel walls)'),
    ('FUN_Y1', 'CV_Y1 - 2.75 mm', '#34 funnel mouth Y: runs out to the front of the robot (#35)'),
    ('FUN_YG', '156 mm', '#34 funnel tray rear edge outboard of the pods (wheel guards end at 149.9)'),
    ('FUN_XA', 'CH_INNER / 2', '#34 funnel ball face X at the rear = channel wall inner face'),
    ('FUN_T', '5 mm', '#34/#37 funnel wall thickness'),
    ('FUN_R_YA', '164 mm', '#61 right funnel face ends this far forward (left stays at FUN_Y0): anti-clog stagger, ~half a ball'),
    ('FUN_R_XW', 'CH_INNER / 2 + 4.2 mm', '#61 right funnel inboard edge: 1 mm off the channel wall (wall 3.2 thick)'),
    ('FUN_Z0', '4 mm', '#34 funnel bottom'),
    ('FUN_Z1', '52 mm', '#34 funnel top (Gecko envelope bottom Z 56)'),
    ('FUN_TAB_Z', '76 mm', '#34 inner mounting tab top'),
    ('FUN_TAB_Y0', 'FUN_Y0', '#34 inner mounting tab rear'),
    ('FUN_TAB_Y1', 'IP_BOLT_Y + 7 mm', '#34 inner mounting tab front'),
    ('FUN_IBOLT_Y', 'IP_BOLT_Y', '#34 funnel inner bolt = lower intake-plate bolt (through the pod inside plate)'),
    ('FUN_IBOLT_Z', '68 mm', '#34 funnel inner bolt Z (= intake.IP_BOLT_Z[0])'),
    ('IP_LO_Y', '140 mm', '#34 intake plate: lobe ahead of this Y is raised for the ball'),
    ('IP_Z0F', 'BALL_D + 3.5 mm', '#34 intake plate front-lobe bottom (ball top + 3.5)'),
    ('FUN_OBOLT_Y1', '172 mm', '#34 funnel outer bolt Y (side plate)'),
    ('FUN_OBOLT_Y2', '198 mm', '#34 funnel outer bolt Y (side plate)'),
    ('FUN_OBOLT_Z', '40 mm', '#34 funnel outer bolt Z'),
]
OLD = ('FUN_XM', 'FUN_BOLT_Y1', 'FUN_BOLT_Y2', 'FUN_BOLT_Z')


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def _isect(p, d, q, e):
    """Intersection of lines p + t d and q + s e (2D)."""
    den = d[0] * e[1] - d[1] * e[0]
    t = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / den
    return (p[0] + t * d[0], p[1] + t * d[1])


def _offset(poly, t):
    """Inward offset of a convex counter-clockwise polygon by t."""
    n = len(poly); lines = []
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        d = (b[0] - a[0], b[1] - a[1]); L = (d[0] ** 2 + d[1] ** 2) ** 0.5
        nin = (-d[1] / L, d[0] / L)                        # left normal = inside for CCW
        lines.append(((a[0] + nin[0] * t, a[1] + nin[1] * t), d))
    return [_isect(*lines[i - 1], *lines[i]) for i in range(n)]


FACE_K = (50.0, 50.0)          # Bezier handle lengths at the mouth / at the channel (#37)
FACE_DIR0 = (-0.707, -0.707)   # face direction leaving the mouth (45 deg: a soft, rounded start)
FACE_DIR1 = (0.5, 0.866)       # face direction arriving at the channel, reversed (30 deg off the wall: blends in)
FACE_N = 24


def face_points(um, side='L'):
    """Ball face (right side) from the mouth (SP_X, FUN_Y1) to (FUN_XA, FUN_Y0): a cubic curve, slightly concave
    (curves inward), soft at the front and tangent-ish to the channel wall at the rear (#37). The right funnel ends
    at FUN_R_YA instead (#61 stagger)."""
    E = _E(um)
    M = (E('SP_X'), E('FUN_Y1')); A = (E('FUN_XA'), E('FUN_R_YA') if side == 'R' else E('FUN_Y0'))
    P1 = (M[0] + FACE_K[0] * FACE_DIR0[0], M[1] + FACE_K[0] * FACE_DIR0[1])
    P2 = (A[0] + FACE_K[1] * FACE_DIR1[0], A[1] + FACE_K[1] * FACE_DIR1[1])
    out = []
    for k in range(FACE_N + 1):
        t = k / FACE_N; u = 1 - t
        out.append(tuple(u ** 3 * M[i] + 3 * u * u * t * P1[i] + 3 * u * t * t * P2[i] + t ** 3 * A[i] for i in range(2)))
    return out


def outline(um, side='L'):
    """CCW plan polygon (right side): rear edge, inner tab lane, guard step, side, then the curved ball face.
    Right funnel (#61): the face ends at (FUN_XA, FUN_R_YA); a 1 mm gap to the channel wall is kept by stepping
    out to FUN_R_XW and straight back to the rear edge."""
    E = _E(um)
    xi, xs = E('IP_X_IN'), E('SP_X')
    face = face_points(um, side)
    if side == 'R':
        return [(E('FUN_R_XW'), E('FUN_Y0')), (xi, E('FUN_Y0')), (xi, E('FUN_YG')), (xs, E('FUN_YG'))] + face + [(E('FUN_R_XW'), E('FUN_R_YA'))]
    return [(E('FUN_XA'), E('FUN_Y0')), (xi, E('FUN_Y0')), (xi, E('FUN_YG')), (xs, E('FUN_YG'))] + face[:-1]


def _sketch_poly(root, pts_mm, name):
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = name
    P = adsk.core.Point3D.create
    L = sk.sketchCurves.sketchLines; n = len(pts_mm); first = prev = None
    for i in range(n):
        a = prev.endSketchPoint if prev else P(pts_mm[i][0] / 10, pts_mm[i][1] / 10, 0)
        b = first.startSketchPoint if i == n - 1 else P(pts_mm[i + 1][0] / 10, pts_mm[i + 1][1] / 10, 0)
        ln = L.addByTwoPoints(a, b); first = first or ln; prev = ln
    for ln in L:
        ln.isFixed = True
    return sk


def _extrude(root, sk, za, zb, op):
    ef = root.features.extrudeFeatures
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ei = ef.createInput(profs, op)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByString(za))
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('(%s) - (%s)' % (zb, za))),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    return ef.add(ei)


def build(design, side):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    s = 1 if side == 'R' else -1
    FO = adsk.fusion.FeatureOperations
    t = E('FUN_T'); xo = E('IP_X_IN')
    mir = lambda poly: [(s * x, y) for x, y in poly]
    out = outline(um, 'R' if side == 'R' else 'L')
    _extrude(root, _sketch_poly(root, mir(out), 'Outline'), 'FUN_Z0', 'FUN_Z1', FO.NewBodyFeatureOperation)
    # hollow tray: shell with the top face open (works for the curved, non-convex outline)
    body = root.bRepBodies.item(0)
    top = [f for f in body.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType
           and abs(f.pointOnFace.z * 10 - E('FUN_Z1')) < 1e-3]
    col = adsk.core.ObjectCollection.create(); col.add(top[0])
    si = root.features.shellFeatures.createInput(col, False)
    si.insideThickness = adsk.core.ValueInput.createByString('FUN_T')
    root.features.shellFeatures.add(si)
    tab = [(xo - t, E('FUN_TAB_Y0')), (xo, E('FUN_TAB_Y0')), (xo, E('FUN_TAB_Y1')), (xo - t, E('FUN_TAB_Y1'))]
    _extrude(root, _sketch_poly(root, mir(tab), 'Tab'), 'FUN_Z1 - 1 mm', 'FUN_TAB_Z', FO.JoinFeatureOperation)
    ef = root.features.extrudeFeatures
    for nm, pts in (('InnerHole', [(E('FUN_IBOLT_Y'), E('FUN_IBOLT_Z'))]),
                    ('OuterHoles', [(E('FUN_OBOLT_Y1'), E('FUN_OBOLT_Z')), (E('FUN_OBOLT_Y2'), E('FUN_OBOLT_Z'))])):
        sk = root.sketches.add(root.yZConstructionPlane); sk.name = nm
        for y, z in pts:
            q = sk.modelToSketchSpace(P(0, y / 10, z / 10))
            sk.sketchCurves.sketchCircles.addByCenterRadius(P(q.x, q.y, 0), E('M4_CLEAR_D') / 20).isFixed = True
        profs = adsk.core.ObjectCollection.create()
        for p in sk.profiles:
            profs.add(p)
        ei = ef.createInput(profs, FO.CutFeatureOperation)
        # cut only through the wall the bolt belongs to (the tray floor / other walls stay whole)
        x0, x1 = ((xo - t - 0.5, xo + 0.5) if nm == 'InnerHole' else (E('SP_X') - t - 0.5, E('SP_X') + 0.5))
        x0, x1 = (x0, x1) if s > 0 else (-x1, -x0)
        ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByString('%g mm' % x0))
        ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('%g mm' % (x1 - x0))),
                            adsk.fusion.ExtentDirections.PositiveExtentDirection)
        ef.add(ei)
    b = root.bRepBodies.item(0); b.name = '30-Funnel-' + side
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in ('PETG', 'Plastic', 'ABS Plastic'):
        m = lib.materials.itemByName(n) if lib else None
        if m:
            b.material = m; break
    root.partNumber = '26123-30-03' + side
    root.description = ('Intake funnel %s (#34), PETG: slanted guide under the roller steers off-centre balls into the '
                        'channel; hollow tray, tab bolted 2 x M4 to the intake plate. Rebuild with funnel.build' % side)
    return b


def fastener_items(des):
    """Outer: 2802-0004-0012 heads on the funnel's outer wall (inside), nylocks on the side plate's outer face.
    Inner: 2802-0004-0012 head on the intake plate's outboard face, nylock on the tab's inner face (Gecko side is clear
    there: the Gecko envelope at Z 68 starts at Y 161)."""
    E = _E(des.unitsManager)
    xi, xs, t, T = E('IP_X_IN'), E('SP_X'), E('FUN_T'), E('PLATE_T')
    out = []
    for side, s in (('R', 1), ('L', -1)):
        for i, y in enumerate((E('FUN_OBOLT_Y1'), E('FUN_OBOLT_Y2'))):
            z = E('FUN_OBOLT_Z')
            out.append(('2802-0004-0012', 'Funnel-' + side, 'S', (s * (xs - t), y, z), (s, 0, 0), 'FunOScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'SidePlate-' + side, 'N', (s * (xs + T), y, z), (s, 0, 0), 'FunONut%d-%s' % (i + 1, side)))
        y, z = E('FUN_IBOLT_Y'), E('FUN_IBOLT_Z')      # tab + intake plate + pod inside plate + guard ear, nut outboard
        out.append(('2802-0004-0020', 'Funnel-' + side, 'S', (s * (xi - t), y, z), (s, 0, 0), 'FunIScr-' + side))
        out.append(('2812-0004-0007', 'IntakePlate-' + side, 'N', (s * (E('POD_IN_X') + E('GUARD_T')), y, z), (s, 0, 0), 'FunINut-' + side))
    return out
