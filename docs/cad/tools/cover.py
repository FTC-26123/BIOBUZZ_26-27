"""Front intake cover (decision #35). Load: fusion_helpers, web, halves (for _cut_half), then this file.

02_Printed/80-FrontCover-R / -L (PETG, robot frame): front face (Y ENV_START/2 - CV_T .. ENV_START/2, Z CV_Z0..CV_Z1)
over the roller with "BEYOND PI" engraved 1 mm and inward chevrons at both ends, a top lip back to CV_LIP_Y0 and a
side flange outboard of each 30-SidePlate, bolted 2 x M4 through it. The full cover is built, then cut at X 0 (#23):
the halves join on top of the lip with 03_Sheet/80-CoverSplice (4 x M4). The ball opening stays below CV_Z0.
"""
import adsk.core, adsk.fusion

VARS = [
    ('CV_T', '6 mm', '#35/#37 front cover wall thickness'),
    ('CV_FL_T', '4 mm', '#35 cover side flange thickness (screw heads stay inside the start cube)'),
    ('NB_Z0', 'BALL_D + 3.5 mm', '#37 nectar bar bottom: POLLEN (71) passes under, NECTAR (91) is stopped before it reaches a Gecko'),
    ('NB_H', '6 mm', '#37 nectar bar height'),
    ('NB_T', '5 mm', '#37 nectar bar depth (Y)'),
    ('CV_Y1', 'ENV_START / 2', '#35 front cover face (front of the start cube working limit)'),
    ('CV_Z0', '114 mm', '#35 front cover face bottom (Gecko front at this height is Y 216.5)'),
    ('CV_Z1', '150 mm', '#35 front cover top'),
    ('CV_LIP_Y0', '195 mm', '#35 top lip rear edge (intake belt passes behind it)'),
    ('CV_FL_Y0', '160 mm', '#35 side flange rear edge'),
    ('CV_FL_Z0', '100 mm', '#35 side flange bottom (side bearing tops out at 99.5)'),
    ('CV_BOLT_Y1', '170 mm', '#35 cover-to-side-plate bolt Y'),
    ('CV_BOLT_Y2', '196 mm', '#35 cover-to-side-plate bolt Y'),
    ('CV_BOLT_Z', '110 mm', '#35 cover-to-side-plate bolt Z'),
    ('CV_TEXT_H', '20 mm', '#35 BEYOND PI letter height'),
    ('CV_SPL_W', '70 mm', '#35/#39 cover splice width (X): 8 x M4, stiff across the seam'),
]
LEG_X = (32.0, 96.0, 155.0)      # between the Geckos (0, 64.25, 128.5, 182.5)
TEXT = 'BEYOND PI'
TEXT_DIR = 1
TEXT_ABOVE = True
SPL_X = (10.0, 28.0, -10.0, -28.0)
SPL_ROWS = (202.0, 214.0)      # nuts under the lip stay clear of the front face (Y >= 220.75)


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def _box(tb, P, lo, hi):
    c = P(*[(lo[i] + hi[i]) / 20 for i in range(3)])
    return tb.createBox(adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                              (hi[0] - lo[0]) / 10, (hi[1] - lo[1]) / 10, (hi[2] - lo[2]) / 10))


def _front_face(root, y_face):
    best = None
    for f in root.bRepBodies.item(0).faces:
        g = f.geometry
        if g.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType and abs(f.pointOnFace.y * 10 - y_face) < 1e-3:
            ok, n = f.evaluator.getNormalAtPoint(f.pointOnFace)
            if n.y > 0.999 and (best is None or f.area > best.area):
                best = f
    return best


def _text(root, um, txt, x, z, h, y_face, depth):
    """Engrave txt centred at (x, z) into the front face (normal +Y), reading left -> right from the front.
    The sketch sits on an XZ-parallel plane at the face; the text runs along a construction line chosen so that it reads
    left -> right for a viewer at +Y (screen left = world +X there), on the side of the line that keeps it above."""
    ci = root.constructionPlanes.createInput()
    ci.setByOffset(root.xZConstructionPlane, adsk.core.ValueInput.createByReal(y_face / 10))
    pl = root.constructionPlanes.add(ci)
    sk = root.sketches.add(pl); sk.name = 'Text ' + txt
    P = adsk.core.Point3D.create
    nrm = sk.xDirection.crossProduct(sk.yDirection)
    w = h * 0.75 * len(txt)
    sg = TEXT_DIR             # +1: the path runs world -X -> +X (found by looking at the result from the front)
    def line(zl):
        a = sk.modelToSketchSpace(P((x - sg * w / 2) / 10, y_face / 10, zl / 10))
        b = sk.modelToSketchSpace(P((x + sg * w / 2) / 10, y_face / 10, zl / 10))
        ln = sk.sketchCurves.sketchLines.addByTwoPoints(P(a.x, a.y, 0), P(b.x, b.y, 0)); ln.isConstruction = True
        return ln
    path = line(z - h / 2)
    ti = sk.sketchTexts.createInput2(txt, h / 10)
    ti.setAsAlongPath(path, TEXT_ABOVE, adsk.core.HorizontalAlignments.CenterHorizontalAlignment, 0)
    t = sk.sketchTexts.add(ti)
    bb = t.boundingBox
    zs = [sk.sketchToModelSpace(p).z * 10 for p in (bb.minPoint, bb.maxPoint)]
    if min(zs) < z - h / 2 - 1:                 # glyphs went below the line: rebuild the line at the top instead
        t.deleteMe(); path.deleteMe()
        path = line(z + h / 2)
        ti = sk.sketchTexts.createInput2(txt, h / 10)
        ti.setAsAlongPath(path, TEXT_ABOVE, adsk.core.HorizontalAlignments.CenterHorizontalAlignment, 0)
        t = sk.sketchTexts.add(ti)
    print('  text', txt, 'sketch normal y', round(nrm.y, 2))
    ef = root.features.extrudeFeatures
    for dirn in (adsk.fusion.ExtentDirections.NegativeExtentDirection, adsk.fusion.ExtentDirections.PositiveExtentDirection):
        ei = ef.createInput(t, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByReal(depth / 10)), dirn)
        f = ef.add(ei)
        b = f.bodies.item(0)
        if b.boundingBox.minPoint.y * 10 < y_face - depth / 2:      # tool goes into the cover
            return list(f.bodies)
        f.deleteMe()
    raise RuntimeError('text tool direction: ' + txt)


def _engrave(root, tools, zc):
    """Fusion's path text comes out turned 180 deg about Y on this face: mirror the tool bodies about X = 0 and about
    Z = zc (= that turn undone), then cut them."""
    ci = root.constructionPlanes.createInput()
    ci.setByOffset(root.xYConstructionPlane, adsk.core.ValueInput.createByReal(zc / 10))
    zpl = root.constructionPlanes.add(ci)
    cur = list(tools)
    for pl in (root.yZConstructionPlane, zpl):
        ents = adsk.core.ObjectCollection.create()
        for b in cur:
            ents.add(b)
        mf = root.features.mirrorFeatures.add(root.features.mirrorFeatures.createInput(ents, pl))
        new = list(mf.bodies)
        for b in cur:
            root.features.removeFeatures.add(b)
        cur = new
    mirrored = cur
    cover = [b for b in root.bRepBodies if b.name == 'Cover'][0]
    col = adsk.core.ObjectCollection.create()
    for b in mirrored:
        col.add(b)
    ci = root.features.combineFeatures.createInput(cover, col)
    ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    ci.isKeepToolBodies = False
    root.features.combineFeatures.add(ci)


def build(design, side):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    U = adsk.fusion.BooleanTypes.UnionBooleanType; D = adsk.fusion.BooleanTypes.DifferenceBooleanType
    t = E('CV_T'); y1 = E('CV_Y1'); xs = E('SP_X') + E('PLATE_T')
    z0, z1 = E('CV_Z0'), E('CV_Z1')
    body = _box(tb, P, (-xs - E('CV_FL_T'), y1 - t, z0), (xs + E('CV_FL_T'), y1, z1))     # front face
    tb.booleanOperation(body, _box(tb, P, (-xs - E('CV_FL_T'), E('CV_LIP_Y0'), z1 - t), (xs + E('CV_FL_T'), y1, z1)), U)   # top lip
    tf = E('CV_FL_T')
    nb0, nb1, nt = E('NB_Z0'), E('NB_Z0') + E('NB_H'), E('NB_T')
    # #37 nectar bar across the front (pollen under it), legs up to the face between the Geckos and at the ends
    tb.booleanOperation(body, _box(tb, P, (-xs - tf, y1 - nt, nb0), (xs + tf, y1, nb1)), U)
    for lx in LEG_X:
        for sx in (1, -1):
            tb.booleanOperation(body, _box(tb, P, (sx * lx - 4, y1 - nt, nb1 - 1), (sx * lx + 4, y1, z0 + 1)), U)
    for sx in (1, -1):
        lo, hi = (xs, y1 - nt, nb0), (xs + tf, y1, E('CV_FL_Z0') + 1)
        if sx < 0:
            lo, hi = (-hi[0], lo[1], lo[2]), (-lo[0], hi[1], hi[2])
        tb.booleanOperation(body, _box(tb, P, lo, hi), U)
    for s in (1, -1):                                                                  # side flanges
        lo, hi = (xs, E('CV_FL_Y0'), E('CV_FL_Z0')), (xs + tf, y1, z1)
        if s < 0:
            lo, hi = (-hi[0], lo[1], lo[2]), (-lo[0], hi[1], hi[2])
        tb.booleanOperation(body, _box(tb, P, lo, hi), U)
        r = E('M4_CLEAR_D') / 20
        for y in (E('CV_BOLT_Y1'), E('CV_BOLT_Y2')):
            zc = E('CV_BOLT_Z') / 10
            tb.booleanOperation(body, tb.createCylinderOrCone(P(s * (xs - 1) / 10, y / 10, zc), r, P(s * (xs + tf + 1) / 10, y / 10, zc), r), D)
    r = E('M4_CLEAR_D') / 20
    for sx in SPL_X:                                                                   # splice holes in the lip
        for y in SPL_ROWS:
            tb.booleanOperation(body, tb.createCylinderOrCone(P(sx / 10, y / 10, (z1 - t - 1) / 10), r, P(sx / 10, y / 10, (z1 + 1) / 10), r), D)
    bf = root.features.baseFeatures.add(); bf.startEdit()
    root.bRepBodies.add(body, bf).name = 'Cover'
    bf.finishEdit()
    zc = (z0 + z1) / 2
    tools = _text(root, um, TEXT, 0.0, zc, E('CV_TEXT_H'), y1, 1.5)
    for x, ch in ((xs - 22, '<<'), (-(xs - 22), '>>')):
        tools += _text(root, um, ch, x, zc, E('CV_TEXT_H') * 1.2, y1, 1.5)
    _engrave(root, tools, zc)
    _cut_half(root, um, side)
    b = root.bRepBodies.item(0); b.name = '80-FrontCover-' + side
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in ('PETG', 'Plastic', 'ABS Plastic'):
        m = lib.materials.itemByName(n) if lib else None
        if m:
            b.material = m; break
    root.partNumber = '26123-80-01' + side
    root.description = 'Front intake cover %s half (#35), PETG: BEYOND PI engraved, lip + side flange, split at X 0 (#23)' % side
    return b


def build_splice(design):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    w, z1, T = E('CV_SPL_W'), E('CV_Z1'), E('PLATE_T')
    body = _box(tb, P, (-w / 2, SPL_ROWS[0] - 6, z1), (w / 2, SPL_ROWS[1] + 6, z1 + T))
    r = E('M4_CLEAR_D') / 20
    for sx in SPL_X:
        for y in SPL_ROWS:
            tb.booleanOperation(body, tb.createCylinderOrCone(P(sx / 10, y / 10, (z1 - 1) / 10), r, P(sx / 10, y / 10, (z1 + T + 1) / 10), r),
                                adsk.fusion.BooleanTypes.DifferenceBooleanType)
    bf = root.features.baseFeatures.add(); bf.startEdit()
    root.bRepBodies.add(body, bf).name = '80-CoverSplice'
    bf.finishEdit()
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    m = lib.materials.itemByName('Aluminum 6061') if lib else None
    if m:
        root.bRepBodies.item(0).material = m
    root.partNumber = '26123-80-02'
    root.description = 'Front cover seam splice (#35), 3.175 mm 6061, 4 x M4 on top of the lip'
    return root.bRepBodies.item(0)


def fastener_items(des):
    E = _E(des.unitsManager)
    xs, t, T, z1 = E('SP_X') + E('PLATE_T'), E('CV_T'), E('PLATE_T'), E('CV_Z1')
    tf = E('CV_FL_T')
    out = []
    for side, s in (('R', 1), ('L', -1)):
        for i, y in enumerate((E('CV_BOLT_Y1'), E('CV_BOLT_Y2'))):
            z = E('CV_BOLT_Z')
            out.append(('2802-0004-0014', 'Cover-' + side, 'S', (s * (xs + tf), y, z), (-s, 0, 0), 'CvScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'SidePlate-' + side, 'N', (s * E('SP_X'), y, z), (-s, 0, 0), 'CvNut%d-%s' % (i + 1, side)))
    k = 0
    for sx in SPL_X:
        side = 'R' if sx > 0 else 'L'
        for y in SPL_ROWS:
            k += 1
            out.append(('2802-0004-0016', 'CoverSplice', 'S', (sx, y, z1 + T), (0, 0, -1), 'CvSplScr%d-%s' % (k, side)))
            out.append(('2812-0004-0007', 'Cover-' + side, 'N', (sx, y, z1 - t), (0, 0, -1), 'CvSplNut%d-%s' % (k, side)))
    return out
