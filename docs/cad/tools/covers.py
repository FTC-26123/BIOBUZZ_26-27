"""Enclosure parts (decision #39). Load: fusion_helpers (+ web for pockets), then this file.

03_Sheet/10-FrontTop-Half (5052, formed, one file used L and R turned 180 deg about Y): top plate over the intake and
transfer motors and their belts (Y FT_Y0..FT_Y1, X 0..FT_X, on top of the intake-plate towers at Z IP_TZ1), with a flange
down the outer face of each tower (2 x M4). The two halves join on top with 03_Sheet/10-FrontTopSplice (4 x M4). It is
also the front cross-tie that replaces the opened front-brace centre (#38).
02_Printed/10-SideSkin-F / -R (PETG, one pair used L and R by mirror files): solid skins over the webbed outside pod plates
so the wheels are only open at the bottom; clamped under longer standoff screws; clearance holes for every protrusion.
"""
import adsk.core, adsk.fusion

VARS = [
    ('FT_Y0', 'DECK_Y_F + 0.6 mm', '#39 front top plate rear edge (just ahead of the deck)'),
    ('FT_Y1', 'CV_LIP_Y0', '#39 front top plate front edge (meets the front cover lip)'),
    ('FT_X', '172 mm', '#39 front top plate half width (covers the motors, pulleys and belts)'),
    ('FT_FL_Y0', '74 mm', '#39 front top flange (on the tower outer face) rear'),
    ('FT_FL_Y1', '108 mm', '#39 front top flange front (motor bodies start at Y 114)'),
    ('FT_FL_H', '30 mm', '#39 front top flange height'),
    ('FT_BOLT_Z', 'IP_TZ1 - 17 mm', '#39 front top flange bolts Z'),
    ('SKIN_T', '3 mm', '#39 side skin thickness'),
]
FT_BOLT_Y = (82.0, 100.0)
FTS_ROWS = ((70.0, 10.0), (70.0, -10.0), (110.0, 10.0), (110.0, -10.0))   # splice bolts (Y, X)


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def _box(tb, P, lo, hi):
    lo, hi = [min(lo[i], hi[i]) for i in range(3)], [max(lo[i], hi[i]) for i in range(3)]
    c = P(*[(lo[i] + hi[i]) / 20 for i in range(3)])
    return tb.createBox(adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                              (hi[0] - lo[0]) / 10, (hi[1] - lo[1]) / 10, (hi[2] - lo[2]) / 10))


def _cyl(tb, P, a, b, r):
    return tb.createCylinderOrCone(P(*[v / 10 for v in a]), r / 10, P(*[v / 10 for v in b]), r / 10)


def _finish(root, body, name, pn, desc, mats):
    bf = root.features.baseFeatures.add(); bf.startEdit()
    b = root.bRepBodies.add(body, bf); b.name = name
    bf.finishEdit()
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in mats:
        m = lib.materials.itemByName(n) if lib else None
        if m:
            b.material = m; break
    root.partNumber = pn; root.description = desc
    return b


def build_front_top(design, side='R'):
    """Half in the robot frame (right: X 0.25 .. FT_X; left mirrored)."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType; U = adsk.fusion.BooleanTypes.UnionBooleanType
    T = E('PLATE_T'); z0 = E('IP_TZ1'); y0, y1 = E('FT_Y0'), E('FT_Y1'); xo = E('IP_X_IN') + T
    k = 1 if side == 'R' else -1
    body = _box(tb, P, (k * E('SEAM_GAP') / 2, y0, z0), (k * E('FT_X'), y1, z0 + T))
    body2 = _box(tb, P, (k * xo, E('FT_FL_Y0'), z0 - E('FT_FL_H')), (k * (xo + T), E('FT_FL_Y1'), z0 + T))
    tb.booleanOperation(body, body2, U)
    d = E('M4_CLEAR_D') / 2
    for y in FT_BOLT_Y:
        tb.booleanOperation(body, _cyl(tb, P, (k * (xo - 1), y, E('FT_BOLT_Z')), (k * (xo + T + 1), y, E('FT_BOLT_Z')), d), D)
    for y, x in FTS_ROWS:
        if x * k > 0:
            tb.booleanOperation(body, _cyl(tb, P, (x, y, z0 - 1), (x, y, z0 + T + 1), d), D)
    # vents over the motors (keeps it light; motors stay covered by the ribs)
    for yc in (128.0, 152.0):
        for xc in (60.0, 95.0, 130.0):
            tb.booleanOperation(body, _box(tb, P, (k * (xc - 14), yc - 7, z0 - 1), (k * (xc + 14), yc + 7, z0 + T + 1)), D)
    return _finish(root, body, '10-FrontTop-Half' + ('' if k > 0 else '-L'), '26123-10-13' + side,
                   'Front top plate half (#39), 3.175 mm 5052 formed: covers the front motors / belts, ties the front pods (replaces the brace centre), used L and R',
                   ('Aluminum 5052', 'Aluminum 6061'))


def build_front_top_splice(design):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    T = E('PLATE_T'); z0 = E('IP_TZ1') + T
    body = _box(tb, P, (-20, 60, z0), (20, 120, z0 + T))
    for y, x in FTS_ROWS:
        tb.booleanOperation(body, _cyl(tb, P, (x, y, z0 - 1), (x, y, z0 + T + 1), E('M4_CLEAR_D') / 2), adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return _finish(root, body, '10-FrontTopSplice', '26123-10-14', 'Front top plate splice (#39), 3.175 mm 6061, 4 x M4', ('Aluminum 6061',))


def ft_fastener_items(des):
    E = _E(des.unitsManager)
    T = E('PLATE_T'); z0 = E('IP_TZ1'); xo = E('IP_X_IN') + T; xi = E('IP_X_IN')
    out = []
    for side, s in (('R', 1), ('L', -1)):
        for i, y in enumerate(FT_BOLT_Y):
            out.append(('2802-0004-0010', 'FrontTop-' + side, 'S', (s * (xo + T), y, E('FT_BOLT_Z')), (-s, 0, 0), 'FtScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'FrontTop-' + side, 'N', (s * xi, y, E('FT_BOLT_Z')), (-s, 0, 0), 'FtNut%d-%s' % (i + 1, side)))
    for i, (y, x) in enumerate(FTS_ROWS):
        out.append(('2802-0004-0010', 'FrontTopSplice', 'S', (x, y, z0 + 2 * T), (0, 0, -1), 'FtsScr%d' % (i + 1)))
        out.append(('2812-0004-0007', 'FrontTopSplice', 'N', (x, y, z0), (0, 0, -1), 'FtsNut%d' % (i + 1)))
    return out


SKIN_X0 = 216.5      # skin inner face: 0.3 mm over the 2.2 mm screw heads on the outside plate (X 214)
SKINS = {'A': ((-198.0, 14.0), (-50.0, 120.0)), 'B': ((-50.0, 14.0), (101.0, 120.0))}
# clamp screws = existing outside-plate standoff screws (2802-0004-0008, head at X 214), right-side (Y, Z)
CLAMPS = {'A': [(-104.4, 100.0), (-58.8, 80.0), (-56.8, 30.0)], 'B': [(-36.8, 30.0), (-34.8, 80.0), (17.4, 108.0), (49.4, 108.0)]}


def build_skin(design, part, side):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    D = adsk.fusion.BooleanTypes.DifferenceBooleanType; U = adsk.fusion.BooleanTypes.UnionBooleanType
    s = 1 if side == 'R' else -1
    (ya, za), (yb, zb) = SKINS[part]
    t = E('SKIN_T'); x0 = SKIN_X0; xp = E('POD_OUT_X') + E('PLATE_T')
    X = lambda a, b: (min(s * a, s * b), max(s * a, s * b))
    xa, xb = X(x0, x0 + t)
    body = _box(tb, P, (xa, ya, za), (xb, yb, zb))
    for y, z in CLAMPS[part]:
        ba, bb = X(xp, x0 + 0.5)
        tb.booleanOperation(body, _cyl(tb, P, (ba, y, z), (bb, y, z), 5.5), U)          # boss down to the plate
        ha, hb = X(xp - 1, x0 + t + 1)
        tb.booleanOperation(body, _cyl(tb, P, (ha, y, z), (hb, y, z), E('M4_CLEAR_D') / 2), D)
    return _finish(root, body, '10-SideSkin-%s-%s' % (part, side), '26123-10-15%s%s' % (part, side),
                   'Side skin %s %s (#39), PETG: covers the webbed outside pod plate (wheel only open at the bottom), on bosses under the standoff screws' % (part, side),
                   ('PETG', 'Plastic', 'ABS Plastic'))


def skin_swaps(des):
    """(old head point, new sku, new head point, direction) for every clamp screw, both sides."""
    E = _E(des.unitsManager)
    xp = E('POD_OUT_X') + E('PLATE_T')
    out = []
    for part, pts in CLAMPS.items():
        for y, z in pts:
            for s in (1, -1):
                out.append(((s * xp, y, z), '2802-0004-0014', (s * (SKIN_X0 + E('SKIN_T')), y, z), (-s, 0, 0)))
    return out
