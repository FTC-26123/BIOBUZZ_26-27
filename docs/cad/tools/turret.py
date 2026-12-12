"""Phase F turret (decisions #30, #33). Load: fusion_helpers, geom_check, fasteners, then this file.

3208-0004-0001 STEP frame: axis Z through the origin, outer race bottom Z 0 (on the deck top), ring gear top Z 20
(= TURRET_ORIGIN_Z - DECK_Z), 64T hub-mount gear at (96, 0). Placed turned TURRET_ANG about Z.
Outer race: 8 x M4 TAPPED holes (thread Z 0..7.95, counterbore on top) at (+/-68, +/-24), (+/-24, +/-68): screwed from
under the deck (2802-0004-0010; -0012 where a transfer wall bracket foot is clamped too).
Ring gear top: M4 tapped (thread Z 14..19.6) at (+/-64, +/-16), (+/-16, +/-64): turret plate, 8 x 2802-0004-0010.
50-TurretPlate is modelled in the turret STEP frame (placed with the same TURRET_ANG); its stop tab is at the azimuth
opposite the post so the turret stops at +/-TURRET_LIMIT. 50-StopPost is modelled in the robot frame.
"""
import math
import adsk.core, adsk.fusion

RACE = [(sx * a, sy * b) for a, b in ((68.0, 24.0), (24.0, 68.0)) for sx in (1, -1) for sy in (1, -1)]
PLATE_H = [(sx * a, sy * b) for a, b in ((64.0, 16.0), (16.0, 64.0)) for sx in (1, -1) for sy in (1, -1)]

VARS = [
    ('TURRET_ORIGIN_Z', 'DECK_Z + 20 mm', '#33 top of the 2325 ring gear (STEP planar faces: race bottom 0, gear top 20.0)'),
    ('POST_X', '103.4 mm', '#33 turret stop post X'),
    ('POST_Y', '-120.7 mm', '#33 turret stop post Y'),
    ('POST_D', '12.7 mm', '#33 turret stop post diameter'),
    ('POST_BOLT_DY', '11 mm', '#33 stop post foot bolts either side of the post (Y)'),
    ('POST_FOOT_T', '6 mm', '#33 stop post foot thickness'),
    ('TP_OD', '218 mm', '#33 turret plate outer diameter'),
    ('TP_ID', '105 mm', '#33 turret plate bore'),
    ('TP_T', '5 mm', '#33 turret plate thickness'),
    ('DOG_R', '125 mm', '#33 stop tab outer radius (the tab is part of the turret plate)'),
    ('POST_TOP_Z', 'TURRET_ORIGIN_Z + TP_T + 2 mm', '#33 stop post top (2 mm above the turret plate)'),
]


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def post_polar(um):
    """(radius mm, azimuth rad from +X) of the stop post about the turret axis."""
    E = _E(um)
    dx, dy = E('POST_X'), E('POST_Y') - E('TURRET_Y')
    return math.hypot(dx, dy), math.atan2(dy, dx)


def tab_half_angle(um):
    """Radial side faces of the tab touch the post cylinder at exactly +/-TURRET_LIMIT."""
    E = _E(um)
    r, _ = post_polar(um)
    return math.pi - um.evaluateExpression('TURRET_LIMIT', 'rad') - math.asin(E('POST_D') / 2 / r)


def _mat(body, names):
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in names:
        m = lib.materials.itemByName(n) if lib else None
        if m:
            body.material = m
            return


def build_plate(design):
    """Ring TP_OD / TP_ID x TP_T, z 0..TP_T, in the turret STEP frame, + stop tab out to DOG_R."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    ro, ri, rd = E('TP_OD') / 20, E('TP_ID') / 20, E('DOG_R') / 10
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'Ring'
    C = sk.sketchCurves.sketchCircles
    for r in (ro, ri):
        C.addByCenterRadius(P(0, 0, 0), r).isFixed = True
    ring = min(sk.profiles, key=lambda p: abs(p.areaProperties().area - math.pi * (ro * ro - ri * ri)))
    ef = root.features.extrudeFeatures
    NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation; JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
    CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
    ef.addSimple(ring, adsk.core.ValueInput.createByString('TP_T'), NEW)
    # stop tab: annular sector (just inside the rim .. DOG_R), +/-tab_half_angle about the azimuth opposite the post
    _, az = post_polar(um)
    a0 = az + math.pi - um.evaluateExpression('TURRET_ANG', 'rad')
    h = tab_half_angle(um)
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'StopTab'
    r1 = ro - 0.2
    pt = lambda r, a: P(r * math.cos(a), r * math.sin(a), 0)
    L = sk.sketchCurves.sketchLines; A = sk.sketchCurves.sketchArcs
    L.addByTwoPoints(pt(r1, a0 - h), pt(rd, a0 - h)); L.addByTwoPoints(pt(r1, a0 + h), pt(rd, a0 + h))
    A.addByThreePoints(pt(rd, a0 - h), pt(rd, a0), pt(rd, a0 + h)); A.addByThreePoints(pt(r1, a0 - h), pt(r1, a0), pt(r1, a0 + h))
    for c in sk.sketchCurves:
        c.isFixed = True
    assert sk.profiles.count == 1, 'tab profiles %d' % sk.profiles.count
    ef.addSimple(sk.profiles.item(0), adsk.core.ValueInput.createByString('TP_T'), JOIN)
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'GearHoles'
    for x, y in PLATE_H:
        sk.sketchCurves.sketchCircles.addByCenterRadius(P(x / 10, y / 10, 0), E('M4_CLEAR_D') / 20).isFixed = True
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ei = ef.createInput(profs, CUT)
    ei.setOneSideExtent(adsk.fusion.ThroughAllExtentDefinition.create(), adsk.fusion.ExtentDirections.PositiveExtentDirection)
    ef.add(ei)
    body = root.bRepBodies.item(0); body.name = '50-TurretPlate'
    _mat(body, ('PETG', 'Plastic', 'ABS Plastic'))
    root.partNumber = '26123-50-01'
    root.description = 'Turret plate (#33), CF-PETG, on the 2325 ring gear (8 x M4); stop tab on the rim hits 50-StopPost at +/-TURRET_LIMIT'
    return body, math.degrees(a0), math.degrees(h)


def build_post(design):
    """Robot frame: foot (along Y) on the deck top, column POST_D up to POST_TOP_Z, TPU sleeve body at plate height."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    U = adsk.fusion.BooleanTypes.UnionBooleanType; D = adsk.fusion.BooleanTypes.DifferenceBooleanType
    x, y, z0, z1 = E('POST_X') / 10, E('POST_Y') / 10, E('DECK_Z') / 10, E('POST_TOP_Z') / 10
    r, dy, ft = E('POST_D') / 20, E('POST_BOLT_DY') / 10, E('POST_FOOT_T') / 10
    hw = r + 0.1; hl = dy + 0.65
    foot = tb.createBox(adsk.core.OrientedBoundingBox3D.create(P(x, y, z0 + ft / 2), adsk.core.Vector3D.create(1, 0, 0),
                                                              adsk.core.Vector3D.create(0, 1, 0), 2 * hw, 2 * hl, ft))
    zs = E('TURRET_ORIGIN_Z') / 10 - 0.3            # sleeve from 3 mm under the turret plate to the top
    tb.booleanOperation(foot, tb.createCylinderOrCone(P(x, y, z0), r, P(x, y, zs), r), U)
    rc = r - 0.135
    tb.booleanOperation(foot, tb.createCylinderOrCone(P(x, y, zs), rc, P(x, y, z1), rc), U)
    rh = E('M4_CLEAR_D') / 20
    for s in (1, -1):
        tb.booleanOperation(foot, tb.createCylinderOrCone(P(x, y + s * dy, z0 - 0.1), rh, P(x, y + s * dy, z0 + ft + 0.1), rh), D)
    sleeve = tb.createCylinderOrCone(P(x, y, zs), r, P(x, y, z1), r)
    tb.booleanOperation(sleeve, tb.createCylinderOrCone(P(x, y, zs - 1), rc, P(x, y, z1 + 1), rc), D)
    bf = root.features.baseFeatures.add(); bf.startEdit()
    root.bRepBodies.add(foot, bf).name = '50-StopPost'
    root.bRepBodies.add(sleeve, bf).name = 'Sleeve-TPU'
    bf.finishEdit()
    _mat(root.bRepBodies.item(0), ('PETG', 'Plastic', 'ABS Plastic'))
    root.partNumber = '26123-50-02'
    root.description = 'Turret stop post (#33), PETG 100 %: foot bolted 2 x M4 through the deck, TPU sleeve at turret plate height; rebuild with turret.build_post'
    return root.bRepBodies.item(0)


def world_xy(um, lx, ly):
    E = _E(um); a = um.evaluateExpression('TURRET_ANG', 'rad')
    return lx * math.cos(a) - ly * math.sin(a), lx * math.sin(a) + ly * math.cos(a) + E('TURRET_Y')


def stage1(app, des, robot):
    root = des.rootComponent
    have = {j.name for j in list(root.joints) + list(root.asBuiltJoints)}
    pr = _sub(robot, '02_Printed')
    out = []
    if 'Turret' not in have:
        place(root, vendor(app, '3208-0004-0001', robot), 'Turret', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', 'TURRET_Y', 'DECK_Z', clock='TURRET_ANG'); out.append('Turret')
    if 'TurretPlate' not in have:
        place(root, _sub(pr, '50-TurretPlate', True), 'TurretPlate', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', 'TURRET_Y', 'TURRET_ORIGIN_Z', clock='TURRET_ANG'); out.append('TurretPlate')
    if 'StopPost' not in have:
        place(root, _sub(pr, '50-StopPost', True), 'StopPost', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm'); out.append('StopPost')
    return out


def fastener_items(des):
    um = des.unitsManager; E = _E(um)
    T = E('PLATE_T'); zd = E('DECK_Z'); bx = E('WALL_BRKT_X')
    out = []
    for i, (lx, ly) in enumerate(RACE):
        x, y = world_xy(um, lx, ly)
        brk = abs(abs(x) - bx) < 0.05           # the 4 holes that also clamp a transfer wall bracket foot
        out.append(('2802-0004-0012' if brk else '2802-0004-0010', 'Turret', 'S', (x, y, zd - (2 * T if brk else T)), (0, 0, 1), 'RaceScr%d' % (i + 1)))
    zt = E('TURRET_ORIGIN_Z') + E('TP_T')
    for i, (lx, ly) in enumerate(PLATE_H):
        x, y = world_xy(um, lx, ly)
        out.append(('2802-0004-0010', 'TurretPlate', 'S', (x, y, zt), (0, 0, -1), 'PlateScr%d' % (i + 1)))
    for i, s in enumerate((1, -1)):
        x, y = E('POST_X'), E('POST_Y') + s * E('POST_BOLT_DY')
        out.append(('2802-0004-0014', 'StopPost', 'S', (x, y, zd - T), (0, 0, 1), 'PostScr%d' % (i + 1)))
        out.append(('2812-0004-0007', 'StopPost', 'N', (x, y, zd + E('POST_FOOT_T')), (0, 0, 1), 'PostNut%d' % (i + 1)))
    return out
