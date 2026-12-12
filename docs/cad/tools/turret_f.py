"""Phase F turret, v2 (decisions #40-#44). Load: fusion_helpers, geom_check, fasteners, turret, then this file.

Drive (#40): goBILDA ServoBlock 3202-0001-2501 (vendor copy -DeckMount, its 4 top screws replaced by 2802 screws through
the deck into the 1221 posts) hangs under the deck; servo 2000-0025-0003 (Dual Mode, continuous); printed 50-GearSpacer
lifts the 64T 2302 gear from the hub-shaft face to the ring-gear plane. The turret is the vendor copy
3208-0004-0001-TurretOnly (no 1231 mount, no pinion): pinions are placed here.
Encoder (#41): second 64T on a 1309 Sonic Hub + 1522 6 mm REX spacer, 2106-4008-0720 REX shaft, 1611 bearing in the
printed 50-EncoderBracket under the deck, REV Through Bore (flipped, ears up) on a printed 50-EncoderSleeve (1/2" hex
outside, REX bore). Servo pinion at azimuth TURRET_DRV_ANG (world), encoder pinion at 180 deg - TURRET_DRV_ANG: the deck
half is one part used mirrored, so both pinions use the same deck holes (32 mm square + SB_HUB_D clearance hole).
Pinion frame ("PF"): origin on the pinion axis at the deck top, Z up, X along the 32 mm square's edge (angle th).
"""
import math
import adsk.core, adsk.fusion

VARS2 = [
    ('TURRET_DRV_ANG', '-60 deg', '#40 servo pinion azimuth (world, from +X); encoder pinion at 180 deg - this (mirror)'),
    ('SB_CLOCK', '0 deg', '#40 ServoBlock square turned from radial so its hub holes match the meshed 64T gear'),
    ('SB_SQ', '16 mm', '#40 ServoBlock top screws: 32 mm square half size (also the encoder bracket bolts)'),
    ('SB_HUB_D', '38 mm', '#40 deck hole round the ServoBlock hub-shaft disc (dia 32 + 2 x 3 mm moving clearance)'),
    ('SB_HUB_H', '9.24 mm', '#40 hub-shaft face above the ServoBlock top (3202 STEP: top 55.26, face 64.5)'),
    ('PIN_Z0', '13 mm', '#40 64T pinion bottom above the deck top (3208 STEP)'),
    ('GSP_T', 'PIN_Z0 + PLATE_T - SB_HUB_H', '#40 50-GearSpacer thickness (hub-shaft face to pinion)'),
    ('TP_OD', '217 mm', '#42 turret plate outer diameter (218 -> 217: rim 3 mm clear of the stop post)'),
    ('TP_T', '8 mm', '#42 turret plate thickness (was 5)'),
    ('TP_RELIEF_R', '66.6 mm', '#42 turret plate underside relief starts here (pinion tip r 69.6 -> 3 mm)'),
    ('TP_RELIEF_T', '3 mm', '#42 turret plate underside relief depth (pinion top 19 -> 3+ mm)'),
    ('ENC_FL_T', '10 mm', '#41 encoder bracket flange thickness (nut traps inside)'),
    ('ENC_FL_L', '66 mm', '#41 encoder bracket length (along the Through Bore ears)'),
    ('ENC_FL_W', '44 mm', '#41 encoder bracket width'),
    ('ENC_EAR_R', '24.15 mm', '#41 Through Bore ear screws, radius (slot centre)'),
]

HUB_AX = (-37.87, 55.26, 4.0)     # 3202 STEP: hub axis = local Y through (x, z); block top y 55.26


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def push_vars(app, rows):
    """Add / update rows in the open 00_Variables (top-level) document. Returns the changed names."""
    d = [x for x in app.documents if x.name.split(' v')[0] == '00_Variables' and is_top(x)][0]
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    up = des.userParameters
    out = []
    for n, e, c in rows:
        p = up.itemByName(n)
        if not p:
            unit = 'deg' if 'deg' in e else ('' if not any(ch.isalpha() for ch in e) else 'mm')
            up.add(n, adsk.core.ValueInput.createByString(e), unit, c); out.append(n)
        else:
            if p.expression != e:
                p.expression = e; out.append(n)
            p.comment = c
    return d, out


def pins(um):
    """[(side, x, y, th rad)] in mm: 'S' servo pinion (right), 'E' encoder pinion (left, mirror)."""
    E = _E(um)
    A = um.evaluateExpression('TURRET_DRV_ANG', 'rad'); d = um.evaluateExpression('SB_CLOCK', 'rad')
    R, ty = E('TURRET_GEAR_R'), E('TURRET_Y')
    x, y = R * math.cos(A), ty + R * math.sin(A)
    return [('S', x, y, A + d), ('E', -x, y, math.pi - A - d)]


def pf(um, side, z_mm=0.0, spin=0.0):
    """Matrix of the pinion frame (cm), optionally lifted z_mm and turned spin rad about its Z."""
    E = _E(um)
    s = [p for p in pins(um) if p[0] == side][0]
    th = s[3] + spin
    M = adsk.core.Matrix3D.create()
    M.setWithCoordinateSystem(adsk.core.Point3D.create(s[1] / 10, s[2] / 10, (E('DECK_Z') + z_mm) / 10),
                              adsk.core.Vector3D.create(math.cos(th), math.sin(th), 0),
                              adsk.core.Vector3D.create(-math.sin(th), math.cos(th), 0), adsk.core.Vector3D.create(0, 0, 1))
    return M


def local(M, P):
    """M (frame in world) * local matrix P -> world matrix."""
    R = P.copy(); R.transformBy(M); return R


def mat(o, x, y, z):
    """Local placement matrix: origin o (mm), axes x, y, z (unit tuples)."""
    M = adsk.core.Matrix3D.create()
    V = adsk.core.Vector3D.create
    M.setWithCoordinateSystem(adsk.core.Point3D.create(o[0] / 10, o[1] / 10, o[2] / 10), V(*x), V(*y), V(*z))
    return M


def deck_extra(um):
    """Replaces chassis_ek.deck_extra (#40): race + post + switch holes kept; the old servo cutout and encoder-plate holes
    are gone; per pinion (right half only, the left is the mirror) 4 M4 on the SB_SQ square + one SB_HUB_D hole."""
    E = _E(um)
    A, B = E('TURRET_RACE_A'), E('TURRET_RACE_B')
    race = [turret_xy(um, sx * a, sy * b) for a, b in ((A, B), (B, A)) for sx in (1, -1) for sy in (1, -1)]
    race = [p for p in race if p[0] > 1]
    sw = [(E('SW_HOLE_X1'), E('SW_HOLE_Y')), (E('SW_HOLE_X2'), E('SW_HOLE_Y'))]
    sw += [(E('POST_X'), E('POST_Y') + s * E('POST_BOLT_DY')) for s in (1, -1)]
    _, x, y, th = pins(um)[0]
    q = E('SB_SQ'); c, s = math.cos(th), math.sin(th)
    sq = [(x + a * q * c - b * q * s, y + a * q * s + b * q * c) for a in (1, -1) for b in (1, -1)]
    return {'holes': race + sw + sq, 'big': [(E('GROMMET_X'), E('GROMMET_Y'), E('GROMMET_D')), (x, y, E('SB_HUB_D'))], 'cut': None}


def leaf_bodies(occ, prefix):
    out = []
    for o in [occ] + list(occ.childOccurrences) + [x for c in occ.childOccurrences for x in c.childOccurrences]:
        if o.name.startswith(prefix) or (o.component.name.startswith(prefix)):
            out += [b for b in o.bRepBodies]
    return out


def mesh_scan(body_world, ring_bodies, ax_pt_cm, step_deg=0.375, span=5.625):
    """Overlap (mm^3) of a gear body (temp, world) spun about Z through ax_pt_cm vs the ring-gear bodies."""
    tb = adsk.fusion.TemporaryBRepManager.get()
    ring = [tb.copy(b) for b in ring_bodies]
    res = []
    n = int(round(span / step_deg))
    for i in range(n):
        a = i * step_deg
        g = tb.copy(body_world)
        R = adsk.core.Matrix3D.create()
        R.setToRotation(math.radians(a), adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(*ax_pt_cm))
        tb.transform(g, R)
        v = 0.0
        for r in ring:
            x = tb.copy(r)
            try:
                tb.booleanOperation(x, g, adsk.fusion.BooleanTypes.IntersectionBooleanType)
                v += x.volume * 1000
            except Exception:
                pass
        res.append((round(a, 3), round(v, 3)))
    return res


# ---------------------------------------------------------------- printed parts (built in their own local frames)
def _tb_body(root, bodies, part_no, desc, mat=('PETG', 'Plastic', 'ABS Plastic')):
    bf = root.features.baseFeatures.add(); bf.startEdit()
    for b, n in bodies:
        root.bRepBodies.add(b, bf).name = n
    bf.finishEdit()
    _mat(root.bRepBodies.item(0), mat)
    root.partNumber = part_no; root.description = desc
    return root.bRepBodies.item(0)


def _cyl(tb, x, y, z0, z1, r):
    P = adsk.core.Point3D.create
    return tb.createCylinderOrCone(P(x / 10, y / 10, z0 / 10), r / 10, P(x / 10, y / 10, z1 / 10), r / 10)


def _box(tb, cx, cy, cz, lx, ly, lz, ang=0.0):
    V = adsk.core.Vector3D.create
    return tb.createBox(adsk.core.OrientedBoundingBox3D.create(adsk.core.Point3D.create(cx / 10, cy / 10, cz / 10),
                        V(math.cos(ang), math.sin(ang), 0), V(-math.sin(ang), math.cos(ang), 0), lx / 10, ly / 10, lz / 10))


def _hexp(tb, cx, cy, z0, z1, af, ang):
    """Hex prism, across flats af, one flat normal at ang (rad), as the union of 3 boxes."""
    w = af / math.sqrt(3)
    h = None
    for k in range(3):
        b = _box(tb, cx, cy, (z0 + z1) / 2, af, w, z1 - z0, ang + k * math.pi / 3)
        if h is None:
            h = b
        else:
            tb.booleanOperation(h, b, adsk.fusion.BooleanTypes.UnionBooleanType)
    return h


U_, D_ = adsk.fusion.BooleanTypes.UnionBooleanType, adsk.fusion.BooleanTypes.DifferenceBooleanType


def build_spacer(design):
    """50-GearSpacer: hub-shaft face (z 0) -> pinion (z GSP_T); pilots into the hub recess (dia 14.02 x 2) and the gear
    bore (dia 14); 4 x M4 on the 16 mm square at 0/90/180/270 deg (local)."""
    root = design.rootComponent; E = _E(design.unitsManager)
    tb = adsk.fusion.TemporaryBRepManager.get()
    t = E('GSP_T')
    s = _cyl(tb, 0, 0, 0, t, 16.0)
    tb.booleanOperation(s, _cyl(tb, 0, 0, -1.8, 0.01, 6.95), U_)
    tb.booleanOperation(s, _cyl(tb, 0, 0, t - 0.01, t + 3.0, 6.95), U_)
    tb.booleanOperation(s, _cyl(tb, 0, 0, -5, t + 5, 3.75), D_)
    for k in range(4):
        a = k * math.pi / 2
        tb.booleanOperation(s, _cyl(tb, 11.31 * math.cos(a), 11.31 * math.sin(a), -5, t + 5, E('M4_CLEAR_D') / 2), D_)
    return _tb_body(root, [(s, '50-GearSpacer')], '26123-50-03',
                    '#40 PETG-CF 100 %: lifts the 64T 2302 gear from the ServoBlock hub-shaft face to the ring-gear plane; 4 x 2802-0004-0018 through gear + spacer into the hub-shaft')


def build_bracket(design):
    """50-EncoderBracket in the pinion frame (z 0 = deck top): flange under the deck, 1611 bearing pocket on top, the
    Through Bore bolted (ears up) to its underside; 6 nylock traps (side slots) at mid depth."""
    root = design.rootComponent; E = _E(design.unitsManager)
    tb = adsk.fusion.TemporaryBRepManager.get()
    T, F, L, W = E('PLATE_T'), E('ENC_FL_T'), E('ENC_FL_L'), E('ENC_FL_W')
    z1, z0 = -T, -T - F
    b = _box(tb, 0, 0, (z0 + z1) / 2, L, W, F)
    tb.booleanOperation(b, _cyl(tb, 0, 0, z1 - 4.0, z1 + 1, E('BRG_OD') / 2 + 0.05), D_)       # bearing pocket
    tb.booleanOperation(b, _cyl(tb, 0, 0, z0 - 1, z1, 7.0), D_)                                 # shaft, 3 mm radial
    tb.booleanOperation(b, _cyl(tb, 0, 0, z0 - 1, z0 + 1.0, 15.0), D_)                          # rotor relief
    rh = E('M4_CLEAR_D') / 2; q = E('SB_SQ'); er = E('ENC_EAR_R')
    tz0, tz1 = -11.5, -6.5                                                                      # trap z (nylock 4.85)
    pts = [((sx * q, sy * q), (0, sy)) for sx in (1, -1) for sy in (1, -1)] + [((sx * er, 0), (sx, 0)) for sx in (1, -1)]
    for (x, y), (dx, dy) in pts:
        tb.booleanOperation(b, _cyl(tb, x, y, z0 - 1, z1 + 1, rh), D_)
        tb.booleanOperation(b, _hexp(tb, x, y, tz0, tz1, 7.2, 0.0 if dy else math.pi / 2), D_)
        # slot from the trap to the nearest edge, width = across flats
        if dy:
            ln = W / 2 - abs(y) + 1
            tb.booleanOperation(b, _box(tb, x, y + dy * ln / 2, (tz0 + tz1) / 2, 7.2, ln, tz1 - tz0), D_)
        else:
            ln = L / 2 - abs(x) + 1
            tb.booleanOperation(b, _box(tb, x + dx * ln / 2, y, (tz0 + tz1) / 2, ln, 7.2, tz1 - tz0), D_)
    return _tb_body(root, [(b, '50-EncoderBracket')], '26123-50-04',
                    '#41 PETG-CF 100 %: under the deck on the 32 mm square (4 x 2802-0004-0012 + nylocks in side traps); 1611 bearing on top; REV Through Bore ears up on its underside (2 x 2802-0004-0012 + nylocks)')


ENC_DIAG = 45.0                    # deg in PF_E: Through Bore ears on this diagonal of the 32 mm square (#41 rev.)


ENC_FL = 8.0                       # plug flange thickness under the deck (nylock traps inside)


def build_plug(design):
    """50-EncoderPlug in PF_E (z 0 = deck top): fills the SB_HUB_D deck hole, carries the 1611 bearing (flange flush with
    the deck top); 8 mm cross flange under the deck: diagonal ENC_DIAG + 90 -> 2 x 2802-0004-0012 down through the deck
    (32 mm square holes), diagonal ENC_DIAG -> 2 x 2802-0004-0012 up through the Through Bore ears (slot centre r
    ENC_EAR_R); 4 nylock traps open to the strip ends."""
    root = design.rootComponent; E = _E(design.unitsManager)
    tb = adsk.fusion.TemporaryBRepManager.get()
    T = E('PLATE_T'); rc = E('SB_SQ') * math.sqrt(2); er = E('ENC_EAR_R'); a = math.radians(ENC_DIAG)
    z0, z1 = -T - ENC_FL, -T
    b = _cyl(tb, 0, 0, -T - 0.01, 0, E('SB_HUB_D') / 2 - 0.2)          # overlaps the flange by 0.01 to fuse
    tb.booleanOperation(b, _cyl(tb, 0, 0, z0, z1, 20.0), U_)
    for r, aa in ((er, a), (rc, a + math.pi / 2)):
        tb.booleanOperation(b, _box(tb, 0, 0, (z0 + z1) / 2, 2 * (r + 4.5), 12.0, ENC_FL, aa), U_)
    tb.booleanOperation(b, _cyl(tb, 0, 0, -1.0, 1, 7.7), D_)                                  # bearing flange recess
    tb.booleanOperation(b, _cyl(tb, 0, 0, -5.0, 0, E('BRG_OD') / 2 + 0.05), D_)               # bearing body
    tb.booleanOperation(b, _cyl(tb, 0, 0, z0 - 1, 0, 7.0), D_)                                # shaft, 3 mm radial
    tb.booleanOperation(b, _cyl(tb, 0, 0, z0 - 1, z0 + 1.0, 15.0), D_)                        # Through Bore rotor relief
    tz0, tz1 = -10.95, -6.0                                                     # inside the flange (-11.175)
    for r, aa in ((er, a), (rc, a + math.pi / 2)):
        for k in (0, 1):
            d = aa + k * math.pi; x, y = r * math.cos(d), r * math.sin(d)
            tb.booleanOperation(b, _cyl(tb, x, y, z0 - 1, 1, E('M4_CLEAR_D') / 2), D_)
            tb.booleanOperation(b, _hexp(tb, x, y, tz0, tz1, 7.2, d + math.pi / 2), D_)
            ln = 4.5 + 2
            tb.booleanOperation(b, _box(tb, x + ln / 2 * math.cos(d), y + ln / 2 * math.sin(d), (tz0 + tz1) / 2, ln, 7.2, tz1 - tz0, d), D_)
    return _tb_body(root, [(b, '50-EncoderPlug')], '26123-50-04',
                    '#41 PETG-CF 100 %: plug in the deck hole for the encoder 1611 bearing; 8 mm cross flange: 2 x 2802-0004-0012 to the deck, 2 x 2802-0004-0012 from the Through Bore ears, 4 nylocks in side traps')


def build_plate2(design):
    """turret.build_plate + underside relief (#42): full thickness only on the bolt ring r <= TP_RELIEF_R."""
    body, a0, h = build_plate(design)
    root = design.rootComponent; E = _E(design.unitsManager)
    rr, t = E('TP_RELIEF_R'), E('TP_RELIEF_T')
    P = adsk.core.Point3D.create
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'Relief'
    for r in (rr, E('DOG_R') + 2):
        sk.sketchCurves.sketchCircles.addByCenterRadius(P(0, 0, 0), r / 10).isFixed = True
    prof = min(sk.profiles, key=lambda p: abs(p.areaProperties().area - math.pi * ((E('DOG_R') + 2) ** 2 - rr ** 2) / 100))
    ef = root.features.extrudeFeatures
    ei = ef.createInput(prof, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByString('TP_RELIEF_T'))
    ei.participantBodies = [body]
    ef.add(ei).name = 'Relief'
    root.description = 'Turret plate (#33, #42), PETG-CF, 8 x M4 on the 2325 ring gear; underside relieved TP_RELIEF_T beyond TP_RELIEF_R (pinions 3 mm clear); stop tab hits 50-StopPost at +/-TURRET_LIMIT'
    return body, a0, h


# ---------------------------------------------------------------- 50_Turret assembly
PSI_S, PSI_E = 0.94, 4.69          # mesh scan (#40): pinion clock past the frame at SB_CLOCK 0 (A = -60 deg only)
TBE_EAR = -50.98                   # REV-11-1271 STEP: ear slot direction (deg, local)
HUB_C = (-3.93, 17.67, -14.38)     # 1309 STEP: axis Z through (x, y), bottom face z


def spins(um):
    d = math.degrees(um.evaluateExpression('SB_CLOCK', 'rad'))
    return math.radians(PSI_S - d), math.radians(PSI_E + d)


def _rz(a, P):
    """Rotate a local matrix P about the frame Z axis by a (rad)."""
    R = adsk.core.Matrix3D.create()
    R.setToRotation(a, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    Q = P.copy(); Q.transformBy(R); return Q


def asm_drive(app, des, robot, flat_shaft=None):
    """ServoBlock, servo, spacer, servo pinion; encoder bracket, bearing, REX spacer, Sonic Hub, pinion, shaft, Through Bore."""
    root = des.rootComponent; um = des.unitsManager; E = _E(um)
    have = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    host = have['Turret']
    gb = lambda n: vendor(app, n, robot)
    pr = _sub(robot, '02_Printed')
    T = E('PLATE_T')
    sS, sE = spins(um)
    S, Ef = pf(um, 'S'), pf(um, 'E')
    jobs = [
        ('ServoBlock', gb('3202-0001-2501-DeckMount'), S, mat((37.87, 4.0, -T - 55.26), (1, 0, 0), (0, 0, 1), (0, -1, 0))),
        ('TurretServo', gb('2000-0025-0003'), S, mat((10, 0, -38.0 - T), (1, 0, 0), (0, 1, 0), (0, 0, 1))),
        ('GearSpacer', _sub(pr, '50-GearSpacer', True), S, _rz(sS + math.pi / 4, mat((0, 0, -T + E('SB_HUB_H')), (1, 0, 0), (0, 1, 0), (0, 0, 1)))),
        ('PinionS', gb('2302-0014-0064'), S, _rz(sS, mat((0, 0, E('PIN_Z0')), (1, 0, 0), (0, 1, 0), (0, 0, 1)))),
        ('EncPlug', _sub(pr, '50-EncoderPlug', True), Ef, mat((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))),
        ('EncBearing', gb('1611-0514-4008'), Ef, _rz(math.radians(18.75), mat((0, 0, -5.0), (1, 0, 0), (0, 0, 1), (0, -1, 0)))),   # REX bore clocked to the shaft (scan)
        ('EncSpacer', gb('1522-0010-0040'), Ef, mat((0, 0, 2.0), (1, 0, 0), (0, 0, 1), (0, -1, 0))),
        ('EncHub', gb('1309-0016-4008'), Ef, _rz(sE, mat((-HUB_C[0], -HUB_C[1], 4.0 - HUB_C[2]), (1, 0, 0), (0, 1, 0), (0, 0, 1)))),
        ('PinionE', gb('2302-0014-0064'), Ef, _rz(sE, mat((0, 0, 14.0), (1, 0, 0), (0, 1, 0), (0, 0, 1)))),
    ]
    a = math.radians(TBE_EAR + ENC_DIAG); c, s = math.cos(a), math.sin(a)
    zb = -T - ENC_FL - 2.0
    jobs.append(('EncTBE', None, Ef, mat((0, 0, zb), (c, s, 0), (s, -c, 0), (0, 0, -1))))
    if flat_shaft is not None:
        g = sE + math.radians(45) - flat_shaft
        jobs.append(('EncShaft', gb('2106-4008-0720'), Ef, _rz(g, mat((43.354, -6.967, 19.5 - 23.419 + 23.419 + 23.419), (1, 0, 0), (0, 0, -1), (0, 1, 0)))))
    out = []
    for name, f, F, P in jobs:
        if name in have:
            continue
        if f is None:
            f = app.data.findFileById('urn:adsk.wipprod:dm.lineage:DMkbhYZmQs6vVmgIKNegTQ')     # REV-11-1271
        place_matrix(root, f, name, local(F, P), have.get('EncPlug', host) if name in ('EncBearing', 'EncTBE') else host)
        out.append(name)
    return out


ROTOR_HEX = 38.98 + ENC_DIAG       # rotor hex flat normal in PF_E (deg mod 60): measured 38.98 with ears on PF x; turning the
                                   # flipped TBE by +ENC_DIAG turns its flats by +ENC_DIAG (re-checked by overlap)


def build_sleeve(design):
    """50-EncoderSleeve in PF_E: 1/2" hex (AF 12.7) outside, 8 mm REX bore (dia 8.1 cut by a hex AF 7.1 on the shaft
    flats), inside the Through Bore rotor."""
    root = design.rootComponent; um = design.unitsManager
    tb = adsk.fusion.TemporaryBRepManager.get()
    sE = spins(um)[1]
    z0, z1 = -25.45, -14.45                    # rotor hex z -25.7..-14.2 (Through Bore ears at -T - ENC_FL)
    s = _hexp(tb, 0, 0, z0, z1, 12.6, math.radians(ROTOR_HEX))
    tb.booleanOperation(s, _cyl(tb, 0, 0, z0, z1, 7.0), adsk.fusion.BooleanTypes.IntersectionBooleanType)   # round the corners
    bore = _cyl(tb, 0, 0, z0 - 1, z1 + 1, 4.05)
    tb.booleanOperation(bore, _hexp(tb, 0, 0, z0 - 2, z1 + 2, 7.1, sE + math.radians(45)), adsk.fusion.BooleanTypes.IntersectionBooleanType)
    tb.booleanOperation(s, bore, D_)
    return _tb_body(root, [(s, '50-EncoderSleeve')], '26123-50-05',
                    '#41 PETG-CF 100 %: adapts the 8 mm REX encoder shaft to the 1/2" hex bore of the REV Through Bore (no goBILDA part fits it)')


def fastener_items_f(des):
    """(sku, host, kind, point mm, dir, name, flats) for the whole turret (#40-#43)."""
    um = des.unitsManager; E = _E(um)
    zd, T = E('DECK_Z'), E('PLATE_T')
    out = []
    for sku, host, kind, P, d, name in fastener_items(des):              # turret.py: race, plate, post
        if name.startswith('PlateScr'):
            sku = '2802-0004-0014'                                       # TP_T 8 + 6 into the ring-gear thread
        out.append((sku, host, kind, P, d, name, None))
    sS, sE = spins(um)
    q = E('SB_SQ'); er = E('ENC_EAR_R')

    def W(side, x, y, z):
        M = pf(um, side); p = adsk.core.Point3D.create(x / 10, y / 10, 0); p.transformBy(M)
        return (p.x * 10, p.y * 10, zd + z)

    def ax(side, a):
        th = [p for p in pins(um) if p[0] == side][0][3] + a
        return (math.cos(th), math.sin(th), 0.0)
    sq = [(sx * q, sy * q) for sx in (1, -1) for sy in (1, -1)]
    for i, (x, y) in enumerate(sq):
        out.append(('2802-0004-0016', 'ServoBlock', 'S', W('S', x, y, 0), (0, 0, -1), 'SbScr%d' % (i + 1), None))
    rc = q * math.sqrt(2); aa0 = math.radians(ENC_DIAG)
    for i, k in enumerate((0, 1)):
        aa = aa0 + math.pi / 2 + k * math.pi
        x, y = rc * math.cos(aa), rc * math.sin(aa)
        out.append(('2802-0004-0012', 'EncPlug', 'S', W('E', x, y, 0), (0, 0, -1), 'EpScr%d' % (i + 1), None))
        out.append(('2812-0004-0007', 'EncPlug', 'N', W('E', x, y, -6.05), (0, 0, -1), 'EpNut%d' % (i + 1), ax('E', aa + math.pi / 2)))
        aa = aa0 + k * math.pi
        x, y = er * math.cos(aa), er * math.sin(aa)
        out.append(('2802-0004-0012', 'EncTBE', 'S', W('E', x, y, -T - ENC_FL - 5.0), (0, 0, 1), 'TbeScr%d' % (i + 1), None))
        out.append(('2812-0004-0007', 'EncPlug', 'N', W('E', x, y, -10.9), (0, 0, 1), 'TbeNut%d' % (i + 1), ax('E', aa + math.pi / 2)))
    for k in range(4):
        a = sS + math.pi / 4 + k * math.pi / 2          # hub-shaft tapped set (the other set is counterbored thru)
        out.append(('2802-0004-0018', 'PinionS', 'S', W('S', 11.31 * math.cos(a), 11.31 * math.sin(a), E('PIN_Z0') + 6.0), (0, 0, -1), 'PinSScr%d' % (k + 1), None))
        a = sE + k * math.pi / 2
        out.append(('2802-0004-0010', 'PinionE', 'S', W('E', 11.31 * math.cos(a), 11.31 * math.sin(a), 20.0), (0, 0, -1), 'PinEScr%d' % (k + 1), None))
    return out


def place_items_f(app, des, robot, items, limit=40):
    root = des.rootComponent
    occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    n = 0
    for sku, host, kind, Pt, d, name, fl in items:
        if name in occ:
            continue
        if n >= limit:
            break
        M = screw_matrix(Pt, d) if kind == 'S' else nut_matrix(Pt, d, fl)
        place_matrix(root, vendor(app, sku, robot), name, M, occ[host]); n += 1
    return n


def check_f(app, des, only, against=None):
    """Overlaps (mm^3 > 0.01) of the occurrences whose joint names start with `only` against every other top-level
    occurrence (or the `against` prefixes). Fastener-vs-tapped-hole hits are nominal thread fits."""
    nm = {}
    for j in list(des.rootComponent.asBuiltJoints) + list(des.rootComponent.joints):
        nm[j.occurrenceOne.name] = j.name
    occ = [(nm.get(o.name, o.name), o) for o in des.rootComponent.occurrences]
    A = [(n, world_bodies(o)) for n, o in occ if n.startswith(only)]
    B = [(n, world_bodies(o)) for n, o in occ if not n.startswith(only) and (against is None or n.startswith(against))]
    res = []
    for a in A:
        for b in B:
            v, w = overlap(a[1], b[1])
            if v > 0.01:
                res.append((a[0], b[0], round(v, 2)))
    return res


def robot_check(app, d99, first, count, pad=3.0, skip=('2802', '2812')):
    """Overlaps of 50_Turret children [first:first+count] (in 99_Robot_Top) against every robot leaf outside 50_Turret
    whose box comes within pad mm. Returns (rows, children total)."""
    des = adsk.fusion.Design.cast(d99.products.itemByProductType('DesignProductType'))
    root = des.rootComponent
    tur = [o for o in root.occurrences if o.name.startswith('50_Turret')][0]
    kids = [o for o in tur.childOccurrences if not o.component.name.startswith(skip)]
    leaves = []
    for o in root.allOccurrences:
        if o.childOccurrences.count or o.fullPathName.startswith('50_Turret'):
            continue
        b = o.boundingBox
        leaves.append((o, [v * 10 for v in b.minPoint.asArray()], [v * 10 for v in b.maxPoint.asArray()]))
    rows = []
    for k in kids[first:first + count]:
        A = world_bodies(k)
        mn, mx = bbox(A)
        for o, lo, hi in leaves:
            if all(lo[i] - pad <= mx[i] and mn[i] - pad <= hi[i] for i in range(3)):
                v, w = overlap(A, world_bodies(o))
                if v > 0.01:
                    rows.append((k.component.name, o.fullPathName[-50:], round(v, 2)))
    return rows, len(kids)
