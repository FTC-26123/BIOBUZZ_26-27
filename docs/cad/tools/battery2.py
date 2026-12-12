"""Battery slot for the team's two goBILDA 12 V NiMH packs (decision #36). Load: fusion_helpers, then this file.

  3100-0012-0020 nested pack: 224.0 x 42.4 x 43.6 (STEP: local X -99.7..124.3, Y -19.7..22.7, Z -43.6..0)
  14-0014 Matrix pack:        111.4 x 45.4 x 43.8 (STEP: local X -55.7..55.7, Y -22.7..22.7, Z -43.8..0) + fuse lead
The slot is as long as the nested pack and as wide as the Matrix pack; the nested pack gets 02_Printed/10-BatteryShim
(3 mm, on the -Y wall), the Matrix pack gets 02_Printed/10-BatterySpacer filling the rest of the length (with a pocket
for its fuse lead). Both are snug (0.5 mm). 02_Printed/10-BatteryCradle (PETG, robot frame) sits on the belly top with a
5 mm floor; 4 x M4 through the old cradle holes, nylocks in hex pockets in the floor (flush), heads under the belly.
"""
import adsk.core, adsk.fusion

VARS = [
    ('BATT2_L', '224 mm', '#36 goBILDA 3100-0012-0020 nested pack length (STEP)'),
    ('BATT2_W', '42.4 mm', '#36 nested pack width'),
    ('BATT2_H', '43.6 mm', '#36 nested pack height'),
    ('BATT3_L', '111.4 mm', '#36 goBILDA 14-0014 Matrix pack length (STEP, cells)'),
    ('BATT3_W', '45.4 mm', '#36 Matrix pack width'),
    ('SLOT_L', 'BATT2_L + 1 mm', '#36 battery slot length (X)'),
    ('SLOT_W', 'BATT3_W + 0.6 mm', '#36 battery slot width (Y): fits the wider Matrix pack; the nested pack is held by the strap'),
    ('SLOT_YC', '-157 mm', '#36 battery slot centre Y (rear wall clears the rear brace at Y -182)'),
    ('CR2_FLOOR', '5 mm', '#36 cradle floor (nylock pockets flush)'),
    ('CR2_H', '28 mm', '#36 cradle wall height above the floor'),
    ('CR2_T', '4 mm', '#36 cradle wall'),
    ('STRAP_W', '22 mm', '#36 hook-and-loop strap slot width (goBILDA 1209-0032-0001 cinch strap)'),
    ('STRAP_H', '3.5 mm', '#36 strap slot height'),
]
HOLES = [(sx * 66.3, y) for sx in (1, -1) for y in (-139.0, -189.0)]      # existing belly holes (old cradle, #27)
LEAD_W = 22.0
STRAP_X = (-60.0, 60.0)


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def _box(tb, P, lo, hi):
    c = P(*[(lo[i] + hi[i]) / 20 for i in range(3)])
    return tb.createBox(adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                              (hi[0] - lo[0]) / 10, (hi[1] - lo[1]) / 10, (hi[2] - lo[2]) / 10))


def _hex_prism(tb, P, x, y, z0, z1, af):
    import math
    out = None
    c = af / math.sqrt(3)
    for k in range(3):
        a = math.radians(60 * k)
        b = tb.createBox(adsk.core.OrientedBoundingBox3D.create(P(x / 10, y / 10, (z0 + z1) / 20), adsk.core.Vector3D.create(math.cos(a), math.sin(a), 0),
                                                                adsk.core.Vector3D.create(-math.sin(a), math.cos(a), 0), 2 * c / 10, af / 10, (z1 - z0) / 10))
        if out is None:
            out = b
        else:
            tb.booleanOperation(out, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)
    return out


def _finish(root, body, name, pn, desc, mat=('PETG', 'Plastic', 'ABS Plastic')):
    bf = root.features.baseFeatures.add(); bf.startEdit()
    b = root.bRepBodies.add(body, bf); b.name = name
    bf.finishEdit()
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in mat:
        m = lib.materials.itemByName(n) if lib else None
        if m:
            b.material = m; break
    root.partNumber = pn; root.description = desc
    return b


def slot_box(um):
    E = _E(um)
    z0 = E('BELLY_TOP_Z') + E('CR2_FLOOR')
    return (-E('SLOT_L') / 2, E('SLOT_YC') - E('SLOT_W') / 2, z0), (E('SLOT_L') / 2, E('SLOT_YC') + E('SLOT_W') / 2, z0 + E('CR2_H'))


def build_cradle(design):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    U = adsk.fusion.BooleanTypes.UnionBooleanType; D = adsk.fusion.BooleanTypes.DifferenceBooleanType
    (x0, y0, zf), (x1, y1, zt) = slot_box(um)
    t = E('CR2_T'); zb = E('BELLY_TOP_Z')
    body = _box(tb, P, (x0 - t, y0 - t, zb), (x1 + t, y1 + t, zt))
    tb.booleanOperation(body, _box(tb, P, (x0, y0, zf), (x1, y1, zt + 1)), D)
    # rear tab carrying the two rear bolts (Y -189), floor only
    tb.booleanOperation(body, _box(tb, P, (-66.3 - 9, -189 - 9, zb), (66.3 + 9, y0, zf)), U)
    for ex in (x0 - t - 1, x1 - 1):                       # lead notches in both end walls
        tb.booleanOperation(body, _box(tb, P, (ex, E('SLOT_YC') - LEAD_W / 2, zf + 4), (ex + t + 2, E('SLOT_YC') + LEAD_W / 2, zt + 1)), D)
    # two strap slots through both long walls at floor level: the strap goes through one wall, over the pack, back
    for sx in STRAP_X:
        tb.booleanOperation(body, _box(tb, P, (sx - E('STRAP_W') / 2, y0 - t - 1, zf), (sx + E('STRAP_W') / 2, y1 + t + 1, zf + E('STRAP_H'))), D)
    for x, y in HOLES:
        r = E('M4_CLEAR_D') / 20
        tb.booleanOperation(body, tb.createCylinderOrCone(P(x / 10, y / 10, (zb - 1) / 10), r, P(x / 10, y / 10, (zf + 1) / 10), r), D)
        tb.booleanOperation(body, _hex_prism(tb, P, x, y, zb - 1, zf + 1, 7.2), D)      # nylock pocket through the floor (nut bears on the belly)
    return _finish(root, body, '10-BatteryCradle', '26123-10-10',
                   'Battery tray (#36), PETG: rectangle that fits the goBILDA nested 3100-0012-0020 and the Matrix 14-0014 pack, 2 strap slots, 4 x M4')


def build_shim(design):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    (x0, y0, zf), (x1, y1, zt) = slot_box(um)
    body = _box(tb, P, (-E('BATT2_L') / 2, y0, zf), (E('BATT2_L') / 2, y0 + E('SHIM_T'), zt))
    return _finish(root, body, '10-BatteryShim', '26123-10-11', 'Battery side shim (#36) for the 42.4 mm nested pack, PETG')


def build_spacer(design):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    (x0, y0, zf), (x1, y1, zt) = slot_box(um)
    xs = x0 + E('BATT3_L') + 0.5                         # Matrix pack against the -X end wall
    body = _box(tb, P, (xs, y0 + 0.25, zf), (x1 - 0.25, y1 - 0.25, zt))
    # pocket for the Matrix fuse lead (STEP: 40 x 23 x 32 next to the pack end)
    tb.booleanOperation(body, _box(tb, P, (xs - 1, E('SLOT_YC') - 8, zf + 5), (xs + 45, E('SLOT_YC') + 22, zt + 1)),
                        adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return _finish(root, body, '10-BatterySpacer', '26123-10-12', 'Battery end filler (#36) for the 111 mm Matrix pack, PETG, lead pocket')


def nested_pose(um):
    """World matrix for 3100-0012-0020 in the slot (against the shim)."""
    E = _E(um)
    (x0, y0, zf), (x1, y1, zt) = slot_box(um)
    m = adsk.core.Matrix3D.create()
    lx, ly = (-99.7 + 124.3) / 2, -19.7
    m.translation = adsk.core.Vector3D.create(-lx / 10, (E('SLOT_YC') - (ly + 22.7) / 2) / 10, (zf + 43.6) / 10)
    return m


def fastener_items(des):
    E = _E(des.unitsManager)
    zb, zt = E('BELLY_TOP_Z') - E('PLATE_T'), E('BELLY_TOP_Z')
    out = []
    for i, (x, y) in enumerate(HOLES):
        out.append(('2802-0004-0008', 'Cradle', 'S', (x, y, zb), (0, 0, 1), 'CrScr%d' % (i + 1)))
        out.append(('2812-0004-0007', 'Cradle', 'N', (x, y, zt), (0, 0, 1), 'CrNut%d' % (i + 1)))
    return out
