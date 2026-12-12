"""Phase D intake (decision #28). Load: fusion_helpers, web, pod_plate (for _rect/_hole/_pt), then this file.

Layout (right side shown; left mirrors):
  30-IntakePlate (03_Sheet, 3.175 6061, one file used L and R): on the inboard face of the pod inside plate ahead of
  the front brace (X IP_X_IN .. IP_X_IN + PLATE_T), lower lobe carries the roller bearing, tower above the pod plate
  carries a YJ 1150 face (right = intake motor, left = transfer motor, phase E).
  Roller: 2106-4008-0320 in two 1611 flanged bearings, 7 Gecko 3613-0014-0072 on 1309 hubs + 2 printed vectoring
  hubs per side (11 slots, pitch SLOT_PITCH), all inside |X| <= 134.5 (the wheel guards / pod plates start at 147.65).
  Drive: YJ 1150 on the right tower, 24T HTD5 pulleys, 68T belt 3412-0009-0340 (CD 110) in plane INT_BELT_X.
Plate-local frame (pod_plate convention): x = world Y, y = world Z, thickness +z (-> world +X).
"""
import math
import adsk.core, adsk.fusion

VARS = [
    ('ROLLER_Y', '171 mm', '#28 roller axis Y (was 172.7): Gecko 3.0 mm from the ramp tube'),
    ('GECKO_W', '24 mm', '#28 Gecko 3613-0014-0072 width (STEP)'),
    ('SLOTS', '11', '#28 roller slots: 7 Gecko + 2 vectoring per side'),
    ('IP_X_IN', 'POD_IN_X - 2 * PLATE_T', '#28 intake plate inboard face'),
    ('IP_Y0', '124.5 mm', '#28 intake plate rear edge (clear of the front brace web)'),
    ('IP_Y1', 'ROLLER_Y + 15 mm', '#28 intake plate front edge'),
    ('IP_Z0', '60 mm', '#28 intake plate bottom'),
    ('IP_Z1', '137 mm', '#28 intake plate lower-lobe top'),
    ('IP_TY0', 'TR_A_Y - 15 mm', '#29 motor tower rear (carries the outboard bearing of transfer shaft A)'),
    ('IP_TY1', '160 mm', '#28 motor tower front'),
    ('IP_TZ0', 'FB_Z1 + 1 mm', '#28 motor tower bottom (above the front brace flange)'),
    ('IP_TZ1', '222 mm', '#28 motor tower top'),
    ('IP_BOLT_Y', '132 mm', '#28 intake plate bolts to the pod inside plate'),
    ('INT_DY', '38 mm', '#28 intake motor behind the roller'),
    ('INT_MOTOR_Y', 'ROLLER_Y - INT_DY', '#28 intake / transfer motor axis Y'),
    ('INT_MOTOR_Z', 'ROLLER_Z + sqrt(BELT_CD_F ^ 2 - INT_DY ^ 2)', '#28 intake / transfer motor axis Z (68T belt)'),
    ('INT_BELT_X', 'IP_X_IN + BRG_L - BRG_FLANGE_T + 4 mm + PULLEY_W / 2 + 0.125 mm', '#28 intake belt plane (>= 3 mm off the pod plate)'),
    ('VEC_N_R', '7', '#28 rollers per vectoring wheel (9 x dia 15 collide at 45 deg)'),
    ('VEC_ROLLER_D', '13 mm', '#28 vectoring roller diameter'),
    ('VEC_ROLLER_L', '18 mm', '#28 vectoring roller length'),
    ('VEC_ROLLER_R', '28.9 mm', '#28 vectoring roller centre radius (envelope dia 72)'),
    ('VEC_CORE_D', '64 mm', '#28 vectoring hub core diameter'),
    ('VEC_W', 'SLOT_PITCH', '#28 vectoring hub width'),
    ('REX_AF', '7.1 mm', '#28 printed REX bore across flats (goBILDA REX = dia 8 round with 7 mm hex flats)'),
    ('REX_D', '8.1 mm', '#28 printed REX bore across corners'),
]
IP_BOLT_Z = (68.0, 84.0, 118.0)
MOTOR_PAT = ((8, 8), (8, -8), (-8, 8), (-8, -8), (0, 12), (0, -12))


def ip_holes(hand='R'):
    """#34: the right plate carries the intake motor (INT_MOTOR), the left one the transfer motor (TR_MOT)."""
    my, mz = ('INT_MOTOR_Y', 'INT_MOTOR_Z') if hand == 'R' else ('TR_MOT_Y', 'TR_MOT_Z')
    h = [('ROLLER_Y', 'ROLLER_Z', 'BRG_OD'), (my, mz, 'MOTOR_SHAFT_CLR_D'), ('TR_A_Y', 'TR_A_Z', 'BRG_OD'),
         ('STO_Y_F', 'STO_Z_T', '10 mm')]            # relief for the STO_Y_F standoff screw head
    h += [('IP_BOLT_Y', '%g mm' % z, 'M4_CLEAR_D') for z in IP_BOLT_Z]
    h += [('%s + %g mm' % (my, a), '%s + %g mm' % (mz, b), 'M4_CLEAR_D') for a, b in MOTOR_PAT]
    h += [('%g mm' % y, 'FT_BOLT_Z', 'M4_CLEAR_D') for y in (82.0, 100.0)]      # #39 front top plate flange (= covers.FT_BOLT_Y)
    return h


def build_intake_plate(design, hand='R'):
    um = design.unitsManager; root = design.rootComponent
    ev = lambda e: um.evaluateExpression(e, 'mm') * 10
    ef = root.features.extrudeFeatures
    NEWB = adsk.fusion.FeatureOperations.NewBodyFeatureOperation; JOINB = adsk.fusion.FeatureOperations.JoinFeatureOperation
    # #34: the lobe ahead of IP_LO_Y starts at IP_Z0F so balls sliding along the funnel pass under it
    for k, (r, op) in enumerate(((('IP_Y0', 'IP_LO_Y', 'IP_Z0', 'IP_Z1'), NEWB), (('IP_LO_Y - 1 mm', 'IP_Y1', 'IP_Z0F', 'IP_Z1'), JOINB),
                                 (('IP_TY0', 'IP_TY1', 'IP_TZ0', 'IP_TZ1'), JOINB))):
        sk = root.sketches.add(root.xYConstructionPlane); sk.name = ('Lobe', 'LobeFront', 'Tower')[k]
        _rect(sk, um, *r)
        ef.addSimple(sk.profiles.item(0), adsk.core.ValueInput.createByString('PLATE_T'), op)
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'Holes'
    for h in ip_holes(hand):
        _hole(sk, um, *h)
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ei = ef.createInput(profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('PLATE_T')),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    ef.add(ei)
    B = ev('WEB_BOSS')
    circ = [(ev(y), ev(z), ev(d) / 2 + (10 if d == 'BRG_OD' else B)) for y, z, d in ip_holes(hand)]
    my, mz = (ev('INT_MOTOR_Y'), ev('INT_MOTOR_Z')) if hand == 'R' else (ev('TR_MOT_Y'), ev('TR_MOT_Z'))
    keep = [(my - 22, my + 22, mz - 22, mz + 22),                       # YJ face stays solid
            (ev('IP_Y0'), ev('IP_Y0') + 16, ev('IP_Z0'), ev('IP_Z1'))]  # lap on the pod plate stays solid
    n = 0
    for r in (('IP_Y0', 'IP_LO_Y', 'IP_Z0', 'IP_TZ0'), ('IP_LO_Y', 'IP_Y1', 'IP_Z0F', 'IP_TZ0'), ('IP_TY0', 'IP_TY1', 'IP_Z1', 'IP_TZ1')):
        tris = pockets(tuple(ev(e) for e in r), circ, keep, ev('WEB_PITCH'), ev('WEB_RIB'), ev('WEB_FRAME'))
        _, k = cut_pockets(root, root.xYConstructionPlane, root.bRepBodies.item(0), tris, 'PLATE_T',
                           adsk.fusion.ExtentDirections.PositiveExtentDirection, 'WEB_FILLET')
        n += k or 0
    body = root.bRepBodies.item(0); body.name = '30-IntakePlate' + ('' if hand == 'R' else '-L')
    root.partNumber = '26123-30-01'
    root.description = 'Intake side plate (#28), 3.175 mm 6061, webbed: roller bearing + YJ 1150 face, 3 x M4 to the pod inside plate'
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    m = lib.materials.itemByName('Aluminum 6061') if lib else None
    if m:
        body.material = m
    return body, n


def build_vector_hub(design, hand):
    """02_Printed/30-VectorHub-LH / -RH: axis = local Y (like the Gecko STEP), centred. Core (PETG) with VEC_N_R
    slanted roller pockets + REX bore; rollers (TPU) are separate bodies in the same file, on dia 3 pin bores."""
    root = design.rootComponent; um = design.unitsManager
    ev = lambda e: um.evaluateExpression(e, 'cm')
    tb = adsk.fusion.TemporaryBRepManager.get()
    P = adsk.core.Point3D.create; V = adsk.core.Vector3D.create
    W = ev('VEC_W'); Rc = ev('VEC_CORE_D') / 2; rr = ev('VEC_ROLLER_D') / 2; L = ev('VEC_ROLLER_L'); R0 = ev('VEC_ROLLER_R')
    n = int(round(design.userParameters.itemByName('VEC_N_R').value))
    s = 1 if hand == 'LH' else -1
    core = tb.createCylinderOrCone(P(0, -W / 2, 0), Rc, P(0, W / 2, 0), Rc)
    # REX bore: hex prism across flats REX_AF
    af = ev('REX_AF'); c = af / math.sqrt(3) * 2 / 2
    hexb = None
    for k in range(3):
        a = math.radians(60 * k)
        bx = adsk.core.OrientedBoundingBox3D.create(P(0, 0, 0), V(math.cos(a), 0, math.sin(a)), V(0, 1, 0), 2 * c, W * 1.2, af)
        b = tb.createBox(bx)
        if hexb is None:
            hexb = b
        else:
            tb.booleanOperation(hexb, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)
    rd = ev('REX_D') / 2
    tb.booleanOperation(hexb, tb.createCylinderOrCone(P(0, -W, 0), rd, P(0, W, 0), rd), adsk.fusion.BooleanTypes.IntersectionBooleanType)
    tb.booleanOperation(core, hexb, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    rollers = []
    for k in range(n):
        a = 2 * math.pi * k / n
        rad = (math.cos(a), 0.0, math.sin(a)); tan = (-math.sin(a), 0.0, math.cos(a))
        ctr = [R0 * rad[i] for i in range(3)]
        ax = [(tan[i] + s * (0, 1, 0)[i]) / math.sqrt(2) for i in range(3)]
        pa = P(*[ctr[i] - ax[i] * L / 2 for i in range(3)]); pb = P(*[ctr[i] + ax[i] * L / 2 for i in range(3)])
        rollers.append(tb.createCylinderOrCone(pa, rr, pb, rr))
        # pocket: roller + 0.75 mm, 1 mm longer each end, opened radially outward
        qa = P(*[ctr[i] - ax[i] * (L / 2 + 0.1) for i in range(3)]); qb = P(*[ctr[i] + ax[i] * (L / 2 + 0.1) for i in range(3)])
        tb.booleanOperation(core, tb.createCylinderOrCone(qa, rr + 0.075, qb, rr + 0.075), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        out = adsk.core.OrientedBoundingBox3D.create(P(*[ctr[i] + rad[i] * 0.6 for i in range(3)]), V(*ax), V(*rad), L + 0.2, 1.2, 2 * rr + 0.15)
        tb.booleanOperation(core, tb.createBox(out), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        # pin bore dia 3 through core and roller
        ha = P(*[ctr[i] - ax[i] * (L / 2 + 0.45) for i in range(3)]); hb = P(*[ctr[i] + ax[i] * (L / 2 + 0.45) for i in range(3)])
        pin = tb.createCylinderOrCone(ha, 0.15, hb, 0.15)
        tb.booleanOperation(core, pin, adsk.fusion.BooleanTypes.DifferenceBooleanType)
        tb.booleanOperation(rollers[-1], pin, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    bf = root.features.baseFeatures.add(); bf.startEdit()
    cb = root.bRepBodies.add(core, bf); cb.name = '30-VectorHub-' + hand
    for k, r in enumerate(rollers):
        root.bRepBodies.add(r, bf).name = 'Roller%d-TPU' % (k + 1)
    bf.finishEdit()
    root.partNumber = '26123-30-02' + hand[0]
    root.description = 'Vectoring wheel %s (#28): PETG core dia VEC_CORE_D x VEC_W, %d TPU rollers dia VEC_ROLLER_D at 45 deg on 3 mm pins; rebuild with intake.build_vector_hub after changing VEC_*' % (hand, n)
    return root.bRepBodies.item(0)


def yj_face_y(app, robot, sku):
    """Gearbox mounting-face plane (local y) of a 5203 YJ: the largest planar face with normal +Y below the shaft tip."""
    nd = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(nd.products.itemByProductType('DesignProductType'))
    o = des.rootComponent.occurrences.addByInsert(vendor(app, sku, robot), adsk.core.Matrix3D.create(), True)
    best = (0, None)
    for b in bodies(o):
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType:
                ok, nrm = f.evaluator.getNormalAtPoint(f.pointOnFace)
                if nrm.y > 0.999 and f.area > best[0]:
                    best = (f.area, f.pointOnFace.y * 10)
    nd.close(False)
    return best[1]


def gecko_x(i):
    return '%g * SLOT_PITCH' % (i - 5)


def build_intake(app, des, robot, face_y, part=0):
    """part 0: plates, shaft, bearings, pulleys, motor, belt, spacers. part 1: Geckos + hubs. part 2: vectoring hubs."""
    root = des.rootComponent
    gb = lambda n: vendor(app, n, robot)
    RY, RZ = 'ROLLER_Y', 'ROLLER_Z'
    out = []

    def put(f, name, ex, ey, ez, ref, tx, ty=RY, tz=RZ, clock=None):
        out.append(place(root, f, name, ex, ey, ez, ref, tx, ty, tz, clock))
    if part == 0:
        ip = _sub(_sub(robot, '03_Sheet'), '30-IntakePlate', True)
        put(ip, 'IntakePlate-R', '+Y', '+Z', '+X', (0, 0, 0), 'IP_X_IN', '0 mm', '0 mm')
        put(ip, 'IntakePlate-L', '+Y', '+Z', '+X', (0, 0, 0), '-(IP_X_IN + PLATE_T)', '0 mm', '0 mm')
        put(gb('2106-4008-3360'), 'RollerShaft', '+Y', '-X', '+Z', (0, -164.0, 0), 'INT_BELT_X + PULLEY_W / 2')
        put(gb('1611-0514-4008'), 'RollerBrg-R', '+Y', '-X', '+Z', (0, 4.0, 0), 'IP_X_IN')
        put(gb('1611-0514-4008'), 'RollerBrg-L', '+Y', '+X', '-Z', (0, 4.0, 0), '-IP_X_IN')
        put(gb('1522-0010-0040'), 'RollerSpacer4', '+Y', '+X', '-Z', (0, 0, 0), 'IP_X_IN + BRG_L - BRG_FLANGE_T + 2 mm')
        put(gb('3414-4008-0024'), 'RollerPulley', '-X', '-Z', '-Y', (9.96, 21.38, 28.79), 'INT_BELT_X')
        put(gb('3414-4008-0024'), 'IntakeMotorPulley', '-X', '-Z', '-Y', (9.96, 21.38, 28.79), 'INT_BELT_X', 'INT_MOTOR_Y', 'INT_MOTOR_Z')
        put(gb('5203-2402-0005'), 'IntakeMotor', '+Z', '+X', '+Y', (-37.17, face_y, -11.08), 'IP_X_IN', 'INT_MOTOR_Y', 'INT_MOTOR_Z')
        put(gb('3412-0009-0340'), 'IntakeBelt', '+Y', '+Z', '+X', (0, 0, 0), 'INT_BELT_X', 'INT_MOTOR_Y', 'INT_MOTOR_Z',
            '-acos(INT_DY / BELT_CD_F)')
        for s, sg, ey, ez in ((1, '', '+X', '-Z'), (-1, '-', '-X', '+Z')):
            put(gb('1520-4012-0080'), 'RollerSpacer8-' + 'RL'[s < 0], '+Y', ey, ez, (0, 0, 0), '%s(3 * SLOT_PITCH + GECKO_W / 2 + 2 * VEC_W)' % sg)
            put(gb('2807-0811-0500'), 'RollerShim-' + 'RL'[s < 0], '+Y', ey, ez, (0, 0, 0), '%s(3 * SLOT_PITCH + GECKO_W / 2 + 2 * VEC_W + 8 mm)' % sg)
    elif part == 1:
        for i in range(2, 9):
            put(gb('3613-0014-0072'), 'Gecko%d' % i, '+Y', '+X', '-Z', (0, 0, 0), gecko_x(i))
            put(gb('1309-0016-4008'), 'GeckoHub%d' % i, '+Y', '+Z', '+X', (-3.93, 17.67, -6.38), gecko_x(i) + ' + 0.1 mm', clock='-15 deg')
    else:
        pr = _sub(robot, '02_Printed')
        lh = _sub(pr, '30-VectorHub-LH', True); rh = _sub(pr, '30-VectorHub-RH', True)
        for k in (0, 1):
            off = '3 * SLOT_PITCH + GECKO_W / 2 + VEC_W / 2 + %d * VEC_W' % k
            put(lh, 'VecL%d' % k, '+Y', '+X', '-Z', (0, 0, 0), '-(%s)' % off)
            put(rh, 'VecR%d' % k, '+Y', '+X', '-Z', (0, 0, 0), off)
    return out
