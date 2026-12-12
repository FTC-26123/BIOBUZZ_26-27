"""Full-width intake (decision #34). Load: fusion_helpers, web, pod_plate, geom_check, fasteners, transfer_asm (for
_seat / _pulley_M), then this file.

Roller: 2106-4008-4320 (432 mm REX) at (ROLLER_Y 188, ROLLER_Z 92), carried by bearings in 03_Sheet/30-SidePlate (one
file used L / R) on the outer face of each front outside pod plate, and in the two intake plates. 7 Gecko 3613 on 1309
hubs at X 0, +/-GECKO_X1, +/-GECKO_X2, +/-GECKO_X3: every gap <= GECKO_GAP_MAX (ball chord at the Gecko bottom plane
minus 4 mm), the plate / belt zone at |X| 141.5..170.5 included. No vectoring wheels: the funnels (funnel.py) steer
balls inward. The intake motor moves with the roller (INT_DY 38, 68T belt); the transfer motor keeps its own position
(TR_MOT_*), so the plates are two files: 30-IntakePlate (right, intake motor) and 30-IntakePlate-L (transfer motor).
Side plate frame (pod_plate convention): x = world Y, y = world Z, thickness +z (-> world +X on the right).
"""
import math
import adsk.core, adsk.fusion

SHAFT_ECLIP_Y = -212.7      # 2106-4008-4320 STEP: axis local Y (+/-216), e-clip at y -212.7 .. -212.0
P24 = (9.96, 21.381, 28.792)


def gecko_xs(um):
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    a, b, c = E('GECKO_X1'), E('GECKO_X2'), E('GECKO_X3')
    return [-c, -b, -a, 0.0, a, b, c]


def guard_screw_yz(um):
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    r, a = E('GUARD_Q_R'), um.evaluateExpression('GUARD_Q_A1', 'rad')
    return E('WHEEL_Y_F') + r * math.cos(a), E('WHEEL_Z') + r * math.sin(a)


def sp_holes(um):
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    d = E('M4_CLEAR_D')
    gy, gz = guard_screw_yz(um)
    return [(E('ROLLER_Y'), E('ROLLER_Z'), E('BRG_OD')), (E('STO_Y_F'), E('STO_Z_T'), d), (gy, gz, d),
            (E('FUN_OBOLT_Y1'), E('FUN_OBOLT_Z'), d), (E('FUN_OBOLT_Y2'), E('FUN_OBOLT_Z'), d),
            (E('CV_BOLT_Y1'), E('CV_BOLT_Z'), d), (E('CV_BOLT_Y2'), E('CV_BOLT_Z'), d)]          # #35 front cover


def build_side_plate(design):
    root = design.rootComponent; um = design.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    P = adsk.core.Point3D.create
    ef = root.features.extrudeFeatures
    FO = adsk.fusion.FeatureOperations
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'Outline'
    _rect(sk, um, 'SP_Y0', 'SP_Y1', 'SP_Z0', 'SP_Z1')
    ef.addSimple(sk.profiles.item(0), adsk.core.ValueInput.createByString('PLATE_T'), FO.NewBodyFeatureOperation)
    H = sp_holes(um)
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'Holes'
    for y, z, d in H:
        sk.sketchCurves.sketchCircles.addByCenterRadius(P(y / 10, z / 10, 0), d / 20).isFixed = True
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        if p.profileLoops.count == 1:
            profs.add(p)
    ei = ef.createInput(profs, FO.CutFeatureOperation)
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('PLATE_T')),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    ef.add(ei)
    n = 0      # #39: solid (no webbing) - it is the side cover over the intake motor, belt and roller end
    # notch for the front cover lip (the lip runs out to the cover's side flange outside this plate)
    if E('SP_Z1') <= E('CV_Z1') - E('CV_T'):
        return _side_finish(root)
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'LipNotch'
    _rect(sk, um, 'CV_LIP_Y0 - 0.5 mm', 'SP_Y1 + 1 mm', 'CV_Z1 - CV_T - 0.5 mm', 'CV_Z1 + 0.5 mm')
    ei = ef.createInput(sk.profiles.item(0), FO.CutFeatureOperation)
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString('PLATE_T')),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    ef.add(ei)
    return _side_finish(root)


def _side_finish(root):
    n = 0
    body = root.bRepBodies.item(0); body.name = '30-SidePlate'
    root.partNumber = '26123-30-04'
    root.description = ('Intake side plate (#34), 3.175 mm 6061, webbed, used L / R: outer roller bearing; clamped by the '
                        'front standoff + guard screws on the outside pod plate; 2 funnel bolts')
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    m = lib.materials.itemByName('Aluminum 6061') if lib else None
    if m:
        body.material = m
    return body, n


OLD_ROLLER = (['RollerShaft', 'RollerPulley', 'IntakeMotorPulley', 'RollerSpacer8-R', 'RollerSpacer8-L', 'RollerShim-R',
               'RollerShim-L', 'VecL0', 'VecL1', 'VecR0', 'VecR1', 'Funnel-R', 'Funnel-L', 'IntakePlate-L']
              + ['Gecko%d' % i for i in range(2, 9)] + ['GeckoHub%d' % i for i in range(2, 9)]
              + ['FunScr%d-%s' % (i, s) for i in (1, 2) for s in 'RL'] + ['FunNut%d-%s' % (i, s) for i in (1, 2) for s in 'RL'])


def strip(root, limit=16):
    n = 0
    names = {j.name for j in list(root.joints) + list(root.asBuiltJoints)}
    for nm in OLD_ROLLER:
        if nm in names and n < limit:
            kill(root, nm); n += 1
    left = [nm for nm in OLD_ROLLER if nm in {j.name for j in list(root.joints) + list(root.asBuiltJoints)}]
    return n, left


def place_roller(app, des, robot):
    """Place side plates, left intake plate, shaft, side bearings, funnels, 7 Geckos (place()); seat hubs + pulleys."""
    root = des.rootComponent; um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    gb = lambda n: vendor(app, n, robot)
    have = {j.name for j in list(root.joints) + list(root.asBuiltJoints)}
    sheet = _sub(robot, '03_Sheet'); pr = _sub(robot, '02_Printed')
    out = []

    def put(f, name, ex, ey, ez, ref, tx, ty='ROLLER_Y', tz='ROLLER_Z', clock=None):
        if name not in have:
            place(root, f, name, ex, ey, ez, ref, tx, ty, tz, clock); out.append(name)
    sp = _sub(sheet, '30-SidePlate', True)
    put(sp, 'SidePlate-R', '+Y', '+Z', '+X', (0, 0, 0), 'SP_X', '0 mm', '0 mm')
    put(sp, 'SidePlate-L', '+Y', '+Z', '+X', (0, 0, 0), '-(SP_X + PLATE_T)', '0 mm', '0 mm')
    put(_sub(sheet, '30-IntakePlate-L', True), 'IntakePlate-L', '+Y', '+Z', '+X', (0, 0, 0), '-(IP_X_IN + PLATE_T)', '0 mm', '0 mm')
    brg = gb('1611-0514-4008')
    put(brg, 'SideBrg-R', '+Y', '-X', '+Z', (0, 4.0, 0), 'SP_X')
    put(brg, 'SideBrg-L', '+Y', '+X', '-Z', (0, 4.0, 0), '-SP_X')
    put(gb('2106-4008-4320'), 'RollerShaft', '+Y', '-X', '+Z', (0, SHAFT_ECLIP_Y, 0), 'SP_X - BRG_FLANGE_T')
    for s in 'RL':
        put(_sub(pr, '30-Funnel-' + s, True), 'Funnel-' + s, '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm')
    for i, x in enumerate(gecko_xs(um)):
        put(gb('3613-0014-0072'), 'Gecko%d' % (i + 1), '+Y', '+X', '-Z', (0, 0, 0), '%g mm' % x)
    return out


def seat(app, des, robot, only=None):
    """Hubs (1309, clamped to the Gecko) and the two 24T pulleys, clocked onto the REX shaft by an overlap scan."""
    root = des.rootComponent; um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    gb = lambda n: vendor(app, n, robot)
    occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    y, z = E('ROLLER_Y'), E('ROLLER_Z')
    out = []
    # hub frame from the old build: '+Y','+Z','+X' with ref (-3.93, 17.67, -6.38) at x + 0.1
    for i, x in enumerate(gecko_xs(um)):
        nm = 'GeckoHub%d' % (i + 1)
        if nm in occ or (only and nm not in only):
            continue
        X, Y, Z = (0, 1, 0), (0, 0, 1), (1, 0, 0)
        ref = (-3.93, 17.67, -6.38); tgt = (x + 0.1, y, z)
        o = [tgt[k] - (ref[0] * X[k] + ref[1] * Y[k] + ref[2] * Z[k]) for k in range(3)]
        M0 = _cs(o, X, Y, Z)
        out.append((nm,) + _seat(app, root, gb('1309-0016-4008'), nm, M0, (x / 10, y / 10, z / 10), occ['RollerShaft'], occ['Gecko%d' % (i + 1)]))
    for nm, x, host in (('RollerPulley', E('INT_BELT_X'), 'RollerShaft'),):
        if nm in occ or (only and nm not in only):
            continue
        out.append((nm,) + _seat(app, root, gb('3414-4008-0024'), nm, _pulley_M(P24, x, y, z), (x / 10, y / 10, z / 10), occ['RollerShaft'], occ[host]))
    nm = 'IntakeMotorPulley'
    if nm not in occ and not (only and nm not in only):
        x, my, mz = E('INT_BELT_X'), E('INT_MOTOR_Y'), E('INT_MOTOR_Z')
        out.append((nm,) + _seat(app, root, gb('3414-4008-0024'), nm, _pulley_M(P24, x, my, mz), (x / 10, my / 10, mz / 10), occ['IntakeMotor'], occ['IntakeMotor']))
    return out


def chassis_swaps(des):
    """10_Chassis screws that now also clamp the side plate: (old position mm, new sku, new head point, direction)."""
    um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    gy, gz = guard_screw_yz(um)
    xs = E('SP_X') + E('PLATE_T')
    out = []
    for s in (1, -1):
        out.append(((s * E('SP_X'), E('STO_Y_F'), E('STO_Z_T')), '2802-0004-0012', (s * xs, E('STO_Y_F'), E('STO_Z_T')), (-s, 0, 0)))
        out.append(((s * E('SP_X'), gy, gz), '2802-0004-0016', (s * xs, gy, gz), (-s, 0, 0)))
    return out
