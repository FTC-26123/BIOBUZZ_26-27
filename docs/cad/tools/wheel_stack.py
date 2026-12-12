"""One drive-pod wheel stack (decisions #9-#13). Needs fusion_helpers loaded into the same globals.

corner(app, root, robot, side, end, wheel_sku) places, for side 'R'/'L' and end 'F'/'R':
outside bearing, 1 mm shim, 16 + 8 mm REX spacers, wheel, hub, 6 mm spacer, 0.5 mm shim, pulley,
4 mm spacer, inside bearing, 80 mm REX axle (decisions #13, #15). Positions are parameter expressions.
Vendor local frames are listed in docs/cad/memory.md.
"""
import math
import adsk.core, adsk.fusion


def _axle_angle(v):
    """Angle (deg) of a world vector about +X, measured from +Y toward +Z."""
    return math.degrees(math.atan2(v.z, v.y))


def wheel_hub_joints(app, root, robot, side, end, wheel_sku, clock):
    """Hub by place() clocked about the axle (REX bore is 6-fold; -15 deg fits on the right).
    The wheel is bolted to the hub, so it gets an as-built rigid joint to the hub, positioned from
    the verified relation: hub 14 mm boss in the wheel's 14 mm bore ring, 32 mm face on the wheel's
    nut-side face, hub 16 mm bolt pattern on the wheel's (+/-8, +/-8) holes."""
    s = 1 if side == 'R' else -1
    sg = '' if s == 1 else '-'
    WY = 'WHEEL_Y_F' if end == 'F' else 'WHEEL_Y_R'
    tag = end + side
    Vd = lambda n: vendor(app, n, robot)
    hub = place(root, Vd('1309-0016-4008'), 'Hub-' + tag, '+Y', '+Z' if s == 1 else '-Z', '+X' if s == 1 else '-X',
                (-3.93, 17.67, -4.38), '%s(WHEEL_X - WHEEL_CORE_T / 2 + HUB_BOSS_L)' % sg, WY, 'WHEEL_Z', clock)
    # wheel and hub in a common frame F (X = world +Y, Y = world +Z, Z = world +X; origin = wheel centre)
    if s == 1:
        wm = [1, 0, 0, 0,  0, 0, 1, 0,  0, -1, 0, 0,  0, 0, 0, 1]
        hm = [1, 0, 0, 0.393,  0, 1, 0, -1.767,  0, 0, 1, 0.038,  0, 0, 0, 1]
    else:
        wm = [1, 0, 0, 0,  0, 0, -1, 0,  0, 1, 0, 0,  0, 0, 0, 1]
        hm = [1, 0, 0, 0.393,  0, -1, 0, 1.767,  0, 0, -1, -0.038,  0, 0, 0, 1]
    W = adsk.core.Matrix3D.create(); W.setWithArray(wm)
    Hi = adsk.core.Matrix3D.create(); Hi.setWithArray(hm); Hi.invert()
    W.transformBy(Hi)                      # wheel in hub-local frame
    W.transformBy(hub.transform2)          # -> world
    w = root.occurrences.addByInsert(Vd(wheel_sku), W, True)
    w.isGroundToParent = False
    w = root.occurrences.item(root.occurrences.count - 1)
    w.transform2 = W
    ab = root.asBuiltJoints.createInput(w, hub, None)
    ab.setAsRigidJointMotion()
    j = root.asBuiltJoints.add(ab)
    j.name = 'Wheel-' + tag
    return hub, root.occurrences.item(root.occurrences.count - 1)


def check_corner(design, tag):
    """Roller X-pattern test (top roller axis must point at the robot centre in plan) and
    interference of the corner's non-wheel parts (wheel is too heavy for analyzeInterference)."""
    root = design.rootComponent
    side, end = tag[1], tag[0]
    sx = 1 if side == 'R' else -1; sy = 1 if end == 'F' else -1
    wj = [j for j in root.asBuiltJoints if j.name == 'Wheel-' + tag][0]
    wheel = wj.occurrenceOne if wj.occurrenceOne.component.name.startswith('3625') else wj.occurrenceTwo
    mw = wheel.transform2
    best = None
    for o in wheel.component.allOccurrences:      # roller pins, in wheel-local space
        if o.component.name != 'Pin':
            continue
        b = o.component.bRepBodies.item(0).createForAssemblyContext(o)
        f = max([f for f in b.faces if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType], key=lambda f: f.area)
        bb = b.boundingBox
        c = adsk.core.Point3D.create((bb.minPoint.x + bb.maxPoint.x) / 2, (bb.minPoint.y + bb.maxPoint.y) / 2, (bb.minPoint.z + bb.maxPoint.z) / 2)
        ax = f.geometry.axis.copy()
        c.transformBy(mw); ax.transformBy(mw)
        if best is None or c.z > best[0]:
            best = (c.z, ax)
    ax = best[1]
    want = sx * sy  # top roller axis parallel to (-sx, -sy): pointing at the robot centre
    x_ok = (ax.x * ax.y) * want > 0
    col = adsk.core.ObjectCollection.create()
    for o in root.occurrences:
        if o.component.name.startswith('3625'):
            continue
        j = [jj for jj in root.joints if jj.occurrenceOne == o or jj.occurrenceTwo == o]
        if j and j[0].name.endswith('-' + tag):
            col.add(o)
    res = design.analyzeInterference(design.createInterferenceInput(col))
    hits = sorted([(x.entityOne.parentComponent.name[:9] + '/' + x.entityTwo.parentComponent.name[:9], round(x.interferenceBody.volume * 1000, 3)) for x in res], key=lambda t: -t[1])
    return x_ok, [round(v, 3) for v in ax.asArray()], col.count, hits


def motor(app, root, robot, side, end):
    """YJ 312 on the inside plate's inboard face (slot centred), output shaft outboard, face holes
    (0, +/-12) vertical; 24T pulley on its shaft in the belt plane."""
    s = 1 if side == 'R' else -1
    sg = '' if s == 1 else '-'
    MY = 'MOTOR_Y_F' if end == 'F' else 'MOTOR_Y_R'
    tag = end + side
    Vd = lambda n: vendor(app, n, robot)
    m = place(root, Vd('5203-2402-0019'), 'Motor-' + tag, '+Z', '+X' if s == 1 else '-X', '+Y' if s == 1 else '-Y',
              (-37.175, 101.74, -11.075), '%s(POD_IN_X - PLATE_T)' % sg, MY, 'MOTOR_Z')
    # #15: flipped vs the axle pulley so the big flange faces the plate, away from the wheel
    p = place(root, Vd('3414-4008-0024'), 'MotorPulley-' + tag, '+X' if s == 1 else '-X', '-Z', '+Y' if s == 1 else '-Y',
              (9.96, 21.38, 28.79), '%sDRIVE_BELT_X' % sg, MY, 'MOTOR_Z')
    return m, p


def belt(app, root, robot, side, end):
    """Modelled 55T belt (decision #14): local X from the motor pulley to the wheel pulley."""
    sg = '' if side == 'R' else '-'
    MY = 'MOTOR_Y_F' if end == 'F' else 'MOTOR_Y_R'
    ex, ez = ('+Y', '+X') if end == 'F' else ('-Y', '-X')
    return place(root, vendor(app, '3412-0009-0275', robot), 'Belt-' + end + side, ex, '+Z', ez,
                 (0, 0, 0), '%sDRIVE_BELT_X' % sg, MY, 'MOTOR_Z')


def corner(app, root, robot, side, end, wheel_sku, clock=None):
    # hub REX clock that fits the axle: right -15 deg, left +15 deg (verified by interference)
    clock = clock or ('-15 deg' if side == 'R' else '15 deg')
    s = 1 if side == 'R' else -1
    sg = '' if s == 1 else '-'
    WY = 'WHEEL_Y_F' if end == 'F' else 'WHEEL_Y_R'
    tag = end + side
    inb = '-X' if s == 1 else '+X'      # inboard direction
    outb = '+X' if s == 1 else '-X'
    ez_in = '+Z' if s == 1 else '-Z'    # ez when local Y -> inboard and local X -> +Y
    ez_out = '-Z' if s == 1 else '+Z'   # ez when local Y -> outboard and local X -> +Y
    X = lambda e: '%s(%s)' % (sg, e)
    V = lambda n: vendor(app, n, robot)
    out = {}

    def put(sku, name, ex, ey, ez, ref, xe):
        out[name] = place(root, V(sku), name + '-' + tag, ex, ey, ez, ref, X(xe), WY, 'WHEEL_Z')

    # outside bearing: flange underside (local y 4.0) on the outside plate's inner face, body pointing outboard
    put('1611-0514-4008', 'BrgOut', '+Y', inb, ez_in, (0, 4.0, 0), 'POD_OUT_X')
    # REX parts with local y from 0 (outboard end) to L
    put('2807-0811-1000', 'ShimOut', '+Y', inb, ez_in, (0, 0, 0), 'POD_OUT_X - BRG_FLANGE_T')
    put('1520-4012-0160', 'Spacer16', '+Y', inb, ez_in, (0, 0, 0), 'POD_OUT_X - BRG_FLANGE_T - SHIM_T')
    put('1520-4012-0080', 'Spacer8', '+Y', inb, ez_in, (0, 0, 0), 'POD_OUT_X - BRG_FLANGE_T - SHIM_T - 16 mm')
    # wheel (nut side inboard) + hub (boss in the wheel's 14 mm bore), clocked onto the REX shaft
    out['Hub'], out['Wheel'] = wheel_hub_joints(app, root, robot, side, end, wheel_sku, clock)
    # 4 mm spacers are centred on local y = 0
    put('1522-0010-0060', 'SpacerHub', '+Y', inb, ez_in, (0, 0, 0),
        'WHEEL_X - WHEEL_CORE_T / 2 - HUB_T - HUB_SPACER_L / 2')
    put('2807-0811-0500', 'ShimHub', '+Y', inb, ez_in, (0, 0, 0),
        'WHEEL_X - WHEEL_CORE_T / 2 - HUB_T - HUB_SPACER_L')
    # pulley: axis local X, mid-width at the belt plane
    put('3414-4008-0024', 'Pulley', inb, '-Z', '-Y' if s == 1 else '+Y', (9.96, 21.38, 28.79), 'DRIVE_BELT_X')
    put('1522-0010-0040', 'SpacerIn', '+Y', inb, ez_in, (0, 0, 0),
        'DRIVE_BELT_X - PULLEY_W / 2 - IN_SPACER_L / 2')
    # (#15: no inboard shim; the 4 mm spacer bears on the bearing's inner race)
    # inside bearing: flange underside on the inside plate's outboard face, body pointing inboard
    put('1611-0514-4008', 'BrgIn', '+Y', outb, ez_out, (0, 4.0, 0), 'POD_IN_X')
    # axle (#24): 2106-4008-0720, e-clip end inboard, the clip (3.3-4.0 mm from the end) on the inside bearing's
    # inboard face; outboard end flush with the outside bearing's outer end
    put('2106-4008-0720', 'Axle', '+Y', outb, ez_out, (-43.35, 23.42, 6.97), 'POD_IN_X - BRG_L + BRG_FLANGE_T - 4 mm')
    return out
