"""U1 (decision #24): drive motors stand vertical against the inside plate, driving the 1:1 HTD5 belt through a goBILDA
2320-4008-0024 miter pair and a cross-shaft that runs in flanged bearings in both pod plates.
Needs fusion_helpers (place, vendor) in the same globals. All positions are parameter expressions.

Per corner (side 'R'/'L', end 'F'/'R'), 20_Drivetrain gets:
  LCh   goBILDA 1113-0001-0048 L-channel: leg A (2.5) under the YJ face, leg B bolted to the inside plate's inboard face
  Motor YJ 312 5203-2402-0019, axis vertical at (MOTOR_AX_X, MOTOR_Y_x), face at MOTOR_FACE_Z, output down
  GearA 2320 on the motor shaft, back face MITER_MD above the cross-shaft axis
  GearB 2320 on the cross-shaft, back face MITER_MD outboard of the motor axis, 3 x 1 mm shims to the inside bearing
  BrgInB / SpacerInB / PulleyB / Spacer8B / Spacer16aB / Spacer16bB / Shim05B / BrgOutB / ShaftB (2106-4008-0800, e-clip on the outside bearing)
Vendor frames: 2320 gear axis local Z, back (built-in shim) face z 0, tip z -14, axis at local (7.36, 4.665).
1113-0001-0048: leg A z 0..2.5 (pattern centred x 0, y 24), leg B x 21.5..24, z -45.5..2.5.
"""

import adsk.core, adsk.fusion

GEAR_REF = (7.36, 4.665, 0.0)
LCH_REF = (0.0, 24.0, 0.0)
YJ_REF = (-37.175, 101.74, -11.075)


def motor_unit(app, root, robot, side, end, clock_a=None, clock_b=None, parts=None):
    s = 1 if side == 'R' else -1
    sg = '' if s == 1 else '-'
    MY = 'MOTOR_Y_F' if end == 'F' else 'MOTOR_Y_R'
    tag = end + side
    X = lambda e: '%s(%s)' % (sg, e)
    Vd = lambda n: vendor(app, n, robot)
    inb = '-X' if s == 1 else '+X'
    outb = '+X' if s == 1 else '-X'
    ez_in = '+Z' if s == 1 else '-Z'
    ez_out = '-Z' if s == 1 else '+Z'
    out = {}

    def put(sku, name, ex, ey, ez, ref, xe, ye=MY, ze='MOTOR_Z', clock=None):
        if parts and name not in parts:
            return
        out[name] = place(root, Vd(sku), name + '-' + tag, ex, ey, ez, ref, X(xe), ye, ze, clock)

    # L-channel: local x -> outboard, local z -> down (leg B rises beside the motor)
    put('1113-0001-0048', 'LCh', outb, '-Y' if s == 1 else '+Y', '-Z', LCH_REF, 'MOTOR_AX_X', ze='MOTOR_FACE_Z')
    # YJ: output (local +Y) down, face holes (local X, +/-12) along world Y
    put('5203-2402-0019', 'Motor', '+Y', '-Z', '-X', YJ_REF, 'MOTOR_AX_X', ze='MOTOR_FACE_Z')
    # gear A: tip down
    put('2320-4008-0024', 'GearA', '+X', '+Y', '+Z', GEAR_REF, 'MOTOR_AX_X', ze='MOTOR_Z + MITER_MD', clock=clock_a)
    # gear B: tip inboard (local z -> outboard)
    put('2320-4008-0024', 'GearB', '+Y', '+Z' if s == 1 else '-Z', outb, GEAR_REF, 'MOTOR_AX_X + MITER_MD', clock=clock_b)
    for k in range(3):   # 3 x 1 mm shims, gear B back face -> inside bearing inner race (0.175 end play)
        put('2807-0811-1000', 'ShimG%d' % (k + 1), '+Y', outb, ez_out, (0, 0, 0), 'MOTOR_AX_X + MITER_MD + %d mm' % k)
    put('1611-0514-4008', 'BrgInB', '+Y', outb, ez_out, (0, 4.0, 0), 'POD_IN_X')
    put('1522-0010-0040', 'SpacerInB', '+Y', inb, ez_in, (0, 0, 0), 'DRIVE_BELT_X - PULLEY_W / 2 - IN_SPACER_L / 2')
    put('3414-4008-0024', 'PulleyB', inb, '-Z', '-Y' if s == 1 else '+Y', (9.96, 21.38, 28.79), 'DRIVE_BELT_X')
    put('1520-4012-0080', 'Spacer8B', '+Y', inb, ez_in, (0, 0, 0), 'DRIVE_BELT_X + PULLEY_W / 2 + 8 mm')
    put('1520-4012-0160', 'Spacer16aB', '+Y', inb, ez_in, (0, 0, 0), 'DRIVE_BELT_X + PULLEY_W / 2 + 24 mm')
    put('1520-4012-0160', 'Spacer16bB', '+Y', inb, ez_in, (0, 0, 0), 'DRIVE_BELT_X + PULLEY_W / 2 + 40 mm')
    put('2807-0811-0500', 'Shim05B', '+Y', inb, ez_in, (0, 0, 0), 'POD_OUT_X - BRG_FLANGE_T - SHIM_T')
    put('1611-0514-4008', 'BrgOutB', '+Y', inb, ez_in, (0, 4.0, 0), 'POD_OUT_X')
    # 2106 shafts ship with an e-clip 3.3-4.0 mm from one end: it bears on the outside bearing's inner race
    put('2106-4008-0800', 'ShaftB', '+Y', inb, ez_in, (-43.35, 23.42, 6.97), 'POD_OUT_X - BRG_FLANGE_T + 3.3 mm')
    return out


B_GROUP = ('ShaftB', 'GearB', 'PulleyB', 'Spacer8B', 'Spacer16aB', 'Spacer16bB', 'SpacerInB', 'BrgInB', 'BrgOutB')


def _rot(ang, axis, pt):
    import math
    R = adsk.core.Matrix3D.create()
    R.setToRotation(math.radians(ang), adsk.core.Vector3D.create(*axis), adsk.core.Point3D.create(*pt))
    return R


def _rot_bodies(bs, R):
    tb = adsk.fusion.TemporaryBRepManager.get()
    out = []
    for b in bs:
        x = tb.copy(b); tb.transform(x, R); out.append(x)
    return out


def seat_search(app, design, tag):
    """Gear A clock on the YJ shaft, gear B clock on the cross-shaft, then the cross-shaft group's extra turn that
    meshes the teeth (REX is 6-fold, a 2320 has 24 teeth). Needs geom_check. Returns (a, b, e, overlaps)."""
    root = design.rootComponent
    P = lambda n: design.userParameters.itemByName(n).value
    s = 1 if tag[1] == 'R' else -1
    my = P('MOTOR_Y_F' if tag[0] == 'F' else 'MOTOR_Y_R'); mz = P('MOTOR_Z'); ax = s * P('MOTOR_AX_X')
    J = {j.name: j.occurrenceOne for j in root.joints}
    ga = world_bodies(J['GearA-' + tag]); gb = world_bodies(J['GearB-' + tag])
    mot = [b for b in world_bodies(J['Motor-' + tag]) if b.boundingBox.minPoint.z * 10 < mz * 10 + 30]
    sh = world_bodies(J['ShaftB-' + tag])
    RA = lambda a: _rot(a, (0, 0, 1), (ax, my, 0))
    RB = lambda a: _rot(a, (1, 0, 0), (0, my, mz))
    fa = lambda a: overlap(_rot_bodies(ga, RA(a)), mot)[0]
    fb = lambda a: overlap(_rot_bodies(gb, RB(a)), sh)[0]

    def best(f):
        c = min(range(0, 60, 3), key=f)
        return min([c + d / 2 for d in range(-6, 7)], key=f)
    a = best(fa); b = best(fb)
    A = _rot_bodies(ga, RA(a))
    fm = lambda e: overlap(A, _rot_bodies(gb, RB(b + e)))[0]
    e = min([x / 2 for x in range(0, 30)], key=fm)
    return a, b, e, (round(fa(a), 3), round(fb(b), 3), round(fm(e), 3))


def apply_seat(design, tag, a, b, e):
    """Turn gear A by a about the motor axis (as-built to the motor); turn the cross-shaft group by e (gear B by b + e)
    about the cross-shaft axis, each part as-built rigid to the motor (a real shaft is free to turn)."""
    root = design.rootComponent
    P = lambda n: design.userParameters.itemByName(n).value
    s = 1 if tag[1] == 'R' else -1
    my = P('MOTOR_Y_F' if tag[0] == 'F' else 'MOTOR_Y_R'); mz = P('MOTOR_Z'); ax = s * P('MOTOR_AX_X')
    J = {j.name: j for j in root.joints}
    motor = J['Motor-' + tag].occurrenceOne
    jobs = [('GearA', _rot(a, (0, 0, 1), (ax, my, 0)))]
    jobs += [(n, _rot(b + e if n == 'GearB' else e, (1, 0, 0), (0, my, mz))) for n in B_GROUP]
    for n, R in jobs:
        j = J[n + '-' + tag]
        o = j.occurrenceOne
        M = o.transform2.copy(); M.transformBy(R)
        dfile = o.component.parentDesign.parentDocument.dataFile if o.isReferencedComponent else None
        dfile = dfile or o.component.parentDesign.parentDocument.dataFile
        jo = [x for x in root.jointOrigins if x.name == 'JO_' + n + '-' + tag]
        o.deleteMe()                 # also removes its joint
        for x in jo:
            x.deleteMe()
        # fresh insert at the turned pose (setting transform2 on a formerly jointed occurrence does not hold)
        o = root.occurrences.addByInsert(dfile, M, True)
        o.isGroundToParent = False
        o = root.occurrences.item(root.occurrences.count - 1)
        o.transform2 = M
        motor = [x for x in root.joints if x.name == 'Motor-' + tag][0].occurrenceOne
        ab = root.asBuiltJoints.createInput(o, motor, None)
        ab.setAsRigidJointMotion()
        nj = root.asBuiltJoints.add(ab); nj.name = n + '-' + tag
    return len(jobs)


def belt_u1(app, root, robot, side, end):
    """Front 68T 3412-0009-0340 / rear 55T 3412-0009-0275 from the cross-shaft pulley to the wheel pulley, tilted by
    BELT_ANG_x about the belt-plane normal (the cross-shaft sits MOTOR_Z - WHEEL_Z above the axle)."""
    sg = '' if side == 'R' else '-'
    MY = 'MOTOR_Y_F' if end == 'F' else 'MOTOR_Y_R'
    sku = '3412-0009-0340' if end == 'F' else '3412-0009-0275'
    ex, ez = ('+Y', '+X') if end == 'F' else ('-Y', '-X')
    ang = 'BELT_ANG_F' if end == 'F' else '-BELT_ANG_R'   # clock is about ez (-X at the rear): sign flips
    return place(root, vendor(app, sku, robot), 'Belt-' + end + side, ex, '+Z', ez,
                 (0, 0, 0), '%sDRIVE_BELT_X' % sg, MY, 'MOTOR_Z', ang)


def fastener_list(design):
    """(sku, host, kind, point, dir, name) for fasteners.place_batch: 6 x 2802-0004-0008 YJ face screws through leg A
    (heads under leg A), 4 x 2802-0004-0012 + 2812 nylock per L-channel (heads on leg B, nuts on the inside plate's
    outboard face; the 1 mm rule #21 exception: nothing moves near those nuts, see Checkpoint C)."""
    P = lambda n: design.userParameters.itemByName(n).value * 10
    ax, fz, xin = P('MOTOR_AX_X'), P('MOTOR_FACE_Z'), P('POD_IN_X')
    legb = ax + P('LCH_OFF') - P('CH_WALL')
    out = []
    for side, s in (('R', 1), ('L', -1)):
        for end, myn in (('F', 'MOTOR_Y_F'), ('R', 'MOTOR_Y_R')):
            my = P(myn); tag = end + side
            pts = [(8, 8), (8, -8), (-8, 8), (-8, -8), (0, 12), (0, -12)]
            for i, (dx, dy) in enumerate(pts):
                out.append(('2802-0004-0008', 'Motor-' + tag, 'S', (s * (ax + dx), my + dy, fz - 2.5), (0, 0, 1),
                            'MotScr%d-%s' % (i + 1, tag)))
            for i, (dy, dz) in enumerate(((-16, 5.5), (16, 5.5), (-8, 37.5), (8, 37.5))):
                out.append(('2802-0004-0012', 'LCh-' + tag, 'S', (s * legb, my + dy, fz + dz), (s, 0, 0), 'LchScr%d-%s' % (i + 1, tag)))
                out.append(('2812-0004-0007', 'LCh-' + tag, 'N', (s * xin, my + dy, fz + dz), (s, 0, 0), 'LchNut%d-%s' % (i + 1, tag)))
    return out
