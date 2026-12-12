"""40_Transfer v2 assembly (decision #38). Load: fusion_helpers, geom_check, fasteners, transfer, transfer_asm (for _seat,
_pulley_M, _cs), transfer2, then this file. Stages: strip -> stage1 (walls, splices, frame, bearings, shafts) -> stage2
(hubs, pulleys, clocked onto the REX shafts) -> stage3 (belts) -> fastener_items."""
import math
import adsk.core, adsk.fusion

KEEP = ('TransferMotor', 'MotorPulley', 'BrgA-T', 'TowerSpacer6', 'TowerShim', 'BrktDeck1-R', 'BrktDeck1-L', 'BrktDeck2-R', 'BrktDeck2-L')
KEEP_PREFIX = ('LegScr1-', 'LegScr2-', 'LegScr3-', 'LegScr4-', 'LegNut1-', 'LegNut2-', 'LegNut3-', 'LegNut4-')
SH_AX = (-43.354, 6.967)        # 2106 STEP: axis local Y at (x, z); y from 23.419 (e-clip end) to 23.419 + L


def strip(root, limit=40):
    n = 0
    for j in list(root.joints) + list(root.asBuiltJoints):
        try:
            nm = j.name
        except Exception:
            continue
        if nm in KEEP or nm.startswith(KEEP_PREFIX):
            continue
        if n >= limit:
            break
        kill(root, nm); n += 1
    left = [j.name for j in list(root.joints) + list(root.asBuiltJoints) if not (j.name in KEEP or j.name.startswith(KEEP_PREFIX))]
    return n, left


def occ_map(root):
    return {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}


def stage1(app, des, robot):
    root = des.rootComponent
    gb = lambda n: vendor(app, n, robot)
    have = set(occ_map(root))
    sheet = _sub(robot, '03_Sheet'); pr = _sub(robot, '02_Printed')
    XW = 'CH_INNER / 2 + PLATE_T'
    out = []

    def put(f, name, ex, ey, ez, ref, tx, ty, tz):
        if name not in have:
            place(root, f, name, ex, ey, ez, ref, tx, ty, tz); out.append(name)
    for part in 'FR':
        w = _sub(sheet, '40-ChannelWall-' + part, True)
        put(w, 'Wall%s-R' % part, '+Y', '+Z', '+X', (0, 0, 0), 'CH_INNER / 2', '0 mm', '0 mm')
        put(w, 'Wall%s-L' % part, '+Y', '+Z', '+X', (0, 0, 0), '-(%s)' % XW, '0 mm', '0 mm')
    spl = _sub(sheet, '40-WallSplice', True)
    put(spl, 'WallSplice-R', '+Y', '+Z', '+X', (0, 0, 0), XW, '0 mm', '0 mm')
    put(spl, 'WallSplice-L', '+Y', '+Z', '+X', (0, 0, 0), '-(%s + PLATE_T)' % XW, '0 mm', '0 mm')
    put(_sub(pr, '40-InclineFrame', True), 'InclineFrame', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm')
    brg = gb('1611-0514-4008')
    for s in ('S1', 'S2', 'S3'):
        ty, tz = 'TR_%s_Y' % s, 'TR_%s_Z' % s
        put(brg, 'Brg%s-R' % s, '+Y', '+X', '-Z', (0, 4.0, 0), XW, ty, tz)
        put(brg, 'Brg%s-L' % s, '+Y', '-X', '+Z', (0, 4.0, 0), '-(%s)' % XW, ty, tz)
    put(brg, 'BrgD-L', '+Y', '-X', '+Z', (0, 4.0, 0), '-(%s)' % XW, 'TR_A_Y', 'TR_A_Z')
    for s, sku, L, xl in (('S1', '2106-4008-1120', 112.0, '-(TR_BP1 + PULLEY_W / 2)'), ('S2', '2106-4008-1440', 144.0, '-(TR_BP3 + PULLEY_W / 2)'),
                          ('S3', '2106-4008-1440', 144.0, '-(TR_BP3 + PULLEY_W / 2)')):
        put(gb(sku), 'Shaft' + s, '+Y', '-X', '+Z', (SH_AX[0], 23.419 + L, SH_AX[1]), xl, 'TR_%s_Y' % s, 'TR_%s_Z' % s)
    # drive shaft (left only): e-clip against the inside face of the left wall bearing flange, out to the motor plane
    put(gb('2106-4008-1440'), 'ShaftD', '+Y', '-X', '+Z', (SH_AX[0], 27.42, SH_AX[1]), '-(CH_INNER / 2 - BRG_FLANGE_T + 0.17 mm)', 'TR_A_Y', 'TR_A_Z')
    return out


def stage2(app, des, robot, only=None):
    root = des.rootComponent; um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    gb = lambda n: vendor(app, n, robot)
    occ = occ_map(root)
    out = []
    pr = _sub(robot, '02_Printed')
    hubL = _sub(pr, '40-TubingHub-L', True); hubS = _sub(pr, '40-TubingHub', True)
    jobs = []
    for s, hub in (('S1', hubL), ('S2', hubL), ('S3', hubS)):
        for k, x in enumerate(HUBS[s]):
            jobs.append(('Hub%s_%d' % (s, k + 1), s, s, hub, x, 'hub'))
    for nm, s, xp in (('PulD1', 'D', 'TR_BP1'), ('PulD2', 'D', 'TR_BP2'), ('PulDM', 'D', 'INT_BELT_X'), ('PulS1', 'S1', 'TR_BP1'),
                      ('PulS3a', 'S3', 'TR_BP2'), ('PulS3b', 'S3', 'TR_BP3'), ('PulS2', 'S2', 'TR_BP3')):
        jobs.append((nm, s, 'A' if s == 'D' else s, gb('3414-4008-0024'), -E(xp), 'pulley'))
    for nm, s, key, f, x, kind in jobs:
        if nm in occ or (only and nm not in only):
            continue
        y, z = E('TR_%s_Y' % key), E('TR_%s_Z' % key)
        M0 = _cs((x, y, z), (0, 1, 0), (1, 0, 0), (0, 0, -1)) if kind == 'hub' else _pulley_M(P24, x, y, z)
        out.append((nm,) + _seat(app, root, f, nm, M0, (x / 10, y / 10, z / 10), occ['Shaft' + s], occ['Shaft' + s], step=2.0))
    return out


def stage3(app, des, robot):
    root = des.rootComponent; um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    gb = lambda n: vendor(app, n, robot)
    occ = occ_map(root)
    Pk = lambda k: (E('TR_%s_Y' % k), E('TR_%s_Z' % k))
    out = []
    for name, sku, x, p1, p2, host in (('MotorBelt', '3412-0009-0215', -E('INT_BELT_X'), (E('TR_MOT_Y'), E('TR_MOT_Z')), Pk('A'), 'MotorPulley'),
                                       ('BeltD1', '3412-0009-0245', -E('TR_BP1'), Pk('A'), Pk('S1'), 'PulD1'),
                                       ('BeltD3', '3412-0009-0295', -E('TR_BP2'), Pk('A'), Pk('S3'), 'PulD2'),
                                       ('Belt23', '3412-0009-0245', -E('TR_BP3'), Pk('S2'), Pk('S3'), 'PulS2')):
        if name in occ:
            continue
        d = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        ux = (0.0, (p2[0] - p1[0]) / d, (p2[1] - p1[1]) / d); uz = (1.0, 0.0, 0.0)
        uy = (uz[1] * ux[2] - uz[2] * ux[1], uz[2] * ux[0] - uz[0] * ux[2], uz[0] * ux[1] - uz[1] * ux[0])
        place_matrix(root, gb(sku), name, _cs((x, p1[0], p1[1]), ux, uy, uz), occ[host])
        out.append((name, round(d, 2)))
    return out


def fastener_items2(des):
    um = des.unitsManager
    E = lambda e: um.evaluateExpression(e, 'mm') * 10
    T = E('PLATE_T'); xw = E('CH_INNER') / 2 + T; xi = E('CH_INNER') / 2
    hw, rail = E('FRAME_HW'), E('FRAME_RAIL')
    split = E('TR_SPLIT')
    out = []
    for side, s in (('R', 1), ('L', -1)):
        inb, outb = (-s, 0, 0), (s, 0, 0)
        for i, (y, z) in enumerate(lugs(um)):
            host = 'WallF-' + side if y >= split else 'WallR-' + side
            out.append(('2802-0004-0018', host, 'S', (s * xw, y, z), inb, 'LugScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'InclineFrame', 'N', (s * (hw - rail), y, z), inb, 'LugNut%d-%s' % (i + 1, side)))
        for i, (dy, z) in enumerate([(sy * 10, z) for sy in (1, -1) for z in SPLICE_Z]):
            host = 'WallF-' + side if dy > 0 else 'WallR-' + side
            out.append(('2802-0004-0010', host, 'S', (s * xi, split + dy, z), outb, 'WsScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'WallSplice-' + side, 'N', (s * (xw + T), split + dy, z), outb, 'WsNut%d-%s' % (i + 1, side)))
    return out


def place_items2(app, des, robot, items):
    root = des.rootComponent
    occ = occ_map(root); n = 0
    for sku, host, kind, Pt, d, name in items:
        if name in occ:
            continue
        M = screw_matrix(Pt, d) if kind == 'S' else nut_matrix(Pt, d)
        place_matrix(root, vendor(app, sku, robot), name, M, occ[host]); n += 1
    return n
