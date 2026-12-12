"""Transfer v2 (decision #38): solid back plate + tubing on the front side.

The ball leaves the roller, rides a solid PETG back plate (02_Printed/40-InclineFrame) up a 24 deg incline that curves
(radius TR_RS) into a vertical wall at Y TR_WALL_Y, right under the turret bore, and is pushed the whole way by three
tubing shafts on the open (front / upper) side, so it can never roll back between stages:
    S1 (TR_S1)  just behind the roller, long fingers (FINGER_LEN2), hubs at X +/-31.75
    S2 (TR_S2)  mid incline, long fingers, hubs at 0 and +/-18.75
    S3 (TR_S3)  in front of the vertical part, short fingers (FINGER_LEN), hubs at +/-31.75
Fingers of neighbouring shafts sit in different X bands, so their sweeps may overlap in Y/Z.
Drive (one motor, the transfer YJ 1150 at TR_MOT): 16T -> 24T (43T belt) to the drive shaft TR_D (no fingers, left side
only, bearings in the left wall and the left intake-plate tower = TR_A hole); 24T:24T belts D-S1 (49T), D-S3 (59T),
S2-S3 (49T) in planes X -TR_BP1 / -TR_BP2 / -TR_BP3 on the left. Centre distances are goBILDA belt sizes.
Walls: 03_Sheet/40-ChannelWall-F / -R (one pair of files used L and R), split at Y TR_SPLIT, joined by 40-WallSplice.
Load: fusion_helpers, web, transfer (for _poly / _circles / _ext / pockets), then this file.
"""
import math
import adsk.core, adsk.fusion

VARS = [
    ('INCLINE_DEG', '24 deg', '#38 incline (was 33): the curve reaches the vertical wall under the bore at Z 150'),
    ('TR_RS', '60 mm', '#38 back-plate arc radius (incline -> vertical)'),
    ('TR_WALL_Y', '-99 mm', '#38 vertical back surface (ball centre on the turret axis Y -63.5)'),
    ('TR_SPLIT', '30 mm', '#38 channel wall split (front / rear part, each <= 256)'),
    ('TR_S1_Y', '128 mm', '#38 tubing shaft 1'), ('TR_S1_Z', '123 mm', '#38 tubing shaft 1'),
    ('TR_S2_Y', '55 mm', '#38 tubing shaft 2'), ('TR_S2_Z', '156 mm', '#38 tubing shaft 2'),
    ('TR_S3_Y', '-3.14 mm', '#38 tubing shaft 3 (exactly 87.5 from D: 59T, 62.5 from S2: 49T)'), ('TR_S3_Z', '178.93 mm', '#38 tubing shaft 3'),
    ('TR_A_Y', '83.5 mm', '#38 drive shaft (left only; tower bearing = TR_A)'), ('TR_A_Z', '166.7 mm', '#38 drive shaft'),
    ('TR_BP1', 'CH_INNER / 2 + PLATE_T + BRG_FLANGE_T + 0.5 mm + PULLEY_W / 2', '#38 belt plane D-S1 (left)'),
    ('TR_BP2', 'TR_BP1 + PULLEY_W + 2.1 mm', '#38 belt plane D-S3'),
    ('TR_BP3', 'TR_BP2 + PULLEY_W + 2.1 mm', '#38 belt plane S2-S3'),
    ('FINGER_LEN2', '35 mm', '#38 long tubing fingers (S1, S2)'),
    ('WALL_Y_F', '147 mm', '#38 channel wall front edge (S1 bearing ring)'),
    ('WALL_Y_R', '-119 mm', '#38 channel wall rear edge (behind the vertical back plate rail)'),
    ('WALL_Z_BOT', '10 mm', '#29 channel wall lowest edge'),
    ('WALL_Z_TOP', '215 mm', '#29 channel wall top'),
    ('WALL_DROP', '16 mm', '#29 wall bottom edge / frame rail depth below the floor surface'),
]
HUBS = {'S1': (19.75, -19.75), 'S2': (0.0, 32.0, -32.0), 'S3': (19.75, -19.75)}   # fingers must meet the ball near its middle
BELTS = [('D', 'S1', 49, 'TR_BP1'), ('D', 'S3', 59, 'TR_BP2'), ('S2', 'S3', 49, 'TR_BP3')]
FRAME_Y_F = 134.0
FUN_CLEAR_Z = 57.0       # wall bottom ahead of the funnel tips (funnel top 52)


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def geom(um):
    E = _E(um)
    t = math.tan(um.evaluateExpression('INCLINE_DEG', 'rad'))
    a = math.atan(t); s, c = math.sin(a), math.cos(a)
    Rs, Wy = E('TR_RS'), E('TR_WALL_Y')
    C = E('INC_Z0') + E('INC_Y0') * t
    Yc = Wy + Rs; Zc = C - t * Yc + math.sqrt(1 + t * t) * Rs
    return dict(t=t, s=s, c=c, Rs=Rs, Wy=Wy, Yc=Yc, Zc=Zc, zf=lambda y: E('INC_Z0') + (E('INC_Y0') - y) * t)


def surface(um, d=0.0, y_front=FRAME_Y_F, z_top=None, n_arc=16):
    """Back-plate surface offset d mm behind (into the plate), front -> top. [(y, z)]"""
    E = _E(um); G = geom(um)
    z_top = E('WALL_Z_TOP') if z_top is None else z_top
    s, c, Rs, Yc, Zc = G['s'], G['c'], G['Rs'], G['Yc'], G['Zc']
    off = d / c
    pts = [(y_front, G['zf'](y_front) - off)]
    a0 = math.atan2(-c, -s); a1 = -math.pi
    for k in range(n_arc + 1):
        a = a0 + (a1 - a0) * k / n_arc
        pts.append((Yc + (Rs + d) * math.cos(a), Zc + (Rs + d) * math.sin(a)))
    pts.append((G['Wy'] - d, z_top))
    return pts


def _interp(poly, y):
    for (ya, za), (yb, zb) in zip(poly, poly[1:]):
        if min(ya, yb) <= y <= max(ya, yb) and ya != yb:
            return za + (y - ya) / (yb - ya) * (zb - za)
    return None


def wall_outline(um, part):
    """Plate-local (y = world Y, z = world Z) outline of the front ('F') or rear ('R') wall part."""
    E = _E(um); G = geom(um)
    dr = E('WALL_DROP'); split = E('TR_SPLIT'); yf, yr = E('WALL_Y_F'), E('WALL_Y_R'); zb, zt = E('WALL_Z_BOT'), E('WALL_Z_TOP')
    low = surface(um, dr, y_front=yf + 1, z_top=zt)[:-1]          # incline + arc (front -> back), no vertical
    low = [(y, max(zb, z)) for y, z in low]
    top = [(yr, zt), (40.0, zt), (105.0, 196.0), (111.0, 172.0), (yf, 172.0)]
    if part == 'F':
        lo = [(split, _interp(low, split))] + sorted([p for p in low if split < p[0] < yf], key=lambda p: p[0]) + [(yf, _interp(low, yf))]
        lo = [(y, max(z, FUN_CLEAR_Z) if y > 126 else z) for y, z in lo]
        if lo[-1][0] > 126:
            lo.insert(next(k for k, p in enumerate(lo) if p[0] > 126), (126.0, _interp(low, 126.0)))
            lo.insert(next(k for k, p in enumerate(lo) if p[0] > 126), (126.0, FUN_CLEAR_Z))
        tops = sorted([p for p in top if split < p[0] < yf], key=lambda p: -p[0])
        return [(yf, _interp(top, yf))] + tops + [(split, _interp(top, split))] + lo
    lo = sorted([p for p in low if p[0] < split], key=lambda p: -p[0])        # split -> back, down the incline, arc
    yv = G['Wy'] - dr
    return [(split, zt), (yr, zt), (yr, G['Zc'])] + sorted([p for p in low if p[0] < split], key=lambda p: p[0]) + [(split, _interp(low, split))]


def holes(um, part):
    E = _E(um)
    d = E('M4_CLEAR_D'); split = E('TR_SPLIT'); dr = E('WALL_DROP')
    h = []
    for nm in ('S1', 'S2', 'S3', 'A'):
        y, z = E('TR_%s_Y' % nm), E('TR_%s_Z' % nm)
        h.append((y, z, E('BRG_OD')))
    h += [(y, z, d) for y, z in lugs(um)]
    zl = E('DECK_Z') - E('PLATE_T') - E('WB_HOLE')
    for yb in (-32.4, -94.6):
        h += [(yb - 8, zl, d), (yb + 8, zl, d)]
    h += [(split + sy * 10, z, d) for sy in (1, -1) for z in SPLICE_Z]
    keep = (lambda y: y >= split) if part == 'F' else (lambda y: y <= split)
    return [p for p in h if keep(p[0])]


SPLICE_Z = (110.0, 150.0)


def lugs(um):
    """Frame-to-wall bolts, 2/3 of WALL_DROP behind the plate surface: two on the incline, one on the vertical part."""
    E = _E(um); G = geom(um)
    dr = E('WALL_DROP') * 2 / 3
    out = [(y, G['zf'](y) - dr / G['c']) for y in (100.0, -20.0)]
    out.append((G['Wy'] - dr, 190.0))
    return out


def build_wall(design, part):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    out = wall_outline(um, part)
    sk = _poly(root, root.xYConstructionPlane, [P(y / 10, z / 10, 0) for y, z in out], 'Outline')
    _ext(root, sk, '0 mm', 'PLATE_T', NEWB)
    H = holes(um, part)
    sk = _circles(root, root.xYConstructionPlane, [(P(y / 10, z / 10, 0), dd / 20) for y, z, dd in H], 'Holes')
    _ext(root, sk, '-1 mm', 'PLATE_T + 1 mm', CUTB)
    B = E('WEB_BOSS')
    circ = [(y, z, dd / 2 + (10 if dd > 10 else B)) for y, z, dd in H]
    ys = [p[0] for p in out]; zs = [p[1] for p in out]
    tris = pockets((min(ys), max(ys), min(zs), max(zs)), circ, [], E('WEB_PITCH'), E('WEB_RIB'), E('WEB_FRAME'))
    F = E('WEB_FRAME')
    tris = [t for t in tris if all(_inside_poly(out, v, F) for v in t)]
    _, n = cut_pockets(root, root.xYConstructionPlane, root.bRepBodies.item(0), tris, 'PLATE_T',
                       adsk.fusion.ExtentDirections.PositiveExtentDirection, 'WEB_FILLET')
    body = root.bRepBodies.item(0); body.name = '40-ChannelWall-' + part
    _mat(body, ('Aluminum 6061',))
    root.partNumber = '26123-40-01' + part
    root.description = 'Transfer channel wall, %s part (#38), 3.175 mm 6061, webbed, used L and R; joined at TR_SPLIT by 40-WallSplice' % ('front' if part == 'F' else 'rear')
    return body, n


def build_splice(design):
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    split = E('TR_SPLIT')
    pts = [(split - 20, 100.0), (split + 15, 100.0), (split + 15, 160.0), (split - 20, 160.0)]     # clear of the S2 bearing flange (Y 47.5)
    sk = _poly(root, root.xYConstructionPlane, [P(y / 10, z / 10, 0) for y, z in pts], 'Plate')
    _ext(root, sk, '0 mm', 'PLATE_T', NEWB)
    sk = _circles(root, root.xYConstructionPlane, [(P((split + sy * 10) / 10, z / 10, 0), E('M4_CLEAR_D') / 20) for sy in (1, -1) for z in SPLICE_Z], 'Holes')
    _ext(root, sk, '-1 mm', 'PLATE_T + 1 mm', CUTB)
    body = root.bRepBodies.item(0); body.name = '40-WallSplice'
    _mat(body, ('Aluminum 6061',))
    root.partNumber = '26123-40-06'; root.description = 'Channel wall seam splice (#38), 3.175 mm 6061, 4 x M4'
    return body


def build_frame2(design):
    """02_Printed/40-InclineFrame: skin FRAME_SKIN along the back surface (incline -> arc -> vertical) across the
    channel, two side rails WALL_DROP deep with the lug holes (M4 through the walls into captive nylocks)."""
    root = design.rootComponent; um = design.unitsManager
    E = _E(um); P = adsk.core.Point3D.create
    zt = E('WALL_Z_TOP')
    s0 = surface(um, 0.0, FRAME_Y_F, zt)
    s1 = surface(um, E('FRAME_SKIN'), FRAME_Y_F, zt)
    s2 = surface(um, E('WALL_DROP'), FRAME_Y_F, zt)
    skin = s0 + s1[::-1]
    rail = s0 + s2[::-1]
    zmin = 3.5
    skin = [(y, max(z, zmin)) for y, z in skin]; rail = [(y, max(z, zmin)) for y, z in rail]
    sk = _poly(root, root.yZConstructionPlane, [P(0, y / 10, z / 10) for y, z in skin], 'Skin')
    _ext(root, sk, '-FRAME_HW', 'FRAME_HW', NEWB)
    sk = _poly(root, root.yZConstructionPlane, [P(0, y / 10, z / 10) for y, z in rail], 'Rail')
    _ext(root, sk, 'FRAME_HW - FRAME_RAIL', 'FRAME_HW', JOINB)
    _ext(root, sk, '-FRAME_HW', '-(FRAME_HW - FRAME_RAIL)', JOINB)
    sk = _circles(root, root.yZConstructionPlane, [(P(0, y / 10, z / 10), E('M4_CLEAR_D') / 20) for y, z in lugs(um)], 'LugHoles')
    _ext(root, sk, '-(FRAME_HW + 1 mm)', 'FRAME_HW + 1 mm', CUTB)
    # relief for the rear deck-bracket leg screw heads (inside the channel at Y -102.6, Z 210)
    zl = E('DECK_Z') - E('PLATE_T') - E('WB_HOLE')
    for yb in (-94.6 - 8,):
        sk = _poly(root, root.yZConstructionPlane, [P(0, (yb - 6) / 10, (zl - 6) / 10), P(0, (yb + 6) / 10, (zl - 6) / 10),
                                                    P(0, (yb + 6) / 10, (zl + 7) / 10), P(0, (yb - 6) / 10, (zl + 7) / 10)], 'HeadRelief')
        _ext(root, sk, 'FRAME_HW - 4.5 mm', 'FRAME_HW + 1 mm', CUTB)
        _ext(root, sk, '-(FRAME_HW + 1 mm)', '-(FRAME_HW - 4.5 mm)', CUTB)
    body = root.bRepBodies.item(0); body.name = '40-InclineFrame'
    _mat(body, ('PETG', 'Plastic', 'ABS Plastic'))
    root.partNumber = '26123-40-03'
    root.description = 'Solid back plate (#38), PETG: 24 deg incline curving into the vertical wall under the turret bore, grip mat, side rails, 3 x M4 per side'
    return body
