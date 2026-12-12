"""goBILDA fasteners for the drive pods (handoff step C, decisions #19-#21). Needs fusion_helpers in the same globals.

Every screw / nut is a referenced goBILDA part, positioned from the current parameter values and held by an
as-built rigid joint to the part it threads into or clamps (it then follows that part when variables move it).

Vendor frames (from the STEPs):
  2802-0004-00LL button head: head top at local z 0, axis local -Z, head underside z -2.2, tip z -(LL + 2.2).
  2812-0004-0007 M4 nylock: axis local +Y, bearing face y 0, nylon end y 4.85, flats at local x +/-3.5 (AC 8.08).
Rule for screws between the pod plates: button heads on the outboard face of the inside plate, nuts inboard (#21).
"""
import adsk.core, adsk.fusion

HEAD_H = 2.2   # 2802 button head height


def _P(design, n):
    return design.userParameters.itemByName(n).value * 10


def _matrix(origin, X, Y, Z):
    m = adsk.core.Matrix3D.create()
    V = lambda v: adsk.core.Vector3D.create(*v)
    m.setWithCoordinateSystem(adsk.core.Point3D.create(*[c / 10 for c in origin]), V(X), V(Y), V(Z))
    return m


def _perp(d):
    """A world axis perpendicular to unit axis-aligned d (used as the screw's local X / nut flats direction)."""
    return (0, 0, 1) if abs(d[2]) < 0.5 else (0, 1, 0)


def _cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def screw_matrix(P, d):
    """Head underside centred on surface point P (mm), shank pointing along unit vector d."""
    Z = tuple(-c for c in d); X = _perp(d); Y = _cross(Z, X)
    return _matrix(tuple(P[i] - HEAD_H * d[i] for i in range(3)), X, Y, Z)


def nut_matrix(Q, d, flats=None):
    """Nut bearing face on surface point Q (mm), body extending along unit vector d."""
    Y = d; X = flats or _perp(d); Z = _cross(X, Y)
    return _matrix(Q, X, Y, Z)


class Placer:
    def __init__(self, app, root, robot):
        self.app, self.root, self.robot, self.comp = app, root, robot, {}
        self.n = 0

    def add(self, sku, M, host, name):
        root = self.root
        # addExistingComponent copies compose with the first instance's transform (seen in Fusion), so every
        # fastener is inserted from its file; the data file lookup is cached
        if sku not in self.comp:
            self.comp[sku] = vendor(self.app, sku, self.robot)
        o = root.occurrences.addByInsert(self.comp[sku], M, True)
        o.isGroundToParent = False
        o = root.occurrences.item(root.occurrences.count - 1)
        o.transform2 = M
        ab = root.asBuiltJoints.createInput(o, host, None)
        ab.setAsRigidJointMotion()
        j = root.asBuiltJoints.add(ab)
        j.name = name
        self.n += 1
        return o


def chassis_list(design):
    """(sku, host, kind 'S'/'N', point mm, direction, joint name) for 10_Chassis, both sides (#23 layout).
    Hosts are joint names from chassis.py ('Standoff3-R', 'PlateInF-R', ...) or occurrence names.
    Needs pod_plate loaded (STANDOFFS, UPRIGHT_NUT_BOLTS)."""
    p = lambda n: _P(design, n)
    um = design.unitsManager
    ev = lambda e: um.evaluateExpression(e, 'mm') * 10
    T = p('PLATE_T'); xin = p('POD_IN_X'); xout = p('POD_OUT_X'); W = p('CH_WALL')
    seam_in = p('SEAM_Y_IN')
    out = []
    for k, (side, s) in enumerate((('R', 1), ('L', -1))):
        inb = (-s, 0, 0); outb = (s, 0, 0)
        In = lambda y: 'PlateIn%s-%s' % ('F' if y > seam_in else 'R', side)
        for i, (ye, ze) in enumerate(STANDOFFS):
            y, z = ev(ye), ev(ze)
            host = 'Standoff%d-%s' % (i + 1, side)
            out.append(('2802-0004-0008', host, 'S', (s * (xout + T), y, z), inb, 'ScrOut%d-%s' % (i + 1, side)))
            if ze == 'STO_Z_B':      # through the belly flange + inside plate (#18)
                out.append(('2802-0004-0012', host, 'S', (s * (xin - 2 * T), y, z), outb, 'ScrIn%d-%s' % (i + 1, side)))
            elif ze == 'STO_Z_U':    # through the front upright's web + inside plate (#23)
                out.append(('2802-0004-0012', host, 'S', (s * (xin - T - W), y, z), outb, 'ScrIn%d-%s' % (i + 1, side)))
            else:
                out.append(('2802-0004-0008', host, 'S', (s * (xin - T), y, z), outb, 'ScrIn%d-%s' % (i + 1, side)))
        for e, (end, uyn) in enumerate((('F', 'UPRIGHT_Y_F'), ('R', 'UPRIGHT_Y_R'))):
            uy = p(uyn)
            for b, (dy, dz) in enumerate(UPRIGHT_NUT_BOLTS[uyn]):
                y = uy + ev(dy); z = p('UPRIGHT_Z0') + ev(dz)
                out.append(('2802-0004-0012', In(y), 'S', (s * xin, y, z), inb, 'UpScr%s%d-%s' % (end, b + 1, side)))
                out.append(('2812-0004-0007', In(y), 'N', (s * (xin - T - W), y, z), inb, 'UpNut%s%d-%s' % (end, b + 1, side)))
            ch = '1120-0004-0120:%d' % (2 * k + e + 1)
            ux = s * p('UPRIGHT_X'); zq = p('DECK_Z') - T - 8
            for b, (sy, dx) in enumerate(((1, -16), (1, 16), (-1, -16), (-1, 16))):
                out.append(('2802-0004-0008', ch, 'S', (ux + dx, uy + sy * p('CH_W') / 2, zq), (0, -sy, 0),
                            'QbScr%s%d-%s' % (end, b + 1, side)))
        br = [('Bel', p('BELLY_HOLE_Y1'), p('STO_Z_B')), ('Bel', p('BELLY_HOLE_Y2'), p('STO_Z_B')),
              ('Rb', p('RB_HOLE_Y'), p('RB_Z0') + 10), ('Rb', p('RB_HOLE_Y'), p('RB_Z1') - 10),
              ('Fb', p('FB_HOLE_Y'), p('FB_Z0') + 10), ('Fb', p('FB_HOLE_Y'), p('FB_Z1') - 10)]
        host = {'Bel': 'Belly-' + side, 'Rb': 'RearBrace-' + side, 'Fb': 'FrontBrace-' + side}
        gt = p('GUARD_T')   # #25: front / rear brace bolts also clamp the wheel guard's inside ear (head on the ear)
        for i, (tag, y, z) in enumerate(br):
            if tag == 'Bel':
                out.append(('2802-0004-0014', host[tag], 'S', (s * xin, y, z), inb, '%sScr%d-%s' % (tag, i % 2 + 1, side)))
            else:
                out.append(('2802-0004-0018', host[tag], 'S', (s * (xin + gt), y, z), inb, '%sScr%d-%s' % (tag, i % 2 + 1, side)))
            out.append(('2812-0004-0007', host[tag], 'N', (s * (xin - 2 * T), y, z), inb, '%sNut%d-%s' % (tag, i % 2 + 1, side)))
    return out


def place_list(placer, design, items):
    occ = {o.name: o for o in design.rootComponent.occurrences}
    for j in design.rootComponent.joints:          # place()-jointed parts by joint name, e.g. 'Motor-FR'
        if j.occurrenceOne:
            occ.setdefault(j.name, j.occurrenceOne)
    for sku, host, kind, P, d, name in items:
        M = screw_matrix(P, d) if kind == 'S' else nut_matrix(P, d)
        placer.add(sku, M, occ[host], name)


def motor_list(design):
    """6 x 2802-0004-0008 per YJ face (#15), heads on the inside plate's outboard face, into the motor."""
    p = lambda n: _P(design, n)
    xin = p('POD_IN_X'); sq = p('MOTOR_HOLE_SQ'); ax = p('MOTOR_HOLE_AX'); mz = p('MOTOR_Z')
    out = []
    for side, s in (('R', 1), ('L', -1)):
        for end, myn in (('F', 'MOTOR_Y_F'), ('R', 'MOTOR_Y_R')):
            my = p(myn)
            pts = [(sq, sq), (sq, -sq), (-sq, sq), (-sq, -sq), (0, ax), (0, -ax)]
            for i, (dy, dz) in enumerate(pts):
                out.append(('2802-0004-0008', 'Motor-' + end + side, 'S', (s * xin, my + dy, mz + dz), (-s, 0, 0),
                            'MotScr%d-%s%s' % (i + 1, end, side)))
    return out


def place_batch(app, design, items):
    """Place items not yet present (by joint name); verify each origin. Returns (placed, bad names)."""
    root = design.rootComponent
    have = {j.name for j in root.asBuiltJoints}
    todo = [i for i in items if i[5] not in have]
    proj = [p for p in app.data.dataProjects if p.name == 'FTC'][0]
    robot = [f for f in proj.rootFolder.dataFolders if f.name == '26123-BIOBUZZ-Robot'][0]
    pl = Placer(app, root, robot)
    place_list(pl, design, todo)
    want = {i[5]: i for i in todo}
    bad = []
    for j in root.asBuiltJoints:
        if j.name in want:
            sku, host, kind, P, d, name = want[j.name]
            t = [v * 10 for v in j.occurrenceOne.transform2.translation.asArray()]
            exp = [P[i] - HEAD_H * d[i] for i in range(3)] if kind == 'S' else list(P)
            if max(abs(a - b) for a, b in zip(t, exp)) > 1e-3:
                bad.append(name)
    return pl.n, bad


def hub_list(design):
    """4 x 2802-0004-0012 per wheel: from the wheel core's centre-plane face (wheel-local y 0) through the
    6 mm core's 16 mm-square holes into the 1309 hub's tapped holes (wheel-local +Y = toward the hub)."""
    root = design.rootComponent
    out = []
    for j in root.asBuiltJoints:
        if not j.name.startswith('Wheel-'):
            continue
        w, h = j.occurrenceOne, j.occurrenceTwo
        if not w.component.name.startswith('3625'):
            w, h = h, w
        M = w.transform2
        dv = adsk.core.Vector3D.create(0, 1, 0); dv.transformBy(M)
        d = tuple(round(c) for c in dv.asArray())
        for i, (x, z) in enumerate(((8, 8), (8, -8), (-8, 8), (-8, -8))):
            q = adsk.core.Point3D.create(x / 10, 0, z / 10); q.transformBy(M)
            out.append(('2802-0004-0012', h.name, 'S', tuple(c * 10 for c in q.asArray()), d,
                        'HubScr%d-%s' % (i + 1, j.name[6:])))
    return out


def deck_list(design):
    """16 x 2802-0004-0008: from the deck top down through the deck into each quad block's deck-face tapped
    holes (block-local (+/-QB_HOLE_R, 0) / (0, +/-QB_HOLE_R) about the upright centre)."""
    p = lambda n: _P(design, n)
    r = p('QB_HOLE_R'); z = p('DECK_Z')
    out = []
    for k, (side, s) in enumerate((('R', 1), ('L', -1))):
        for e, (end, uyn) in enumerate((('F', 'UPRIGHT_Y_F'), ('R', 'UPRIGHT_Y_R'))):
            x = s * p('UPRIGHT_X'); y = p(uyn)
            host = '1201-0043-0002:%d' % (2 * k + e + 1)
            for i, (dx, dy) in enumerate(((r, 0), (-r, 0), (0, r), (0, -r))):
                out.append(('2802-0004-0008', host, 'S', (x + dx, y + dy, z), (0, 0, -1), 'DeckScr%d-%s%s' % (i + 1, end, side)))
    return out


def splice_list(design):
    """Seam splices (#23): 2802-0004-0014 button head + 2812 nylock per hole (grip 2 x PLATE_T = 6.35).
    Belly: heads under the web, nuts on the splice. Braces: heads on the web's outer face, nuts on the splice.
    Deck: heads on top, nuts under the splice. Positions match halves.py (SPLICE_BX, BELLY_ROWS, DECK_SPL)."""
    p = lambda n: _P(design, n)
    T = p('PLATE_T'); bx = 10.0
    out = []
    for i, y in enumerate((-100.0, -66.0, -32.0, 2.0)):
        for sx, side in ((1, 'R'), (-1, 'L')):
            x = sx * bx
            out.append(('2802-0004-0014', 'Belly-' + side, 'S', (x, y, p('BELLY_Z_B')), (0, 0, 1), 'BelSplScr%d-%s' % (i + 1, side)))
            out.append(('2812-0004-0007', 'BellySplice', 'N', (x, y, p('BELLY_TOP_Z') + T), (0, 0, 1), 'BelSplNut%d-%s' % (i + 1, side)))
    zr = (p('RB_Z0') + p('RB_Z1')) / 2; zf = (p('FB_Z0') + p('FB_Z1')) / 2
    for j, dz in enumerate((-10, 10)):
        for sx, side in ((1, 'R'), (-1, 'L')):
            x = sx * bx
            out.append(('2802-0004-0014', 'RearBrace-' + side, 'S', (x, p('POD_Y_R_IN'), zr + dz), (0, 1, 0), 'RbSplScr%d-%s' % (j + 1, side)))
            out.append(('2812-0004-0007', 'RearBraceSplice', 'N', (x, p('POD_Y_R_IN') + 2 * T, zr + dz), (0, 1, 0), 'RbSplNut%d-%s' % (j + 1, side)))
            zs = p('FSPL_HOLE_ZA') if j == 0 else p('FSPL_HOLE_ZB')      # #32
            out.append(('2802-0004-0014', 'FrontBrace-' + side, 'S', (x, p('FB_Y_F'), zs), (0, -1, 0), 'FbSplScr%d-%s' % (j + 1, side)))
            out.append(('2812-0004-0007', 'FrontBraceSplice', 'N', (x, p('FB_Y_F') - 2 * T, zs), (0, -1, 0), 'FbSplNut%d-%s' % (j + 1, side)))
    for tag, ys in (('F', (25.0, 45.0)), ('R', (-170.0, -150.0))):      # #38 front splice moved +10
        for j, y in enumerate(ys):
            for sx, side in ((1, 'R'), (-1, 'L')):
                x = sx * bx
                out.append(('2802-0004-0014', 'Deck-' + side, 'S', (x, y, p('DECK_Z')), (0, 0, -1), 'DkSpl%sScr%d-%s' % (tag, j + 1, side)))
                out.append(('2812-0004-0007', 'DeckSplice' + tag, 'N', (x, y, p('DECK_Z') - 2 * T), (0, 0, -1), 'DkSpl%sNut%d-%s' % (tag, j + 1, side)))
    return out


def deck_list2(design):
    """Deck screws after #23: same block holes, host quad blocks by occurrence order, unchanged positions."""
    return deck_list(design)


def remove_by_joint(design, names):
    """Delete the occurrences held by as-built joints with these names (the joints go with them)."""
    root = design.rootComponent
    occ = [j.occurrenceOne for j in root.asBuiltJoints if j.name in set(names)]
    for o in occ:
        o.deleteMe()
    return len(occ)
