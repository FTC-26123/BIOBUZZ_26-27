"""Phase C4 (decision #27): odometry pods, Pinpoint, battery cradle.
Load after fusion_helpers, web, brace, halves (box, bends, holes_x, _holes, _ev, NEW/JOIN/CUT), fasteners.

Pod (goBILDA 3110-0001-0002, 0 deg STEP) local frame: Mount block centre at origin, x toward the wheel (axle at
x ODO_WOFF 20, z -32), y = axle, z up; back face x -ODO_BACK (5.7) carries 4 through M4 holes on the 32 mm square
(y, z = +/-16). The 25-PodBracket file is modelled in this same frame, so pod + bracket get the same placement.
"""
import adsk.core, adsk.fusion

VARS = [  # name, expression, comment  (changed or new in #27)
    ('POD_FWD_X', '80 mm', '#27 forward pod wheel X (was 91.4: Mount block hit the rear YJ at X 104.9)'),
    ('POD_CUT_W', '46 mm', '#27 belly window across the pod wheel (pod lower body y -19.6..11.6 + 3 mm)'),
    ('POD_CUT_L', '44 mm', '#27 belly window along the pod wheel (lower body x 3.8..36.2 + 3 mm)'),
    ('ODO_Z', '48.2 mm', '#27 pod Mount centre height: 0 deg STEP wheel bottom is 48.2 below it'),
    ('ODO_WOFF', '20 mm', '#27 pod Mount centre to wheel axis (pod local x)'),
    ('ODO_BACK', '5.7 mm', '#27 pod Mount back face (pod local x)'),
    ('ODO_HW', '21.7 mm', '#27 pod Mount half width'),
    ('ODO_HOLE', '16 mm', '#27 pod Mount back-face hole offset (32 mm square)'),
    ('BRKT_TOP', '24 mm', '#27 pod bracket leg top above the Mount centre'),
    ('BRKT_FL', '31 mm', '#27 pod bracket flange length behind the leg'),
    ('BRKT_HOLE', '26 mm', '#27 pod bracket flange holes behind the Mount centre'),
    ('PIN_X', '-45 mm', '#27 Pinpoint centre X (spec -91.4 sits on the strafe pod)'),
    ('PIN_Y', '-90 mm', '#27 Pinpoint centre Y'),
    ('PIN_HOLE', '16 mm', '#27 Pinpoint goBILDA 32 mm square hole offset'),
    ('PIN_H', '15.6 mm', '#27 Pinpoint height (bottom plate + case)'),
    ('BATT_L', '108.6 mm', '#27 REV-31-1302 pack length (STEP; lead extra 38)'),
    ('BATT_W', '90.5 mm', '#27 REV-31-1302 pack width (STEP)'),
    ('BATT_H', '23 mm', '#27 REV-31-1302 pack thickness (STEP)'),
    ('BATT_Y', '-164 mm', '#27 battery centre Y (pack Y -209.25..-118.75, on the belly)'),
    ('BATT_ZC', '2.35 mm', '#27 REV STEP: pack spans local z -52 .. 56.7, centre offset'),
    ('CR_T', '4 mm', '#27 cradle wall thickness'),
    ('CR_FLOOR', '2 mm', '#27 cradle floor'),
    ('CR_H', '20 mm', '#27 cradle wall height above the floor'),
    ('CR_EAR', '14 mm', '#27 cradle ear size'),
    ('CR_EAR_T', '4 mm', '#27 cradle ear thickness'),
    ('CR_EAR_DY', '25 mm', '#27 cradle ear bolts from BATT_Y'),
]


def set_vars(des, rows=VARS):
    up = des.userParameters
    out = []
    for n, e, c in rows:
        p = up.itemByName(n)
        if p:
            if p.expression != e:
                out.append((n, p.expression, e)); p.expression = e
            p.comment = c
        else:
            up.add(n, adsk.core.ValueInput.createByString(e), 'mm', c); out.append((n, None, e))
    return out


def build_bracket(design):
    """03_Sheet/25-PodBracket: 3.175 mm 5052 formed L in the pod frame. Leg on the Mount back face (4 x M4),
    flange on the belly top (2 x M4)."""
    root = design.rootComponent; um = design.unitsManager
    zb = 'BELLY_TOP_Z - ODO_Z'
    box(root, um, ('-(ODO_BACK + PLATE_T)', '-ODO_HW', zb), ('-ODO_BACK', 'ODO_HW', 'BRKT_TOP'), 'XZ', NEW, 'Leg')
    box(root, um, ('-(ODO_BACK + BRKT_FL)', '-ODO_HW', zb), ('-ODO_BACK', 'ODO_HW', '%s + PLATE_T' % zb), 'XZ', JOIN, 'Flange')
    body = root.bRepBodies.item(0)
    body = bends(root, um, body, 'Y', [{0: '-(ODO_BACK + PLATE_T)', 2: '%s + PLATE_T' % zb}], [{0: '-ODO_BACK', 2: zb}])
    E = lambda e: _ev(um, e)
    h = E('ODO_HOLE')
    _holes(root, um, root.yZConstructionPlane, [(0, sy * h, sz * h) for sy in (1, -1) for sz in (1, -1)], 'M4_CLEAR_D', 'LegHoles')
    _holes(root, um, root.xYConstructionPlane, [(-E('BRKT_HOLE'), sy * h, 0) for sy in (1, -1)], 'M4_CLEAR_D', 'FlangeHoles')
    return _finish(design, '25-PodBracket', '26123-25-01',
                   'Odometry pod bracket, 3.175 mm 5052 formed L (#27): leg 4 x M4 into the pod Mount, flange 2 x M4 to the belly')


def build_cradle(design):
    """02_Printed/10-BatteryCradle (PETG), robot frame: floor + front wall + 2 side walls, rear open (door = 4th wall),
    4 ears (2 per side) bolted through the belly; lead notch in the -X wall at the rear corner."""
    root = design.rootComponent; um = design.unitsManager
    ix = 'BATT_L / 2 + BATT_CLEAR'; yf = 'BATT_Y + BATT_W / 2 + BATT_CLEAR'; yr = 'BATT_Y - BATT_W / 2'
    z0 = 'BELLY_TOP_Z'; z1 = 'BELLY_TOP_Z + CR_FLOOR + CR_H'
    box(root, um, ('-(%s + CR_T)' % ix, yr, z0), ('%s + CR_T' % ix, '%s + CR_T' % yf, 'BELLY_TOP_Z + CR_FLOOR'), 'XY', NEW, 'Floor')
    box(root, um, ('-(%s + CR_T)' % ix, yf, z0), ('%s + CR_T' % ix, '%s + CR_T' % yf, z1), 'XY', JOIN, 'Front')
    for s in ('', '-'):
        lo = ('%s(%s)' % (s, ix), yr, z0); hi = ('%s(%s + CR_T)' % (s, ix), yf, z1)
        if s == '-':
            lo, hi = (hi[0], yr, z0), (lo[0], yf, z1)
        box(root, um, lo, hi, 'XY', JOIN, 'Side' + ('L' if s else 'R'))
        for sy in ('+', '-'):
            ex0 = '%s(%s + CR_T)' % (s, ix); ex1 = '%s(%s + CR_T + CR_EAR)' % (s, ix)
            if s == '-':
                ex0, ex1 = ex1, ex0
            box(root, um, (ex0, 'BATT_Y %s CR_EAR_DY - CR_EAR / 2' % sy, z0), (ex1, 'BATT_Y %s CR_EAR_DY + CR_EAR / 2' % sy, 'BELLY_TOP_Z + CR_EAR_T'),
                'XY', JOIN, 'Ear')
    # lead notch: -X wall, rear 22 mm, down to the floor top
    box(root, um, ('-(%s + CR_T + 1 mm)' % ix, '%s - 1 mm' % yr, 'BELLY_TOP_Z + CR_FLOOR'), ('-(%s - 1 mm)' % ix, '%s + 22 mm' % yr, '%s + 1 mm' % z1),
        'XY', CUT, 'LeadNotch')
    E = lambda e: _ev(um, e)
    pts = cradle_holes(um)
    _holes(root, um, root.xYConstructionPlane, [(x, y, 0) for x, y in pts], 'M4_CLEAR_D', 'EarHoles')
    body = root.bRepBodies.item(0); body.name = '10-BatteryCradle'
    root.partNumber = '26123-10-10'; root.description = 'Battery cradle (#27), PETG, 3 walls + floor, rear open to the door'
    return body


def cradle_holes(um):
    E = lambda e: _ev(um, e)
    x = E('BATT_L / 2 + BATT_CLEAR + CR_T + CR_EAR / 2')
    return [(sx * x, E('BATT_Y') + sy * E('CR_EAR_DY')) for sx in (1, -1) for sy in (1, -1)]


def bracket_holes(um):
    """Belly holes under the two bracket flanges (world X, Y)."""
    E = lambda e: _ev(um, e)
    h = E('ODO_HOLE'); b = E('BRKT_HOLE'); w = E('ODO_WOFF')
    fx, fy = E('POD_FWD_X'), E('POD_FWD_Y')      # forward pod: local x -> world -Y, local y -> +X
    sx, sy = E('POD_STR_X'), E('POD_STR_Y')      # strafe pod: local x -> world -X, local y -> -Y
    return ([(fx + d, fy + w + b) for d in (h, -h)] + [(sx + w + b, sy + d) for d in (h, -h)])


def pin_holes(um):
    E = lambda e: _ev(um, e)
    h = E('PIN_HOLE')
    return [(E('PIN_X') + a, E('PIN_Y') + b) for a in (h, -h) for b in (h, -h)]


def belly_extra(um):
    """All new belly holes from #27."""
    return bracket_holes(um) + pin_holes(um) + cradle_holes(um)


def _maps(um):
    E = lambda e: _ev(um, e)
    W, Z0 = E('ODO_WOFF'), E('ODO_Z')
    FX, FY, SX, SY = E('POD_FWD_X'), E('POD_FWD_Y'), E('POD_STR_X'), E('POD_STR_Y')
    return {'F': (lambda lx, ly, lz: (FX + ly, FY + W - lx, Z0 + lz), (0, -1, 0)),
            'S': (lambda lx, ly, lz: (SX + W - lx, SY - ly, Z0 + lz), (-1, 0, 0))}


def odo_fasteners(um):
    """(sku, host joint name, kind, P, d, name) for 25_Odometry."""
    E = lambda e: _ev(um, e)
    h, T, back, bh = E('ODO_HOLE'), E('PLATE_T'), E('ODO_BACK'), E('BRKT_HOLE')
    zt, zb = E('BELLY_TOP_Z'), E('BELLY_Z_B')
    out = []
    for tag, (m, dx) in _maps(um).items():
        host = 'Brkt-' + tag
        for i, (sy, sz) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            out.append(('2802-0004-0010', host, 'S', m(-(back + T), sy * h, sz * h), dx, 'LegScr%d-%s' % (i + 1, tag)))
        for i, sy in enumerate((1, -1)):
            x, y, _ = m(-bh, sy * h, 0)
            out.append(('2802-0004-0012', host, 'S', (x, y, zt + T), (0, 0, -1), 'FlScr%d-%s' % (i + 1, tag)))
            out.append(('2812-0004-0007', host, 'N', (x, y, zb), (0, 0, -1), 'FlNut%d-%s' % (i + 1, tag)))
    for i, (x, y) in enumerate(pin_holes(um)):
        out.append(('2802-0004-0025', 'Pinpoint', 'S', (x, y, zt + E('PIN_H')), (0, 0, -1), 'PinScr%d' % (i + 1)))
        out.append(('2812-0004-0007', 'Pinpoint', 'N', (x, y, zb), (0, 0, -1), 'PinNut%d' % (i + 1)))
    return out


def build_odometry(app, des, robot):
    """Pods, brackets, Pinpoint into the (empty) 25_Odometry design; fasteners separately (odo_fasteners)."""
    root = des.rootComponent
    gb = lambda n: vendor(app, n, robot)
    sh = _sub(_sub(robot, '03_Sheet'), '25-PodBracket', True)
    W = 'ODO_WOFF'
    # forward pod: local x -> -Y, y -> +X ; strafe pod: local x -> -X, y -> -Y
    poses = {'F': ('-Y', '+X', '+Z', 'POD_FWD_X', 'POD_FWD_Y + %s' % W),
             'S': ('-X', '-Y', '+Z', 'POD_STR_X + %s' % W, 'POD_STR_Y')}
    out = {}
    for tag, (ex, ey, ez, tx, ty) in poses.items():
        out['Pod-' + tag] = place(root, gb('3110-0001-0002'), 'Pod-' + tag, ex, ey, ez, (0, 0, 0), tx, ty, 'ODO_Z')
        out['Brkt-' + tag] = place(root, sh, 'Brkt-' + tag, ex, ey, ez, (0, 0, 0), tx, ty, 'ODO_Z')
    out['Pinpoint'] = place(root, gb('3110-0002-0001'), 'Pinpoint', '+X', '+Y', '+Z', (0, 0, -8.0), 'PIN_X', 'PIN_Y', 'BELLY_TOP_Z')
    return out


def cradle_fasteners(um):
    E = lambda e: _ev(um, e)
    zt = E('BELLY_TOP_Z + CR_EAR_T'); zb = E('BELLY_Z_B')
    out = []
    for i, (x, y) in enumerate(cradle_holes(um)):
        out.append(('2802-0004-0014', 'Cradle', 'S', (x, y, zt), (0, 0, -1), 'CrScr%d' % (i + 1)))
        out.append(('2812-0004-0007', 'Cradle', 'N', (x, y, zb), (0, 0, -1), 'CrNut%d' % (i + 1)))
    return out


def place_cradle(app, des, robot):
    f = _sub(_sub(robot, '02_Printed'), '10-BatteryCradle', True)
    return place(des.rootComponent, f, 'Cradle', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm')


def place_battery(app, des, robot):
    """REV-31-1302: local x -> +Y, y -> +Z (thickness vertical), z -> +X (lead toward -X, rear corner)."""
    f = _sub(_sub(_sub(robot, '01_Vendor'), 'REV'), 'REV-31-1302', True)
    return place(des.rootComponent, f, 'Battery', '+Y', '+Z', '+X', (0, 0, _ev(des.unitsManager, 'BATT_ZC')),
                 '0 mm', 'BATT_Y', 'BELLY_TOP_Z + CR_FLOOR + BATT_H / 2')
