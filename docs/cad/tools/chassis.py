"""10_Chassis placement (decisions #9-#18). Needs fusion_helpers in the same globals.
Sheet braces are modelled in the robot frame, so they are placed at identity."""


def sheets(app, root, robot):
    sheet = _sub(robot, '03_Sheet')
    out = []
    for nm in ('10-BellyPlate', '10-RearBrace', '10-FrontBrace'):
        out.append(place(root, _sub(sheet, nm, True), nm.split('-', 1)[1], '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm'))
    return out


def uprights(app, root, robot):
    ch = vendor(app, '1120-0004-0120', robot)
    qb = vendor(app, '1201-0043-0002', robot)
    out = []
    for side in ('R', 'L'):
        s = 1 if side == 'R' else -1
        sg = '' if s == 1 else '-'
        for end, uy in (('F', 'UPRIGHT_Y_F'), ('R', 'UPRIGHT_Y_R')):
            tag = end + side
            # channel: length (local Y) up, web outer face (local z 2.5) on the plate's inboard face
            out.append(place(root, ch, 'Upright-' + tag, '+Y' if s == 1 else '-Y', '+Z', '+X' if s == 1 else '-X',
                             (0, 0, 2.5), '%s(POD_IN_X - PLATE_T)' % sg, uy, 'UPRIGHT_Z0'))
            # quad block in the top end, its y=0 face flush with the channel top (side holes 8 mm down)
            out.append(place(root, qb, 'QuadBlock-' + tag, '+Y', '-Z', '-X', (0, 0, 0),
                             '%sUPRIGHT_X' % sg, uy, 'DECK_Z - PLATE_T'))
    return out


def plates(app, root, robot):
    """8 pod plate pieces (#23). Plate-local X = world Y, Y = world Z, thickness +Z -> world +X; one file per
    piece used on both sides (holes are symmetric in X), the left one just translated."""
    sheet = _sub(robot, '03_Sheet')
    out = []
    for kind, xr, xl in (('In', 'POD_IN_X - PLATE_T', '-POD_IN_X'), ('Out', 'POD_OUT_X', '-(POD_OUT_X + PLATE_T)')):
        for piece in ('F', 'R'):
            f = _sub(sheet, '10-PodPlate-%s-%s' % (kind, piece), True)
            for side, tx in (('R', xr), ('L', xl)):
                out.append(place(root, f, 'Plate%s%s-%s' % (kind, piece, side), '+Y', '+Z', '+X', (0, 0, 0), tx, '0 mm', '0 mm'))
    return out


def standoffs(app, root, robot):
    """1501-0006-0600 at every pod_plate.STANDOFFS position (needs pod_plate loaded in the same globals)."""
    so = vendor(app, '1501-0006-0600', robot)
    out = []
    for side in ('R', 'L'):
        s = 1 if side == 'R' else -1
        sg = '' if s == 1 else '-'
        for i, (y, z) in enumerate(STANDOFFS):
            out.append(place(root, so, 'Standoff%d-%s' % (i + 1, side), '+Y', '+X' if s == 1 else '-X', '-Z' if s == 1 else '+Z',
                             (0, 0, 0), '%s(POD_IN_X + POD_GAP / 2)' % sg, y, z))
    return out


def strip_old(design):
    """Remove the pre-#23 plates, standoffs, sheet braces/deck and every fastener (and their joint origins)."""
    root = design.rootComponent
    pre = ('10-PodPlate', '1501', '2802', '2812', '10-BellyPlate', '10-RearBrace', '10-FrontBrace', '10-DeckPlate', '10-')
    keep = ('1120', '1201')
    n = 0
    for o in list(root.occurrences):
        c = o.component.name
        if c.startswith(pre) and not c.startswith(keep):
            o.deleteMe(); n += 1
    live = {j.name for j in root.joints}
    m = 0
    for jo in list(root.jointOrigins):
        if jo.name.startswith('JO_') and jo.name[3:] not in live:
            jo.deleteMe(); m += 1
    return n, m


def halves(app, root, robot):
    """Split belly / braces / deck (#23) + splice plates. Robot-frame parts go in at identity; the left deck half is
    the right one turned 180 deg about Y; the rear deck splice and the front brace splice are translated copies."""
    sheet = _sub(robot, '03_Sheet')
    F = lambda n: _sub(sheet, n, True)
    out = []
    I = ('+X', '+Y', '+Z', (0, 0, 0), '0 mm', '0 mm', '0 mm')
    for nm, jn in (('10-BellyPlate-R', 'Belly-R'), ('10-BellyPlate-L', 'Belly-L'), ('10-RearBrace-R', 'RearBrace-R'),
                   ('10-RearBrace-L', 'RearBrace-L'), ('10-FrontBrace-R', 'FrontBrace-R'), ('10-FrontBrace-L', 'FrontBrace-L'),
                   ('10-DeckPlate-Half', 'Deck-R'), ('10-BellySplice', 'BellySplice'), ('10-BraceSplice', 'RearBraceSplice'),
                   ('10-DeckSplice', 'DeckSpliceF')):
        out.append(place(root, F(nm), jn, *I))
    zc = 'DECK_Z - PLATE_T / 2'
    out.append(place(root, F('10-DeckPlate-Half'), 'Deck-L', '-X', '+Y', '-Z', (0, 0, 221.5875), '0 mm', '0 mm', zc))
    out.append(place(root, F('10-DeckSplice'), 'DeckSpliceR', '+X', '+Y', '+Z', (0, 0, 0), '0 mm', '-185 mm', '0 mm'))
    out.append(place(root, F('10-BraceSplice'), 'FrontBraceSplice', '+X', '+Y', '+Z', (0, -208.825, 58),
                     '0 mm', 'FB_Y_F - 2 * PLATE_T', '(FB_Z0 + FB_Z1) / 2 - (RB_Z1 - RB_Z0) / 2'))
    return out
