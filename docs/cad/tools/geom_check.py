"""World-space interference / clearance checks that survive deep nesting (Checkpoint C).

Fusion reports bodies of vendor parts nested 2+ levels deep (e.g. 99_Robot_Top > 20_Drivetrain > pulley > ring)
at stale local coordinates, so analyzeInterference and measureMinimumDistance give fake 0.0 / overlap results there.
Here every body is copied as a TemporaryBRep from its native body and moved by the product of the native occurrence
transforms along its path, then intersected / measured directly.

Load after fusion_helpers: exec(open(path).read(), g). Units: results in mm / mm^3.
"""
import math
import adsk.core, adsk.fusion


def _chain(occ):
    """World matrix of a (possibly proxy) occurrence: product of native transforms up the path."""
    m = adsk.core.Matrix3D.create()
    o = occ
    while o is not None:
        nat = o.nativeObject or o
        m.transformBy(nat.transform2)
        o = o.assemblyContext
    return m


def world_bodies(occ, skip=None):
    """TemporaryBRep copies of every body under occ, in world space. skip(component) -> bool to omit."""
    tb = adsk.fusion.TemporaryBRepManager.get()
    out = []

    def walk(o):
        if skip and skip(o.component):
            return
        m = _chain(o)
        for b in o.component.bRepBodies:
            if not b.isSolid:
                continue
            c = tb.copy(b)
            tb.transform(c, m)
            out.append(c)
        for c in o.childOccurrences:
            walk(c)
    walk(occ)
    return out


def bbox(bodies):
    mn = [1e9] * 3; mx = [-1e9] * 3
    for b in bodies:
        bb = b.boundingBox
        for i in range(3):
            mn[i] = min(mn[i], bb.minPoint.asArray()[i] * 10); mx[i] = max(mx[i], bb.maxPoint.asArray()[i] * 10)
    return mn, mx


def _boxes_near(a, b, pad):
    (amn, amx), (bmn, bmx) = a, b
    return all(amn[i] - pad <= bmx[i] and bmn[i] - pad <= amx[i] for i in range(3))


def overlap(A, B):
    """Total intersection volume (mm^3) between body lists A and B, with the worst pair's bbox."""
    tb = adsk.fusion.TemporaryBRepManager.get()
    tot = 0.0; worst = None
    if not _boxes_near(bbox(A), bbox(B), 0.01):
        return 0.0, None
    BB = [(b, bbox([b])) for b in B]
    for a in A:
        ba = bbox([a])
        for b, bbb in BB:
            if not _boxes_near(ba, bbb, 0.01):
                continue
            x = tb.copy(a)
            try:
                tb.booleanOperation(x, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)
            except RuntimeError:
                continue
            v = x.volume * 1000 if x.faces.count else 0.0
            if v > 1e-6:
                tot += v
                if worst is None or v > worst[0]:
                    worst = (v, bbox([x]))
    return tot, worst


def gap(app, A, B, pad=60.0):
    """Minimum distance (mm) between body lists A and B (pairs whose boxes are > pad apart are skipped)."""
    d = None
    mm = app.measureManager
    if not _boxes_near(bbox(A), bbox(B), pad):
        return None
    BB = [(b, bbox([b])) for b in B]
    for a in A:
        ba = bbox([a])
        for b, bbb in BB:
            if not _boxes_near(ba, bbb, pad):
                continue
            v = mm.measureMinimumDistance(a, b).value * 10
            d = v if d is None else min(d, v)
    return d


MOVING = ('3625', '1309', '1520', '1522', '2106', '3414', '3412', '2807', '2320')


def corner_report(app, design, sx, sy, only=None, skip=('3625',), clear=3.0):
    """In 99_Robot_Top: every 20_Drivetrain part of corner (sx, sy) against 10_Chassis parts on that side
    (+ belly, braces, deck). Returns rows (dt part, chassis part, overlap mm^3, gap mm or None) that overlap
    or (for moving parts and motors) sit closer than `clear`. only / skip: SKU prefixes (4 chars)."""
    root = design.rootComponent
    ch = [o for o in root.occurrences if o.name.startswith('10_')][0]
    dt = [o for o in root.occurrences if o.name.startswith('20_')][0]

    def mine(bs):
        mn, mx = bbox(bs); c = [(a + b) / 2 for a, b in zip(mn, mx)]
        return c[0] * sx > 0 and (c[1] + 30) * sy > 0
    D = []
    for c in dt.childOccurrences:
        k = c.component.name[:4]
        if (only and k not in only) or (skip and k in skip):
            continue
        bs = world_bodies(c)
        if mine(bs):
            D.append((c.name, k, bs))
    C = []
    for c in ch.childOccurrences:
        bs = world_bodies(c)
        mn, mx = bbox(bs)
        if (mn[0] + mx[0]) * sx > 0 or c.name.startswith(('10-Belly', '10-Rear', '10-Front', '10-Deck')):
            C.append((c.name, bs))
    rows = []; npairs = 0
    for dn, k, dbs in D:
        for cn, cbs in C:
            npairs += 1
            ov, w = overlap(dbs, cbs)
            gp = gap(app, dbs, cbs, clear + 1) if (k in MOVING or k == '5203') else None
            if ov > 1e-4 or (gp is not None and gp < clear):
                rows.append((dn, cn, round(ov, 3), None if gp is None else round(gp, 2),
                             w and [[round(v, 1) for v in w[1][0]], [round(v, 1) for v in w[1][1]]]))
    return len(D), len(C), npairs, rows


SAME_SHAFT = ('3625', '1309', '1520', '1522', '2106', '2807')   # spin with the wheel (no relative motion)


def wheel_report(app, design, wheel_name, angles=(0, 12, 24), clear=3.0):
    """Wheel occurrence (in 20_Drivetrain) rotated about its axle by each angle (deg, copies only),
    against every 10_Chassis part on its side, belly/braces, and the corner's drivetrain parts that do not
    spin with it (bearings' outer races are static: bearings are checked for overlap only, they carry the shaft;
    3414 / 3412 / 5203 are checked for gap too). Returns rows (angle, part, overlap, gap)."""
    root = design.rootComponent
    ch = [o for o in root.occurrences if o.name.startswith('10_')][0]
    dt = [o for o in root.occurrences if o.name.startswith('20_')][0]
    wo = [c for c in dt.childOccurrences if c.name == wheel_name][0]
    W = world_bodies(wo)
    wmn, wmx = bbox(W)
    cx = (wmn[0] + wmx[0]) / 2
    # axle axis from the parameters (bbox centres of the hex shaft are off by ~0.07 mm)
    up = design.userParameters
    yf, yr, wz = (up.itemByName(n).value * 10 for n in ('WHEEL_Y_F', 'WHEEL_Y_R', 'WHEEL_Z'))
    wy = (wmn[1] + wmx[1]) / 2
    ax = (yf if abs(wy - yf) < abs(wy - yr) else yr, wz)
    N = []
    for c in ch.childOccurrences:
        bs = world_bodies(c)
        if _boxes_near(bbox(bs), (wmn, wmx), clear + 1):
            N.append((c.name, True, bs))
    for c in dt.childOccurrences:
        k = c.component.name[:4]
        if c.name == wheel_name or k in SAME_SHAFT or c.component.name.startswith('2802-0004-0012'):
            continue   # 2802-0004-0012 in 20_Drivetrain = wheel-to-hub screws, spin with the wheel
        bs = world_bodies(c)
        if _boxes_near(bbox(bs), (wmn, wmx), clear + 1):
            N.append((c.name, k != '1611', bs))
    tb = adsk.fusion.TemporaryBRepManager.get()
    rows = []
    for a in angles:
        R = adsk.core.Matrix3D.create()
        R.setToRotation(math.radians(a), adsk.core.Vector3D.create(1, 0, 0),
                        adsk.core.Point3D.create(0, ax[0] / 10, ax[1] / 10))
        WR = []
        for b in W:
            x = tb.copy(b); tb.transform(x, R); WR.append(x)
        for n, need_gap, bs in N:
            ov, w = overlap(WR, bs)
            gp = gap(app, WR, bs, clear + 1) if need_gap else None
            rows.append((a, n, round(ov, 3), None if gp is None else round(gp, 2)))
    return ax, rows


THREAD_MM3_PER_MM = math.pi / 4 * (4.0 ** 2 - 3.3 ** 2)   # M4 screw (D4) in a modelled D3.3 tapped / nut bore


def fastener_report(app, design, prefix=('2802', '2812'), name_filter=None):
    """Every fastener (top-level occurrence whose component starts with prefix) against every other top-level
    occurrence it touches. Returns rows (fastener, other, overlap mm^3, engaged thread mm = overlap / D4-D3.3 ring area).
    A screw through a clearance hole or a nut on a face should show 0; a screw in a tapped hole or nut shows the
    thread ring only (engaged length is reported, so a too-long screw hitting a hole bottom stands out)."""
    root = design.rootComponent
    occs = list(root.occurrences)
    WB = {o.name: world_bodies(o) for o in occs}
    BB = {n: bbox(b) for n, b in WB.items() if b}
    rows = []
    for o in occs:
        if not o.component.name.startswith(prefix):
            continue
        if name_filter and not name_filter(o):
            continue
        for p in occs:
            if p.name == o.name or p.name not in BB or not _boxes_near(BB[o.name], BB[p.name], 0.01):
                continue
            if p.component.name.startswith(prefix) and p.name < o.name:
                continue
            v, w = overlap(WB[o.name], WB[p.name])
            if v > 1e-3:
                rows.append((o.name, p.name, round(v, 3), round(v / THREAD_MM3_PER_MM, 2)))
    return rows
