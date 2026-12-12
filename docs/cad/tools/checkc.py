"""Checkpoint C helpers (after #24/#25). Load after fusion_helpers and geom_check.

World-space body copies are cached in sys.modules['_bb_cache'] between MCP script runs (the Fusion Python
interpreter persists), keyed by occurrence full path, so a corner can be checked family by family under 60 s.
Call reset() after any model change."""
import sys, types

_C = sys.modules.setdefault('_bb_cache', types.ModuleType('_bb_cache'))
if not hasattr(_C, 'd'):
    _C.d = {}


def reset():
    _C.d = {}


def wb(occ):
    k = occ.fullPathName
    if k not in _C.d:
        bs = world_bodies(occ)
        _C.d[k] = (bs, bbox(bs) if bs else None)
    return _C.d[k]


HOST = ('1501', '1201', '5203', '1309', '2812')


def fastener_chunk(design, budget=35.0):
    """Every 2802 / 2812 in both subassemblies against every part it touches; resumes across calls (state in the
    cache). A screw may only overlap its threaded host (standoff, quad block, motor, hub) or its nut, and a nut only
    its screw. Returns (done, total, ok summary {(fastener sku, host sku): [engaged mm]}, bad rows)."""
    import time
    root = design.rootComponent
    st = getattr(_C, 'fst', None)
    if st is None:
        allo = [c for s in root.occurrences for c in s.childOccurrences]
        F = [c.fullPathName for c in allo if c.component.name.startswith(('2802', '2812'))
             and (wb(c)[1][0][0] + wb(c)[1][1][0]) / 2 > -0.1]   # right half + centre (lists are mirror-built)
        st = _C.fst = {'allo': {c.fullPathName: c for c in allo}, 'F': F, 'i': 0, 'ok': {}, 'bad': []}
    t = time.time()
    A = st['allo']
    while st['i'] < len(st['F']) and time.time() - t < budget:
        k = st['F'][st['i']]; c = A[k]; st['i'] += 1
        bs, bb = wb(c)
        for k2, o in A.items():
            if k2 == k:
                continue
            obs, obb = wb(o)
            if not obs or not _boxes_near(bb, obb, 0.01):
                continue
            n2 = o.component.name
            if n2.startswith(('2802', '2812')) and k2 < k:
                continue
            v, w = overlap(bs, obs)
            if v <= 1e-3:
                continue
            a, b = c.component.name[:4], n2[:4]
            pair = {a, b}
            if b in HOST or a in HOST or pair == {'2802', '2812'}:
                st['ok'].setdefault((c.component.name[:14], n2[:14]), []).append(round(v / THREAD_MM3_PER_MM, 1))
            else:
                st['bad'].append((c.name, o.name, round(v, 3)))
    return st['i'], len(st['F']), st['ok'], st['bad']


DENS = {'1120': 2.70, '1113': 2.70, '1201': 2.70, '1309': 2.70, '3414': 2.70, '1501': 2.70, '1520': 1.41,
        '1522': 7.90, '2106': 8.00, '2802': 7.85, '2812': 7.85, '2807': 7.90, '1611': 7.85, '2320': 7.85,
        '10-B': 2.68, '10-R': 2.68, '10-F': 2.68, '10-P': 2.70, '10-D': 2.70, '10-W': 1.30}
CATALOG_G = {'5203': 437.0, '3625': 236.0, '3412-0009-0275': 11.0, '3412-0009-0340': 13.6}


def mass_cg(design):
    """Mass (g) and CG (mm) of 99_Robot_Top from cached world bodies: volume x density per SKU family (g/cm^3), catalog
    mass for motors, wheels and belts (goBILDA pages). Returns (total g, cg, per-family g, unknown families)."""
    root = design.rootComponent
    M = 0.0; S = [0.0, 0.0, 0.0]; fam = {}; unk = set()
    for s in root.occurrences:
        for c in s.childOccurrences:
            n = c.component.name
            bs, bb = wb(c)
            if not bs:
                continue
            key = next((k for k in CATALOG_G if n.startswith(k)), None)
            if key:
                m = CATALOG_G[key]
                ctr = [(bb[0][i] + bb[1][i]) / 2 for i in range(3)]
                parts = [(m, ctr)]
            else:
                rho = DENS.get(n[:4])
                if rho is None:
                    unk.add(n[:14]); rho = 2.70
                parts = []
                for b in bs:
                    v = b.volume   # cm^3
                    try:
                        cm = b.physicalProperties.centerOfMass.asArray(); ctr = [x * 10 for x in cm]
                    except Exception:
                        mn, mx = bbox([b]); ctr = [(mn[i] + mx[i]) / 2 for i in range(3)]
                    parts.append((v * rho, ctr))
            for m, ctr in parts:
                M += m
                for i in range(3):
                    S[i] += m * ctr[i]
                fam[n[:4]] = fam.get(n[:4], 0) + m
    return M, [S[i] / M for i in range(3)], fam, unk


SPIN = ('3625', '1309', '1520', '1522', '2106', '2807')


def wheel(app, design, tag, ang, clear=3.0):
    """Wheel of corner tag ('FR' ...) turned by ang deg about its axle (copies only) against every chassis part and
    every drivetrain part that does not spin with it (wheel-to-hub screws excluded). Bearings: overlap only.
    Rows (part, overlap, gap)."""
    import math
    root = design.rootComponent
    ch = [o for o in root.occurrences if o.name.startswith('10_')][0]
    dt = [o for o in root.occurrences if o.name.startswith('20_')][0]
    P = lambda n: design.userParameters.itemByName(n).value * 10
    wy = P('WHEEL_Y_F') if tag[0] == 'F' else P('WHEEL_Y_R'); wz = P('WHEEL_Z'); sx = 1 if tag[1] == 'R' else -1
    wo = None
    for c in dt.childOccurrences:
        if c.component.name.startswith('3625'):
            bs, bb = wb(c)
            cx = (bb[0][0] + bb[1][0]) / 2; cy = (bb[0][1] + bb[1][1]) / 2
            if cx * sx > 0 and abs(cy - wy) < 5:
                wo = c
    W, wbb = wb(wo)
    R = adsk.core.Matrix3D.create()
    R.setToRotation(math.radians(ang), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, wy / 10, wz / 10))
    tb = adsk.fusion.TemporaryBRepManager.get()
    WR = []
    for b in W:
        x = tb.copy(b); tb.transform(x, R); WR.append(x)
    rows = []
    for sub, is_dt in ((ch, False), (dt, True)):
        for c in sub.childOccurrences:
            n = c.component.name
            if c is wo or (is_dt and (n[:4] in SPIN or n.startswith('2802-0004-0012') and abs(wb(c)[1][0][1] - wy) < 60 and
                                     abs((wb(c)[1][0][0] + wb(c)[1][1][0]) / 2 - sx * P('WHEEL_X')) < 20)):
                continue
            bs, bb = wb(c)
            if not bs or not _boxes_near(bb, wbb, clear + 1):
                continue
            ov, w = overlap(WR, bs)
            gp = None if n.startswith('1611') else gap(app, WR, bs, clear + 1)
            rows.append((c.name, round(ov, 3), None if gp is None else round(gp, 2)))
    return wo.name, rows


def support_chunk(app, design, budget=40.0, touch=0.05):
    """'Nothing floats': every part in 10_Chassis / 20_Drivetrain must be held by a joint in its own subassembly and
    physically touch (overlap, or gap <= touch mm) at least one other part. Resumes across calls.
    Returns (done, total, unjointed names, floating names)."""
    import time
    root = design.rootComponent
    st = getattr(_C, 'sup', None)
    if st is None:
        allo = [c for s in root.occurrences for c in s.childOccurrences]
        unj = []
        for s in root.occurrences:
            comp = s.component
            held = set()
            for j in list(comp.joints) + list(comp.asBuiltJoints):
                for o in (j.occurrenceOne, j.occurrenceTwo):
                    if o:
                        held.add(o.name)
            for c in comp.occurrences:
                if c.name not in held and not c.isGrounded:
                    unj.append(s.name + '/' + c.name)
        st = _C.sup = {'allo': allo, 'i': 0, 'unj': unj, 'float': []}
    t = time.time()
    A = st['allo']
    while st['i'] < len(A) and time.time() - t < budget:
        c = A[st['i']]; st['i'] += 1
        bs, bb = wb(c)
        ok = False
        near = [o for o in A if o is not c and wb(o)[0] and _boxes_near(bb, wb(o)[1], touch)]
        for o in near:   # cheap test first: any overlap
            if overlap(bs, wb(o)[0])[0] > 1e-6:
                ok = True; break
        if not ok:
            for o in near:
                d = gap(app, bs, wb(o)[0], touch + 0.5)
                if d is not None and d <= touch:
                    ok = True; break
        if not ok:
            st['float'].append(c.fullPathName)
    return st['i'], len(A), st['unj'], st['float']


def corner(app, design, sx, sy, fam, clear=3.0, skip=('3625',)):
    """Drivetrain parts of corner (sx, sy) whose SKU starts with one of fam, against every 10_Chassis part near them.
    Rows: (dt part, chassis part, overlap mm^3, gap mm or None)."""
    root = design.rootComponent
    ch = [o for o in root.occurrences if o.name.startswith('10_')][0]
    dt = [o for o in root.occurrences if o.name.startswith('20_')][0]
    D = []
    for c in dt.childOccurrences:
        k = c.component.name[:4]
        if k in skip or not c.component.name.startswith(fam):
            continue
        bs, bb = wb(c)
        if not bs:
            continue
        cx = (bb[0][0] + bb[1][0]) / 2; cy = (bb[0][1] + bb[1][1]) / 2
        if cx * sx > 0 and (cy + 30) * sy > 0:
            D.append((c.name, k, bs, bb))
    C = [(c.name,) + wb(c) for c in ch.childOccurrences]
    rows = []; n = 0
    for dn, k, dbs, dbb in D:
        for cn, cbs, cbb in C:
            if not cbs or not _boxes_near(dbb, cbb, clear + 1):
                continue
            n += 1
            ov, w = overlap(dbs, cbs)
            gp = gap(app, dbs, cbs, clear + 1) if (k in MOVING or k == '5203') else None
            if ov > 1e-4 or (gp is not None and gp < clear):
                rows.append((dn, cn, round(ov, 3), None if gp is None else round(gp, 2)))
    return len(D), n, rows
