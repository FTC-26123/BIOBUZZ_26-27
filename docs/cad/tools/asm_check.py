"""Generic per-module interference / clearance / support checks (phases C4-K). Load after fusion_helpers, geom_check,
checkc (cache), probe.

check(app, occs, others=(), allow=..., clear=0.5, budget=40)
    occs: occurrences of the module just built; others: neighbour occurrences (checked against occs only).
    Every pair with bboxes within `clear` is intersected; overlaps are allowed only for pairs whose names match
    `allow(name_a, name_b)` (screw threads in their host / nut, shaft in bore...). Pairs closer than `clear` that do not
    overlap are reported with their gap (touching faces = 0 are fine: bolted faces). Resumes across calls through the
    cache key `key`. Returns (done, total, bad overlaps, near gaps).
"""
import time

SCREW = ('2802', '2800')
NUT = ('2812',)


def default_allow(a, b):
    a, b = a.split(':')[0], b.split(':')[0]
    for x, y in ((a, b), (b, a)):
        if x.startswith(SCREW) and (y.startswith(NUT) or not y.startswith(SCREW)):
            return True      # thread in a nut or tapped host: report volume separately
    return False


def check(app, occs, others=(), allow=default_allow, clear=0.5, budget=40.0, key='mod'):
    st = getattr(_C, 'chk_' + key, None)
    if st is None:
        A = list(occs); B = list(others)
        pairs = [(i, j) for i in range(len(A)) for j in range(i + 1, len(A))] + [(i, len(A) + k) for i in range(len(A)) for k in range(len(B))]
        st = {'O': A + B, 'P': pairs, 'i': 0, 'bad': [], 'near': [], 'thread': []}
        setattr(_C, 'chk_' + key, st)
    t = time.time()
    O = st['O']
    while st['i'] < len(st['P']) and time.time() - t < budget:
        i, j = st['P'][st['i']]; st['i'] += 1
        a, b = O[i], O[j]
        A, abb = wb(a); B, bbb = wb(b)
        if not A or not B or not _boxes_near(abb, bbb, clear):
            continue
        v, w = overlap(A, B)
        na, nb = a.fullPathName.split('+')[-1], b.fullPathName.split('+')[-1]
        if v > 1e-3:
            (st['thread'] if allow(na, nb) else st['bad']).append((na, nb, round(v, 3), w[1] if w else None))
            continue
        if na.startswith(SCREW + NUT) or nb.startswith(SCREW + NUT):
            continue     # a screw in its clearance hole (0.15 mm radial) is the intended fit
        gp = gap(app, A, B, clear + 0.5)
        if gp is not None and 1e-3 < gp < clear:
            st['near'].append((na, nb, round(gp, 3)))
    return st['i'], len(st['P']), st['bad'], st['near'], st['thread']


def reset_check(key='mod'):
    if hasattr(_C, 'chk_' + key):
        delattr(_C, 'chk_' + key)


def module(design, subs=(), picks=None):
    """Occurrences of a module: every child of the named top-level subassemblies, plus children of other
    subassemblies for which picks(sub_name, child) is true. Returns (module occs, neighbour occs within 3 mm)."""
    root = design.rootComponent
    mod = []; rest = []
    for s in root.occurrences:
        sn = s.name.split(':')[0]
        for c in s.childOccurrences:
            if sn in subs or (picks and picks(sn, c)):
                mod.append(c)
            else:
                rest.append(c)
    mb = bbox([b for o in mod for b in wb(o)[0]])
    others = [c for c in rest if wb(c)[0] and _boxes_near(mb, wb(c)[1], 3)]
    return mod, others


def summary(res):
    i, n, bad, near, thread = res
    tsum = {}
    for a, b, v, _ in thread:
        k = tuple(sorted((a.split(':')[0][:14], b.split(':')[0][:14])))
        tsum.setdefault(k, []).append(v)
    return {'done': '%d/%d' % (i, n), 'bad': bad, 'near': near,
            'thread': {'%s|%s' % k: (len(v), round(min(v), 2), round(max(v), 2)) for k, v in tsum.items()}}


def support(app, design, occs, touch=0.05, budget=45.0, key='sup'):
    """'Nothing floats' for a subset: each occ must be held by a joint in its subassembly (or grounded) and touch
    (overlap or gap <= touch) some other part of the whole robot. Nearest candidates (by bbox) first."""
    import time
    st = getattr(_C, 'sp_' + key, None)
    root = design.rootComponent
    if st is None:
        held = set()
        for s in root.occurrences:
            for j in list(s.component.joints) + list(s.component.asBuiltJoints):
                for o in (j.occurrenceOne, j.occurrenceTwo):
                    if o:
                        held.add(s.name + '+' + o.name)
        allo = [c for s in root.occurrences for c in s.childOccurrences]
        unj = [c.fullPathName for c in occs if c.fullPathName not in held and not c.isGrounded]
        st = {'O': list(occs), 'all': allo, 'i': 0, 'unj': unj, 'float': []}
        setattr(_C, 'sp_' + key, st)
    t = time.time()
    while st['i'] < len(st['O']) and time.time() - t < budget:
        c = st['O'][st['i']]; st['i'] += 1
        bs, bb = wb(c)
        near = [o for o in st['all'] if o.fullPathName != c.fullPathName and wb(o)[0] and _boxes_near(bb, wb(o)[1], touch)]
        ok = any(overlap(bs, wb(o)[0])[0] > 1e-6 for o in near)
        if not ok:
            for o in near:
                d = gap(app, bs, wb(o)[0], touch + 0.5)
                if d is not None and d <= touch:
                    ok = True; break
        if not ok:
            st['float'].append(c.fullPathName)
    return st['i'], len(st['O']), st['unj'], st['float']
