"""Ball-path check (spec 10.5 / 10.6 / 14.1). Load after fusion_helpers, geom_check, checkc, probe.

A sphere of diameter d is stepped along a polyline of centre points (mm); at every step each part whose cached world
bbox is within reach is tested: overlap volume (squeeze into compliant parts is expected for names in `touch`) and
minimum gap. Resumes across calls (state under `key`).

    run(app, design, pts, d, step=10, touch=('3613', '30-VectorHub', '40-Tubing', ...), wedge=1.0, key='ball')
        -> (done, total, rows)   rows: (step index, centre, part, overlap mm^3 or 0, gap mm) for every part that is
           overlapped or closer than `wedge` and is NOT in `touch`; plus contacts list for parts in `touch`.
"""
import math, time
import adsk.core, adsk.fusion


def polyline(pts, step):
    out = []
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b); n = max(1, int(math.ceil(L / step)))
        out += [tuple(a[i] + (b[i] - a[i]) * k / n for i in range(3)) for k in range(n)]
    return out + [tuple(pts[-1])]


def run(app, design, pts, d, step=10.0, touch=(), wedge=1.0, budget=40.0, key='ball', skip=()):
    st = getattr(_C, 'bp_' + key, None)
    if st is None:
        st = {'P': polyline(pts, step), 'i': 0, 'bad': [], 'contact': {}}
        setattr(_C, 'bp_' + key, st)
    tb = adsk.fusion.TemporaryBRepManager.get()
    parts = all_parts(design)
    r = d / 2
    t = time.time()
    while st['i'] < len(st['P']) and time.time() - t < budget:
        c = st['P'][st['i']]; i = st['i']; st['i'] += 1
        sph = tb.createSphere(adsk.core.Point3D.create(c[0] / 10, c[1] / 10, c[2] / 10), r / 10)
        box = ([c[k] - r for k in range(3)], [c[k] + r for k in range(3)])
        for o in parts:
            bs, bb = wb(o)
            if not bs or not _boxes_near(box, bb, wedge):
                continue
            n = o.fullPathName.split('+')[-1]
            if n.startswith(tuple(skip)):
                continue
            ov = overlap([sph], bs)[0]
            if n.startswith(tuple(touch)):
                if ov > 1e-3:
                    st['contact'].setdefault(n.split(':')[0], []).append(i)
                continue
            gp = 0.0 if ov > 1e-3 else gap(app, [sph], bs, wedge + 1)
            if ov > 1e-3 or (gp is not None and gp < wedge):
                st['bad'].append((i, tuple(round(v, 1) for v in c), n, round(ov, 1), None if gp is None else round(gp, 2)))
    return st['i'], len(st['P']), st['bad'], {k: (min(v), max(v)) for k, v in st['contact'].items()}


def reset_ball(key='ball'):
    if hasattr(_C, 'bp_' + key):
        delattr(_C, 'bp_' + key)
