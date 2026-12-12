"""Rotated-copy interference for moving mechanisms (spec 0D.4): turret every 10 deg, hood 45/55/75, gate, ramp.
Load after fusion_helpers, geom_check, checkc, probe.

    sweep(app, design, moving, axis, point_mm, angles, clear=3.0, ignore=None, key='sw')
        moving: occurrences that rotate together (their cached world bodies are copied and turned about `axis` through
        `point_mm`); every other part of the robot is fixed. ignore(name) -> True for fixed parts that are allowed to
        touch (the bearing / pivot the mechanism rides on). Resumes across calls.
        -> (done angles, total, rows)  rows: (angle, moving part, fixed part, overlap mm^3, gap mm) for overlap > 0 or
           gap < clear; plus per-angle envelope (min, max) of the whole robot for the 449.5 / 602 checks.
"""
import math, time
import adsk.core, adsk.fusion


def sweep(app, design, moving, axis, point_mm, angles, clear=3.0, ignore=None, budget=40.0, key='sw'):
    st = getattr(_C, 'sw_' + key, None)
    mv = {o.fullPathName for o in moving}
    if st is None:
        st = {'A': list(angles), 'i': 0, 'rows': [], 'env': {}}
        setattr(_C, 'sw_' + key, st)
    tb = adsk.fusion.TemporaryBRepManager.get()
    fixed = [o for o in all_parts(design) if o.fullPathName not in mv and wb(o)[0]]
    fb = bbox([b for o in fixed for b in wb(o)[0]])
    t = time.time()
    while st['i'] < len(st['A']) and time.time() - t < budget:
        a = st['A'][st['i']]; st['i'] += 1
        R = adsk.core.Matrix3D.create()
        R.setToRotation(math.radians(a), adsk.core.Vector3D.create(*axis), adsk.core.Point3D.create(*[v / 10 for v in point_mm]))
        allm = []
        for o in moving:
            bs, _ = wb(o)
            if not bs:
                continue
            cp = []
            for b in bs:
                x = tb.copy(b); tb.transform(x, R); cp.append(x)
            allm += cp
            cb = bbox(cp)
            mn = o.fullPathName.split('+')[-1]
            for f in fixed:
                fn = f.fullPathName.split('+')[-1]
                fbs, fbb = wb(f)
                if not _boxes_near(cb, fbb, clear) or (ignore and ignore(mn, fn)):
                    continue
                ov = overlap(cp, fbs)[0]
                gp = None if ov > 1e-3 else gap(app, cp, fbs, clear + 1)
                if ov > 1e-3 or (gp is not None and gp < clear):
                    st['rows'].append((a, mn, fn, round(ov, 2), None if gp is None else round(gp, 2)))
        mb = bbox(allm)
        st['env'][a] = ([round(min(mb[0][k], fb[0][k]), 1) for k in range(3)], [round(max(mb[1][k], fb[1][k]), 1) for k in range(3)])
    return st['i'], len(st['A']), st['rows'], st['env']


def reset_sweep(key='sw'):
    if hasattr(_C, 'sw_' + key):
        delattr(_C, 'sw_' + key)
