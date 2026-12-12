"""Region probes on 99_Robot_Top using the checkc world-body cache (load fusion_helpers, geom_check, checkc first).

warm(design, budget)            fill the cache for every part (resumes across calls); returns (done, total)
occupants(design, lo, hi, pad)  parts whose world bbox meets the box lo..hi (mm): [(path, bbmin, bbmax)]
"""
import time


def all_parts(design):
    root = design.rootComponent
    out = []
    for s in root.occurrences:
        if s.childOccurrences.count == 0:
            out.append(s)
        for c in s.childOccurrences:
            out.append(c)
    return out


def warm(design, budget=45.0):
    t = time.time()
    P = all_parts(design)
    n = 0
    for c in P:
        if c.fullPathName in _C.d:
            n += 1; continue
        if time.time() - t > budget:
            break
        wb(c); n += 1
    return n, len(P)


def occupants(design, lo, hi, pad=0.0):
    rows = []
    for c in all_parts(design):
        bs, bb = wb(c)
        if bb and _boxes_near((lo, hi), bb, pad):
            rows.append((c.fullPathName, [round(v, 1) for v in bb[0]], [round(v, 1) for v in bb[1]]))
    return rows
