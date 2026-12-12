"""Webbed (triangular-truss) lightening pockets for flat plate regions (decision #22).

The plate keeps a solid perimeter frame (WEB_FRAME), a solid ring around every hole / slot / bore (keep-outs), and ribs
of WEB_RIB between pockets. Pockets are equilateral triangles of side WEB_PITCH (inset by WEB_RIB / 2); a pocket is cut
only when it lies wholly inside the frame and clear of every keep-out, so all mounting points sit in solid metal joined
by the truss. Pocket corners get WEB_FILLET. Pocket positions are computed from the current parameter values: re-run the
part's build script after changing variables (outline and holes stay dimension-driven).

Pure geometry here (sketch-space mm); `cut_pockets` draws, cuts and fillets in Fusion.
"""
import math
import adsk.core, adsk.fusion


def _seg_dist(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _inside(p, tri):
    (x1, y1), (x2, y2), (x3, y3) = tri
    d = (y2 - y3) * (x1 - x3) + (x3 - x2) * (y1 - y3)
    a = ((y2 - y3) * (p[0] - x3) + (x3 - x2) * (p[1] - y3)) / d
    b = ((y3 - y1) * (p[0] - x3) + (x1 - x3) * (p[1] - y3)) / d
    return a >= 0 and b >= 0 and a + b <= 1


def tri_dist(p, tri):
    if _inside(p, tri):
        return 0.0
    return min(_seg_dist(p, tri[i], tri[(i + 1) % 3]) for i in range(3))


def pockets(rect, keep_circles, keep_rects, pitch, rib, frame):
    """rect = (x0, x1, y0, y1) outline (mm). keep_circles = [(cx, cy, R)] (R already includes the boss ring);
    keep_rects = [(x0, x1, y0, y1)] solid zones. Returns triangles [((x, y) * 3)]."""
    x0, x1, y0, y1 = rect
    fx0, fx1, fy0, fy1 = x0 + frame, x1 - frame, y0 + frame, y1 - frame
    h = pitch * math.sqrt(3) / 2
    r_in = pitch / (2 * math.sqrt(3))
    k = (r_in - rib / 2) / r_in
    out = []
    j = 0
    while fy0 + j * h < fy1:
        yb = fy0 - rib / 2 + j * h
        off = (j % 2) * pitch / 2
        i = -1
        while fx0 + (i - 1) * pitch / 2 < fx1:
            xb = fx0 - rib / 2 - off + i * pitch / 2
            if i % 2 == 0:
                tri = ((xb, yb), (xb + pitch, yb), (xb + pitch / 2, yb + h))
            else:
                tri = ((xb, yb + h), (xb + pitch, yb + h), (xb + pitch / 2, yb))
            c = (sum(v[0] for v in tri) / 3, sum(v[1] for v in tri) / 3)
            t = tuple((c[0] + k * (v[0] - c[0]), c[1] + k * (v[1] - c[1])) for v in tri)
            i += 1
            if not all(fx0 <= v[0] <= fx1 and fy0 <= v[1] <= fy1 for v in t):
                continue
            if any(tri_dist((cx, cy), t) < R for cx, cy, R in keep_circles):
                continue
            if any(not (max(v[0] for v in t) < rx0 or min(v[0] for v in t) > rx1 or
                        max(v[1] for v in t) < ry0 or min(v[1] for v in t) > ry1) for rx0, rx1, ry0, ry1 in keep_rects):
                continue
            out.append(t)
        j += 1
    return out


def cut_pockets(root, sketch_plane, body, tris, depth_expr, direction, fillet_expr, to_model=None):
    """Draw triangles (sketch-space mm, or model mm mapped by to_model(x, y) -> Point3D in cm) on sketch_plane,
    cut them through the plate (depth_expr along direction), fillet the pocket corners."""
    if not tris:
        return None, 0
    sk = root.sketches.add(sketch_plane)
    sk.name = 'Web'
    sk.isComputeDeferred = True
    P = adsk.core.Point3D.create
    lines = sk.sketchCurves.sketchLines
    for t in tris:
        pts = []
        for x, y in t:
            if to_model:
                pts.append(sk.modelToSketchSpace(to_model(x, y)))
            else:
                pts.append(P(x / 10, y / 10, 0))
        l1 = lines.addByTwoPoints(pts[0], pts[1])
        l2 = lines.addByTwoPoints(l1.endSketchPoint, pts[2])
        l3 = lines.addByTwoPoints(l2.endSketchPoint, l1.startSketchPoint)
        for ln in (l1, l2, l3):
            ln.startSketchPoint.isFixed = True
            ln.endSketchPoint.isFixed = True
    sk.isComputeDeferred = False
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ef = root.features.extrudeFeatures
    ei = ef.createInput(profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(adsk.core.ValueInput.createByString(depth_expr)), direction)
    ei.participantBodies = [body]
    cut = ef.add(ei)
    cut.name = 'Web'
    # fillet the pocket corners: straight edges of the cut's side faces that run through the thickness
    n = sk.xDirection.crossProduct(sk.yDirection)
    col = adsk.core.ObjectCollection.create()
    seen = set()
    for f in cut.sideFaces:
        for e in f.edges:
            g = e.geometry
            if g.curveType != adsk.core.Curve3DTypes.Line3DCurveType:
                continue
            v = g.startPoint.vectorTo(g.endPoint)
            v.normalize()
            if abs(abs(v.dotProduct(n)) - 1) < 1e-6 and e.tempId not in seen:
                seen.add(e.tempId)
                col.add(e)
    if col.count:
        fi = root.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(col, adsk.core.ValueInput.createByString(fillet_expr), False)
        root.features.filletFeatures.add(fi)
    return sk, len(tris)
