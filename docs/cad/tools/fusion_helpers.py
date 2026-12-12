import adsk.core, adsk.fusion, time

AX = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0), '-Y': (0, -1, 0), '+Z': (0, 0, 1), '-Z': (0, 0, -1)}


def V(s):
    return adsk.core.ValueInput.createByString(s)


def _sub(f, n, files=False):
    for _ in range(60):
        try:
            coll = f.dataFiles if files else f.dataFolders
            hit = [coll.item(i) for i in range(coll.count) if coll.item(i).name == n]
        except RuntimeError:
            hit = []
        if hit:
            return hit[0]
        adsk.doEvents(); time.sleep(0.25)
    raise RuntimeError('not found: ' + n)


def doc(app, prefix):
    return [d for d in app.documents if d.name.startswith(prefix)][0]


def vendor(app, name, robot_folder):
    return _sub(_sub(_sub(robot_folder, '01_Vendor'), 'goBILDA'), name, True)


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def axis_info(comp, axis):
    """Largest coaxial cylinder along local axis (0/1/2), ignoring hardware sub-components.
    Returns (centre point local mm (3-tuple, axis coord = 0), min, max along axis in mm)."""
    bodies = list(comp.bRepBodies)
    for o in comp.allOccurrences:
        if o.component.name[:2] == '28':
            continue
        bodies += [b for b in o.component.bRepBodies] if o.childOccurrences.count == 0 else []
    # bodies of sub-occurrences are in their own component space; use occurrence proxies for position
    best = None
    lo, hi = 1e9, -1e9
    items = [(None, b) for b in comp.bRepBodies]
    for o in comp.allOccurrences:
        if o.childOccurrences.count or o.component.name[:2] == '28':
            continue
        items += [(o, b.createForAssemblyContext(o)) for b in o.component.bRepBodies]
    for o, b in items:
        bb = b.boundingBox
        lo = min(lo, bb.minPoint.asArray()[axis] * 10); hi = max(hi, bb.maxPoint.asArray()[axis] * 10)
        for f in b.faces:
            g = f.geometry
            if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and abs(abs(g.axis.asArray()[axis]) - 1) < 1e-6:
                if best is None or g.radius > best[0]:
                    best = (g.radius, [v * 10 for v in g.origin.asArray()])
    c = list(best[1]); c[axis] = 0.0
    return tuple(c), lo, hi


def place(root, dfile, name, ex, ey, ez, ref_local, tx, ty, tz, clock=None):
    """Insert dfile; rigid-joint it so local X->ex, Y->ey, Z->ez (world axis names) and the
    local point ref_local (mm) lands on (tx, ty, tz) (parameter expressions).
    clock: optional extra rotation (e.g. '15 deg') about the world axis given by ez, through the
    target point; used to clock REX bores (6-fold profile) onto the shaft."""
    o = _place(root, dfile, name, ex, ey, ez, ref_local, tx, ty, tz)
    if not clock:
        return o
    jo = [j for j in root.jointOrigins if j.name == 'JO_' + name][0]
    jo.angle.expression = '(%s) + (%s)' % (jo.angle.expression, clock)
    # Offsets live in the rotated joint-origin frame: re-express the in-plane offsets so the
    # reference point stays on the target (rotation about the part's own reference point).
    cols = [AX[ex], AX[ey], AX[ez]]
    want = [cols[0][0], cols[1][0], cols[2][0], cols[0][1], cols[1][1], cols[2][1], cols[0][2], cols[1][2], cols[2][2]]
    Rp = [sum(want[r*3+c] * ref_local[c] for c in range(3)) for r in range(3)]
    T = {'X': (tx, Rp[0]), 'Y': (ty, Rp[1]), 'Z': (tz, Rp[2])}

    def comp(axname):
        e, rp = T[axname[1]]
        sg = 1 if axname[0] == '+' else -1
        return '(%s(%s))' % ('' if sg == 1 else '-', e), sg * rp
    (TX, RX), (TY, RY) = comp(ex), comp(ey)
    um = root.parentDesign.unitsManager
    tgt = [um.evaluateExpression(e, 'cm') for e in (tx, ty, tz)]
    P = adsk.core.Point3D.create
    for s in (1, -1):
        jo.offsetX.expression = 'cos(%s) * %s + %d * sin(%s) * %s - (%.4f mm)' % (clock, TX, s, clock, TY, RX)
        jo.offsetY.expression = '%d * -sin(%s) * %s + cos(%s) * %s - (%.4f mm)' % (s, clock, TX, clock, TY, RY)
        o = [x for x in root.occurrences if x.name == o.name][0]
        q = P(ref_local[0] / 10, ref_local[1] / 10, ref_local[2] / 10); q.transformBy(o.transform2)
        if all(abs(q.asArray()[i] - tgt[i]) < 1e-5 for i in range(3)):
            return o
    raise RuntimeError('clock offset failed for ' + name)


def _place(root, dfile, name, ex, ey, ez, ref_local, tx, ty, tz):
    occ = root.occurrences.addByInsert(dfile, adsk.core.Matrix3D.create(), True)
    occ.isGroundToParent = False
    idx = root.occurrences.count - 1
    cols = [AX[ex], AX[ey], AX[ez]]
    assert cross(cols[0], cols[1]) == cols[2], 'left-handed axis map for ' + name
    want = [cols[0][0], cols[1][0], cols[2][0], cols[0][1], cols[1][1], cols[2][1], cols[0][2], cols[1][2], cols[2][2]]
    Rp = [sum(want[r*3+c] * ref_local[c] for c in range(3)) for r in range(3)]
    texpr = ['(%s) - (%.4f mm)' % (e, Rp[i]) for i, e in enumerate((tx, ty, tz))]
    um = root.parentDesign.unitsManager
    tv = [um.evaluateExpression(e, 'cm') for e in texpr]
    axis_ent = {'X': root.xConstructionAxis, 'Y': root.yConstructionAxis, 'Z': root.zConstructionAxis}

    def comp_expr(axname):
        e = {'X': texpr[0], 'Y': texpr[1], 'Z': texpr[2]}[axname[1]]
        return '(' + e + ')' if axname[0] == '+' else '-(' + e + ')'
    offs = (comp_expr(ex), comp_expr(ey), comp_expr(ez))
    for flip in (False, True):
        for ang in ('0 deg', '90 deg', '180 deg', '-90 deg'):
            ji = root.jointOrigins.createInput(adsk.fusion.JointGeometry.createByPoint(root.originConstructionPoint))
            ji.zAxisEntity = axis_ent[ez[1]]
            ji.xAxisEntity = axis_ent[ex[1]]
            ji.isFlipped = flip
            ji.angle = V(ang)
            ji.offsetX = V(offs[0]); ji.offsetY = V(offs[1]); ji.offsetZ = V(offs[2])
            jo = root.jointOrigins.add(ji)
            o = root.occurrences.item(idx)
            g1 = adsk.fusion.JointGeometry.createByPoint(o.component.originConstructionPoint.createForAssemblyContext(o))
            jin = root.joints.createInput(g1, jo)
            jin.setAsRigidJointMotion()
            j = root.joints.add(jin)
            a = root.occurrences.item(idx).transform2.asArray()
            r = [round(a[i]) for i in (0, 1, 2, 4, 5, 6, 8, 9, 10)]
            t = [a[3], a[7], a[11]]
            if r == want and all(abs(t[i] - tv[i]) < 1e-5 for i in range(3)):
                jo.name = 'JO_' + name; j.name = name
                o = root.occurrences.item(idx)
                return o
            j.deleteMe(); jo.deleteMe()
    raise RuntimeError('no orientation found for ' + name)


def bodies(o):
    out = list(o.bRepBodies)
    for c in o.childOccurrences:
        out += bodies(c)
    return out


def bbox(o):
    mn = [1e9] * 3; mx = [-1e9] * 3
    for b in bodies(o):
        bb = b.boundingBox
        for i in range(3):
            mn[i] = min(mn[i], bb.minPoint.asArray()[i]); mx[i] = max(mx[i], bb.maxPoint.asArray()[i])
    return [round(v * 10, 2) for v in mn], [round(v * 10, 2) for v in mx]


def sync_params(app, design):
    """Copy every user parameter from the open 00_Variables document into `design`:
    add missing ones by value, then set expressions (two passes to settle dependency order)."""
    src = adsk.fusion.Design.cast(doc(app, '00_Variables').products.itemByProductType('DesignProductType'))
    up = design.userParameters
    rows = [(p.name, p.expression, p.unit, p.comment, p.value) for p in src.userParameters]
    for n, e, u, c, v in rows:
        if not up.itemByName(n):
            up.add(n, adsk.core.ValueInput.createByReal(v), u, c)
    errs = []
    for _ in range(2):
        errs = []
        for n, e, u, c, v in rows:
            p = up.itemByName(n)
            if p.expression != e:
                try:
                    p.expression = e
                except RuntimeError as ex:
                    errs.append((n, str(ex)[:80]))
            p.comment = c
    bad = [n for n, e, u, c, v in rows if abs(up.itemByName(n).value - v) > 1e-7]
    return errs, bad


def analyze(root, dfile, axis):
    o = root.occurrences.addByInsert(dfile, adsk.core.Matrix3D.create(), True)
    info = axis_info(o.component, axis)
    o.deleteMe()
    return info


def kill(root, name):
    """Remove a place()d part (joint, joint origin, occurrence) or an as-built one by joint name."""
    for coll in (root.joints, root.asBuiltJoints):
        for j in list(coll):
            try:
                if j.name != name:
                    continue
                o = j.occurrenceOne; j.deleteMe(); o.deleteMe()
            except RuntimeError:      # already deleted with a host occurrence
                continue
    for jo in list(root.jointOrigins):
        if jo.name == 'JO_' + name:
            jo.deleteMe()


def place_matrix(root, dfile, name, M, host):
    """Insert dfile at world matrix M and hold it with an as-built rigid joint to occurrence `host` (it then follows
    the host). For parts that need an arbitrary rotation (REX clocking found by a scan)."""
    o = root.occurrences.addByInsert(dfile, M, True)
    o.isGroundToParent = False
    o = root.occurrences.item(root.occurrences.count - 1)
    o.transform2 = M
    ab = root.asBuiltJoints.createInput(o, host, None)
    ab.setAsRigidJointMotion()
    root.asBuiltJoints.add(ab).name = name
    return o


def rex_scan(app, W_part, W_fixed, axis, pt_cm, angles):
    """Overlap (mm^3) of body list W_part turned by each angle (deg) about `axis` through pt_cm against W_fixed."""
    import math
    tb = adsk.fusion.TemporaryBRepManager.get()
    res = []
    for a in angles:
        R = adsk.core.Matrix3D.create()
        R.setToRotation(math.radians(a), adsk.core.Vector3D.create(*axis), adsk.core.Point3D.create(*pt_cm))
        cp = []
        for b in W_part:
            x = tb.copy(b); tb.transform(x, R); cp.append(x)
        res.append((a, round(overlap(cp, W_fixed)[0], 3)))
    return res


def reclock(app, root, dfile, name, host_name, axis, pt_cm, angle):
    """Re-seat the part held by joint `name` turned by angle (deg) about axis through pt_cm; as-built to host."""
    import math
    occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    M = occ[name].transform2.copy()
    R = adsk.core.Matrix3D.create()
    R.setToRotation(math.radians(angle), adsk.core.Vector3D.create(*axis), adsk.core.Point3D.create(*pt_cm))
    M.transformBy(R)
    kill(root, name)
    occ = {j.name: j.occurrenceOne for j in list(root.joints) + list(root.asBuiltJoints)}
    return place_matrix(root, dfile, name, M, occ[host_name])
