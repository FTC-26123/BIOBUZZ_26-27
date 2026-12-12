"""#59 vectoring wheels from AMGD's "Vectored Intake Wheels for FRC" (Printables, CC BY 4.0 — credit AMGD), remixed:
two identical printed halves (the second turned 180 deg about a radial axis) + 8 printed rollers on the halves' pins,
2 x M4 bolts + nuts through the halves (as designed), scaled to Ø72 (= the Gecko contact) and keyed to our 8 mm REX
shaft by a printed 1/2"-hex -> REX sleeve. Left wheel = mirror image (the designer's instruction for the other
vector). Local frame: wheel axis = local Y, centred. Load after shooter.py (hexx-style helper rebuilt here)."""
import math
import adsk.core, adsk.fusion

OD_TARGET = 72.0


def _bodies(app, vol):
    for d in app.documents:
        try:
            des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
        except Exception:
            continue
        bs = [b for c in des.allComponents for b in c.bRepBodies]
        if len(bs) == 1 and abs(bs[0].volume * 1000 - vol) < 1:
            return bs[0]
    raise RuntimeError('import not open: %.1f' % vol)


def _M(cols, o=(0, 0, 0)):
    M = adsk.core.Matrix3D.create()
    V = adsk.core.Vector3D.create
    M.setWithCoordinateSystem(adsk.core.Point3D.create(*o), V(*cols[0]), V(*cols[1]), V(*cols[2]))
    return M


def assemble(app, half_vol=10059.4, roller_vol=2161.0):
    """TemporaryBRep bodies (cm) of the unscaled wheel: [halfA, halfB, roller x8], plus the native OD (mm)."""
    tb = adsk.fusion.TemporaryBRepManager.get()
    H = _bodies(app, half_vol); R = _bodies(app, roller_vol)
    a = tb.copy(H)
    b = tb.copy(H); tb.transform(b, _M(((1, 0, 0), (0, -1, 0), (0, 0, -1))))     # 180 deg about X
    out = [a, b]
    pins = []
    for f in H.faces:
        g = f.geometry
        if g.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType and abs(g.radius * 10 - 1.9) < 0.01:
            o, ax = g.origin, g.axis
            t = -o.y / ax.y                                   # point on the pin axis in the mid-plane y = 0
            c = (o.x + t * ax.x, 0.0, o.z + t * ax.z)
            key = (round(c[0], 3), round(c[2], 3))
            if key not in [p[0] for p in pins]:
                pins.append((key, c, (ax.x, ax.y, ax.z)))
    od = 0.0
    for _, c, ax in pins:
        y = ax
        x = (y[1], -y[0], 0.0) if abs(y[2]) > 0.9 else (-y[2], 0.0, y[0])
        n = math.sqrt(sum(v * v for v in x)); x = tuple(v / n for v in x)
        z = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0])
        r = tb.copy(R); tb.transform(r, _M((x, y, z), c)); out.append(r)
        od = max(od, 2 * (math.hypot(c[0], c[2]) * 10 + 5.5))
    return out, od, len(pins)


def scaled(bodies, k, mirror=False):
    tb = adsk.fusion.TemporaryBRepManager.get()
    S = adsk.core.Matrix3D.create()
    S.setCell(0, 0, -k if mirror else k); S.setCell(1, 1, k); S.setCell(2, 2, k)
    out = []
    for b in bodies:
        c = tb.copy(b); tb.transform(c, S); out.append(c)
    return out


def sleeve(width, af_out, rex_af=7.15, rex_r=4.1):
    """1/2"-hex (scaled) outside, 8 mm REX inside, along local Y (cm bodies)."""
    tb = adsk.fusion.TemporaryBRepManager.get()
    P = adsk.core.Point3D.create; V = adsk.core.Vector3D.create
    def hexy(af, h, ang0):
        w = af / math.sqrt(3); s = None
        for k in range(3):
            a = ang0 + k * math.pi / 3
            bx = tb.createBox(adsk.core.OrientedBoundingBox3D.create(P(0, 0, 0), V(math.cos(a), 0, math.sin(a)), V(0, 1, 0), af / 10, h / 10, w / 10))
            if s is None:
                s = bx
            else:
                tb.booleanOperation(s, bx, adsk.fusion.BooleanTypes.UnionBooleanType)
        return s
    s = hexy(af_out, width, 0.0)
    bore = hexy(rex_af, width + 2, 0.0)
    tb.booleanOperation(bore, tb.createCylinderOrCone(P(0, -(width + 2) / 20, 0), rex_r / 10, P(0, (width + 2) / 20, 0), rex_r / 10),
                        adsk.fusion.BooleanTypes.IntersectionBooleanType)
    tb.booleanOperation(s, bore, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return s


def build(design, bodies, side, k, width):
    root = design.rootComponent
    bf = root.features.baseFeatures.add(); bf.startEdit()
    names = ['HalfA', 'HalfB'] + ['Roller%d' % i for i in range(1, len(bodies) - 1)]
    for b, n in zip(bodies, names):
        root.bRepBodies.add(b, bf).name = n
    root.bRepBodies.add(sleeve(width, 13.0 * k - 0.2), bf).name = 'HexSleeve'
    bf.finishEdit()
    root.partNumber = '26123-30-0' + ('7' if side > 0 else '8')
    root.description = ('#59 vectoring wheel (%s) - remix of AMGD "Vectored Intake Wheels for FRC" (Printables, CC BY 4.0), scaled %.3f '
                        'to Ø72: 2 printed halves + 8 printed rollers, 2 x M4 bolts + nuts, printed 1/2"-hex to 8 mm REX sleeve'
                        % ('right' if side > 0 else 'left, mirrored', k))
    return root
