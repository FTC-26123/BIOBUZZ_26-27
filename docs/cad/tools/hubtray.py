"""Expansion Hub tray (decision #63). Load after the prelude. Builds `02_Printed/70-HubTray-EH` in robot coordinates.

REV-31-1153 stands at the rear (X -111..32, Y -184..-154.5, Z 68..171, ports up). Its four M3 holes (X -103.5 / 24.5,
Z 75.5 / 163.5, 128 x 88 pattern) sit in its back face (Y -184). The tray: a 4 mm PETG-CF plate behind the hub with four
10 mm integral standoff bosses (screw heads in 6.2 mm counterbores at the plate's rear face, M3 x 20 into the hub), top
and bottom ribs, and a thick ear on the left that sits flat on the rear face of the rear-left 1120 channel
(10_Chassis, flange Y -191.6..-189.1) and is bolted with 4 x goBILDA M4 (2802-0004-0016 + 2812-0004-0007 nylocks inside
the channel) through its 8 mm hole grid. Parameters live in 00_Variables (HT_*); `build(design, UM)` reads them there.
"""
import adsk.core, adsk.fusion

VARS = [
    ('HT_YR', '-198 mm', '#63 hub tray plate rear face Y'),
    ('HT_T', '4 mm', '#63 hub tray plate thickness'),
    ('HT_BOSS_L', '10 mm', '#63 standoff boss length (plate front -> hub back face -184)'),
    ('HT_X0', '-138 mm', '#63 hub tray left end (ear); clear of the rear brace nuts at X -144.7..-139.6'),
    ('HT_X1', '38 mm', '#63 hub tray right end'),
    ('HT_Z0', '66 mm', '#63 hub tray bottom'),
    ('HT_Z1', '173 mm', '#63 hub tray top'),
    ('HT_EAR_X1', '-108 mm', '#63 ear right edge'),
    ('HT_EAR_Z0', '100 mm', '#63 ear bottom'),
    ('HT_EAR_Z1', '180 mm', '#63 ear top'),
    ('HT_EAR_YF', '-191.6 mm', '#63 ear front face = rear face of the 1120 channel flange'),
    ('HT_RIB_D', '6 mm', '#63 rib depth behind the plate (brace splice is 7.6 mm further back)'),
    ('HT_RIB_T', '3 mm', '#63 rib thickness'),
]
HUB_BACK_Y = -184.0
# the 4th hub hole (-103.5, 163.5) is not used: it lies behind the rear-left channel's flange (X -148..-100, Y -191.6..-189.1),
# so no boss / screw can pass there; the hub is held by 3 M3 screws + the tray plate
HUB_HOLES = [(-103.5, 75.5), (24.5, 75.5), (24.5, 163.5)]
# relief for the rear-brace splice screws / nylocks (X +/-6..14, Y -214..-197.8, Z 64..92)
RELIEF = (-17.0, 17.0, -206.0, -196.8, 62.0, 95.0)
EAR_HOLES = [(-131.6, 108.0), (-115.6, 108.0), (-131.6, 164.0), (-115.6, 164.0)]
# relief for the rear-left brace screw tips (X -138..-135.8, Z 66..90)
RELIEF2 = (-139.0, -133.0, -200.0, -192.0, 62.0, 93.0)


def _E(um):
    return lambda e: um.evaluateExpression(e, 'mm') * 10


def build(design, um=None):
    root = design.rootComponent
    E = _E(um or design.unitsManager)
    P = adsk.core.Point3D.create; V = adsk.core.Vector3D.create
    tb = adsk.fusion.TemporaryBRepManager.get()
    U, D = adsk.fusion.BooleanTypes.UnionBooleanType, adsk.fusion.BooleanTypes.DifferenceBooleanType

    def box(x0, x1, y0, y1, z0, z1):
        c = P((x0 + x1) / 20, (y0 + y1) / 20, (z0 + z1) / 20)
        return tb.createBox(adsk.core.OrientedBoundingBox3D.create(c, V(1, 0, 0), V(0, 1, 0), (x1 - x0) / 10, (y1 - y0) / 10, (z1 - z0) / 10))

    def cyl(x, z, y0, y1, d):
        return tb.createCylinderOrCone(P(x / 10, y0 / 10, z / 10), d / 20, P(x / 10, y1 / 10, z / 10), d / 20)
    yr, t, bl = E('HT_YR'), E('HT_T'), E('HT_BOSS_L')
    yf = yr + t                                  # plate front face
    x0, x1, z0, z1 = E('HT_X0'), E('HT_X1'), E('HT_Z0'), E('HT_Z1')
    rd, rt, yef = E('HT_RIB_D'), E('HT_RIB_T'), E('HT_EAR_YF')
    body = box(x0, x1, yr, yf, z0, z1)
    tb.booleanOperation(body, box(x0, x1, yr - rd, yr, z0, z0 + rt), U)
    tb.booleanOperation(body, box(x0, x1, yr - rd, yr, z1 - rt, z1), U)
    tb.booleanOperation(body, box(x0, E('HT_EAR_X1'), yr, yef, E('HT_EAR_Z0'), E('HT_EAR_Z1')), U)
    for x, z in HUB_HOLES:
        tb.booleanOperation(body, cyl(x, z, yf - 0.5, yf + bl, 8.0), U)
    for x, z in HUB_HOLES:
        tb.booleanOperation(body, cyl(x, z, yr - 0.5, yf + bl + 0.5, 3.4), D)
        tb.booleanOperation(body, cyl(x, z, yr - 0.5, yr + 3.0, 6.2), D)
    for x, z in EAR_HOLES:
        tb.booleanOperation(body, cyl(x, z, yr - 0.5, yef + 0.5, 4.3), D)
    tb.booleanOperation(body, box(*RELIEF), D)
    tb.booleanOperation(body, box(*RELIEF2), D)
    bf = root.features.baseFeatures.add()
    bf.startEdit()
    root.bRepBodies.add(body, bf)
    bf.finishEdit()
    body = root.bRepBodies.item(0)
    body.name = '70-HubTray-EH'
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in ('PETG', 'Plastic', 'ABS Plastic'):
        m = lib.materials.itemByName(n) if lib else None
        if m:
            body.material = m
            break
    root.partNumber = '26123-70-01'
    root.description = ('Expansion Hub tray (#63), PETG-CF: plate + 4 standoff bosses for the REV-31-1153 M3 holes, ribs, '
                        'ear bolted 2 x 2 M4 to the rear-left 1120 channel. Rebuild with hubtray.build')
    return body
