"""HTD 5M belt on two equal pulleys (decision #14: goBILDA publishes no STEP for 3412 belts).
Local frame: pulley centres at (0,0) and (BELT_CD,0) in XY, width BELT_W centred on Z = 0.
Band from BELT_R_IN (land, sits on the pulley OD) to BELT_R_OUT (back). Teeth are not modelled.
Load after fusion_helpers; build_belt(design)."""
import adsk.core, adsk.fusion


def _stadium(root, um, r_expr, op, name, cd_expr='BELT_CD'):
    P = adsk.core.Point3D.create
    ev = lambda e: um.evaluateExpression(e, 'cm')
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = name
    dims = sk.sketchDimensions; cons = sk.geometricConstraints
    H = adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation
    r = ev(r_expr); cd = ev(cd_expr)
    c1 = sk.sketchCurves.sketchCircles.addByCenterRadius(sk.originPoint, r * 1.01)
    dims.addDiameterDimension(c1, P(r, r, 0)).parameter.expression = '2 * %s' % r_expr
    p2 = sk.sketchPoints.add(P(cd * 1.01, 0.02, 0))
    cons.addHorizontalPoints(sk.originPoint, p2)
    dims.addDistanceDimension(sk.originPoint, p2, H, P(cd / 2, -r - 0.5, 0)).parameter.expression = cd_expr
    c2 = sk.sketchCurves.sketchCircles.addByCenterRadius(p2, r * 1.01)
    cons.addEqual(c1, c2)
    # tangent lines top and bottom close the stadium
    for s in (1, -1):
        ln = sk.sketchCurves.sketchLines.addByTwoPoints(P(0, s * r, 0), P(cd, s * r, 0))
        cons.addCoincident(ln.startSketchPoint, c1); cons.addCoincident(ln.endSketchPoint, c2)
        cons.addTangent(ln, c1); cons.addTangent(ln, c2)
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ei = root.features.extrudeFeatures.createInput(profs, op)
    ei.setSymmetricExtent(adsk.core.ValueInput.createByString('BELT_W'), True)
    return sk, root.features.extrudeFeatures.add(ei)


def build_belt(design, cd_expr='BELT_CD', name='3412-0009-0275'):
    um = design.unitsManager
    root = design.rootComponent
    sk1, f1 = _stadium(root, um, 'BELT_R_OUT', adsk.fusion.FeatureOperations.NewBodyFeatureOperation, 'BeltBack', cd_expr)
    sk2, f2 = _stadium(root, um, 'BELT_R_IN', adsk.fusion.FeatureOperations.CutFeatureOperation, 'BeltLand', cd_expr)
    body = f1.bodies.item(0)
    body.name = name
    lib = adsk.core.Application.get().materialLibraries.itemByName('Fusion Material Library')
    for n in ('Rubber, Neoprene', 'Rubber'):
        m = lib.materials.itemByName(n) if lib else None
        if m:
            body.material = m
            break
    return body, sk1.isFullyConstrained and sk2.isFullyConstrained
