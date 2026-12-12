"""03_Sheet/10-DeckPlate holes for the pod uprights (handoff step D). Needs pod_plate in the same globals (_hole).

Deck-local frame (unchanged from the existing file): X = world X, Y = world Y - (DECK_Y_F + DECK_Y_R) / 2,
top face at z 0, plate extends -Z. Holes: M4 clearance over each quad block's deck-face tapped holes, i.e. at
block-local (+/-QB_HOLE_R, 0) / (0, +/-QB_HOLE_R) about each upright centre (+/-UPRIGHT_X, UPRIGHT_Y_F/R).
"""
import adsk.core, adsk.fusion

YC = '(DECK_Y_F + DECK_Y_R) / 2'


def deck_holes():
    out = []
    for sx in ('', '-'):
        for uy in ('UPRIGHT_Y_F', 'UPRIGHT_Y_R'):
            x = '%sUPRIGHT_X' % sx
            y = '%s - %s' % (uy, YC)
            out += [('%s + QB_HOLE_R' % x, y), ('%s - QB_HOLE_R' % x, y),
                    (x, '%s + QB_HOLE_R' % y), (x, '%s - QB_HOLE_R' % y)]
    return out


def rebuild_holes(design):
    root = design.rootComponent
    tl = design.timeline
    # remove the rail-era hole sketch and its cut
    for f in list(root.features.extrudeFeatures):
        if f.name.startswith('UprightHoles'):
            f.deleteMe()
    for s in list(root.sketches):
        if s.name.startswith('UprightHoles'):
            s.deleteMe()
    um = design.unitsManager
    sk = root.sketches.add(root.xYConstructionPlane)
    sk.name = 'UprightHoles'
    sk.isComputeDeferred = True
    for x, y in deck_holes():
        _hole(sk, um, x, y, 'M4_CLEAR_D')
    sk.isComputeDeferred = False
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        if p.areaProperties().area < 1.0:   # cm^2: the 16 small circles
            profs.add(p)
    ext = root.features.extrudeFeatures
    ei = ext.createInput(profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ei.setOneSideExtent(adsk.fusion.ThroughAllExtentDefinition.create(),
                        adsk.fusion.ExtentDirections.NegativeExtentDirection)
    ei.participantBodies = [root.bRepBodies.item(0)]
    f = ext.add(ei)
    f.name = 'UprightHoles'
    return sk.isFullyConstrained, profs.count
