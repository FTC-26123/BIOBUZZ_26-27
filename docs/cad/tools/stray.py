"""Stray-part detector (what the eye sees vs where the joints say a part is).

A vendor STEP sub-occurrence that is not grounded to its parent is DRAWN at the referencing assembly's origin although
its transform chain (used by geom_check / checkc) puts it in the right place, so interference and support checks pass
while a loose pod / lid floats in the middle of the robot (found in C4). Run after every vendor insert:

    strays(design) -> (leaf count, [(occurrence path, mm off)])   must be []

Fix: open the vendor file top-level, vendor_import.audit(app), MCP save, refresh references.
"""
import adsk.core, adsk.fusion


def strays(design, tol=0.5):
    bad = []; n = 0
    for o in design.rootComponent.allOccurrences:
        if o.childOccurrences.count or not o.bRepBodies.count:
            continue
        n += 1
        m = adsk.core.Matrix3D.create(); x = o
        while x is not None:
            m.transformBy((x.nativeObject or x).transform2); x = x.assemblyContext
        nb = o.component.bRepBodies.item(0).boundingBox
        c = adsk.core.Point3D.create((nb.minPoint.x + nb.maxPoint.x) / 2, (nb.minPoint.y + nb.maxPoint.y) / 2,
                                     (nb.minPoint.z + nb.maxPoint.z) / 2)
        c.transformBy(m)
        pb = o.bRepBodies.item(0).boundingBox
        d = max(abs((pb.minPoint.asArray()[i] + pb.maxPoint.asArray()[i]) / 2 - c.asArray()[i]) for i in range(3)) * 10
        if d > tol:
            bad.append((o.fullPathName, round(d, 1)))
    return n, bad
