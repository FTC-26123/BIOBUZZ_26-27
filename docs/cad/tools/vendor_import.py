"""Import an official vendor STEP once into 01_Vendor/<vendor>/ and ground every sub-occurrence (#26).

Load after fusion_helpers (uses _sub). Long STEPs (> 20 MB) exceed the MCP 60 s budget: call start() in one call,
then finish() in a later call once the document exists (the import keeps running after a timeout).

    start(app, step_path)                      -> imports into a new document (it becomes active)
    finish(app, robot, vendor, name)           -> grounds sub-occurrences, saves into 01_Vendor/<vendor>/<name>
    check_saved(app, robot, vendor, name)      -> latestVersionNumber of the saved file (confirm in a later call)
"""
import adsk.core, adsk.fusion


def start(app, step_path):
    im = app.importManager
    opt = im.createSTEPImportOptions(step_path)
    return im.importToNewDocument(opt)


def ground_all(design):
    """Every occurrence at every level gets isGroundToParent = True (#26). Do NOT set isGrounded afterwards: at the
    root it switches isGroundToParent back off for some occurrences, and a referencing assembly then draws those
    sub-parts at its own origin (the stray pod / Pinpoint lid found in C4). Returns (changed, still not grounded)."""
    def bad():
        return [o for c in list(design.allComponents) for o in list(c.occurrences) if not o.isGroundToParent]
    n = 0
    for _ in range(2000):      # one at a time: setting the flag reorders the collections, a plain loop skips some
        b = bad()
        if not b:
            break
        b[0].isGroundToParent = True; n += 1
    return n, [o.name for o in bad()]


def finish(app, robot, vendor, name):
    d = app.activeDocument
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    n = ground_all(des)
    folder = _sub(_sub(robot, '01_Vendor'), vendor)
    d.saveAs(name, folder, 'official vendor STEP (%s), sub-occurrences grounded (#26)' % vendor, '')
    return n


def one(app, robot, step_path, vendor, name):
    """Import + ground + save in one call (small STEPs only). Leaves the new document open."""
    start(app, step_path)
    return finish(app, robot, vendor, name)


def audit(app):
    """Fix + report the ACTIVE vendor document (open it top-level first, then save with the MCP save)."""
    d = app.activeDocument
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    return (d.name,) + ground_all(des)


def close_saved(app, names):
    """Close imported vendor documents whose upload finished (isSaved and a dataFile with version >= 1)."""
    out = []
    for d in list(app.documents):
        if d.name in names and d.dataFile and d.dataFile.latestVersionNumber >= 1 and not d.isModified:
            out.append((d.name, d.dataFile.latestVersionNumber)); d.close(False)
    return out


def check_saved(app, robot, vendor, name):
    folder = _sub(_sub(robot, '01_Vendor'), vendor)
    f = _sub(folder, name, True)
    return f.latestVersionNumber
