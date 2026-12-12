import adsk.core, adsk.fusion, sys, time, math, traceback
TOOLS = 'C:/GitHub/BIOBUZZ_26-27/docs/cad/tools'
def load(*names):
    g = {}
    for n in names:
        exec(compile(open(TOOLS + '/' + n + '.py', encoding='utf-8').read(), n + '.py', 'exec'), g)
    return g
def robot_folder(app):
    for i in range(app.documents.count):
        d = app.documents.item(i)
        if d.dataFile and d.name.split(' v')[0] in ('99_Robot_Top', '10_Chassis', '30_Intake', '00_Variables', '40_Transfer'):
            return d.dataFile.parentFolder
    proj = [p for p in app.data.dataProjects if p.name == 'FTC'][0]
    return [f for f in proj.rootFolder.dataFolders if f.name == '26123-BIOBUZZ-Robot'][0]


def open_top(app, name, folder=None):
    """Open (top-level) and activate a robot file by name; folder like '03_Sheet' or '01_Vendor/goBILDA'."""
    for d in app.documents:
        if d.name.split(' v')[0] == name and is_top(d):
            d.activate(); return d
    f = robot_folder(app)
    for part in (folder.split('/') if folder else []):
        f = [x for x in f.dataFolders if x.name == part][0]
    df = [x for x in f.dataFiles if x.name == name][0]
    d = app.documents.open(df, True)
    d.activate()
    return d
def is_top(d):
    try:
        d.documentReferences
        return True
    except Exception:
        return False


def activate(app, prefix):
    hits = [app.documents.item(i) for i in range(app.documents.count) if app.documents.item(i).name.startswith(prefix)]
    top = [d for d in hits if is_top(d)]
    if not hits:
        raise RuntimeError('not open: ' + prefix)
    d = (top or hits)[0]
    d.activate()
    return d
def refresh_refs(doc):
    done = []
    for _ in range(40):
        refs = doc.documentReferences
        hit = None
        for i in range(refs.count):
            r = refs.item(i)
            if r.isOutOfDate:
                hit = r; break
        if hit is None:
            break
        done.append((hit.dataFile.name, hit.version, hit.dataFile.latestVersionNumber))
        hit.getLatestVersion()
    return done
def new_part(app, g, folder_name, name, builder, desc):
    robot = robot_folder(app)
    folder = robot
    for part in folder_name.split('/'):
        folder = g['_sub'](folder, part)
    have = [folder.dataFiles.item(j).name for j in range(folder.dataFiles.count)]
    if name in have:
        return None, 'exists'
    nd = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(nd.products.itemByProductType('DesignProductType'))
    errs, bad = g['sync_params'](app, des)
    res = builder(des)
    info = []
    for b in des.rootComponent.bRepBodies:
        bb = b.boundingBox
        info.append((b.name, [round(v * 10, 2) for v in bb.minPoint.asArray()], [round(v * 10, 2) for v in bb.maxPoint.asArray()], round(b.volume * 1000, 1)))
    nd.saveAs(name, folder, desc, '')
    return des, (errs, bad, info)
def close_untitled(app):
    out = []
    for d in list(app.documents):
        if not d.dataFile:
            out.append(d.name); d.close(False)
    return out
