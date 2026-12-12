"""Colour every body of a part file (printed parts: orange). Load after the prelude (uses open_top, robot_folder)."""
import adsk.core, adsk.fusion

ORANGE = (255, 106, 0)


def _base(app):
    for libname in ('Fusion Appearance Library', 'Fusion 360 Appearance Library'):
        lib = app.materialLibraries.itemByName(libname)
        if not lib:
            continue
        for i in range(lib.appearances.count):
            a = lib.appearances.item(i)
            if a.name.startswith('Plastic - Matte') or a.name.startswith('Plastic - Glossy'):
                return a
        if lib.appearances.count:
            return lib.appearances.item(0)
    return None


def orange(app, des, name='Print Orange (PETG-CF)'):
    a = des.appearances.itemByName(name)
    if a:
        return a
    a = des.appearances.addByCopy(_base(app), name)
    for p in a.appearanceProperties:
        if p.objectType == adsk.core.ColorProperty.classType() and p.name in ('Color', 'Colour', 'Diffuse', 'Base Color'):
            p.value = adsk.core.Color.create(ORANGE[0], ORANGE[1], ORANGE[2], 0)
    for p in a.appearanceProperties:   # fallback: first colour property
        if p.objectType == adsk.core.ColorProperty.classType():
            c = adsk.core.ColorProperty.cast(p)
            if c.value.red != ORANGE[0]:
                c.value = adsk.core.Color.create(ORANGE[0], ORANGE[1], ORANGE[2], 0)
            break
    return a


def paint_file(app, name, folder='02_Printed'):
    d = open_top(app, name, folder)
    des = adsk.fusion.Design.cast(d.products.itemByProductType('DesignProductType'))
    a = orange(app, des)
    n = 0
    for c in des.allComponents:
        for b in c.bRepBodies:
            if b.appearance is None or b.appearance.name != a.name:
                b.appearance = a; n += 1
    if n:
        d.save('printed part: orange')
    d.close(False)
    return n
