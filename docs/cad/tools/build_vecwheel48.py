"""Build the 48 mm vectoring (mecanum) intake wheel from the D Bro "8mm Rex FTC Vectored Intake Wheels" remix.

Source: Printables, D Bro, CC BY 4.0 (based on "FTC Vectored Intake Wheels" by Mathijs). Only the source's
8mm-rex-wheel-base-l.step and roller.step are used (its R file and assembly were exported ~7 % oversize).

What it does:
  * scales the half and roller uniformly so the wheel's outer diameter is 48.0 mm (goBILDA 3613-4008-0048 Gecko)
  * replaces the bore with an 8 mm REX hex bore, opened to 7.40 mm across flats for PLA (shaft and Gecko: 7.00)
  * re-cuts the M4 joint at full size (not scaled): 4.3 mm holes, SHCS counterbore, M4 nylock hex pocket
  * writes the left-hand half, its mirror (right-hand half), the roller and both assembled wheels

Run:  <venv-with-cadquery>/python -I build_vecwheel48.py <source_dir> <out_dir>
"""
import math
import sys

import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Surface

SRC, OUT = sys.argv[1].rstrip("/\\") + "/", sys.argv[2].rstrip("/\\") + "/"

OD_TARGET = 48.0          # Gecko 48 mm
# Source rolling diameter: max radial reach of the 8 placed rollers (the 45 deg tilted ends reach past
# centre radius + roller radius). Measured from the tessellated source assembly.
OD_SOURCE = 54.880
S = OD_TARGET / OD_SOURCE

HALF_W0 = 14.37           # source half thickness (mating face y=0, outer face y=-14.37)
HALF_W = HALF_W0 * S
SCREW_X0 = 10.5           # source M4 positions (x = +/-10.5, z = 0)
SX = SCREW_X0 * S

# REX bore. The Gecko's nominal is 7.00 across flats (= the shaft); PLA prints holes small, and a 7.20 test hub
# did not fit on the P1S, so the printed wheel uses 7.40 (0.2 mm per side).
BORE_AF = 7.40

# M4 joint (full size, PLA clearances). Screw: goBILDA M4 x 20 SHCS + M4 nylock.
HOLE_D = 4.0              # plain unthreaded M4 hole (team standard; prints as a snug fit)
HEAD_CB_D = 8.0           # M4 SHCS head 7.0
HEAD_SEAT_Y = -8.2        # counterbore floor (outer face at -HALF_W)
NUT_AF = 7.25             # M4 nylock 7.0 AF, press fit in PLA
NUT_SEAT_Y = -6.6         # pocket floor; the nut is 5.0 tall
STEP_OPT = {"write_pcurves": False}  # 3x smaller STEP; Fusion times out on the default export
PLUG_R = 3.8              # covers the scaled source screw features; 4.1 crowds rollers 1 and 5


def hex_prism(af, y0, y1, cx=0.0, cz=0.0):
    """Hex prism along Y, flats perpendicular to X (flat faces the wheel axis / the screws)."""
    r = af / math.sqrt(3)  # circumradius
    # corners at 30, 90, ... deg -> flats perpendicular to X
    pts = [(cx + r * math.cos(math.radians(a + 30)), cz + r * math.sin(math.radians(a + 30))) for a in range(0, 360, 60)]
    # plane normal +Y: local (u, v) = (x, -z)
    wp = cq.Workplane(cq.Plane(origin=(0, y0, 0), xDir=(1, 0, 0), normal=(0, 1, 0)))
    return wp.polyline([(p[0], -p[1]) for p in pts]).close().extrude(y1 - y0).val()


def cyl_y(r, y0, y1, cx=0.0, cz=0.0):
    return cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(cx, y0, cz), cq.Vector(0, 1, 0))


def build_half():
    half = cq.importers.importStep(SRC + "8mm-rex-wheel-base-l.step").val().scale(S)
    y_out = -HALF_W
    # plug the scaled bore and the scaled screw features
    half = half.fuse(cyl_y(4.6, y_out, 0))
    for x in (SX, -SX):
        half = half.fuse(cyl_y(PLUG_R, y_out, 0, x, 0))
    half = half.clean()
    # Gecko REX bore
    half = half.cut(hex_prism(BORE_AF, y_out - 1, 1))
    # M4 holes
    for x in (SX, -SX):
        half = half.cut(cyl_y(HOLE_D / 2, y_out - 1, 1, x, 0))
    # +X: SHCS counterbore from the outer face; -X: nylock pocket from the outer face
    half = half.cut(cyl_y(HEAD_CB_D / 2, y_out - 1, HEAD_SEAT_Y, SX, 0))
    half = half.cut(hex_prism(NUT_AF, y_out - 1, NUT_SEAT_Y, -SX, 0))
    return half.clean()


def roller_placements(half):
    """Return (centre, axis) for each roller from the half's 8 pin axes."""
    out = []
    for f in half.Faces():
        if f.geomType() != "CYLINDER":
            continue
        cy = BRepAdaptor_Surface(f.wrapped).Cylinder()
        if abs(cy.Radius() - 1.9 * S) > 0.05:
            continue
        a = cy.Axis()
        p = cq.Vector(a.Location().X(), a.Location().Y(), a.Location().Z())
        d = cq.Vector(a.Direction().X(), a.Direction().Y(), a.Direction().Z()).normalized()
        t = -p.y / d.y
        out.append((p + d * t, d))
    return out


def place_roller(roller, c, d):
    y = cq.Vector(0, 1, 0)
    ax = y.cross(d)
    ang = math.degrees(math.acos(max(-1, min(1, y.dot(d)))))
    r = roller.rotate(cq.Vector(0, 0, 0), ax, ang) if ax.Length > 1e-9 else roller
    return r.translate(c)


def main():
    half_l = build_half()
    roller = cq.importers.importStep(SRC + "roller.step").val().scale(S)
    half_r = half_l.mirror("YZ")  # mirror across a plane through the axis: opposite-hand half

    # assembled left-hand wheel: second half is the same part turned 180 deg about Z
    second = half_l.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180)
    rollers = [place_roller(roller, c, d) for c, d in roller_placements(half_l)]
    wheel_l = [half_l, second] + rollers
    wheel_r = [s.mirror("YZ") for s in wheel_l]

    cq.exporters.export(cq.Workplane().add(half_l), OUT + "30-VecWheel48-Half-L.step", opt=STEP_OPT)
    cq.exporters.export(cq.Workplane().add(half_r), OUT + "30-VecWheel48-Half-R.step", opt=STEP_OPT)
    cq.exporters.export(cq.Workplane().add(roller), OUT + "30-VecWheel48-Roller.step", opt=STEP_OPT)
    for nm, sh in (("Half-L", half_l), ("Half-R", half_r), ("Roller", roller)):
        cq.exporters.export(cq.Workplane().add(sh), OUT + f"30-VecWheel48-{nm}.stl", tolerance=0.01, angularTolerance=0.1)
    for nm, parts in (("L", wheel_l), ("R", wheel_r)):
        asm = cq.Assembly()
        for i, p in enumerate(parts):
            asm.add(p, name=f"{'half' if i < 2 else 'roller'}_{i}")
        asm.export(OUT + f"30-VecWheel48-Assembly-{nm}.step", write_pcurves=False)
    print("scale", round(S, 5), "half width", round(HALF_W, 3), "screw x", round(SX, 3), "rollers", len(rollers))


if __name__ == "__main__":
    main()
