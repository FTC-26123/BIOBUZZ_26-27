// Full-width thin flower ramp for FTC 26123 (BIOBUZZ 2026-27)
// Same idea as the reference robot's pink ramp and our FlowerIntake.3mf: a knife-edge wedge that lies
// flat on the tiles across the WHOLE intake, carried by two side arms clamped to the bumper tube,
// which ONE Axon MAX+ turns.
// Thin: 8 mm tall x 40 mm deep (old FlowerIntake was 16.4 x 75.8 mm).
//
// Open in OpenSCAD (free, openscad.org), set `part`, press F6, File > Export > STL.
// Bar halves: print flat on the base, knife edge on the bed. PETG or CF-PETG, 4 walls, 40 % infill.
// Arms: print on their side so the foot tab is strong. All dimensions in mm.

part = "assembly";      // "bar_half", "arm", "splice", or "assembly" (preview)

/* ---------------- bar (two identical halves) ---------------- */
bar_total  = 370;       // whole bar, about 14.6 in: between the curled side-wall noses
half_len   = bar_total/2;   // 185 mm per half
depth      = 40;        // back to knife edge
height     = 8;         // thin
flat       = 10;        // flat strip at the back that carries the bolts
tip        = 0.6;       // printable knife edge
// slope = atan(height / (depth - flat)) = ~15 deg, same as FlowerIntake.3mf
hole_d     = 4.3;       // M4 clearance (vertical, through the flat strip)
hole_pitch = 8;         // goBILDA grid
end_holes  = [8, 16];   // from each end of a half: arm foot at the outer end, splice at the inner end

module bar_half() {
  difference() {
    rotate([90,0,90]) linear_extrude(half_len)
      polygon([[0,0],[depth,0],[depth,tip],[flat,height],[0,height]]);
    for (x = concat(end_holes, [for (e=end_holes) half_len-e]))
      translate([x, flat/2, -1]) cylinder(d=hole_d, h=height+2, $fn=28);
  }
}

/* ---------------- splice plate (joins the two halves at the centre) ---------------- */
module splice() {
  difference() {
    translate([-24,0,0]) cube([48, flat, 3]);
    for (x=[-16,-8,8,16]) translate([x, flat/2, -1]) cylinder(d=hole_d, h=5, $fn=28);
  }
}

/* ---------------- side arm (one each side, mirror for the other) ---------------- */
// ONE Axon MAX+ drives the 1/2 in front bumper tube (1:1 GT2 belt); both arms CLAMP onto the tube ends,
// so both sides move together and the bar cannot twist.
arm_len    = 150;       // tube axis to bar bolts, about 5.9 in
arm_w      = 20;
arm_t      = 8;
tube_d     = 12.9;      // 1/2 in (12.7 mm) aluminum tube + clearance
clamp_od   = 26;

module arm() {
  difference() {
    union() {
      hull() {
        cylinder(d=clamp_od, h=arm_t, $fn=48);
        translate([arm_len,0,0]) cylinder(d=arm_w, h=arm_t, $fn=48);
      }
      // foot tab at the bar end, perpendicular to the arm; the bar's flat strip bolts to it
      translate([arm_len-12, -arm_w/2, 0]) cube([24, arm_w, arm_t+14]);
    }
    cylinder(d=tube_d, h=arm_t*3, center=true, $fn=48);                    // tube bore
    translate([-clamp_od/2-1, -0.75, -1]) cube([clamp_od/2, 1.5, arm_t+2]); // clamp slit
    translate([-clamp_od/2+3, 0, arm_t/2]) rotate([90,0,0]) cylinder(d=3.3, h=clamp_od, center=true, $fn=20); // M3 pinch bolt
    for (dx=[-4,4]) translate([arm_len+dx, 0, arm_t+7]) rotate([90,0,0]) cylinder(d=4.3, h=arm_w*2, center=true, $fn=24);
  }
}

if (part=="bar_half") bar_half();
else if (part=="arm") arm();
else if (part=="splice") splice();
else {
  color("hotpink") bar_half();
  color("hotpink") translate([half_len,0,0]) bar_half();
  color("silver")  translate([half_len,0,height]) splice();
  color("dimgray") translate([0, depth+40, 0]) arm();
  color("dimgray") translate([0, depth+80, 0]) mirror([0,1,0]) arm();
}
