# 26123 BIOBUZZ robot: CAD build spec (POLLEN-only turret robot)

> **Zero collisions.** The 3D model on the concept page is a rough layout made of boxes and cylinders, and **some of its
> parts overlap**. Use it to understand intent, **never as geometry**. The real CAD must have **no interference at all**
> (section 0D).

The CAD agent (or a person) should be able to model the whole robot from this file, using **official vendor CAD only** for
every purchased part. The design intent comes from the concept page `docs/NEXT-ROBOT-CONCEPT.html`. If the two conflict,
this file wins, **unless the CAD agent proposes a change and the team approves it** (section 0A).

---

## 0. Rules for whoever builds the CAD

1. **Never model a purchased part by hand.** Import the vendor's STEP (or its official Onshape document) for every goBILDA,
   REV, Axon, Limelight and AndyMark part. Section 4 lists each one with SKU and download source. If an exact SKU can't be
   found, stop and list it under "Open items" (section 11). Don't substitute a look-alike.
2. **Custom parts** (3D printed, polycarbonate, cut aluminum) are modeled from scratch, but **only** from the dimensions in
   section 6, driven by the variables in section 2.
3. **One component per mechanism**, each a sub-assembly with its own origin (section 3). The top assembly only places
   sub-assemblies. Nothing is modeled in the top-level context.
   **Every printed part and every cut sheet part is its own part file** (`02_Printed/`, `03_Sheet/`) inserted into its
   assembly. Never model one in place inside an assembly.
4. **Everything is driven by variables** (section 2). No magic numbers inside sketches. If a vendor part's real size differs
   from an assumed number here (marked ⚠), update the variable and re-run the checks in section 10.
5. Units: **millimetres**. Angles in degrees.
6. **Exact, not simplified.** The CAD must match the real robot part for part. Every wheel, motor, servo, sensor,
   bearing, hub, belt, sprocket and screw is the **actual vendor model of the exact SKU** we use (section 4), at its real
   size, with no generic cylinders or look-alikes. Example: the intake uses **GripForce Gecko 72 mm, 30A black,
   3613-0014-0072**, and the drive uses **GripForce Mecanum 104 mm**, both from goBILDA's own STEP. A "simplified"
   display state for speed (section 13) may hide detail, but the underlying part is still the real one.
7. **Heavily parameterized.** Every size, position, angle, clearance and part choice that someone might want to change
   is a named variable in section 2. Derived values are written as formulas of other variables, and alternative parts
   are configurations. Changing one number must update the whole robot.
8. **Every printed part fits a 256 × 256 mm plate** (Bambu Lab A1, max part size `PRINT_MAX` = 250 mm in every
   direction). Anything longer is split into pieces joined with the secure joints in section 7A.
9. **Official goBILDA screws only** (section 7B), always secured with nylock nuts, captive nuts or threadlocker. No
   other brands, no wood screws, no glue as a structural joint.
10. **Easy to build once printed** (section 7C): parts locate themselves, only fit one way, use one hex-key size, and
    every mechanism bolts on as a module.
11. **Do it the proper way (section 0B).** No workarounds, hacks or "good enough for now" fixes.
    **And keep it simple:** use the fewest parts that do the job. Never add a moving mechanism (sled, slide, linkage) where
    a fixed part plus a lock works. If a simpler design meets the same requirement, it wins.
12. **Build one mechanism at a time, in small steps, in the order of section 12.** Finish and check each step before
   starting the next, and report at every checkpoint.

---

## 0A. Design authority: the CAD agent may override this spec, but asks first

The numbers here come from a concept model, not real CAD. The CAD agent (Fable 5.2) is **encouraged to make executive
decisions** that improve the build: changing measurements, positions, part choices, print splits, wall thicknesses or
mechanism details. It **must ask the team before applying any of them**.

**When to propose a change:** a real vendor STEP doesn't match an assumed number (⚠), something interferes, a check in
section 10 fails, a part won't print or assemble, or there's a clearly better design (stronger, lighter, simpler,
cheaper, easier to service).

**How to ask:** stop and send one message per decision, or a short batch, in this form:

> **Change #N — <area>**
> Spec says: … · Proposed: … · Why: … · Affects: (other parts, envelope, motor/servo count, rules) ·
> Options: A (proposed) / B (keep spec) / C (alternative, if any)

**Then:** wait for the team's answer. Don't apply the change and don't keep building on it until approved. Work on
unrelated parts while waiting. Once approved, update the variables (section 2), re-run section 10, and add a row to the
decision log below.

**Never change without asking, even if it seems obvious:** the 17.7 in start size and 23.7 in reach limits, the motor
and servo count (8 + 8, R503), POLLEN-only scope, use of official vendor CAD for purchased parts, and anything that
affects game-rule legality.

### Decision log (the CAD agent fills this in)

| # | Date | Area | Spec said | Changed to | Why | Approved by |
|---|---|---|---|---|---|---|
| 1 | 2026-11-14 | Rail length and position | `RAIL_LEN` 345.4 (next stock = 360), `RAIL_Y0` -213.4, `WHEEL_Y_F` 91.4 | 1120-0012-0312 (312 mm), `RAIL_Y0` -200.4 (rail Y -200.4 → +111.6), `WHEEL_Y_F` 87.6 (wheelbase 240) | Ø14 bearing bores are every 24 mm, so axles 243.8 apart can't both sit in a bore; a 360 mm rail would run under the vectoring wheels | Team |
| 2 | 2026-11-14 | Uprights | ≈ 136 mm, Z 76.2 → 211.1, `DECK_Z` 213.9 | 1120-0005-0144 (144 mm), `DECK_Z` = `RAIL_Z` + `CH_W`/2 + `UPRIGHT_LEN` + `PLATE_T` = 223.175 | 1120 stock is 120 or 144 mm, no 136 | Team |
| 3 | 2026-11-14 | Rail height, plate seating | `RAIL_Z` 52.1, belly plate centre Z 25.4, uprights from Z 76.2 | `RAIL_Z` = `WHEEL_Z` (52.0), belly plate top = rail bottom (Z 28.0), upright bottom = rail top (Z 76.0) | Axle must pass through the rail bore centre; spec left a 1.1 mm gap under a bolted plate | Team |
| 4 | 2026-11-14 | Belly plate width | 256.5 (X ±128.25) | `BELLY_W` 286.6 (X ±143.3) | Rail bottom-flange hole rows are at X ±129.3 and ±137.3; the spec plate reached neither | Team |
| 5 | 2026-11-15 | Upright positions, deck length | Uprights Y +25.4 / -167.6; deck Y -191.8 → +49.5 (241.3) | `UPRIGHT_Y_F` = `RAIL_Y0` + 9 × `BORE_PITCH` (15.6), `UPRIGHT_Y_R` = `RAIL_Y0` + `BORE_PITCH` (-176.4); deck rear edge `DECK_Y_R` = `UPRIGHT_Y_R` − `CH_W`/2 (-200.4), `DECK_L` 249.9 | 1120 channel ends have no holes; the goBILDA 1201-0043-0002 quad block in each upright end only lines up with the rail/deck holes when centred on a rail bore (every 24 mm) | Team (option A) |
| 6 | 2026-11-15 | Rear drive motors | Section 5: belted, motor at Y -86.4; step C2: "direct" | Belted (HTD5 9 mm, 1:1), as section 5; step C2 now reads belted | Real YJ body is 116.6 mm long: direct-coupled motors would fill the battery bay (Y -178 → -126) and can't be raised clear of the belly plate | Team (asked agent to pick best) |
| 7 | 2026-11-15 | Drive axle bearings | One flanged bearing in each rail; `WHEEL_RAIL_GAP` 1.5 | goBILDA 1614-0016-4008 dual-bearing pillow block on the rail web's inner face; 8 mm REX axle with goBILDA hub; pulley inboard of the rail. `WHEEL_X` stays 191.8; `WHEEL_RAIL_GAP` = `WHEEL_X` − `WHEEL_W`/2 − (`RAIL_X` + `CH_W`/2) (3.55) | Inward-opening rail gives only one wall, so one bearing would cantilever the wheel (0B). 2110-0608-0002 hub-shaft is too short to reach a pulley clear of the rail. 1.5 was also below `MOVE_CLEAR` | Team |
| 8 | 2026-11-15 | Drive motor layout | L/R motors coaxial (front Y 15.2, rear Y -86.4), Z 52, face + belt plane at X ±120.7 | L/R motors staggered in Y (≥ 55 mm), Z ≥ 55, belt planes ≈ X ±114 inboard of the rail, goBILDA slotted mounts tension the belts; Y set by stock HTD5 belt lengths | Real YJ is 116.6 mm + 23.5 mm shaft: coaxial pairs overlap ≈ 22 mm at the centreline, and at Z 52 the Ø52.3 body cuts 2.1 mm into the belly plate | Team |
| 9 | 2026-11-15 | Chassis + drivetrain architecture | goBILDA 1120 side rails, cantilevered axles in pillow blocks (#7), belly plate bolted to rails | Two parallel-plate drive pods per Brogan M. Pratt's tutorial (youtube.com/watch?v=lda5uDpmjEA): inside + outside 3.175 mm 6061 plates (03_Sheet) on goBILDA standoffs; each axle runs in a goBILDA 1611-0514-4008 flanged bearing in both plates (flanges inward, stack internally constrained); hub, wheel, spacer and HTD5 pulley between the plates; YJ 312 on the inside plate, 1:1 HTD5 belt between the plates; odometry pods on the plates; pods joined by front/back/bottom cross-bracing with triangulation. goBILDA parts only. Supersedes #1, #3, #4, #7 and the rail-bore reason for #5 | Team directed: follow the video; goBILDA equivalents; YJ 312 1:1; aluminium plates |
| 10 | 2026-11-15 | Pod plate gap | Gap = stack length 60.1 (inside plate X 148.9–152.1), two 1 mm shims | `POD_GAP` 60 set by goBILDA 1501-0006-0600 standoffs; `POD_IN_X` = `POD_OUT_X` − `POD_GAP` (152.2); inboard shim → goBILDA 2807-0811-0500 0.5 mm (`SHIM_IN_T`); `END_PLAY` 0.4 | goBILDA standoffs come in whole mm; 60.1 can't be clamped without crush or slop | Team (option A) |
| 11 | 2026-11-15 | Inboard axle stack, motor screws | Hub → 12 mm REX spacer → pulley → shim → bearing; pulley 1.9 mm off the inside plate; `POD_GAP` 60 | Hub → 4 mm 1522-0010-0040 (`HUB_SPACER_L`) → pulley → 6 mm 1522-0010-0060 (`IN_SPACER_L`) → 0.5 shim → bearing; `POD_GAP` 58 (1501-0006-0580); `POD_IN_X` 154.2; `DRIVE_BELT_X` 168.15; `UPRIGHT_X` 127.025; motor bolted with 2800-0004-0010 socket heads | No goBILDA flat-head M4; full-width 3414 pulley would hit the motor screw heads (1.9 mm gap, 4 mm heads). Wheel plate/locknuts reach 12.5 mm inboard of the wheel centre, so the pulley needs ≥ 3 mm past the hub. 23.5 mm motor shaft still fully carries the pulley (0.3 mm spare) | Team (option A) |
| 12 | 2026-11-15 | Outside plate to shell | Outside plate outer face 215.375 (1.3 mm to shell), countersunk outer-face screws; `WHEEL_X` 188.2 | `OUT_HEAD_H` 2.2; `WHEEL_X` = `SHELL_HALF` − `SHELL_T` − `SHELL_GAP` − `OUT_HEAD_H` − `PLATE_T` − `BRG_FLANGE_T` − `SHIM_T` − `OUT_SPACER_L` − `WHEEL_CORE_T`/2 (186.825); pod 1.375 mm inboard; outside-plate screws goBILDA 2802-0004-0008 button head, 0.5 mm to shell | goBILDA has no flat-head M4; lowest head is the 2.2 mm button head | Team (option A) |
| 13 | 2026-11-15 | Hub seat, axle spacers | Hub in a Ø32 × 6 pocket on the wheel centre plane (WHEEL_X … −10); 16 mm outboard spacer against the wheel core; 4 / 6 mm inboard spacers | Hub Ø14 × 2 boss (`HUB_BOSS_L`) in the wheel's Ø14 bore ring, Ø32 body (`HUB_T` 8) seated on the wheel's inner face (hub at `WHEEL_X` −4 … −14); outboard spacer `OUT_SPACER_L` 24 = 1520-4012-0160 + -0080, from the shim through the wheel to the hub boss; inboard 4 mm 1522-0010-0040 both sides of the pulley; `WHEEL_X` 188.825; plates and `POD_GAP` 58 unchanged; `DRIVE_BELT_X` 164.775 | Real STEPs: the old pose overlapped the wheel core ≈ 1728 mm³; the wheel's outboard half has no material near the axle | Team (option A) |
| 14 | 2026-11-15 | Drive belt CAD (rule 0.1) | Purchased parts from official vendor CAD only | goBILDA 3412-0009-0275 (HTD 5M, 9 mm, 55T, 275 mm) modelled in `01_Vendor/goBILDA/3412-0009-0275` from goBILDA's published size and standard HTD 5M dims (`HTD_PITCH` 5, `HTD_PLD` 0.5715, `BELT_BACK_T` 1.54, `BELT_W` 9); band from the pulley OD (`BELT_R_IN` 18.527) to the back; teeth not modelled; mass reads 3.6 g vs goBILDA's 11 g | goBILDA publishes no STEP for its belts (URLs 404, none linked) | Team ("model from goBILDA dims") |
| 15 | 2026-11-15 | Pulley-stack moving clearances (corrects #11) | `POD_GAP` 58; hub → 4 mm → pulley → 4 mm → 0.5 shim → bearing; YJ face screws 2800 socket heads | `POD_GAP` 60 (1501-0006-0600); hub → 6 mm 1522-0010-0060 (`HUB_SPACER_L`) → 0.5 mm shim (`HUB_SHIM_T`) → pulley → 4 mm 1522-0010-0040 → bearing; YJ face screws 2802-0004-0008 button heads (`MOTOR_HEAD_H` 2.2); motor pulleys flipped (big flange toward the plate); `POD_IN_X` 150.825, `DRIVE_BELT_X` 162.275. Check variables: `PULLEY_HEAD_CLR` 3.2, `BELT_WHEEL_CLR` 3.15, `MOTOR_SHAFT_SPARE` 2.825 | #11 left 1.9 mm between the spinning pulley and the screw heads, and the belt ran 0.65 mm from the wheel's inner plate (reaches 18.9 mm inboard); both must be ≥ `MOVE_CLEAR` | Team (option A) |
| 16 | 2026-11-15 | Belly plate → bottom brace | Flat 286.6 belly, top Z 28, bolted to rail bottoms | `03_Sheet/10-BellyPlate`: 3.175 mm **5052** formed U (bendable; 6061-T6 cracks at tight bends), web Z 14.825–18 (`BELLY_TOP_Z` 18), Y −210 → 27.9, flanges up to Z 40 on the inside plates' inboard faces, notched to Z 25.35 under each YJ, bends `BEND_R` = 2 × `PLATE_T`; bolted through the bottom standoff screws + 2 holes per side; odometry windows kept | YJ body bottom Z 25.85 sat 2.15 mm inside the old belly | Agent (user delegated executive decisions) |
| 17 | 2026-11-15 | Rear / front cross braces | 1120 channels across the back and front | `10-RearBrace` (web Y −212, Z 58–98, above the battery slide path) and `10-FrontBrace` (web Y 120–123.175, Z 85–131, above the ball path, clear of the intake roller) as 3.175 mm 5052 formed U's bolted to the inside plates | Gap between inside plates is 295.3; nearest 1120 stock is 288 and channel ends have no holes | Agent (delegated) |
| 18 | 2026-11-15 | Bottom standoff row | `STO_Z_B` 22 | `STO_Z_B` = `POD_Z_B` + 16 (30); the same screw clamps belly flange + inside plate + standoff | Hole at Z 22 fell in the belly bend | Agent (delegated) |
| 19 | 2026-11-15 | Front top standoff | `STO_Y_F` = `WHEEL_Y_F` − 48 (43.4) | `UPRIGHT_Y_F` + `CH_W`/2 + 8 (57.4); later superseded by #23 | Its inboard screw head (Ø7.6) landed on the front upright's web (Y 1.4–49.4 from Z 100) | Agent (delegated) |
| 20 | 2026-11-15 | Upright bolts | 8 × M4 per upright on the 8 mm channel grid | 4 per upright on a checkerboard of the grid, nylock inside the channel; front upright: 2 nut bolts + 2 holes shared with standoffs (#23) | M4 nylock is 8.08 mm across corners: nuts on neighbouring 8 mm holes can't keep 0.5 mm | Agent (delegated) |
| 21 | 2026-11-15 | Fastener rule between the pod plates; moving clearance at bearings | — | Bolts through the inside plate put the 2.2 mm button head on the outboard face (between the plates) and the nylock inboard, so nothing taller than 2.2 mm sits near belts / pulleys / wheels. Parts riding on a bearing's inner race (shim, REX spacers, axle) are exempt from `MOVE_CLEAR` against that bearing's own plate (0.85–2.5 mm, set by the goBILDA 1 mm flange) | goBILDA flanged-bearing stack geometry; all other moving gaps ≥ 3 | Agent (delegated) |
| 22 | 2026-11-15 | Plate style | Solid sheet plates | Every sheet part webbed with a triangular truss (`WEB_PITCH` 20, `WEB_RIB` 4, `WEB_FRAME` 6, `WEB_BOSS` 5, `WEB_FILLET` 1.5); solid rings at every hole, bearing (+10), YJ face (r 22), turret bore (+20), splice and quad-block pads | User: "side plates … webbed design, still connected where it's strong" | User |
| 23 | 2026-11-15 | Part size | Pod plates 352 / 338 mm, belly / braces 295, deck 353 | Every made part ≤ 256 × 256 × 256 (`PART_MAX`). Pod plates split with offset seams (`SEAM_Y_IN` = `STO_Y_M`, `SEAM_Y_OUT` = `UPRIGHT_Y_F`, `SEAM_GAP` 0.5) and standoff pairs straddling each seam, so the uncut opposite plate splices it (box section); standoffs now: `STO_Y_F` 128 @ Z 100, `STO_Y_M` ± `STO_DY_T` 12 @ Z 100, `STO_Y_R` @ Z 100, `UPRIGHT_Y_F` ± `STO_DY_U` 16 @ `STO_Z_U` 108 (also bolt the front upright web), `STO_Y_M` ± `STO_DY_B` 10 @ Z 30; `POD_Z_T_OUT` 120. Belly, rear / front braces and deck split at X 0 and joined by 6061 splice plates (`10-BellySplice`, `10-BraceSplice` ×2, `10-DeckSplice` ×2) with goBILDA 2802-0004-0014 + 2812 nylocks; one deck-half file used twice | User: "every individual piece MUST fit within 256 mm × 256 mm × 256 mm"; "every part easily connects with standard goBILDA screws" | User |
| 24 | 2026-11-15 | Drive motors (U1: middle clear for balls) | YJ 312 axis along X on the inside plate's inboard face, reaching X ±31; 55T belts front and rear | Each YJ stands **vertical** against the inside plate on a goBILDA **1113-0001-0048 L-channel** (leg A under the gearbox face, 6 × 2802-0004-0008; leg B 4 × 2802-0004-0012 + 2812 nylocks through the inside plate). Output drives a goBILDA **2320-4008-0024 clamping miter pair** (1:1, mounting distance `MITER_MD` 20) onto a **cross-shaft** (2106-4008-0800) in 1611 flanged bearings in both pod plates, with the 24T pulley in the belt plane, 3 × 1 mm shims gear → bearing, e-clip on the outside bearing. `MOTOR_AX_X` 123.65, `MOTOR_Z` 57, `MOTOR_FACE_Z` 91, `MOTOR_Y_F` −18.49 (front belt **68T 3412-0009-0340**, `BELT_CD_F` 110), `MOTOR_Y_R` −75.06 (55T, `BELT_CD` 77.5); belts tilt `BELT_ANG_F/R`. Front upright `UPRIGHT_Y_F` 25.4 → **33.4**, `DECK_Y_F` = `UPRIGHT_Y_F` + `CH_W`/2 (57.4); middle standoff pair `STO_Z_M` 80; belly YJ notches removed. Wheel axles → **2106-4008-0720** flipped, e-clip on the inside bearing's inboard face. Checks in 00_Variables: `LANE_CLR` 97.5 (ball lane X ±97.5 empty from the floor to the deck), `SHIELD_PLATE_CLR` 3.1, `MOTOR_DECK_CLR` 12.5, `SHIELD_UPRIGHT_CLR` 1.7, `SHIELD_SHIELD_CLR` 4.3 | Horizontal-along-Y motors don't fit: the Ø52.3 can × 148 mm can't pass two per side between the uprights at one height and the 3 mm pulley-to-roller rule caps the rear belt at ≥ 55T. Vertical motors need only a 52 mm footprint each. goBILDA 1222 / 1142 / 1201 mounts put screw heads or the bore offset where they collide; the 1113 L-channel is the only goBILDA mount with the 24 mm bore offset and a flush-enough 2.5 mm leg. The 2106 shafts ship with an e-clip that sat inside the outside bearing on every old axle (36 mm³, missed by the old check) | Agent (delegated) |
| 25 | 2026-11-15 | Wheel guards (U2) | — | One printed PETG-CF guard per wheel (`02_Printed/10-WheelGuard-FR/-FL/-RR/-RL`, 60 × 60 × 110 mm, ≈ 29 g): 3 mm shell (`GUARD_T`) at `GUARD_R_IN` = `WHEEL_D`/2 + `MOVE_CLEAR` about the axle, covering the outward face from `GUARD_A0` −35° to `GUARD_A1` +42° (clear of the STO_Y_F standoff), 0.5 mm off both plates. Inside ear clamped under the two front / rear brace bolts (now 2802-0004-0018); outside ear 2 × 2802-0004-0012 + nylock through new outside-plate holes on `GUARD_Q_R` 61 at `GUARD_Q_A1/A2` 75° / 85° (nuts ≥ 5 mm from the rollers). L and R are mirror images, so 4 files | User request U2; printed so a hit dents a cheap part, not a plate | Agent (delegated) |
| 26 | 2026-11-15 | Vendor CAD sub-parts | — | In the goBILDA vendor files 1309, 2106-0720/-0800, 2320, 3414, 3625 ×2 and 5203, every sub-occurrence is grounded to its parent (no geometry change); referencing designs drew the free ones at the origin (YJ encoder caps, hub screws, rollers "floating" under the floor) | Imported STEP assemblies arrive with free sub-occurrences; a part must never appear detached from its mount | Agent (delegated) |
| 27 | 2026-11-15 | Odometry, Pinpoint, battery (C4) | Pods under (91.4, −55.9) / (−91.4, −30.5) through 30 × 70 belly cutouts; Pinpoint at (−91.4, −22.9); battery ≈ 150 × 81 × 28 at Y −174 | goBILDA **3110-0001-0002** 4-Bar pods (0° pose, `ODO_Z` 48) bolted by their Mount's 32 mm M4 square to `03_Sheet/25-PodBracket` (3.175 mm 5052 formed L, 2 × M4 + nylock to the belly); forward pod wheel at **(80, −55.9)**, strafe pod (−91.4, −30.5); belly windows `POD_CUT_W` 46 × `POD_CUT_L` 44; Pinpoint on the belly at **(−45, −90)** with 4 × 2802-0004-0025 + nylocks; REV-31-1302 is **113.4 × 90.5 × 23** (+ lead), flat at `BATT_Y` **−164**, lead toward −X at the rear corner; `02_Printed/10-BatteryCradle` = floor + front + 2 side walls (rear open for the door), 4 ears, 2802-0004-0014 + nylocks | At X 91.4 the pod's Mount (±21.7 wide, top Z 69.7) hits the rear YJ (X ≥ 104.9 above Z 67.5); the spec Pinpoint spot is inside the strafe pod; the real pod needs a 46-wide window; the real battery is shorter and wider | Agent (delegated) |
| 28 | 2026-11-15 | Intake (D): roller, motor, vectoring wheels | 13 slots at pitch 26.7 (X ±160), roller (Y 172.7, Z 91.4) in bearings "in the front side walls", motor at (Y 121.9, Z 121.9) with #25 chain at X 207; vectoring wheel 9 rollers Ø15 × 25 | **11 slots** (7 Gecko 3613-0014-0072 on 1309-0016-4008 hubs + 2 printed vectoring wheels per side), `GECKO_W` 24 (STEP), `SLOT_PITCH` 24.5, all inside \|X\| ≤ 134.5; `ROLLER_Y` **171** (Z 92). Roller = goBILDA **2106-4008-3360** (336 mm REX) in 1611 flanged bearings in two `03_Sheet/30-IntakePlate` (3.175 mm 6061, webbed, one file used L/R) bolted 3 × M4 to the inboard face of each pod inside plate ahead of the front brace (new holes at `IP_BOLT_Y` 132, Z 68 / 84 / 118). Each plate has a motor tower above the brace: **intake YJ 1150 at (Y 133, Z 195.2)** on the right (transfer motor mirrored on the left, phase E), 24T 3414 pulleys + **68T 3412-0009-0340** belt (CD 110) in plane `INT_BELT_X` 160.65. Vectoring wheel `30-VectorHub-LH/-RH`: Ø64 × 24.5 PETG core, **7 TPU rollers Ø13 × 18** at 45° on Ø3 pins, printed REX bore (7.1 AF / Ø8.1). Front wheel guards: inside ear trimmed to the plate end (Y 140) | Slots at \|X\| > 147 hit the pod inside plates (to Y 140, Z 135) and the wheel guards (to Y 149.9); the spec roller sat 1.4 mm from the ramp tube; the spec motor went through the front brace web; no metal existed at the roller ends; 9 × Ø15 rollers at 45° overlap each other on a Ø72 wheel (13.4 mm between axes); a chain at X 207 would run through the guard and outside plate; goBILDA "-0320" is a 32 mm shaft | Agent (delegated) |
| 29 | 2026-11-15 | Transfer (E): channel, shafts, motor; front brace height | 1.5 mm polycarbonate walls at X ±44.5; 4 tubing shafts (2 incline at (111.3, 130.3) / (70.8, 156.6), 2 chimney at Y −116.8, Z 127 / 172.7), 16 hubs; motor at (Y 121.9, Z 121.9), ≈ 2:1; chimney back wall Y −128.3; front brace Z 85–131 | `03_Sheet/40-ChannelWall` (3.175 mm 6061, webbed, **one 255 mm file used L/R**, inner faces X ±42) from Y 127 to −128 carries the shaft bearings; it hangs on 3 × `03_Sheet/40-WallBracket` (formed 5052 L) per side: 1 on the front brace web, 2 under the deck on the turret outer-race screws. **Two tubing shafts**: A (incline) at (79.2, 164.1) on 2106-4008-2400, C (chimney) at (−115.5, 118.4) on 2106-4008-1120, 4 × `02_Printed/40-TubingHub` each (X ±10, ±30). **Transfer motor = YJ 1150 on the left intake tower** (mirror of the intake motor), 16T 3414-4008-0016 → 24T on A with a **45T 3412-0009-0225** belt (`TRANSFER_RATIO` 1.5, 767 rpm), A → C with a **104T 3412-0009-0520** belt (CD 200) in plane X −52.7. `02_Printed/40-InclineFrame` (incline 33° + chimney floor Z 100.3 to Y −78) and `40-ChimneyFront` (Y −14, Z 172–215) bolt between the walls. No chimney back wall (the shaft C hubs are the back). **Front brace raised to Z 100–135** (`FB_Z0` / `FB_Z1`), guard ears and pod-plate holes follow | Polycarbonate can't hold bearings and nothing else was there to hold the shafts. A POLLEN on the incline tops out at Z 93.9 under the old brace (85). The spec shaft (111.3, 130.3) sweeps through the brace; a second incline shaft doesn't fit between the brace and the deck (≥ 80 mm between shafts needed, fingers Ø77 sweep); two chimney shafts 45.7 apart intermesh and a higher one hits the deck. goBILDA makes REX HTD pulleys in 16T and 24T only, so 2:1 isn't available | Agent (delegated) |
| 30 | 2026-11-15 | Turret mounting (F) | Servo 64T gear at (83.1, −15.5), Through Bore at (−83.1, −15.5); `TURRET_ORIGIN_Z` from STEP | 3208-0004-0001 turned **45°** (`TURRET_ANG`): servo pinion at (67.9, 4.4), Through Bore gear at (−67.9, 4.4), both 96 mm from the axis (176T : 64T = 2.75). Outer race bolted to the deck through its 8 holes (2800-0004-0020 + nylock; the 4 at X ±65.05 also clamp the transfer wall brackets). The servo body hangs through a 41 × 21 deck cutout (10 mm outboard of its spline); the same cutout on the left half (one deck file, mirrored) is bridged by `03_Sheet/50-EncoderPlate`. `TURRET_ORIGIN_Z` = `DECK_Z` + 20.4 = **243.575** | At ±83.1 / −15.5 the servo and encoder hit the drive-motor cans (X ≥ 97.5, Y −101…+8); at 45° they sit ahead of the cans and inboard of the front uprights (19.9 / 3.4 mm clear). The deck half is one file used twice, so its features must be mirror-symmetric (45° is) | Agent (delegated) |
| 32 | 2026-11-16 | Front brace centre + splice; transfer details (E4) | Front brace web Z 100–135 full width; `10-BraceSplice` (Z 97.5–137.5, bolts at 107.5 / 127.5) on its rear face; `WALL_DROP` 12; `CF_Z0` 172 | **Ball relief** in both front brace halves: web bottom raised to Z 106 (`FB_RELIEF_Z`) for \|X\| ≤ 26 (`FB_RELIEF_HW`), R3 corner. New `03_Sheet/10-FrontSplice` (40 × 27, Z 108–135, `FSPL_Z0`) replaces the shared brace splice at the front, bolts at Z 115 / 130 (`FSPL_HOLE_ZA/ZB`). `WALL_DROP` **16** (channel wall lower edge and incline-frame rails 4 mm deeper, lug holes at 2/3). `CF_Z0` **175**, lower bolt fixed at Z 182 (`CF_HOLE_ZA`); `40-ChimneyFront` has 4 captive-nylock slots (`CF_NUT_IN` 8). Wall-bracket leg screws have their button heads inside the channel, nylocks outboard | The envelope of a Ø71 ball rolling up the 33° incline is the plane 2R above the floor: Z 101.7 at the brace web and 103.8 at the splice, so the ball hit the web (1.7 mm), the splice (6.3 mm) and its lower nuts (#29 only checked the point directly under the brace). A nylock on the frame lug bolts did not fit under the 4 mm skin with a 12 mm rail. A ball on the chimney floor tops out at 171.3: 0.7 mm under the old block. An 83 mm solid block cannot take a nut without a slot; nuts inside the channel would narrow it to 74 mm | Agent (delegated) |
| 34 | 2026-11-16 | Full-width intake + funnel (user request) | Roller between the pod plates (\|X\| ≤ 134.5), Y 171; 7 Geckos at 24.5 pitch + 4 vectoring wheels; balls only enter at the centre | **Roller as wide as the drivetrain**: 2106-4008-**4320** (432 mm REX) at `ROLLER_Y` **188** (Gecko envelope clears the front wheel guards, front edge Y 224 inside the start cube), bearings in new `03_Sheet/30-SidePlate` (L/R, on the outside face of each front outside pod plate, clamped by the front standoff + guard screws, now 0012 / 0016) and in both intake plates. **7 Geckos at X 0, ±64.25, ±128.5, ±182.5**: every gap ≤ `GECKO_GAP_MAX` = ball chord at the Gecko bottom plane (57.97) − 4 = 53.97 (the plate/belt zone included); vectoring wheels removed. **Funnel** `02_Printed/30-Funnel-R/-L`: ball face slants from the drivetrain side (X ±214, Y 222) to the channel wall (X ±42, Y 128) under the roller (Z 4–52), so any ball the Geckos push back slides into the 84 mm channel while still driven; bolted 2 × M4 to the side plate + 1 × M4 through the intake plate / pod plate / guard ear (new holes in `10-WheelGuard-FR/-FL`). Intake plates now two files (`30-IntakePlate` = intake motor at (150, 195.2), `30-IntakePlate-L` = transfer motor kept at `TR_MOT_Y/Z` (133, 195.228)); front lobe raised to Z 74.5 (`IP_Z0F`) so sliding balls pass under it. Tubing: the two stages stay belted to the one transfer motor (8 motors total unchanged) | User: intake only took balls from the middle; wanted a slant that guides balls inward while they are still on the roller, a roller as wide as the drivetrain, and Geckos spread to the largest gap that still always hits a ball. Roller contact now ends at Y 144 (was 127): the ball reaches the first tubing shaft on momentum over ~17 mm of incline (open item: longer fingers or a lower shaft A if testing shows stalls) | User |
| 35 | 2026-11-16 | Front cover (user request, inspired by a reference robot) | — | `02_Printed/80-FrontCover-R/-L` (PETG, split at X 0, `03_Sheet/80-CoverSplice` + 4 × M4 on the lip): front face Y 220.75–224.75, Z 114–150 over the roller with **BEYOND PI** engraved 1.5 mm and inward chevrons, top lip to Y 195, side flanges bolted 2 × M4 each through the side plates. Funnels run to the front (`FUN_Y1` = `CV_Y1` − 2.75) | User asked for the covered look with the team name; the ball opening stays below Z 114 | User |
| 36 | 2026-11-16 | Battery (user request) | REV-31-1302 pack, cradle with 3 walls | Team's packs: goBILDA **3100-0012-0020** nested (224 x 42.4 x 43.6) and **14-0014** Matrix (111.4 x 45.4 x 43.8). `10-BatteryCradle` is a plain rectangular tray 225 x 46 inside (`SLOT_L` / `SLOT_W`), 5 mm floor with flush nylock pockets, 28 mm walls, lead notches at both ends and **two strap slots** for the goBILDA 1209-0032-0001 hook-and-loop cinch strap that wraps the whole pack. Same 4 belly holes; slot centre Y -157 (rear wall clears the rear brace) | User asked for a simple tray that fits both, held by a strap | User |
| 37 | 2026-11-16 | Intake refinements (user request) | Straight funnel faces, roller Y 188, no nectar stop | Funnel face is a smooth curve (45 deg at the mouth, 30 deg off the channel wall at the rear, slightly concave), shelled 5 mm. `ROLLER_Y` **180.5** (Geckos 3.2 mm off the front wheel guards) so a **nectar bar** fits in front of the Geckos: part of `80-FrontCover-R/-L`, bottom at Z 74.5 (POLLEN 71 passes, NECTAR 91 is stopped 10 mm before it reaches a Gecko), legs between the Geckos. Cover wall 6 mm | Ball sliding in must stay driven; bar has to sit inside the start cube in front of the wheels | User |
| 38 | 2026-11-16 | Transfer v2 (user request) | Incline 33 deg + flat chimney floor, shafts A / C, chimney front block | **Solid back plate**: `40-InclineFrame` = 24 deg incline curving (R 90, `TR_RS`) into a vertical wall at Y -99 under the turret bore. **Three tubing shafts on the open side** (S1 (128, 123) hubs X ±19.75 and S2 (55, 156) hubs X 0 / ±32 with 41 mm fingers (`FINGER_LEN2`), S3 (-3.14, 178.93) hubs X ±19.75 with 27 mm fingers; fingers near the ball middle) keep the ball squeezed against the plate the whole way to Z ~208, so a last ball can't roll back. One motor: transfer YJ 1150 -> 16T:24T 43T belt -> drive shaft D (83.5, 166.7) -> 49T to S1, 59T to S3, S3 -> 49T to S2 (all exact goBILDA centre distances). Drive shaft D flipped (plain end inside the left wall bearing, nothing in the channel). Front deck splice moved +10 mm (Y 15–55) to clear S3. Swept coverage of a centred ball: pushed from the roller to Z ~212 with no gap (min squeeze 1.3 mm at the corner, max ~20 mm). Walls split into `40-ChannelWall-F/-R` + `40-WallSplice` (each <= 256). **Front brace centre opened** to |X| <= 95 (`FB_RELIEF_*`), its splice removed; the front pods are tied by the new front top plate (#39) | Two tubing stages leave > 200 mm unpushed (user picked 3-4 shafts on one motor); the brace blocked the first shaft (user approved opening it) | User |
| 39 | 2026-11-16 | Enclosure and protection (user request) | Webbed outside pod plates, webbed side plates, motors open from above | (Side skins over the outside pod plates and a taller side plate were tried and removed on user review: the pod plates and intake towers already are the guards.) `30-SidePlate` solid, Z 30–120. `03_Sheet/10-FrontTop-Half` / `-L` + `10-FrontTopSplice`: top plate over both front motors, pulleys and belts, flanges bolted to the intake towers (also the front cross-tie). Front cover halves now joined by a 70 mm splice with 8 x M4 | User: cover everything important, protect motors, joints between prints must not flex | User |
| 40 | 2026-11-17 | Turret drive (user choice) | Bare servo through a deck cutout on the included 1231 mount, pinion at TURRET_ANG 45 deg | goBILDA **ServoBlock 3202-0001-2501** (vendor copy `-DeckMount`: its 4 top 2800 screws replaced by 4 x 2802-0004-0016 through the deck into the 1221 posts) hanging under the deck + goBILDA **Dual Mode servo 2000-0025-0003** (continuous). The 1231 mount does not match the ServoBlock (16 vs 32 mm pattern) and stays in the bag: turret is vendor copy `3208-0004-0001-TurretOnly` (no 1231, no pinion). Printed `50-GearSpacer` (dia 32 x `GSP_T` 6.935, pilots both sides) lifts the 64T from the hub-shaft face to the ring plane; 4 x 2802-0004-0018 into the hub-shaft's **tapped** 16 mm set (the other set is counterbored thru). Pinions at `TURRET_DRV_ANG` -60 deg (servo, rear right) and its mirror 240 deg (encoder): the front spot is above transfer shaft S3. `SB_CLOCK` -1.04 deg lines the hub holes up with the meshed gear (mesh scan: servo pinion +0.94 deg, encoder +4.69 deg, ~1 mm3 nominal). Deck half v5: race / post / switch holes kept, old servo cutout + encoder-plate holes removed, 32 mm square (`SB_SQ`) + dia 38 (`SB_HUB_D`) per side (mirror) | A bare servo cannot drive the hub-mount 64T; motors are all used (user picked ServoBlock + goBILDA servo over Axon) | User |
| 41 | 2026-11-17 | Turret encoder (user choice) | Through Bore on its own MOD 0.8 pinion on a 50-EncoderPlate | REV Through Bore driven by a **second 64T** meshing with the ring at the mirror azimuth: 2302 gear on a 1309 Sonic Hub, 1522-0010-0040 spacer, 2106-4008-0720 REX shaft (top Z deck + 19.5), 1611 bearing (clocked 18.75 deg to the REX flats) in printed `50-EncoderPlug` that fills the deck hole; plug's 8 mm cross flange: 2 x 2802-0004-0012 down through 2 square holes, 2 x 2802-0004-0012 up through the Through Bore ears (slot centre r 24.15), 4 nylocks in side traps. Through Bore flipped (ears up), connector to the rear. Printed `50-EncoderSleeve` (1/2" hex AF 12.6 outside, REX bore) since no goBILDA part fits the 1/2" hex bore (user approved). A 66 x 44 bracket was tried first: no rear azimuth has room for it (transfer wall corner and rear deck splice ~28 mm from the axis) | Ring-side encoder reads the turret itself, not the servo | User |
| 42 | 2026-11-17 | Turret plate | OD 218 x 5 | `50-TurretPlate` **OD 217 x 8** (`TP_T`), underside relieved 3 mm (`TP_RELIEF_T`) beyond r 66.6 (`TP_RELIEF_R`): pinion tops 3.0+ mm clear, rim 3.3 mm clear of the stop post. Not webbed yet: the shooter (G) mounts on it, web it then. 8 x 2802-0004-0014 into the ring gear | Moving clearance >= 3 mm. Note: at the bolt ring the pinion tips pass 3.0 mm from the pad edge (set by goBILDA's ring/pinion geometry) | Agent |
| 43 | 2026-11-17 | Turret fasteners | Race screws 2802-0004-0010/-0012 from under the deck | As planned for the race (8, the 4 at X +/-65.05 also clamp the transfer deck brackets) and post (2 x 2802-0004-0014 + nylocks); plate 8 x 2802-0004-0014; ServoBlock 4 x 2802-0004-0016; servo pinion 4 x 2802-0004-0018; encoder pinion 4 x 2802-0004-0010 into the Sonic Hub; encoder plug 4 x 2802-0004-0012 + 4 nylocks. 40 fasteners in `50_Turret` | Rule 4 | Agent |
| 44 | 2026-11-17 | Turret checks | — | `50_Turret` (55 children) in `99_Robot_Top`: **0 overlaps** vs the robot; inside the assembly only nominal fits (servo spline in hub-shaft bore 16 mm3 - both modelled as cylinders; screw threads; REX shaft in hub 0.36, in bearing 0.09). Sweep -170..170 deg: stop tab meets the post at exactly +/-170 (gap 0, no overlap), 2.06 mm at +/-169, rim 3.32 mm elsewhere; pinions / shaft never touch the plate | K checks | Agent |
| 45 | 2026-11-17 | Hood range | `HOOD_MIN` / `HOOD_MAX` 45 / 75 | **40 / 60** (launch angle) | shot_sim (72 mm Gecko, axis Z 292): with 40 every distance 24-120 in passes (40 from 30 in out, 45 at 24 in); with 45, 114-120 in fail; steeper than 60 never wins | User |
| 46 | 2026-11-17 | Flywheel + drive | 82 mm compliant wheel, 3 contact wheels, 2 motors belted 1:1 on both sides, motors at local (-81.3, 30.5) | Flywheel shaft 2106-4008-1680 at local Y 68.5 / Z `SH_FLY_Z` 296.2 in 1611 bearings in `55-SidePlate-R/-L` (6 mm PETG-CF, inner faces X +/-56): 2 x Gecko 72 (3613) at X +/-13.75, 2 x steel 3628 (82 mm) outboard, 1309 hubs, 1522 spacers. **Both YJ 6000 (5203-2402-0001) face the left plate** (M1 local (-93.5, 283.2), M2 (-118.8, 338.2), M2 face holes slotted +/-1.5 for tension) and drive the flywheel through **one serpentine 107T belt 3412-0009-0535** (modelled #14) on three 24T pulleys in plane X -73.05. Plates: foot pads on 4 ring-gear holes (2802-0004-0020 replace those 4 plate screws), 3 printed `55-Tie` (M4 + nylock traps) | goBILDA has no 82 mm compliant wheel; a belt on each side left no room for the hood servo; one belt frees the right side | User approved layout; serpentine + pivot details by agent |
| 47 | 2026-11-17 | Hood | Hood shell on R 125.7 pivoting on the flywheel axis, 7 rollers on 4 mm shafts + 684ZZ, printed sector + pinion bracket | **Passive rollers, 6 mm squeeze**: 6 x `56-HoodRoller` (PETG core + TPU skin, Ø22 x 70, 2 x 1611 each) on R `SH_ROLL_R` 112 round the flywheel axis, every 12.8 deg from `HOOD_MIN`. Hood **pivots on the rearmost (entry) roller's shaft** (2106-4008-1440 in 1611 bearings in both plates); arms `56-HoodArm-R/-L` clamp it (hex) and hold the other 5 roller shafts (2106-4008-0960). Opening up to `SH_HOOD_OPEN` 8 deg lifts the front rollers (earlier release, steeper shot; calibrate on the rig). **Servo 2** (2000-0025-0003) in `56-ServoMount` outside the right plate, 1906-0025-0032 hub + 2302-0014-0048 pinion, printed `56-HoodSector` (3:1) on a 1309 hub on the pivot shaft; hard stops = 2 bosses on the right plate | A hood pivoting on the flywheel axis left a gap or pushed its rear rollers into the ball column; 684ZZ / 4 mm shafts are not goBILDA | User asked: passive rollers, a little compression, hood needs a servo |
| 48 | 2026-11-17 | Feed | Gate servo + ball stack | No turret feed stage: S3 (767 rpm) throws the ball ~1.2 m/s into the pivot roller lead-in, balls behind push it too; Gecko grips from ball centre Z ~267. Gate (servo 3) + Limelight stay in G4 | Ball top is under the turret plate when S3 releases it; nothing on the plate can reach it | User approved layout |
| 49 | 2026-11-17 | Phase G fasteners + checks | — | 52 shooter fasteners: 4 x 2802-0004-0020 foot screws into the ring gear (replace those 4 plate screws), 12 x 2802-0004-0012 motor faces (heads recessed 0.5 mm, 3.05 mm from the pulleys), ties 6 x 2802-0004-0020 + nylock traps, servo mount 4 x 2802-0004-0018 + nylock, servo ears 2 x -0016 + 2 x -0014 (counterbored next to the 1906 hub) + nylocks under the ears (servo ear blocks are 4.43 mm), sector 4 x -0010 into the pivot 1309, pinion 4 x -0010 into the 1906. Turret plate webbed (75 pockets, -17 %; bolt ring, foot pads, bore and rim solid). **Checks**: shooter (126 parts) vs 50_Turret: 0 real overlaps in 14 301 pairs (only REX / belt / thread / bolted-face fits); hood at 0 / 4 / 8.5 deg: 0 overlaps, contacts only at the two hard stops; turret any angle: nothing in the stop-post band, nothing past r 161.25 (inside 449.5 at every angle), top Z 396 | Rule 4, 0D | Agent |
| 50 | 2026-11-17 | Gate + Limelight (G4) | Gate servo 3 + pear flap over the bore; Limelight at local (0, 128.3, 52.1) on 55-LimelightMount | **No gate**: when the transfer motor stops, its tubing fingers hold the top ball ~55 mm under the flywheel's grip, so the transfer is the gate (servo 3 freed). **Limelight 3A** (official STEP `01_Vendor/Limelight/Limelight-3A`) on `55-LimelightMount` across the top-rear of the side plates, 50 deg pitch, body centre turret-local (y -70, Z 424.5), top Z 446.3; 4 x 2802-0004-0008 into its M4 threads (5.06 mm3 thread fit), 4 x 2802-0004-0018 + nylocks through both side plates (side plates v4 have the holes). Camera sees 29-71 deg over the hood | A gate flap needed a slot through the right plate and lower foot pads; in front of the flywheel the Limelight hit the steel flywheels and the start cube | User (gate: "transfer is the gate") |
| 51 | 2026-11-17 | Limelight cable / turret crossing | USB from the turret to the hubs not planned | Limelight USB-C (right-angle plug, -X end) -> 10 mm corridor down outside the left belt (X -88) -> turret exit (-88, -110) turret-local -> **fixed cable ring channel** r 128-158, Z 231.2-251 round the turret (the bundle coils in it over +/-170 deg; shooter motor / servo leads join at the exit) -> anchor opposite the exit (81.2, 38.0) -> Ø16 hole in `10-DeckPlate-Half` (v6; the mirrored half gets an unused twin) -> right-angle USB-A on the Control Hub USB 3.0 port. Keep-outs (not parts): `05_KeepOut/KO-LimelightCable` (in 50_Turret), `KO-CableRing` (in 70_Electronics). Checks: 0 hits vs the whole robot (ring axisymmetric, so every turret angle), corridor inside r 161.25, clear of the stop-post band | User: account for the USB-C to A cable to the Control Hub | User |
| 52 | 2026-11-17 | Control Hub space | Hubs vertical at the rear under the deck (Y -205.7) | Rear spot is taken by the turret servo / encoder. **REV-31-1595 upright right of the transfer channel**: X 64-93.6, Y -19-124, Z 76-179, ports edge up (USB-A under the deck hole), 0 interferences / > 0.5 mm from every part (front drive motor 4.4 mm, transfer S2 shaft end 7 mm). Placed grounded in 70_Electronics as a space reservation; its mount (M3 standoffs, tray) and the Expansion Hub location are phase H | User |
| 53 | 2026-11-17 | Flywheel motors | 2 x YJ 6000 on a 107T serpentine belt (#46) | **One YJ 6000** (frees a motor): M1 face on the left side plate at turret-local (y -110, Z 334.2), 24T:24T on **97T 3412-0009-0485** (CD 182.5 exact, face holes slotted +/-1.5 for tension); M2, its pulley and screws removed (14 orphan occurrences from the old positions deleted). M1 moved up/back so the rear-low bay is free | User: one motor is enough (slower spin-up / recovery; the steel flywheels carry the shot) | User |
| 54 | 2026-11-17 | Gate (supersedes the "no gate" of #50) | Gate servo 3 + pear flap | Intaking runs the transfer, so the top ball would be pushed into the flywheel: **gate needed**. **Small printed PETG-CF slider** `55-GateSlider` (4 mm, 16 mm wide, round tip) caps the ball column at Z 262-266 (top ball held with centre <= 226.5, below the flywheel grip); it slides **54 mm** out (crank r 27, servo spline at X 99; open, the bar end is 10.5 mm clear of the ball column) through a guide window in `55-SidePlate-R` (v5). Scotch yoke: **servo 3** (2000-0025-0003, spline down) in printed `55-GateMount` on the right plate outer face, 1906-0025-0032 hub, printed `55-GateCrank` (r 22.8, 6 mm, printed pin in the slider slot); 180 deg servo travel = closed -> open. Fasteners: crank 4 x 2802-0004-0008 (counterbored), mount 2 x -0018 + nylock (Z 295), ears 4 x 2802-0004-0014 counterbored into the shelf underside + nylocks on the ears (the crank sweeps under the shelf). Checks: 0 real overlaps (32 new parts vs 50_Turret); full travel 0-180 deg every 30 deg: 0 overlaps, moving gaps >= 3 mm except the intended sliding fits (window 0.2, pin / slot 0.1); hood 0 / 4 / 8.5 deg unchanged; turret any angle clear of the stop post and inside r 161.25, top Z 444.7 | User: gate must be a small sturdy printed part that blocks balls unless open | User |
| 55 | 2026-11-17 | Flywheel contact wheels | 2 x GripForce Gecko 72 mm 30A (3613-0014-0072) (#46) | **2 x goBILDA Hogback traction wheel 72 mm 50A (3626-0014-0072)**, official STEP, same 72 x 24 envelope and place (X +/-13.75, outboard of them the steel flywheels and 1309 hubs); the hood geometry (roller radius 112, 6 mm ball squeeze) is unchanged. Checks: 0 overlaps vs 50_Turret, >= 3 mm to every other part | Team: the wheel itself should not compress (the Gecko is soft) | User |
| 56 | 2026-11-17 | Hood squeeze | `HOOD_SQUEEZE` 6 mm, rollers Ø22 (#47) | **4.5 mm** at all 6 rollers: roller OD 22 -> **19** (`SH_ROLL_D`; PETG-CF core Ø14/Ø17 + 1 mm TPU skin), roller centres unchanged (`SH_ROLL_R` 112), so arms, pivot, sector and servo stay put; measured 4.5 mm per roller in 50_Turret. Clearances only grow | With the hard Hogback wheels (#55) the squeeze is all in the ball; start lower and tune on the rig | User |
| 57 | 2026-11-18 | Wheel guards (user request) | Curved PETG-CF shell per wheel (#25) | **Flat vertical wall** per wheel: Y = axle +/-(55.5..58.5) (3.5 mm off the wheel), Z from the old bottom corner (18.4) to the old top corner (rear 83.9; front capped at 67.8 so it stays 3 mm off the outer intake wheel), between the pod plates; same ears / bolts as #25 plus a bridge strip so each guard is one solid. `guard.py` reads 00_Variables directly (`SRC`; the part files' parameter copies were stale). Checks: 0 overlaps, >= 3 mm to wheels and intake wheels | User: the curved guards were too complex | User |
| 58 | 2026-11-18 | Outer intake wheels (user request) | Gecko 72 at X +/-182.5 | **`02_Printed/30-VectorWheel-R/-L`, print-in-place vectoring wheels**: one PETG-CF print = hub disc + 8 printed axle pins (Ø4.4) + end brackets + 8 rollers (Ø11 x 16, 45 deg, 0.4 mm print-in-place clearance, measured), Ø72 x 22, mirror pair so both push balls inward; bolted flat to the existing 1309 hubs (4 x M4, 16 mm pattern, hub in a Ø32.6 recess); hubs re-jointed to the roller shaft. Checks: 0 overlaps; funnel 5.7, cover 4.6 mm. Sheet parts stay aluminium: the team has a CNC (a 3D-printed conversion was discussed and dropped) | User | User |
| 59 | 2026-11-18 | Outer intake wheels (supersedes #58) | Own print-in-place wheel (#58) | **Remix of AMGD "Vectored Intake Wheels for FRC" (Printables, CC BY 4.0 — credit AMGD)**, the team's chosen design: 2 identical printed halves (second turned 180 deg) + 8 printed rollers on the halves' pins, halves joined by 2 x M4 + nuts; **scaled x1.175 to Ø62 x 36** (largest that clears the front-cover flange bolt tips by 3 mm; Ø72 would hit them), left wheel mirrored (designer's instruction for the other vector); printed 1/2"-hex -> 8 mm REX sleeve keys it to the roller shaft (clocked 28 deg, 0 overlap); at X +/-186.1; retained by REX spacers (right: pulley inboard + 1522-0010-0080 out; left: 1522-0040 + -0080 + -0060 in, -0080 out; 0.9 / 1.6 mm play). The Gecko hubs at these slots were removed. Checks: 0 overlaps; intake belt 3.3, funnel 10.3, cover 9.9 mm. Reaches 10 mm into a ball (Geckos 15) | User: wheel should be like the AMGD design | User |
| 60 | 2026-11-18 | Intake: second pair of vectoring wheels (user request) | Gecko 72 at X +/-128.5 | Same printed wheels as #59 (`30-VectorWheel-R/-L`, Ø62 x 36) at **X +/-122.4** (3.9 mm off the intake plates; 28 mm gap to the centre Geckos <= 54); retained outboard by a 1522-0010-0030 REX spacer against the roller bearing, inboard by the 1309 hub re-used as a clamp collar (X +/-94.4..104.4). Intake now: 3 Gecko (X 0, +/-64.25) + 4 vectoring wheels. Checks: 0 overlaps, no orphans; the spacers are 2.3 mm from the intake plates (inner-race exemption #21) | User | User |
| 61 | 2026-11-18 | Intake: anti-clog asymmetry (user request, team 21229 idea) | Both funnels mirror-identical: face meets the channel line at Y 128 on each side, so two balls from opposite sides reach the 84 mm mouth together and wedge | **`30-Funnel-R` only**: face now ends at `FUN_R_YA` **164 mm** (left stays at `FUN_Y0` 128); body steps out to `FUN_R_XW` 46.2 (1 mm off the channel wall F, which runs Y 30-147) and back to the rear edge, tab / bolts unchanged. Face centre line ends at (12.9, 184) on the right vs (12.6, 148) on the left: the right ball's path to the channel line is longer (~231 vs ~207 mm) and the shallower face (18 deg vs 29 deg off X) moves it inward more slowly, so right and left balls no longer arrive together. Left-funnel-back option dropped: wall F would overlap the funnel body. Rebuilt with `funnel.build(des, 'R')`, orange. Checks: funnel R vs 30_Intake 0 overlaps (3 existing Gecko-belt / cover pairs unchanged), Gecko 4.0, vectoring wheel 8.8 mm; vs whole robot: channel wall F 2.25, pod plate 3.17, incline 4.7, guard 6.1 mm | Static ball sweep of the right face: no cover / plate hits; first contact is the centre Gecko hub (drive contact) and funnel face. **Not yet verified**: a physical or dynamic two-ball run (stagger estimated, not simulated) and a ball sliding off the face end at Y 164 with no guide until wall F at Y 147; options if it jams: a short guide lip at the face end, or `FUN_R_YA` 150-156 | User |
| 62 | 2026-11-18 | Expansion Hub location (user: best cable routing) | Mirror of the Control Hub left of the transfer | **REV-31-1153 (same 103 x 143 x 29.6 as the 1595) upright at the rear**: box X -111..32, Y -184..-154.5 (moved 3 mm rearward after the clearance check), Z 68..171, long side along X, ports edge up, jointed `ExpHub` in 70_Electronics (placed, saved, 99 refreshed). Left mirror rejected: transfer belts / pulleys at X -86..-62, Z 130-205 and the left drive / transfer motors leave only Z < 130 free (needs 103 tall and 20 mm from belts). Routing: battery (Y -178..-136) and switch (rear right) within ~150 mm, rear drive motors, turret cable exit (-88, ~-173) drops straight onto the hub top; only the RS485 link to the Control Hub (front right) is long (~300 mm along the deck). Bottom Z 68 is 1.4 mm over the battery top | Clearance by padded-box boolean (hub is a slab, so the box is exact): battery 1.0-1.5 (static), turret shaft 2106-4008-0720 3.5-4.5 (moving, >= 3 ok), turret servo body 4.5-6, rear-left beam 1120 4.5-6, 1801 plate 6-8 mm, everything else > 12. Static >= 0.5 and moving >= 3 pass; the spec's 20 mm hub-to-moving-part margin does NOT (shaft, servo spline region). **Not yet done**: real interference / distance check, hub mount (tray + 4 x M3 standoffs; attach to rear braces / 1120 beam), Control Hub tray, cable ring tray, grommet | User |
| 63 | 2026-11-18 | Expansion Hub tray (user: accept the 20 mm margin, build the tray) | No mount for the rear Expansion Hub | **`02_Printed/70-HubTray-EH`** (PETG-CF, orange, 86 cm3, X -138..38, Y -204..-184, Z 66..180): 4 mm plate behind the hub with **3 integral 10 mm standoff bosses** on the hub's M3 holes (X -103.5 / 24.5, Z 75.5 / 163.5; the 4th hole (-103.5, 163.5) lies behind the rear-left 1120 channel flange so it is unused), M3 x 20 screws (`01_Vendor/REV/M3x20-SHCS`, generic ISO 4762, heads in 6.2 mm counterbores, ~9 mm into the hub), 3 mm top / bottom ribs (6 mm deep), relief pockets for the rear-brace splice screws (X +/-17, Z 62-95) and rear-left brace screw tips (X -139..-133). **Left ear sits flat on the rear face of the rear-left 1120 channel** (flange Y -191.6..-189.1) and is bolted with 4 x 2802-0004-0016 + 2812-0004-0007 nylocks (inside the channel) at X -131.6 / -115.6, Z 108 / 164 on the channel's 8 mm grid. Parameters `HT_*` in 00_Variables; builder `tools/hubtray.py`. Checks: tray 0 overlaps with every part (contacts only: channel flange, screws, hub face 0.02); nearest others: splice screws 1.2, brace splice 1.65, nuts 2.5 mm; hub + M3 0.07 mm3 (thread engagement); no orphans | Hub is held at the left only by the ear (plus the plate's own stiffness: U-section from the ribs, 150 mm cantilever): not FEA-checked, add a second support to the rear brace if it flexes | User |
| 64 | 2026-11-19 | **PENDING (not built): gate redesign** (user request) | #54 printed PETG-CF slider (scotch yoke, servo 3 + crank, 54 mm stroke) | **Replace with a gate attached directly to a small servo** (arm / flap on the servo spline, held by the servo in both positions), no free-sliding part: the slider has nothing really holding it and falls under gravity when pulled back. Options with numbers to be proposed first; keep the ball-column cap at Z 262-266 and >= 10 mm open clearance; remove `ShGateSlider` / `GateLink`, the side-plate window and the crank | Slider only guided by the window; gravity pulls it down when retracted | User |
| 65 | 2026-11-19 | **PENDING (not built): order of the next work** (user) | Phase H, then I | 1) gate redesign (#64), 2) finish phase H (Control Hub tray, cable-ring tray, grommet, wiring, hub-tray flex check), 3) **phase I flower ramp (spec steps I1-I2, parts in 60_FlowerRamp)**, 4) J shell, 5) K final checks; test #61 intake stagger on the real robot | User asked that these be written as direct next steps | User |
| 66 | 2026-11-19 | **PENDING (not done): print-vs-CNC review of every part** (user request) | Process chosen part by part as the build went (e.g. turret plate, shooter side plates, Limelight mount, hub tray printed; chassis plates, bent parts CNC) | **A review step that goes along with every part**: for each existing part (pass over `02_Printed/*`, `03_Sheet/*`) and for every new part before it is built, decide print or CNC and record it in a table (part, current, recommended, reason, effort to switch). Criteria: stiffness / flex under load (the turret plate carries the shooter and turns +/-170 deg), bearing / hole precision, strength / creep / heat near motors and flywheel, weight, <= 256 mm size limit, part and joint count, cost / lead time / re-spin speed, shape fit (flat or bent plate = CNC, ribbed / curved / hollow = print), material (PETG-CF vs 6061 / 5052). The user approves the table before anything is remodelled | User is unsure whether parts like the turret plate should be CNC rather than printed; printing may still win for some | User |

---

## 0B. Do it the proper way: no workarounds

Every design choice must be the engineered, intended way to do it, the way the vendor and the game manual expect. If the
proper way doesn't fit, **change the design or ask the team (section 0A). Never paper over it.**

| Do this | Never this |
|---|---|
| Shafts turn in proper bearings (goBILDA flanged bearings or pillow blocks), retained by collars or clamping hubs | A shaft spinning directly in a printed hole, or held by friction |
| Belts and chains tensioned by slotted mounts or an idler designed into the part | Tension by "it's tight enough", or by a zip tie |
| Every structural joint uses goBILDA screws + nylock/captive nut/tapped hole (section 7B) | Zip ties, hot glue, tape, hook-and-loop or friction fits as structure |
| Electronics mounted with their own mounting holes per the vendor (REV hubs, Limelight, switch cutout) | Strapping or taping electronics down |
| Battery held by a fixed cradle and the locked door, with the legal 20 A fuse in place (R601) | Battery held only by hook-and-loop, or fuse bypassed |
| Wires sized per R609, strain-relieved, routed in raceways and combs, away from moving parts | Loose wires, wires pinched by panels, wires crossing a belt or the turret |
| Servos used within their rated travel and torque (R502), with hard stops before the servo's limit | A servo stalling against something as its "stop" |
| Parts sized to clear with the stated clearances (`MOVE_CLEAR`, `WHEEL_SHELL_CLEAR`) | Sanding, bending or forcing parts so they fit |
| Rules followed as written (R102–R105, R5xx, R6xx, G-rules). Anything unclear is a question to the team | Reading a rule "creatively" to get around a limit |
| Real vendor CAD for every purchased part (rule 6) | A stand-in shape "just for now" |

---

## 0D. Zero interference, checked at every step

1. **Nothing overlaps. Ever.** The only allowed contact is intended contact: bolted faces, shafts in bearings, belts on
   pulleys, chain on sprockets, gear teeth in mesh, the battery against its cradle and door pad, and a test ball against the
   parts meant to touch it.
2. **Static clearance:** ≥ 0.5 mm between parts that aren't meant to touch. **Moving clearance:** ≥ `MOVE_CLEAR` (3 mm)
   across the whole range of motion. Wires get a 10 mm routing corridor that no part enters.
3. **Check after every step in section 12, not just at the end:** run the CAD tool's interference detection on the module
   just built **plus every module it touches**. The step isn't done until the result is **0 interferences**.
4. **Check every moving part through its full travel:** turret every 10° from -170° to +170°, hood at 45° / 55° / 75°, gate
   open and closed, flower ramp every 10° from deployed to stowed, wheels and rollers rotated. Use a motion study or
   configurations, and interference-check each position.
5. **Vendor parts collide too:** check the real STEP bodies (motor cans, wheel rollers, servo horns, connector housings,
   the Limelight USB-C plug), not simplified boxes.
6. **When something collides:** first try to fix it inside this spec's rules and variables (move by a variable, resize a
   custom part). If the fix changes any number in this spec, a part, the envelope or a clearance, **ask first (section 0A)**.
   Never "fix" a collision by suppressing a part, hiding it, cutting a vendor part, or accepting a small overlap.
7. **Checkpoint report:** every ■ report includes the interference result: "0 interferences, N positions checked", or the
   list of collisions and the proposed fixes.

---

## 1. Coordinate frame (top assembly)

| Axis | Direction |
|---|---|
| **Origin** | On the floor (tile surface), directly under the robot's rotation center |
| **+X** | Robot right |
| **+Y** | Robot front (intake side) |
| **+Z** | Up |

All positions below are **(X, Y, Z) in mm** in this frame unless a section says "local". The turret is drawn at
**turret angle 0°** (shooting toward +Y). The flower ramp is drawn **stowed**, with a configuration or mate value for
"deployed".

---

## 2. Master variables (create these first, in a variables table or feature)

Write derived values as **formulas** (shown in the "=" column), not as typed numbers. Values are mm or degrees.

### 2.1 Envelope and printing

| Name | Value / formula | Meaning |
|---|---|---|
| `ENV_START` | 449.5 | Max start size in every axis (17.7 in) |
| `ENV_REACH` | 602.0 | Max total length with the ramp anywhere in its swing (23.7 in) |
| `PRINT_BED` | 256 | Bambu Lab A1 bed size |
| `PRINT_MAX` | = `PRINT_BED` − 6 | Largest allowed printed-part dimension |
| `MOVE_CLEAR` | 3.0 | Minimum clearance between any moving part and anything else |

### 2.2 Shell

| Name | Value / formula | Meaning |
|---|---|---|
| `SHELL_HALF` | 222.3 | Shell outer half-width and half-length |
| `SHELL_T` | 5.6 | Printed wall thickness |
| `SHELL_FLOOR_GAP` | 14.0 | Shell bottom edge above tiles |
| `SHELL_H_MAIN` | 193.0 | Main tub wall height |
| `SHELL_H_FRONT` | 127.0 | Front wall section height |
| `SHELL_RC` | 22.9 | Rear corner outer radius (keeps the rear wheels inside, see `WHEEL_SHELL_CLEAR`) |
| `NOSE_R` | 5.1 | Front-wall nose radius |
| `CURL_IN` | 14.0 | Front curl depth inward |
| `CURL_BACK` | 26.7 | Curl blend length |
| `GUIDE_H` | 44.0 | Guide-wall height (must stay under the roller) |
| `LAP_W` | 10.0 | Shell seam lap width |

### 2.3 Chassis and drive

| Name | Value / formula | Meaning |
|---|---|---|
| `RAIL_X` | 145.3 | Side rail centerline X (±) |
| `RAIL_Z` | = `WHEEL_Z` (52.0) | Rail centerline Z (decision #3) |
| `RAIL_LEN` | 312 | goBILDA 1120-0012-0312 (decision #1) |
| `RAIL_Y0` | -200.4 | Rail rear end Y (decision #1) |
| `CH_W` / `CH_WALL` | 48 / 2.5 | 1120 channel section and wall (from STEP) |
| `UPRIGHT_LEN` | 144 | goBILDA 1120-0005-0144 (decision #2) |
| `UPRIGHT_Y_F` / `_R` | = `RAIL_Y0` + 9 × `BORE_PITCH` (15.6) / = `RAIL_Y0` + `BORE_PITCH` (-176.4) | Upright Y positions, centred on rail bores (decision #5) |
| `DECK_Y_F` / `DECK_Y_R` / `DECK_L` | 49.5 / = `UPRIGHT_Y_R` − `CH_W`/2 (-200.4) / = difference (249.9) | Deck plate Y extent (decision #5) |
| `DECK_Z` | = `RAIL_Z` + `CH_W`/2 + `UPRIGHT_LEN` + `PLATE_T` (223.175) | Deck plate top face (decision #2) |
| `BELLY_W` / `BELLY_L` / `BELLY_Y` | 286.6 / 243.8 / -94.0 | Belly plate size and centre Y (decision #4) |
| `BELLY_TOP_Z` | = `RAIL_Z` − `CH_W`/2 (28.0) | Belly plate top face = rail bottom (decision #3) |
| `PLATE_T` | 3.175 | Aluminum plate thickness |
| `WHEEL_D` | 104 | GripForce mecanum diameter (from STEP) |
| `WHEEL_W` | 37.9 (from STEP) | Mecanum wheel width (measured on 3625-0001-0104) |
| `WHEEL_X` | 191.8 | Wheel center X (±). Must satisfy the next two rows |
| `WHEEL_SHELL_CLEAR` | ≥ 3.0 | Wheel (incl. rollers) to shell inner surface, everywhere |
| `WHEEL_RAIL_GAP` | 1.5 | Spacer between wheel inner face and rail |
| `WHEEL_Z` | = `WHEEL_D` / 2 | Axle height |
| `WHEEL_Y_F` | 87.6 | Front axle Y (decision #1) |
| `WHEEL_Y_R` | -152.4 | Rear axle Y (moved forward so the wheel clears the rear corner) |
| `DRIVE_MOTOR` | config: 312 / 435 rpm | Yellow Jacket choice |
| `FRONT_BELT_CD` | = `WHEEL_Y_F` − 15.2 | Front belt center distance |

### 2.4 Intake (POLLEN only)

| Name | Value / formula | Meaning |
|---|---|---|
| `BALL_D` | 71.0 | POLLEN diameter |
| `NECTAR_D` | 91.0 | NECTAR diameter (must NOT fit under `TUBE_Z` − `TUBE_D`/2) |
| `GECKO_D` | 72 | GripForce Gecko diameter (3613-0014-0072) |
| `GECKO_W` | from STEP | Gecko width |
| `GECKO_DURO` | config: 30A black / 15A grey | Gecko durometer |
| `ROLLER_SQUEEZE` | 15.0 | How far the roller presses into a ball |
| `ROLLER_Z` | = `BALL_D` − `ROLLER_SQUEEZE` + `GECKO_D` / 2 | Roller axis Z (= 92) |
| `ROLLER_Y` | 172.7 | Roller axis Y |
| `SLOT_PITCH` | = `GECKO_W` + 0.5 | Wheel spacing on the roller |
| `SLOTS` | 13 | Total slots (outer 2 each side = vectoring) |
| `VECTOR_N` | 2 | Vectoring wheels per side |
| `VECTOR_ROLLER_DEG` | 45 | Vectoring roller angle |
| `INTAKE_MOTOR` | config: 1150 / 1620 rpm | Intake Yellow Jacket |

### 2.5 Transfer

| Name | Value / formula | Meaning |
|---|---|---|
| `CH_INNER` | = `BALL_D` + 13 | Channel inner width |
| `INCLINE_DEG` | 33 | Incline angle |
| `TUBING_OD` | 9.5 | Surgical tubing OD |
| `FINGER_LEN` | 27 | Tubing finger length |
| `FINGERS_PER_HUB` | 4 | Fingers per hub |
| `HUBS_PER_SHAFT` | 4 | Hubs per shaft |
| `TRANSFER_RATIO` | 2.0 | Motor to shaft reduction |

### 2.6 Turret and shooter

| Name | Value / formula | Meaning |
|---|---|---|
| `TURRET_Y` | -63.5 | Turret axis Y |
| `TURRET_ORIGIN_Z` | from STEP | ⚠ Top of the goBILDA turret's rotating ring |
| `TURRET_LIMIT` | 170 | ± hard stop |
| `TURRET_SOFT` | = `TURRET_LIMIT` − 5 | Software limit |
| `TURRET_SERVO` | config: Dual Mode / Axon MAX+ | Turret servo |
| `FLY_D` | 82 | Flywheel contact diameter |
| `FLY_LOCAL_Y` / `_Z` | 68.6 / 69.9 | Flywheel axis, turret-local |
| `HOOD_SQUEEZE` | 6.0 | Squeeze on a ball between flywheel and hood rollers |
| `HOOD_ROLLER_D` | 17.8 | Hood roller diameter |
| `HOOD_ROLLER_R` | = `FLY_D`/2 + `BALL_D` − `HOOD_SQUEEZE` + `HOOD_ROLLER_D`/2 | Hood-roller center radius (≈ 115) |
| `HOOD_MIN` / `HOOD_MAX` | 45 / 75 | Hood launch-angle hard stops |
| `HOOD_RATIO` | 3.0 | Sector-gear reduction |
| `LL_PITCH` | 50 | Limelight pitch up. With V-FOV 42°, it sees 29°–71° above horizontal, so the HIVE tags stay in view up close |
| `LL_W` / `LL_H` / `LL_T` | 72.11 / 48.11 / 16.80 | Limelight 3A body size |

### 2.7 Flower ramp

| Name | Value / formula | Meaning |
|---|---|---|
| `TUBE_D` | 12.7 | 1/2 in tube |
| `TUBE_Y` / `TUBE_Z` | 215.9 / 85.1 | Tube axis (bottom at 78.7: NECTAR excluder) |
| `BAR_W` / `BAR_D` / `BAR_H` | 370 / 40 / 8 | Bar width, depth, height |
| `BAR_SLOPE` | 15 | Knife-edge slope (deg) |
| `ARM_T` | 8 | Arm thickness |
| `RAMP_ARM_R` | 157.5 | Pivot to knife edge (keep swing ≤ `ENV_REACH`) |
| `RAMP_STOW_DEG` | -153 | Stowed rotation |

### 2.8 Electronics

| Name | Value / formula | Meaning |
|---|---|---|
| `BATT_L` / `BATT_W` / `BATT_H` | from REV-31-1302 STEP | Battery size (concept assumed ≈ 150 × 81 × 28) |
| `BATT_CLEAR` | 1.0 | Battery to cradle wall clearance per side |
| `BATT_Y` | -174.0 | Battery center Y (rear bay) |
| `HUB_STANDOFF` | 10 | Standoff height under each hub |
| `HUB_GAP` | 12 | Gap between hubs |
| `PORT_CLEAR` | 15 | Free space on every port edge |
| `DOOR_GAP` | 15 | Door to hub ports |
| `SWITCH_HOLE_D` | 32 | Finger hole in the top cover |
| `SWITCH_RECESS` | 15 | Switch actuator below the cover |
| `SWITCH_CUTOUT` | 27.5 × 10.6 | REV-31-1387 panel cutout (from REV) |

---

## 3. File and assembly structure

Onshape is recommended (goBILDA and REV publish official Onshape/STEP CAD, and teammates can edit at the same time). In
Fusion 360, use the same tree with one component per row.

```
26123-BIOBUZZ-Robot            (Onshape document, or Fusion project folder)
├─ 00_Variables                 Part Studio: variables table only (section 2)
├─ 01_Vendor/                   Imported official STEP/Onshape parts, untouched, one folder per vendor
│   ├─ goBILDA/  REV/  Axon/  Limelight/  Hardware(McMaster)/
├─ 02_Printed/                  ONE PART FILE PER PRINTED PART (see section 7). Each one is its own Part Studio /
│   │                            Fusion design, driven by 00_Variables, exportable straight to a 3MF for the A1
│   ├─ 10-BatteryCradle                       ├─ 30-VectorHub-LH / -RH     ├─ 40-TubingHub          ├─ 40-InclineFrame
│   ├─ 40-ChimneyRib-L / -R      ├─ 50-TurretPlate            ├─ 50-StopPost / 50-StopDog
│   ├─ 55-SidePlate-L / -R       ├─ 55-MotorMount             ├─ 55-LimelightMount     ├─ 56-Hood
│   ├─ 56-HoodRoller             ├─ 56-PinionBracket          ├─ 55-Gate (if printed)
│   ├─ 60-Arm-L / -R             ├─ 60-BarHalf                ├─ 60-Splice            ├─ 60-StopBlock
│   ├─ 70-HubFrame               ├─ 70-HubClip               ├─ 70-SwitchPocket       ├─ 70-CableComb
│   ├─ 80-WallFront-L / -R       ├─ 80-WallRear-L / -R        ├─ 80-RearLower-L / -R
│   ├─ 80-DoorHinge / 80-DoorLatch                            ├─ 80-SignPlate
├─ 03_Sheet/                    Cut parts (aluminum + polycarbonate), one part file each, with DXF export
│   ├─ 10-BellyPlate  10-DeckPlate  40-ChannelWall-L/-R  70-HubTray  80-TopCover  80-RearDoor
├─ 10_Chassis          (asm)    rails, uprights, inserts 03_Sheet/10-*, 02_Printed/10-BatteryCradle
├─ 20_Drivetrain       (asm)    4 motors, 4 mecanum wheels, axles, belts, pulleys
├─ 25_Odometry         (asm)    Pinpoint + 2 four-bar pods
├─ 30_Intake           (asm)    roller shaft, 9 Gecko + inserts 30-VectorHub-LH ×2 / -RH ×2, intake motor, chain, throat sensor
├─ 40_Transfer         (asm)    inserts 40-* printed + sheet parts, 4 tubing shafts, transfer motor, belts/chain, gate sensor
├─ 50_Turret           (asm)    goBILDA turret, turret servo + 64T gear, Through Bore, inserts 50-*
│   └─ 55_Shooter      (asm)    inserts 55-*, flywheel shaft/wheels/masses, 2 motors + belts, gate servo, Limelight
│       └─ 56_Hood     (asm)    inserts 56-Hood, 56-HoodRoller ×7, 56-PinionBracket, hood servo
├─ 60_FlowerRamp       (asm)    tube, bearings, inserts 60-* , Axon MAX+, GT2 belt + pulleys
├─ 70_Electronics      (asm)    Control Hub, Expansion Hub, inserts 70-* + 03_Sheet/70-HubTray, battery, switch, Blinkin, Servo Hub
├─ 80_Shell            (asm)    inserts 80-* printed + 03_Sheet/80-TopCover, 80-RearDoor
└─ 99_Robot_Top        (asm)    places 10–80 and holds the envelope check bodies (section 10)
```

**Printed parts are never modeled inside an assembly.** Each one lives in `02_Printed/` as its own part file and is
**inserted** into its assembly as a component. Mirror pairs are separate files (or one file with L/R configurations),
and repeated parts (tubing hubs, hood rollers) are one file inserted many times. That way each print can be opened,
changed and exported to a 3MF on its own, and the change shows up everywhere it's used.

**Naming:** `<asm#>-<part>-<variant>`, for example `30-VectorWheel-LH`, `80-WallFront-R`. Mirror pairs end in `-L` / `-R`.
Custom parts get a Part Number property `26123-<asm#>-<nn>` and a Material property.

**Configurations:** `60_FlowerRamp` has `Stowed` / `Deployed` (the arm rotation mate at `RAMP_STOW_DEG` / 0). `56_Hood` has
`45°` / `55°` / `75°`. `50_Turret` exposes a rotation mate from -170° to +170°.

---

## 4. Official purchased parts (import these; don't model them)

goBILDA STEP files follow the pattern `https://www.gobilda.com/content/step_files/<SKU>.zip`. Each product page also links
"STEP file" and "Onshape". REV parts: the REV product page, under "CAD". Treat ⚠ SKUs as best known; confirm on the vendor
page before placing.

| # | Part | SKU / source | Qty | Used in |
|---|---|---|---|---|
| P1 | goBILDA 1120 Series U-Channel (48 mm), length per `RAIL_LEN` | goBILDA 1120 series ⚠ pick length | 2 | 10 rails |
| P2 | goBILDA 1120 Series U-Channel, ≈ 136 mm | goBILDA 1120 series ⚠ | 4 | 10 uprights |
| P3 | Yellow Jacket 5203, 312 rpm 19.2:1 | 5203-2402-0019 ⚠ | 4 | 20 drive |
| P4 | Yellow Jacket 5203, 1150 rpm 5.2:1 | 5203-2402-0005 ⚠ | 2 | 30 intake, 40 transfer |
| P5 | 6000 rpm motor (5000 Series or 5203 1:1) | goBILDA 5000 Series / 5203-2402-0001 ⚠ | 2 | 55 flywheel |
| P6 | GripForce Mecanum Wheel Set 104 mm | goBILDA (set of 4) ⚠ | 1 set | 20 |
| P7 | **GripForce Gecko Wheel 72 mm, 30A black, hub-mount** (14 mm bore, 16 mm square hole pattern, 52 g) | **3613-0014-0072** (STEP: gobilda.com/content/step_files/3613-0014-0072.zip) | 9 | 30 roller. Mounted on the 8 mm REX shaft through goBILDA hubs on the 16 mm pattern ⚠ (hub SKU) |
| P8 | Gear-Driven Turret 2.75:1, 105 mm ID (incl. 64T gear 2302-0014-0064 and 1-side 2-post mount) | **3208-0004-0001** | 1 | 50 |
| P9 | goBILDA Dual Mode Servo | **2000-0025-0003** (team owns) | 3 | 50 turret, 56 hood, 55 gate |
| P10 | Axon MAX+ servo | Axon Robotics (official CAD) | 1 | 60 |
| P11 | Pinpoint Odometry Computer | 3110-0002-0001 ⚠ | 1 | 25 |
| P12 | 4-Bar Odometry Pod | 3110-0001-0001 ⚠ | 2 | 25 |
| P13 | Steel Flywheel 82 mm / 152 g | 3628-0032-0082 ⚠ | 2 | 55 |
| P14 | REV Control Hub | REV-31-1595 | 1 | 70 |
| P15 | REV Expansion Hub | REV-31-1153 | 1 | 70 |
| P16 | REV Slim Battery | REV-31-1302 | 1 | 70 |
| P17 | **REV Switch Cable and Bracket**: rated > 20 A at 12 V, one male + one female XT30, panel-mount in a **27.5 × 10.6 mm** rectangular cutout, mounting bracket included | **REV-31-1387** (STEP: revrobotics.com/content/cad/REV-31-1387.STEP; Onshape doc linked on the product page) | 1 | 70 |
| P18 | REV Blinkin LED Driver | REV-11-1105 | 1 | 70 |
| P19 | REV Servo Hub (optional) | REV-11-1855 | 1 | 70 |
| P20 | REV Through Bore Encoder | REV-11-1271 | 1 | 50 |
| P21 | REV Color Sensor V3 | REV-31-1557 | 1 | 30 throat |
| P22 | REV 2m Distance Sensor | REV-31-1505 | 1 | 40 gate |
| P23 | REV Magnetic Limit Switch | REV-31-1462 | 1 | 50 home |
| P24 | **Limelight 3A** (team spec): footprint **72.11 × 48.11 mm**, thickness **16.80 mm**, 0.20 lb; mounting **4 × #10 thru, 4 × M3 and 6 × M4 threaded holes**; USB-C only (4.1–5.75 V, 4 W max); OV5647 640 × 480 at 90 fps; FOV **H 54.5° × V 42°**; green status light, no LEDs | Limelight official STEP. If none, model from these numbers plus measured hole positions on the team's unit (ask first, section 0A) | 1 | 55. Mount with goBILDA **M4 screws into its M4 threaded holes**. Leave ≥ 20 mm behind the USB-C port for a right-angle cable |
| P25 | goBILDA 8 mm REX shafts, flanged bearings, pillow blocks, hubs, M4 hardware | goBILDA, per joint | — | all |
| P26 | goBILDA servo hub (25T) | goBILDA ⚠ | 3 | 50, 56, 60 |
| P27 | HTD 5 mm belts/pulleys, GT2 belt/pulleys, #25 chain/sprockets | goBILDA / Misumi STEP | — | 20, 40, 55, 60 |
| P28 | 1/2 in (12.7 mm) aluminum round tube, 432 mm | goBILDA 1/2 in tube ⚠ | 1 | 60 |
| P29 | 3/8 in OD surgical tubing | McMaster (model as Ø9.5 cylinders, 27 mm long) | — | 40 |
| P30 | Compliant contact wheel ≈ 82 mm 45A | AndyMark Stealth / goBILDA Gecko ⚠ | 3 | 55 |

The **mecanum-style vectoring wheels** (4: 2 left-hand, 2 right-hand, Ø72 mm) have no confirmed COTS part. Model them as
custom printed hubs (section 6.3) carrying 9 rollers each.

---

## 5. Placement of every component (top frame, mm)

### 10_Chassis

| Item | Position / orientation |
|---|---|
| Side rails (P1) ×2 | Channel centerline X = ±`RAIL_X` (145.3), Z = 52.1; runs along Y from -213.4 to +132.0; channel opening faces inward (toward X = 0) |
| Front uprights (P2) ×2 | Vertical, centered X = ±145.3, Y = 25.4, from Z 76.2 to 211.1, bolted to rail top |
| Rear uprights (P2) ×2 | Vertical, X = ±145.3, Y = -167.6, Z 76.2 → 211.1 |
| Belly plate (custom C1) | 3.175 mm aluminum, 256.5 (X) × 243.8 (Y), center (0, -94.0, 25.4), bolted to rail bottoms; cutouts for both odometry pods |
| Turret deck plate (custom C2) | 3.175 mm aluminum, 353.1 (X) × 241.3 (Y), from Y -191.8 to +49.5, top face Z = 213.9; Ø111.8 bore cutout centered (0, -63.5); bolted to the 4 upright tops |

### 20_Drivetrain

| Item | Position / orientation |
|---|---|
| Mecanum wheels (P6) | Centers (±191.8, 91.4, 52.1) front, (±191.8, -152.4, 52.1) rear. **No part of any wheel may cross the shell outline: ≥ 3 mm to the shell inner surface everywhere, including the rear corners (checked in the concept model: 3.7 mm).** 1.5 mm spacer to the rail. Axle along X. Roller pattern: viewed from above, rollers form an **X** |
| Axles | 8 mm REX, through a flanged bearing in each rail, wheel outboard of the rail |
| Rear motors (P3) ×2 | Axis along X at (Y -86.4, Z 52.1); output at X = ±120.7; **belted** (HTD5 9 mm, 1:1, plane X = ±119.4) to the rear axle at Y -152.4, so the rear bay stays free for the battery. Previously pointing outward, direct-coupled to the rear axle; body runs inward to X ≈ ±20 |
| Front motors (P3) ×2 | Axis along X at (Y 15.2, Z 52.1); output at X = ±120.7; 9 mm HTD5 belt in plane X = ±120.7 to a 1:1 pulley on the front axle (76.2 mm center distance) |

### 25_Odometry

| Item | Position |
|---|---|
| Forward pod (P12) | Wheel contact under (91.4, -55.9); wheel axis along X (measures Y travel); mounted to the underside of the belly plate through a cutout |
| Strafe pod (P12) | Wheel contact under (-91.4, -30.5); wheel axis along Y (measures X travel) |
| Pinpoint (P11) | On top of the belly plate at (-91.4, -22.9, 31.8). Record both pod offsets from origin for the Pinpoint setup |

### 30_Intake

| Item | Position / orientation |
|---|---|
| Roller shaft | 8 mm REX along X, axis (Y 172.7, Z 91.4), length 422, ends in bearings in the front side walls |
| 13 wheel slots | Slot i (i = 0…12) center X = -160.0 + i × 26.7. Slots 0, 1, 11, 12 = vectoring wheels (custom C6: slots 0–1 **left-hand**, 11–12 **right-hand**, rollers angled to push balls toward X = 0). Slots 2–10 = Gecko 72 mm (P7) |
| Intake motor (P4) | Axis along X at (Y 121.9, Z 121.9), output end at X = +201 (pointing +X); #25 15T sprocket at X = 207 |
| Roller sprocket | #25 15T on the roller shaft at X = 207 (outboard of the right vectoring wheel, inside the right front wall) |
| Guide walls (part of shell piece "front side wall", see 80_Shell) ×2 | 5 mm printed walls, 44 mm tall (Z 9 → 53, stays under the roller and vectoring wheels). Start **flush with the side wall's inner face** at (±216.7, 182.9), run back along it to (±216.7, 152.4), then curve inward through (±177.8, 147.3) and (±114.3, 138.4) to the channel at (±45.7, 133.4). Tangent-continuous (G1) everywhere, no ledge where it meets the side wall. Must stay above Y 143.5 wherever |X| > 181.6 (front drive wheel clearance) |
| Throat sensor (P21) | On the left guide wall inner face at (49.5, 132.1, 40.6), facing +X |

**Rule:** nothing sits under the balls in front of the incline. No floor plate.

### 40_Transfer

| Item | Position |
|---|---|
| Incline floor (custom C8) | Printed rib frame + grip mat, 91 mm wide, plane from (Y 134.6, Z 7.6) up to (Y -10.2, Z 101.6) (≈ 33°) |
| Channel walls | 1.5 mm polycarbonate (custom C9), planes X = ±44.5 (inner gap `CH_INNER` = 84), following the incline, 112 mm tall |
| Incline tubing shaft 1 | Along X, axis (Y 111.3, Z 130.3), length 81, 4 tubing hubs (custom C10), extended on the left to X = -88.9 for the drive pulley |
| Incline tubing shaft 2 | Axis (Y 70.8, Z 156.6) |
| Chimney | Polycarbonate side walls at X = ±44.5, back wall at Y -128.3, front wall at Y -14.0 with grip mat; floor at Z 100.3; open up through the deck bore |
| Chimney tubing shafts | Axis (Y -116.8, Z 127.0) and (Y -116.8, Z 172.7) |
| Transfer motor (P4) | Axis along X at (Y 121.9, Z 121.9), output end at X = -88.9 pointing **+X** (inward), HTD5 belt in plane X = -88.9 to incline shaft 1 |
| Stage links | HTD5 belts in plane X = -52.1 and #25 chain in plane X = +52.1, linking shaft 1 → 2 → chimney 1 → chimney 2, ≈ 2:1 reduction from the motor |
| Gate sensor (P22) | Chimney front wall, Z ≈ 200, facing -Y |

### 50_Turret (rotating frame: origin (0, -63.5, `TURRET_ORIGIN_Z`), local axes = top axes at 0°)

| Item | Position |
|---|---|
| goBILDA turret (P8) | Housing bolted on the deck plate top, bore coaxial with Z axis through (0, -63.5) |
| Turret drive (#40) | ServoBlock 3202-0001-2501-DeckMount under the deck, servo 2000-0025-0003, 50-GearSpacer + 64T at azimuth `TURRET_DRV_ANG` -60 deg (world (48, -146.6)), square turned `SB_CLOCK` |
| Through Bore (P20, #41) | Mirror azimuth 240 deg (world (-48, -146.6)): 64T + 1309 hub + REX 72 shaft, 1611 in 50-EncoderPlug, Through Bore ears up under the plug flange, 50-EncoderSleeve |
| Stop post (custom C11) | Fixed on the deck at (`POST_X`, `POST_Y`) = (103.4, -120.7), dia 12.7, TPU sleeve at plate height |
| Stop tab (custom C12) | Part of the turret plate rim, out to `DOG_R` 125; hits the post at +/-170 deg (checked) |
| Home switch (P23) | On the deck near the post, magnet on the tab (phase H) |
| Turret plate (custom C13, #42) | 50-TurretPlate OD 217 / ID 105 x 8, underside relieved 3 mm beyond r 66.6, on the ring gear (8 x M4) |

### 55_Shooter (turret-local)

| Item | Local position |
|---|---|
| Side plates (custom C14) ×2 | Inner faces at X = ±58.4, 6.4 mm thick, from local Z 17.8 up |
| Flywheel shaft | 8 mm REX along X at local (Y 68.6, Z 69.9), length 152 |
| Contact wheels (P30) ×3 | At local X = -29.2, 0, +29.2 |
| Steel flywheels (P13) ×2 | At local X = ±47.0 |
| Flywheel motors (P5) ×2 | Axes along X at local (Y -81.3, Z 30.5), outputs outward at X = ±72.4; 1:1 belts in planes X = ±72.4 up to pulleys on the flywheel shaft |
| Gate (custom C15) + servo (P9) | Pivot axis vertical at local (76.2, 39.4), plate 2.3 mm at local Z 12.2–14.5; closed covers the bore center, open = rotate -100° |
| Limelight 3A (P24) | Lens center at local (0, 128.3, 52.1), pitched **50° up** |

### 56_Hood (pivots on the flywheel axis)

| Item | Position |
|---|---|
| Hood shell (custom C16) | Arc radius 125.7 around the flywheel axis, from 140° to 215° (angle measured in the local Y-Z plane from +Y toward +Z), width 112 |
| Hood rollers ×7 | Ø17.8 printed sleeves on 4 mm shafts + 684ZZ, on radius `HOOD_ROLLER_R` = 113 at 145°, 155° … 205° |
| Sector gear (custom C17) | MOD 1, pitch radius 135.1 from 130° to 180°, in plane local X = -50.8 |
| Hood servo (P9) | Outside the left side plate, pinion meshing at 160° on radius 148.6, local (X -74.9, Y -71.0, Z 120.7) |
| TPU stop blocks | Both sector ends (127° and 183°); fixed pinion bracket (custom C18) at 160° stops them at 45° and 75° launch |

### 60_FlowerRamp (pivot axis = tube axis (Y 215.9, Z 85.1), rotation about X)

| Item | Position (deployed = 0°) |
|---|---|
| Tube (P28) | Along X, length 432, axis (Y 215.9, Z 85.1); bearings pressed into the two front-wall noses |
| Arms (custom C19) ×2 | At X = ±185.4; straight from the tube to the bar foot at local (ΔZ -77.5, ΔY +94.0) |
| Bar halves (custom C20) ×2 | Deployed: lying on the tiles, back edge Y = 308.6, knife edge Y = 348.5, total X span ±185 |
| Axon MAX+ (P10) | Inside the right wall at (200.7, 160.0, 162.6), output +X; GT2 1:1 belt in plane X = 212.1 to a tube-clamp pulley |
| Stops | TPU blocks at (±194.3, 207.0, 102.9) for deployed; TPU stow stops on the same blocks' back faces (no front fairing) |
| Stowed | Rotate the whole sub-assembly `RAMP_STOW_DEG` = -153° about the tube axis |

### 70_Electronics

| Item | Position |
|---|---|
| Hub tray (03_Sheet/70-HubTray) | 1.5 mm polycarbonate, vertical, plane Y = -183, X ±140, Z 60 → 205, **bolted to 70-HubFrame**, which is bolted to both rear uprights (4 × M4) and the belly plate (2 × M4). It can't flex or slide |
| Control Hub (P14) | Vertical, center (-59.7, -205.7, 133.4) (above the battery bay), ports facing -Y (toward the door). **Fixed with M3 screws through its own mounting holes into 10 mm aluminum standoffs** on the tray, plus 2 × 70-HubClip over its top edge. No hook-and-loop or zip ties |
| Expansion Hub (P15) | Vertical, center (+59.7, -205.7, 133.4), mounted the same way. ≥ 12 mm gap between hubs, ≥ 15 mm free on every port edge, ≥ 6 mm under the deck plate (orient so no port faces the deck; confirm with the REV STEP and ask if tighter), ≥ 20 mm from any moving part |
| Safety | Both hubs sit **inside the metal frame**: between the rear uprights, above the rear drive motors, under the deck, behind the door. Nothing that moves (turret, belts, chain, wheels) can reach them. The rear door is spaced 15 mm off the hub ports, so a hit to the door can't press on the plugs. Every cable is strain-relieved in a 70-CableComb |
| **Battery bay (P16)** | **Fixed cradle, no moving parts.** The REV Slim battery sits flat in **10-BatteryCradle**, center (0, `BATT_Y` = -174.0, 41.1), long side along X. The cradle has 3 printed walls (front + both sides, 28 mm tall, 1 mm clearance to the battery) bolted to the belly plate with 4 goBILDA M4 screws. **The rear door is the 4th wall:** a 3 mm TPU pad on the door's inside presses the battery gently against the cradle when the door is shut. **Lock:** 2 × **80-DoorLatch**, recessed push-and-turn latches sunk 5 mm into the door, with no edge a robot can catch. Opening takes press + 90° turn, which a hit can't do. **Swap:** press-turn both latches, fold the door down, unplug the XT30, lift the battery out, then reverse. No tools. Leave 40 mm of free XT30 cable |
| **Main power switch (P17)** | **Inside the robot, protected, but reachable without opening anything.** Mounted in the red printed 70-SwitchPocket on top of the turret deck plate at the rear right corner, switch center (162.6, -188.0, 216.0). The pocket's top plate has the REV **27.5 × 10.6 mm** panel cutout (`SWITCH_CUTOUT`) and uses the included REV bracket. Both XT30 leads run down through a grommet in the deck to the battery and the hubs, ≥ 18 AWG (R609). Its actuator sits **15 mm below the top cover**, reached through a **Ø32 mm finger hole** in 80-TopCover directly above it. Robots can't hit it: it's inboard of the shell walls, above the bumpers, and recessed under the cover. It's ≈ 35 mm outside the turret's swing circle (radius ≈ 157 around (0, -63.5)) and below every turret part and away from belts and wheels (R603). Print "POWER ON/OFF" on the cover next to the hole. If the inspector asks for faster access, the hole can grow to Ø40 |
| Blinkin (P18) | Tray, (-124.5, -215.9, 185.4) |

### 80_Shell

| Item | Geometry |
|---|---|
| Main tub | U-shape (open at front) outer ±222.3 × rear -222.3, outer rear corner radius `SHELL_RC` = 22.9, wall `SHELL_T`, Z 14.0 → 207, top edge filleted 6 mm |
| Front wall sections ×2 | Continue the side walls from Y 132 to 222.3, height Z 14 → 141. Front: nose radius 5.1, inner face curls inward 14.0 mm then blends back into the inner wall face over 26.7 mm, smooth (G1) on both sides. The curl must end in front of the outer vectoring wheel (wheel front Y ≈ 208.8) |
| Top cover | 1.5 mm polycarbonate, X ±219, Y -219 → 55.9, Ø180 turret cutout at (0, -63.5), Ø32 power-switch finger hole at (162.6, -188.0), on 8 mm spacers above the deck |
| Rear door | 1.5 mm smoked polycarbonate, 249 × 178, from Z 23 to 201, **bottom-hinged on 2 printed hinges with goBILDA M4 pivots, so it folds down for battery and hub access**, locked by 2 recessed push-and-turn latches (80-DoorLatch). TPU pad on the inside holds the battery |
| Signs ×3 | 6.5 × 2.5 in team-number plates on both sides at (±224.4, -61, 74) and rear center (0, -224.4, 51), with swappable red/blue inserts (R401–R403) |

---

## 6. Custom parts (model from these dimensions)

| ID | Part | Key dimensions | Material / process |
|---|---|---|---|
| C1 | Belly plate | 256.5 × 243.8 × 3.175, goBILDA 8 mm grid holes on rail lines, 2 pod cutouts 30 × 70 | 6061 aluminum (SendCutSend) |
| C2 | Turret deck plate | 353.1 × 241.3 × 3.175, Ø111.8 bore, turret bolt pattern from P8 STEP | 6061 aluminum |
| C6 | Vectoring wheel | Ø72 OD, 26 wide, printed hub with 9 rollers Ø15 × 25 at 45°, 8 mm REX bore; LH and RH versions | PETG hub, TPU rollers on 3 mm pins |
| C7 | Guide wall | Part of the front side-wall print: 5 thick × 44 tall, curve per section 5, M4 tab to the rail top | ASA/PETG (with the wall) |
| C8 | Incline rib frame | 91 wide, plane per section 5, ribs every 40 mm, grip mat on top | PETG |
| C9 | Channel walls | 1.5 polycarbonate, 112 tall, follow the incline and chimney | Polycarbonate |
| C10 | Tubing hub | Ø22, 12 wide, 8 mm REX bore with M3 clamp, 4 radial Ø9.6 sockets for 27 mm tubing fingers | PETG 100 % |
| C11–C12 | Turret stops | Post Ø12.7 × 20; dog 14 × 19 × 6; both with 3 mm TPU faces | PETG + TPU |
| C13 | Turret plate | OD 218 / ID 105 × 5, pattern from P8 | CF-PETG |
| C14 | Shooter side plates | Profile per concept page, 6.4 thick, bearing bosses for the flywheel shaft | CF-PETG |
| C15 | Feed gate | Pear shape: Ø43 at pivot, Ø89 lobe 82 mm away, 2.3 thick, 8 lightening holes | 5052 aluminum or CF-PETG |
| C16 | Hood shell | R125.7 arc 140–215°, 112 wide, 4.5 thick, roller bosses | CF-PETG |
| C17 | Sector gear | MOD 1, R135.1, 130–180°, 8 thick, integrated with C16 | CF-PETG 100 % |
| C18 | Pinion bracket | Surrounds the hood servo pinion, TPU stop faces at both ends | PETG |
| C19 | Flower arm | 8 thick, 20 wide, 1/2 in tube clamp (Ø12.9 bore, slit, M3 pinch) at one end, foot tab with 2 × M4 (8 mm apart) at the other | CF-PETG |
| C20 | Flower bar half | 185 × 40 × 8, profile: 10 mm flat back strip then ≈ 15° slope to a 0.6 mm edge, 4 × M4 vertical holes | CF-PETG |
| C21 | Electronics tray | 1.5 polycarbonate, standoff holes for P14/P15 patterns (from REV STEP) | Polycarbonate |
| Shell | See section 7 | 5.6 walls, M4 bosses on the 8 mm grid where they meet channel | ASA or PETG |

`docs/cad/mini_flower_wedge.scad` already holds parametric C19/C20 (bar halves, splice and arm). Use it as the dimension
reference.

---

## 7. Printed parts register: every part fits the Bambu Lab A1 (256 × 256 × 256 mm)

**Hard rule:** every printed part's bounding box is ≤ **250 × 250 × 250 mm** (6 mm margin for the A1's 256 mm bed and
brim). If a part grows past that, split it at a metal-backed seam and ask first (section 0A). Each row is its own file in
`02_Printed/`.

| File | Qty | Inserted in | Bbox (mm) | Material | Print orientation | Joins with |
|---|---|---|---|---|---|---|
| 80-WallFront-L / -R | 1 + 1 | 80_Shell | 250 × 175 × 145 | ASA / PETG | Outer face down | Rail + front upright (M4); 10 mm lap to WallRear (2 × M3 heat-set); guide wall integral |
| 80-WallRear-L / -R | 1 + 1 | 80_Shell | 220 × 60 × 205 | ASA / PETG | Outer face down | Rail + rear upright (M4); laps to WallFront and RearLower |
| 80-RearLower-L / -R | 1 + 1 | 80_Shell | 170 × 12 × 60 | ASA / PETG | Flat | Belly plate edge (M4); door hinge knuckles integral |
| 80-DoorHinge | 2 | 80_Shell | 40 × 15 × 15 | PETG | Flat | Rear door (M3) |
| 80-DoorLatch | 2 | 80_Shell | 35 × 35 × 18 | PETG | Flat | **Recessed push-and-turn latch:** flush knob in a 5 mm deep pocket in the door, spring-loaded (goBILDA M4 screw + compression spring ⚠), its cam hooks behind a printed catch on the rear upright |
| 80-SignPlate | 3 | 80_Shell | 170 × 68 × 4 | PETG + color inserts | Flat | Shell (M3) |
| 10-BatteryCradle | 1 | 10_Chassis | 160 × 90 × 30 | PETG | Flat | Belly plate (4 × goBILDA M4); 3 walls, open at the door side |
| 30-VectorHub-LH / -RH | 2 + 2 | 30_Intake | 72 × 72 × 26 | PETG hub + TPU rollers | Axis vertical | Roller shaft (8 mm REX) |
| 40-TubingHub | 16 | 40_Transfer | 22 × 22 × 12 | PETG 100 % | Axis vertical | Hex shaft (M3 clamp) |
| 40-InclineFrame | 1 | 40_Transfer | 175 × 95 × 30 | PETG | Flat | Rails/belly (M4); grip mat on top |
| 40-ChimneyRib-L / -R | 1 + 1 | 40_Transfer | 125 × 20 × 115 | PETG | Flat | Belly plate + deck plate (M4); polycarb walls (M3) |
| 50-TurretPlate | 1 | 50_Turret | 218 × 218 × 5 | CF-PETG | Flat | goBILDA turret rotating face (M4) |
| 50-StopPost | 1 | 50_Turret | 13 × 13 × 20 | PETG + TPU cap | Upright | Deck plate (M4) |
| 50-StopDog | 1 | 50_Turret | 19 × 14 × 6 | PETG + TPU face | Flat | Turret plate (M3) |
| 55-SidePlate-L / -R | 1 + 1 | 55_Shooter | 175 × 7 × 180 | CF-PETG | Flat | Turret plate (M4), flywheel bearings |
| 55-MotorMount | 1 | 55_Shooter | 145 × 56 × 20 | CF-PETG | Flat | Side plates (M4), 2 flywheel motors |
| 55-LimelightMount | 1 | 55_Shooter | 85 × 60 × 45 | PETG | On its back | Side plates (goBILDA M4); Limelight to mount via 4 × M4 into its threaded holes; 50° pitch; USB-C cable relief |
| 55-Gate (if printed) | 1 | 55_Shooter | 135 × 90 × 2.3 | CF-PETG | Flat | Gate servo horn (M3) |
| 56-Hood | 1 | 56_Hood | 120 × 115 × 145 | CF-PETG | Arc on its side | Flywheel shaft bearings; sector gear integral |
| 56-HoodRoller | 7 | 56_Hood | 18 × 18 × 105 | PETG + TPU sleeve | Upright | 4 mm shaft + 684ZZ |
| 56-PinionBracket | 1 | 56_Hood | 50 × 40 × 25 | PETG + TPU faces | Flat | Left side plate (M3) |
| 60-Arm-L / -R | 1 + 1 | 60_FlowerRamp | 175 × 26 × 22 | CF-PETG | On its side | 1/2 in tube (M3 pinch) + bar (M4) |
| 60-BarHalf | 2 | 60_FlowerRamp | 185 × 40 × 8 | CF-PETG | Base down | Splice + arm foot (M4) |
| 60-Splice | 1 | 60_FlowerRamp | 48 × 10 × 3 | CF-PETG (or aluminum) | Flat | Both bar halves (4 × M4) |
| 60-StopBlock | 2 | 60_FlowerRamp | 25 × 20 × 15 | PETG + TPU faces | Flat | Wall noses (M3) |
| 70-HubFrame | 1 | 70_Electronics | 245 × 25 × 160 | PETG | Flat | Rear uprights + belly plate (6 × M4); stiffens the polycarb hub tray |
| 70-HubClip | 4 | 70_Electronics | 30 × 18 × 15 | PETG | Flat | Hub tray (M3), over each hub's top edge |
| 70-SwitchPocket | 1 | 70_Electronics | 50 × 50 × 22 | PETG (red) | Base down | Deck plate (2 × M4), holds the REV switch |
| 70-CableComb | 4 | 70_Electronics | 60 × 12 × 10 | PETG | Flat | Hub frame (M3) |

**Check:** before release, measure every file's bounding box and confirm all three dimensions are ≤ 250 mm (section 10, item 8).

### 7A. Parts longer than 250 mm: split with very secure joints

If a printed part would be longer than `PRINT_MAX` (250 mm) in any direction, split it. Every split joint must have
**all** of these:

1. **Metal behind it:** the seam sits over a goBILDA channel, upright or aluminum plate, and both pieces bolt to that
   metal. The joint is never the only thing holding the part.
2. **Overlap, not butt:** a stepped lap of at least 15 mm, or a tongue-and-groove at least 10 mm deep. Never two flat
   faces glued or butted.
3. **Alignment:** two printed 5 mm pegs into matching holes (0.2 mm clearance), so the pieces can only go together one
   way and can't shift.
4. **At least 2 goBILDA M4 screws per joint, 24 mm apart or more**, through both pieces into goBILDA M4 nylock nuts
   sitting in printed hex pockets (captive, press-fit) on the far side.
5. **Strength around holes:** ≥ 4 perimeters, ≥ 6 mm from hole center to edge, 40 % infill locally raised to 100 % with a
   modifier.
6. **Splice plate for long thin parts** (flower bar halves): a goBILDA aluminum pattern plate or a printed plate ≥ 4 mm
   thick across the seam, with 2 screws on each side.

Name split pieces `<file>-A`, `-B`… and model them in the same part file, so the seam moves when the part changes.

### 7B. Fasteners: official goBILDA hardware only

- **Screws:** goBILDA M4 socket-head and button-head screws (2800-series ⚠ confirm SKUs and lengths on gobilda.com),
  imported from goBILDA's STEP files. Use **no more than 4 different lengths** on the whole robot.
- **Nuts:** goBILDA M4 nylock nuts everywhere a nut is used. Use captive printed hex pockets so no wrench is needed.
- **Into goBILDA metal:** screws thread into goBILDA tapped holes or through to a nylock nut. Use blue threadlocker on any
  metal-to-metal screw without a nylock.
- **Standoffs and spacers:** goBILDA M4 standoffs and spacers only (hub standoffs, wheel spacers).
- **Exception:** screws that come in the box with a vendor part (servo horn screws, REV hub screws, Limelight screws) are
  used as supplied.
- Wherever this spec says "M3 into heat-set insert" for a printed joint, **replace it with a goBILDA M4 screw + captive
  goBILDA M4 nylock nut**. If a part is too thin for that, ask first (section 0A).
- Every screw in the CAD is the actual goBILDA model at the correct length, with engagement checked (≥ 1 full nut height
  of thread past the nylock).

### 7C. Easy to build once printed

1. **Self-locating:** each printed part has tabs or pegs that drop into the goBILDA 8 mm grid holes or into the part it
   mates with. It's in position before any screw goes in.
2. **One way only:** asymmetric pegs or tabs, so a part can't go in backwards or upside down. Mirror pairs are embossed
   **L** / **R**.
3. **One tool:** all printed-part screws are goBILDA M4 with the same hex size. No wrench, thanks to captive nuts.
4. **Screw access:** every screw is reachable with a straight hex key from outside the module, with ≥ 15 mm of clear
   access around each screw head.
5. **Modules:** each mechanism (intake, transfer, turret + shooter, flower ramp, electronics bay, each shell piece)
   attaches to the chassis with **4 screws or fewer** and comes off without removing any other mechanism. The only
   exception is the transfer chimney, which sits under the turret.
6. **No supports on mating faces:** print orientation (section 7) keeps every mating face and hole support-free, so parts
   fit straight off the printer.
7. **Built-in tolerances:** holes +0.2 mm, peg fits 0.2 mm clearance, captive-nut pockets sized to goBILDA nut + 0.1 mm,
   bearing seats tuned with a printed test coupon first.
8. **Labels:** each printed part is embossed with its file name (e.g. `30-VectorHub-LH`) on a hidden face.
9. **Assembly sheet:** at each step-12 checkpoint, export an exploded view of that module with numbered parts and a
   screw list (count × length), so the team can build it straight from the printouts.

---

## 8. Joints and mates

- Every metal-to-metal joint uses goBILDA M4 hardware on the 8 mm grid. Use the vendor screw models.
- Printed-to-metal: M4 through the print into goBILDA tapped holes or nylock nuts. Printed-to-printed: M3 into heat-set inserts.
- Revolute mates: wheels (4), roller, 4 tubing shafts, flywheel shaft, hood (limited 45–75°), turret (limited ±170°),
  gate (0 to -100°), ramp tube (0 to `RAMP_STOW_DEG`).
- Gear/belt relations: turret 2.75:1 (servo to ring), hood ≈ 3:1 (pinion to sector), ramp 1:1.

---

## 9. Motor and servo summary (exact count for R503)

| Kind | Item | Where |
|---|---|---|
| Motor 1–4 | YJ 312 rpm | Drive (20) |
| Motor 5 | YJ 1150 rpm | Intake (30) |
| Motor 6 | YJ 1150 rpm | Transfer (40) |
| Motor 7–8 | 6000 rpm | Flywheel (55) |
| Servo 1 | goBILDA Dual Mode, continuous | Turret (50) |
| Servo 2 | goBILDA Dual Mode | Hood (56) |
| Servo 3 | goBILDA Dual Mode | Gate (55) |
| Servo 4 | Axon MAX+ | Flower ramp (60) |
| (port) | REV Blinkin | LEDs (70) |

---

## 10. Checks before calling the CAD done

1. **Start envelope:** a 449.5 mm cube centered on the origin's XY with its bottom on Z = 0 contains the whole robot with the
   ramp stowed and the turret at every angle from -170° to +170°. Interference check = zero.
2. **Reach:** sweep the ramp from 0° to -153°. Robot Y extent (rear to farthest ramp point) ≤ 602 mm at every step.
   Concept value: 598 mm.
3. **Height:** ≤ 449.5 mm at all hood and turret positions. Concept value: 417 mm.
4. **Interference:** **0 interferences** in the full assembly, and in every position listed in section 0D item 4 (turret
   every 10°, hood 45/55/75°, gate open/closed, ramp every 10°). Static clearance ≥ 0.5 mm, moving ≥ 3 mm.
5. **Ball path:** a Ø71 mm sphere path passes under the tube (Z ≥ 78.7 clear), between the guides, up the incline, up the
   chimney and through the 105 mm bore, touching only the roller, tubing and grip mat.
6. **NECTAR blocked:** a Ø91 mm sphere on the tiles in front of the intake can't pass under the tube.
7. **Hubs:** ≥ 15 mm clear on every port edge, and every status light visible through the rear door.
8. **Print fit:** every file in `02_Printed/` has a bounding box ≤ 250 × 250 × 250 mm (A1 bed 256 with margin), checked one file at a time.
9. **Wheels inside:** in a top view, no wheel or roller crosses the shell outline, and each has ≥ `WHEEL_SHELL_CLEAR` to the shell inner surface.
10. **Exact parts:** every purchased part in the assembly is the vendor STEP for the exact SKU in section 4, with no stand-ins.
11. **Parameters:** change `BALL_D`, `GECKO_D`, `WHEEL_X` and `HOOD_SQUEEZE` one at a time. The model must rebuild without errors and the checks must still pass.
12. **Splits and screws:** every printed part is ≤ 250 mm. Every split has metal behind it, an overlap, pegs and ≥ 2 goBILDA M4 screws. Every screw in the model is a goBILDA part with a nylock, captive nut or tapped hole.
13. **Battery:** with the door locked, the battery can't move when the robot is shaken or flipped, and no outside edge of the latches can be caught by a 50 mm ball. Unlocked, the battery lifts out through the folded-down door with no tools.
14. **Proper way:** walk through the section 0B table for every module. No row from the "never" column appears anywhere.
15. **Ease of build:** every module comes off with ≤ 4 screws, every screw head has ≥ 15 mm hex-key access, and there are ≤ 4 screw lengths on the whole robot.
16. **Power and hubs:** with the robot fully assembled, a finger through the top-cover hole can flip the switch. A 50 mm ball pushed against any outer surface can't touch it. Neither hub moves when pushed by hand (screwed down, not strapped).

---

## 11. Open items (confirm, then update variables)

- Exact goBILDA SKUs and lengths for the ⚠ rows: 1120 channel lengths, YJ SKUs, Pinpoint/pods, steel flywheel, servo hub, tube.
- goBILDA turret housing thickness and ring tooth count: set `TURRET_ORIGIN_Z` and the turret-servo gear position from the
  3208-0004-0001 STEP.
- Gecko 72 mm actual width: set `SLOT_PITCH`.
- Vectoring wheel: confirm there's no COTS mecanum-style wheel near 72 mm before printing C6.
- The Dual Mode turret and hood servos are untested under load. Leave mounting room for an Axon MAX+ swap (same body
  footprint ± 2 mm).
- **Drivetrain Checkpoint C passed (2026-11-15, #24/#25):** 0 interferences (4 corners, 12 wheel positions, all fasteners,
  4 motor units, 4 guards); nothing floats (413 / 413 parts jointed and touching their mount); envelope 432.4 × 364.1 ×
  225.4 mm; largest made part 249.2 mm; drivetrain + chassis 6.91 kg, CG (0, −16.2, 42.3). Report:
  `docs/cad/DRIVETRAIN-HANDOFF.md`, screenshots `docs/cad/checkpoint_c/`.
- From #24/#25 for later steps: turret servo / Through Bore pinions (spec §5 50_Turret, now at (±83.1, −15.5)) must mesh
  ≥ 45° from the X axis to stay clear of the drive-motor cans (X ≥ 97.5, Y −101 … +8, Z 138–208); intake guide walls must
  start ≥ 6.5 mm further forward than §5 (front guards reach Y 149.9 for 151 < |X| < 211); 2320 miter gear was sold out on
  2026-11-15 (fallback 2317, same 20 mm mounting distance).

---

## 12. Build order: one mechanism at a time, small steps

Each mechanism is built from the ground up in this order, because each one sets the mounting points for the next. Each step also runs its section 14 tests (ball path, motion, mass/CG, FEA), and every ■ report includes the interference result and the test results. Every
step is small: do it, run its check, write one or two lines of status, then move on. At each **■ checkpoint**, stop and
send the team a short report (what was built, check results, any ⚠ values that changed, and proposed changes per
section 0A). Then continue unless a change is waiting for approval.

| Step | Build | Check before moving on |
|---|---|---|
| **A. Setup** | | |
| A1 | Create the document/project, folders from section 3, and `00_Variables` with every variable in section 2 | Variables resolve; nothing else built yet |
| A2 | Import **only** the vendor parts needed for steps B–C (P1–P3, P6, P11, P12, P25) into `01_Vendor/` | Each imports once and opens; note real dimensions that differ from ⚠ values |
| **B. Chassis (10)** ■ | | |
| B1 | Insert the 2 side rails and place them | Rail centerlines at X ±152.4, Z 52.1 |
| B2 | Insert the 4 uprights | Tops at Z 211.1 |
| B3 | Model `03_Sheet/10-BellyPlate`, insert, bolt | Hole grid matches the rails |
| B4 | Model `03_Sheet/10-DeckPlate` (with bore cutout), insert, bolt | Top face Z 213.9; bore Ø111.8 at (0, -63.5) |
| **C. Drivetrain + odometry (20, 25)** ■ | | |
| C1 | Insert one wheel + axle + bearing, mate it, then pattern/mirror to 4 | Wheel centers match section 5; X pattern of rollers from above |
| C2 | Insert one rear motor + belt + pulleys (belted, decision #6), mirror | No interference with rails |
| C3 | Insert one front motor + belt + pulleys, mirror | Belt center distance 76.2 |
| C4 | Insert pods + Pinpoint; model `10-BatteryCradle`, insert; battery lift-out test | Pods touch Z 0; Pinpoint offsets recorded |
| C5 | **Run checks 1 and 4 (section 10) on the chassis + drive only** | ■ Report |
| **D. Intake (30)** ■ | | |
| D1 | Import P4, P7, P21. Insert the roller shaft | Axis (Y 172.7, Z 91.4) |
| D2 | Model `30-VectorHub-LH`, derive -RH as mirror/config; insert 9 Gecko + 4 vectoring | Slot centers per section 5 |
| D3 | Insert the intake motor + chain + sprockets | Clears the front wheel and roller |
| D4 | **Temporarily** sketch the front-wall footprint (curl + guide curve) as a reference only, to check ball flow | Ø71 sphere path from the corner reaches a vectoring wheel ■ Report |
| **E. Transfer (40)** ■ | | |
| E1 | Model + insert `40-InclineFrame` and the polycarbonate channel walls | Channel inner 84 |
| E2 | Model `40-TubingHub` once; insert shafts + hubs (pattern) | Fingers clear the Gecko roller |
| E3 | Model + insert `40-ChimneyRib-L/-R`, chimney walls | Chimney lines up with the bore |
| E4 | Insert transfer motor, belts, chain, gate sensor | Ø71 sphere passes intake → incline → chimney ■ Report |
| **F. Turret (50)** ■ | | |
| F1 | Import P8, P9, P20, P23. Insert the turret on the deck | Set `TURRET_ORIGIN_Z` from the real STEP |
| F2 | Insert the turret servo + 64T gear and the Through Bore pinion | Gear mesh per goBILDA mount |
| F3 | Model + insert `50-TurretPlate`, `50-StopPost`, `50-StopDog` | Rotation limited to ±170°, no other collision ■ Report |
| **G. Shooter + hood (55, 56)** ■ | | |
| G1 | Model + insert `55-SidePlate-L/-R`, `55-MotorMount` | Flywheel axis at local (68.6, 69.9) |
| G2 | Insert flywheel shaft, contact wheels, steel masses, 2 motors, belts | Swing radius keeps the robot ≤ 449.5 at all turret angles |
| G3 | Model `56-Hood` (shell + sector), `56-HoodRoller` (once, insert ×7), `56-PinionBracket`; insert hood servo | Hood moves only 45–75°; 6 mm squeeze on a Ø71 ball |
| G4 | Gate (part + servo), `55-LimelightMount` + Limelight | Gate covers the bore when closed ■ Report |
| **H. Electronics (70)** ■ | | |
| H1 | Model `70-HubFrame`, `03_Sheet/70-HubTray`, insert | Bolted to uprights + belly |
| H2 | Insert both hubs on standoffs, `70-HubClip` ×4, `70-CableComb` | Port clearances per section 5 |
| H3 | Insert battery, `70-SwitchPocket` + switch, Blinkin, Servo Hub | Switch reachable through the cover hole, clear of the turret swing ■ Report |
| **I. Flower ramp (60)** ■ | | |
| I1 | Insert the tube + bearings; model `60-Arm` and `60-BarHalf` (from `mini_flower_wedge.scad` dimensions), `60-Splice`, `60-StopBlock` | — |
| I2 | Insert the Axon + belt; add Stowed/Deployed configurations | Swing reach ≤ 602 at every angle ■ Report |
| **J. Shell (80)** ■ | | |
| J1 | Model `80-WallFront-L` (with curl + guide wall), derive -R | Bbox ≤ 250; curl ends before the vectoring wheel |
| J2 | `80-WallRear-L/-R`, `80-RearLower-L/-R`, hinges, latches | Bboxes ≤ 250; every seam over metal |
| J3 | `03_Sheet/80-TopCover`, `80-RearDoor`, `80-SignPlate` ×3 | Door clears hub ports by 15 mm |
| **K. Final** ■ | | |
| K1 | Assemble everything in `99_Robot_Top`; run **all** of section 10 | ■ Final report with the decision log |

---

## 13. Efficient-build rules (keep compute, rebuild time and file size low)

1. **Import each vendor part once** into `01_Vendor/` and insert instances. Never re-import the same SKU.
2. **Model a repeated part once** and insert it N times (tubing hubs, hood rollers, wheels, screws, standoffs). Use
   patterns for regular spacing (roller slots, hubs on a shaft) instead of placing copies one by one.
3. **Mirror, don't redraw.** Every -L/-R pair is one design plus a mirror or configuration.
4. **Simplify vendor parts for the top assembly:** use the vendor's lightweight/simplified body where offered, or
   suppress internal details (motor internals, wheel rollers) in `99_Robot_Top` with a "simplified" display state.
5. **Fasteners last:** place one representative screw per joint while building. Fill in all hardware only in step K.
6. **Small, cheap checks per step:** interference-check only the current sub-assembly against its neighbors, not the whole
   robot, until step K.
7. **No cosmetic detail until the end:** fillets, chamfers, logos and sign text go in last, after all checks pass.
8. **One source of truth:** dimensions live only in `00_Variables`. Change a number there, never inside a sketch.
9. **Report briefly:** each checkpoint report is a short list (built / checks / changed values / questions), not a
   full re-description.

---

## 14. Testing and simulation: prove it works before printing

Every mechanism gets tested in simulation as soon as it's modeled (inside its section 12 step), then on a cheap physical
test print before the full build. Results go in the ■ checkpoint report as **pass / fail + the number measured**. If a
test fails, propose the fix per section 0A.

### 14.1 In the CAD tool (Onshape or Fusion 360)

| Test | How | Pass when |
|---|---|---|
| Interference, all positions | Interference detection + configurations/motion study (section 0D) | 0 interferences in every listed position |
| Ball path | Insert a Ø`BALL_D` sphere part. Drive it along the path with a motion study or step it through 10 positions: tiles → under the tube → roller → incline → chimney → bore → flywheel | Touches only roller, tubing, grip mat, gate, flywheel and hood rollers. Never wedged (≥ 1 mm gap everywhere else) |
| NECTAR blocked | Ø`NECTAR_D` sphere in front of the intake | It can't pass under the tube |
| Mechanism motion | Revolute mates with limits: turret ±170°, hood 45–75°, ramp 0 to `RAMP_STOW_DEG`, gate | Each hits its hard stop before anything else touches. The servo's programmed range ends ≥ 2° before the stop |
| Gear and belt ratios | Gear/belt relations in the mates | Turret 2.75:1, hood ≈ 3:1, ramp 1:1, front/rear drive 1:1 |
| Mass and center of gravity | Assign real materials (vendor masses, PETG 1.27 g/cm³, ASA 1.07, aluminum 2.7, polycarbonate 1.2) and read mass properties | Total mass recorded. CG height ≤ 90 mm. CG within 25 mm of center in X and Y |
| Tip-over angle | From the CG and the wheel contact patch: tip angle = atan(distance from CG to the nearest wheel-contact edge ÷ CG height), each direction | ≥ 45° in every direction, turret at worst angle, ramp deployed |
| Stress on printed parts (FEA) | Linear static simulation on these parts at their print material (use 50 % of the bulk material strength for layer lines): flower arm with 50 N side load at the bar; wall nose with 200 N impact on the curl; turret plate with flywheel + motor weight × 3 g; battery cradle with battery × 5 g; hub frame with hubs × 5 g | Safety factor ≥ 2 and deflection ≤ 1 mm |
| Screw access | Place a Ø3 hex-key cylinder 100 mm long on each screw axis | No collision for any screw (section 7C) |
| Print fit | Bounding box of every `02_Printed/` file | ≤ 250 × 250 × 250 mm |

### 14.2 Shot simulation (spreadsheet or script)

Build a small projectile model before choosing final hood and flywheel numbers:

- **Inputs:** launch height (from the CAD: flywheel axis Z at the hood exit), hood angle 45–75°, exit speed (start at
  0.5 × flywheel surface speed and correct it with real measurements), POLLEN mass and diameter, and air drag (Cd ≈ 0.5
  for a ball).
- **Target:** the HIVE upward CELL opening from the game manual: bottom at 30.6 in, 14 in tall, 20 in wide.
- **Output:** for each distance from 24 in to 120 in in 6 in steps, the hood angle and RPM that put the ball through the
  middle of the opening, plus the speed window that still scores (± 1 hood step and ± 50 rpm).
- **Pass:** every distance has a solution inside 45–75° and ≤ 5000 rpm with a speed window ≥ ± 3 %. This becomes the
  starting shot table for the code.

### 14.3 Match simulation (the team's existing simulator)

The repo already uses the BIOBUZZ community simulator (`docs/SIMULATOR-CALIBRATION.md`, `tools/auton/*.java`,
`tools/auton/sim-calibration.json`). After the CAD is done:

- Update `sim-calibration.json` with the new robot's size (17.7 × 17.7 in), drive rpm (312 YJ on 104 mm), turret, hood
  range and the measured shot table from 14.2.
- Run the existing path checks (`PathClearanceChecks`, `TeammateParkingChecks`) with the new footprint and the deployed
  ramp length (`ENV_REACH`), so autos still clear the walls and the teammate.
- Run a full teleop cycle estimate: intake 4 → shoot 4. Record seconds per cycle and tips per match against the 4- and
  7-tip POLLINATOR thresholds.

### 14.4 Physical test prints (before the full robot)

Simulation can't prove grip, compression or wear, so print and test these small rigs first, cheapest first:

| Rig | What it proves | Pass |
|---|---|---|
| Tolerance coupon | Hole, peg, captive-nut and bearing-seat fits on your printer | goBILDA screws and nuts fit by hand, bearings press in |
| Intake slice (3 Gecko + 1 vectoring on a short shaft, one curled wall nose) | Pickup and corner pickup with real POLLEN | 10 of 10 corner balls pulled in |
| Shooter rig (flywheel + hood on a wood base, fixed angle) | Squeeze, exit speed, bounce-out rate | ≥ 8 of 10 into a CELL mock-up at 3 distances. Measured exit speed fed back into 14.2 |
| Flower-ramp arm + bar half | Bar seats in a FLOWER mock-up and survives drive-ins | 20 drive-ins, no crack, servo holds |
| Door + latch | Robot hits can't open it | 20 hard shoves on the door. It stays locked and the battery doesn't move |
