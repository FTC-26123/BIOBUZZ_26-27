# CAD build: handoff memory (for the next chat)

> **NEXT CHAT: read `docs/cad/DRIVETRAIN-HANDOFF.md` first.** It has the goal (finish the drivetrain without stopping,
> delegated executive decisions), the exact remaining steps, and the current state. This file holds the detailed history.

Last updated 2026-11-15. Read this first, then `docs/cad/CAD-BUILD-SPEC.md` (the spec, with the decision log in section 0A, decisions #1–#9).

## The job

Build the FTC 26123 BIOBUZZ robot CAD in **Autodesk Fusion** (through the Fusion MCP `fusion_mcp_execute` script tool), following `CAD-BUILD-SPEC.md` section 12 one step at a time.

Rules from the user:
- Stop at every ■ checkpoint with a short report.
- **Ask before any change to the spec** (section 0A format: "Change #N — area / Spec says / Proposed / Why / Affects / Options"), then log the change in the 0A decision table.
- Use only official vendor CAD for purchased parts.
- **goBILDA hardware only.**
- Every printed or sheet part is its own part file.
- Zero interference.

**The drivetrain MUST follow Brogan M. Pratt's parallel-plate mecanum video:** https://www.youtube.com/watch?v=lda5uDpmjEA (decision #9). The user also said "learn how you actually connect these parts": joint parts the way they physically assemble.

## Where things are

- **Fusion hub** "FTC 26123 BeyondPi" → project **FTC** → folder **26123-BIOBUZZ-Robot**.
- **Folders:** `01_Vendor/{goBILDA,REV,Axon,Limelight,Hardware}`, `02_Printed/` (empty), `03_Sheet/`.
- **Design files:**
  - `00_Variables`: master parameter list. Edit numbers **only here**.
  - `10_Chassis`: still holds the old rail design, which needs stripping (see next steps).
  - `03_Sheet/10-BellyPlate`, `03_Sheet/10-DeckPlate`: both need rework.
  - `20_Drivetrain`: holds a front-right corner built for the old rail design (wheel, hub, spacer, 3 shims, pillow block, collar, pulley, 96 mm axle). Delete it and rebuild for the pods.
  - `99_Robot_Top`: holds `10_Chassis` and `20_Drivetrain`, grounded at the origin.
- **Repo:** `docs/cad/tools/fusion_helpers.py` is the placement helper (see "Technique"). The old scratchpad copies (`fh.py`, `vars.json`, downloaded STEPs) are temporary and may be gone.

### Vendor STEPs imported to `01_Vendor/goBILDA`, each once

| Part | SKU |
|---|---|
| Channel | `1120-0014-0360` (unused), `1120-0012-0312`, `1120-0005-0144` |
| Quad block mount | `1201-0043-0002` |
| Mecanum wheels, both hands | `3625-0001-0104`, `3625-0100-0104` |
| Yellow Jacket 312 | `5203-2402-0019` |
| Pinpoint | `3110-0002-0001` |
| Bearings | `1611-0514-0008` (round bore), `1611-0514-4008` (8 REX ID × 14 OD, flanged) |
| Screw | `2800-0004-0010` |
| Pillow block, hub-shaft (no longer needed) | `1614-0016-4008`, `2110-0608-0002` |
| HTD5 pulley | `3414-4008-0024` |
| Sonic hub | `1309-0016-4008` |
| Collar | `2910-0920-4008` |
| 8 mm REX shafts | `2106-4008-0800`, `-0880`, `-0960` |
| REX spacers | `1520-4012-0080`, `1520-4012-0120` |
| Shim | `2807-0811-1000` |

**Still needed:**
- goBILDA parts: `1520-4012-0160` (16 mm spacer; STEP downloads fine, not imported), 9 mm HTD5 belt `3412-0009-0275` (55 teeth), `1120-0004-0120` (120 mm uprights), goBILDA M4 standoffs, the 4-Bar pod `3110-0001-0002`.
- REV parts.
- goBILDA STEP URL pattern: `https://www.gobilda.com/content/step_files/<SKU>.zip`

## Decisions made (full text in the spec 0A log)

| # | Decision | Status |
|---|---|---|
| 1–5 | Rail-chassis decisions: 312 mm rails, 144 mm uprights + `DECK_Z` 223.175, `RAIL_Z` = `WHEEL_Z`, 286.6 mm belly, uprights on rail bores | **#1, #3, #4 superseded by #9; #5 superseded.** `DECK_Z` 223.175 is kept |
| 6 | Rear drive belted | Still true |
| 7 | Pillow-block axle | **Superseded by #9** |
| 8 | Staggered motors | **Superseded:** the pods put motor back ends at X ±32.3, so they no longer collide |
| 9 | **Parallel-plate pods**, goBILDA parts only, YJ 312 at 1:1 HTD5, 3.175 mm 6061 plates | Approved, including the layout below |

## Approved pod layout (right side; left mirrors it)

**Plates**
- Outside plate: X 212.2–215.4.
- Inside plate: X 148.9–152.1.

**Wheel stack, outside to inside**
1. Flanged bearing in the outside plate, flange inward.
2. 1 mm shim.
3. 16 mm spacer.
4. Wheel (core 12 mm, e-clip/nut side facing in). The core has a **Ø32 × 6 mm pocket** on the inside face, and the Sonic hub seats in it on the wheel centre plane.
5. Hub, 10 mm, running from `WHEEL_X` to `WHEEL_X` − 10.
6. 12 mm spacer.
7. 24T pulley (12.1 mm wide); the belt plane is X 160.15.
8. 1 mm shim.
9. Flanged bearing in the inside plate.

An 80 mm shaft runs flush with the outer end of the outside bearing. A bearing is 5.0 mm long with a 1.0 mm flange, so it sticks out 0.825 mm past a 3.175 mm plate.

**Positions**
- `WHEEL_X` 188.2 = `SHELL_HALF` − `SHELL_T` − 0.5 − (6 + 16 + 1 + 5).
- `WHEEL_Y_F` 91.4, `WHEEL_Y_R` −152.4, `WHEEL_Z` 52.
- Motors: YJ 312 on the inside plate's inboard face, Z 52, front Y 13.9, rear Y −74.9. 55T belt, centre distance 77.5 = (55 − 24) × 2.5. Motor holes slotted ±1.5 mm for tension.
- Plate outlines:
  - Outside plate: Y −198 to 140, Z 14 to 110. The rear end is held back to clear the shell's rear corner radius.
  - Inside plate: Y −212 to 140, Z 14 to 135.
- Uprights: `1120-0004-0120`, web bolted against the inside plate, X centre ≈ 124.9, Z 100 to 220 (above the motors), Y 25.4 and −167.6. A quad block in each top end bolts to the deck.
- Deck: back to the spec size (Y −191.8 to 49.5), top face 223.175, Ø111.8 bore at (0, −63.5).
- Belly plate becomes the bottom cross-brace, with bent flanges bolted to both inside plates (a flat sheet also stops racking).
- Rear brace: 1120 channel across the back. Front brace: 1120 channel above the ball path, Z ≥ 80; nothing may sit under the balls in front of the incline.

## Status (2026-11-15, second chat)

- **Done:** pod variables added to `00_Variables` (v8) and synced into `10_Chassis`, `20_Drivetrain`, `99_Robot_Top`, `10-BellyPlate`, `10-DeckPlate` with `sync_params()` in `fusion_helpers.py`. `10_Chassis` stripped to belly + deck. `20_Drivetrain` emptied (old corner deleted). Next-steps 1, 2 and the delete half of 4 are complete.
- **Changes #10, #11, #12 approved and applied in 00_Variables** (spec 0A log). Current numbers: `WHEEL_X` 186.825, outside plate X 210.825–214.0 (button heads `2802-0004-0008`, 2.2 mm, end 0.5 mm from shell 216.7), wheel stack outside → inside: flanged bearing → 1 mm shim → 16 mm REX spacer `1520-4012-0160` → wheel → hub 10 → 4 mm `1522-0010-0040` → 24T pulley (belt plane `DRIVE_BELT_X` 166.775) → 6 mm `1522-0010-0060` → 0.5 mm shim `2807-0811-0500` → 0.4 end play → flanged bearing in inside plate (outboard face `POD_IN_X` 152.825, plate X 149.65–152.825). `UPRIGHT_X` 125.65. `POD_GAP` 58 = goBILDA `1501-0006-0580` standoffs. Motor face on inside plate inboard face (X 151.025), bolted with `2800-0004-0010`; motor pulley 7.9 mm off the plate. The 12 mm REX spacer is no longer used. **Not yet synced** to the other design files (re-run `sync_params`).
- Wheel geometry fact: within r 27.5 mm, wheel plate/screws/locknuts reach 12.5 mm inboard (nut side) and 11.5 mm outboard of the wheel centre.
- goBILDA STEP for belt `3412-0009-0275` is NOT at the usual URL; find another official source at step 5.
- 1120 channel web: Ø14 bores at 24/48/72/96 mm from the end, Ø4 holes at bore ±8 along the length and x = ±8, ±16 across.
- **YJ 312 face (measured from STEP, motor local +Y = output):** face plane flat, no boss; M4 tapped holes at (±8, ±8) and (±12, 0) about the shaft; 8 mm REX output 23.5 mm long; gearbox 36 mm square. Shaft hole in the plate only needs to clear the shaft.
- **Pod plates done (next-step 3):** `03_Sheet/10-PodPlate-In` (26123-10-03, 354.5 g) and `03_Sheet/10-PodPlate-Out` (26123-10-04, 274.9 g), built by `docs/cad/tools/pod_plate.py` (`build_plate(design, 'In'|'Out')`), fully constrained, all positions are parameter expressions (`abs()` because distance dims are unsigned). Plate-local frame: X = world Y, Y = world Z, thickness +Z. **L = R:** one file per type, inserted twice with the same orientation (local Z → world +X), the left one just translated. No countersinks (no goBILDA flat heads). Holes: Ø14 bearing bores; standoffs at (`STO_Y_F`/`STO_Y_M`/`STO_Y_R`, `STO_Z_T` 100) and (`STO_Y_M` ± 8, `STO_Z_B` 22) kept clear of belts and wheels; inside plate also has YJ shaft slot Ø12 and 6 M4 slots (±8,±8 and 0,±12 vertical), all ±1.5 in Y, and 8 M4 holes per upright at `UPRIGHT_Y` ±8/±16, `UPRIGHT_Z0` + 8/16. Vendor files added: `1501-0006-0580/-0600`, `1522-0010-0040/-0060`, `1520-4012-0160`, `2807-0811-0500`, `1120-0004-0120`, `2802-0004-0008`.
- **Change #13 applied (supersedes the stack above):** `WHEEL_X` 188.825. Outside → in: flanged bearing (flange on outside plate inner face 210.825) → 1 mm shim → 24 mm of REX spacer (`1520-4012-0160` + `-0080`) passing through the wheel's empty centre to the hub boss tip at `WHEEL_X` − 4 → hub `1309-0016-4008` (Ø14×2 boss in the wheel's Ø14 bore ring, Ø32×8 body seated on the wheel's nut-side face at `WHEEL_X` − 6, back face `WHEEL_X` − 14, its 2 clamp-screw heads stick out 0.95 more) → 4 mm `1522-0010-0040` → pulley (163.775 plane... `DRIVE_BELT_X` 164.775) → 4 mm `1522-0010-0040` → 0.5 shim → 0.4 end play → bearing in inside plate. Plates unchanged (POD_OUT_X 210.825, POD_IN_X 152.825, gap 58). The old "Ø32×6 pocket, hub at centre plane" note was wrong (≈1728 mm³ overlap); the 0.18 mm³ boss-in-bore overlap is the intended locating fit.
- **Vendor local frames (for placement):** wheel `3625-0001-0104`: axis local Y, centre at origin, nut side (Ø14 bore ring, hub side) = local +Y; its core is spoked, empty near the axle on the −Y half. Hub `1309`: axis local Z, centre (−3.93, 17.67), Ø32 face z −14.38, boss end z −4.38 (boss −6.38…−4.38), clamp screws to z −15.33. Bearing `1611-0514-4008`: axis Y, 0…5, flange Ø15 at y 4.0–4.8 end. Shims/REX spacers: axis Y, from 0 to length. `1522` spacers: axis Y, centred (±L/2). Pulley `3414`: axis X, x 3.91…16.01, centre (y 21.38, z 28.79). Shaft `2106-4008-0800`: axis Y, y 23.42…103.42, centre (x −43.35, z 6.97). YJ 312: output along local +Y, face y 101.74, shaft centre (x −37.175, z −11.075).
- **Plan:** plates, standoffs, uprights go in `10_Chassis`; wheel stacks, motors, belts in `20_Drivetrain`.
- **Next-step 4 DONE (20_Drivetrain v10):** 4 wheel stacks by `docs/cad/tools/wheel_stack.py` `corner(app, root, robot, side, end, wheel_sku)`. Hands: FR + RL = `3625-0001-0104`, FL + RR = `3625-0100-0104` (top rollers point at the robot centre = X; `check_corner()` verifies). Each corner checked: only nominal REX shaft-in-bore fits (≤ 0.66 mm³) and the 4 mm spacer's face on the hub (0.099).
- **Hub clocking:** goBILDA REX is 6-fold; the 1309 hub bore sits 15° off the other REX bores, so the hub is placed with `place(..., clock='-15 deg')` on the right and `'+15 deg'` on the left (`clock` rotates about the part's local Z = ez, through its reference point; implemented in `fusion_helpers.place`). The **wheel** is joined to the hub by an **as-built rigid joint** (it is bolted to the hub), positioned from the verified wheel/hub relation, so it follows the hub when variables change.
- **Fusion lessons (this session):** (1) A failed script rolls back entirely. (2) Don't build sub-component wrappers: `addByInsert` into a moved sub-component and `transform2` on its children don't persist (grounding snaps them back), and deleting inside them can break the design ("XREF_TARGETCOMPONENT_MISSING") → close without saving and reopen. (3) Joints on nested vendor geometry (e.g. wheel `Core` edge) don't move the parent part. (4) TemporaryBRep copies of assembly proxies lose their placement; use `analyzeInterference`. (5) Bounding boxes of nested vendor children are stale; transform known local points with `occ.transform2` instead. (6) `analyzeInterference` with a wheel in the set times out; scripts that insert a wheel + 11 parts exceed the MCP timeout but still finish, so check the state after.
- **CURRENT (supersedes the stack numbers above), after #14 and #15:** `POD_GAP` 60 (1501-0006-0600), inside plate X 147.65–150.825, outside plate 210.825–214.0. Wheel stack outside → in: bearing, 1 mm shim, 16 + 8 REX spacers, wheel (188.825) + hub, 6 mm `1522-0010-0060`, 0.5 mm shim, pulley (belt plane `DRIVE_BELT_X` 162.275), 4 mm `1522-0010-0040`, 0.4 end play, bearing. Motor pulleys flipped (big flange toward the plate). YJ face screws must be `2802-0004-0008` button heads (not modelled yet). Clearance check variables in 00_Variables: `PULLEY_HEAD_CLR` 3.2, `BELT_WHEEL_CLR` 3.15, `MOTOR_SHAFT_SPARE` 2.825 (keep all ≥ 3 / > 0 if anything changes). `UPRIGHT_X` 123.65. Belts placed (`wheel_stack.belt()`), modelled part `01_Vendor/goBILDA/3412-0009-0275` built by `docs/cad/tools/htd_belt.py` (#14; teeth not modelled, mass 3.6 g vs real 11 g). 20_Drivetrain v13, 10_Chassis and 99_Robot_Top synced. Per-corner interference: only nominal shaft fits, the belt land on the pulley OD (0.047), spacer face on hub (0.099).
- **analyzeInterference artefact:** when two instances of the same nested vendor part (e.g. two `3414` pulleys) are in one set, their sub-bodies are compared in local space and report large fake overlaps with bounding boxes near the origin. Check the overlap's bbox location before believing it.
- **Next:** step 6 (standoffs, 120 mm uprights, rear/front cross channels, flanged belly brace, deck holes). Open question for step 6: YJ body bottom Z 25.85 vs belly plate top Z 28.
- **Was — Next-step 5 (20_Drivetrain v11):** 4 YJ 312 + 4 motor pulleys placed by `wheel_stack.motor()`; face at X ±149.65, shaft to ±173.15, pulley fully on the shaft; motor/pulley interference 0 on all four (only the vendor motor's own internal overlaps). **Belts not placed:** goBILDA has no STEP for `3412-0009-0275` (zip/STEP URLs 404, none linked) — asked the user (open item vs. modelling it from goBILDA's dimensions).
- **Open question for step 6:** YJ body bottom (Z 25.85) is below the belly plate top (Z 28).
- **Was:** next-step 5 (motors, motor pulleys, belts). YJ placement: local Y → outboard, local X → ±Z (face holes ±12 vertical), ref (−37.175, 101.74, −11.075) at (±(`POD_IN_X` − `PLATE_T`), `MOTOR_Y_F/R`, `MOTOR_Z`). Known clash for step 6: YJ body bottom Z 25.85 is below the belly plate top Z 28 (the belly becomes the flanged brace; lower it or relieve it — ask).

## Status (2026-11-15, third chat): see DRIVETRAIN-HANDOFF.md for the full state

- Step A done (pod plates rebuilt + saved; 10_Chassis placements saved). Step B done: 0 interferences. Step C fasteners modelled (108 chassis, 24 motor face, 16 wheel-to-hub), checked, saved. Step D deck re-drilled.
- Then the user added: webbed plates (#22), every part ≤ 256 mm (#23), every split joined by goBILDA screws, motors sideways for the ball path (open U1), wheel guards front/back (open U2).
- #19–#23 logged in spec 0A. New sheet parts saved (split + webbed). `10_Chassis` v17 still has the old layout: rebuild in small batches.
- New scripts: `web.py`, `halves.py`, `fasteners.py`, `geom_check.py`, `deck.py`; `pod_plate.py` and `chassis.py` updated.

## Status (2026-11-15, fourth chat): drivetrain finished, Checkpoint C passed

- **U1 (#24):** vertical YJ 312 on goBILDA 1113-0001-0048 L-channels, 2320 miter pair, cross-shaft 2106-4008-0800 in both pod
  plates, 68T front / 55T rear belts, front upright Y 33.4, wheel axles 2106-4008-0720 flipped (e-clip fix).
  Seat/mesh angles found by `drive_u1.seat_search`: gear A 33.5°, gear B 30°, cross-shaft group +4° (right) / +11° (left).
- **Step 2:** 10_Chassis rebuilt in batches (v17 → v41). **U2 (#25):** 4 printed wheel guards.
- **Vendor STEP lesson:** imported goBILDA assemblies had free sub-occurrences; referencing designs drew them at the
  origin (the "floating parts" under the floor). Grounded in 1309, 2106 ×2, 2320, 3414, 3625 ×2, 5203. Ground every new
  multi-part vendor import (all levels: loop `des.allComponents`, set `isGroundToParent`, then `isGrounded` at root).
- **Checkpoint C numbers:**
  - Interference: 0 overlaps. Sub-3 mm moving gaps only for parts riding a bearing's inner race vs that bearing's plate
    (#21): shims 1.8–2.5, spacers 2.24–2.69, e-clips 1.18 (axle) / 1.31 (cross-shaft).
  - Wheels (4 × 0/12/24°): outside plate 3.10, belt ≥ 3.15, guard 3.48, guard nuts ≥ 5.4, standoffs ≥ 5.39.
  - Motor units: REX fits ≤ 0.66 mm³ (nominal), miter teeth 0, gear A ↔ cross-shaft 3.69, YJ ↔ gear B 4.19.
  - Fasteners (124, right half + centre; lists are mirror-built): only thread overlap with standoff / quad block / YJ / hub / nylock.
  - Support: 413 / 413 parts jointed and touching (≤ 0.05 mm) what they mount to.
  - Envelope X ±216.2, Y −214.2 … 149.9, Z 0 … 225.4 (432.4 × 364.1 × 225.4 mm, start cube 449.5). Largest made part 249.2
    (deck half). `LANE_CLR` 97.5: X ±97.5 empty floor to deck.
  - Mass (catalog YJ 437 g, wheel 236 g, belts 11 / 13.6 g; volume × density elsewhere): 6.91 kg; CG (0.0, −16.2, 42.3).
    Largest: YJ ×4 1748 g, pod plates 1080, wheels 944, belly 572, deck 571.
  - Performance: 312 rpm × 1:1 miter × 1:1 belt, 104 mm wheels → 1.70 m/s (5.6 ft/s) free, ≈ 1.2 m/s strafe (mecanum ~0.7).
    Stall 2.38 N·m (24.3 kg·cm, goBILDA page) → 45.8 N per wheel, 183 N total; traction limit at 13 kg, μ 0.5 = 64 N, so
    traction-limited (≈ 3.2 A per motor at the slip point, stall 9.2 A). Miter losses ≈ 2–5 % not included.

## Variables added (for reference; already in 00_Variables)

These were (re)added, with derived values as formulas:

`WHEEL_Y_F` 91.4, `BRG_L` 5, `BRG_FLANGE_T` 1, `OUT_SPACER_L` 16, `IN_SPACER_L` 12, `SHELL_GAP` 0.5, `WHEEL_X` (formula), `POD_OUT_X` = `WHEEL_X` + `WHEEL_CORE_T`/2 + `OUT_SPACER_L` + `SHIM_T` + `BRG_FLANGE_T`, `POD_IN_X` = `WHEEL_X` − `HUB_T` − `IN_SPACER_L` − `PULLEY_W` − `SHIM_T` − `BRG_FLANGE_T`, `DRIVE_BELT_X` = `WHEEL_X` − `HUB_T` − `IN_SPACER_L` − `PULLEY_W`/2, `PULLEY_TEETH` 24, `BELT_TEETH` 55, `BELT_CD` = (`BELT_TEETH` − `PULLEY_TEETH`) × 5 mm / 2, `MOTOR_Y_F` = `WHEEL_Y_F` − `BELT_CD`, `MOTOR_Y_R` = `WHEEL_Y_R` + `BELT_CD`, `MOTOR_Z` = `WHEEL_Z`, `MOTOR_SLOT` 1.5, `POD_Y_F` 140, `POD_Y_R_OUT` −198, `POD_Y_R_IN` −212, `POD_Z_B` 14, `POD_Z_T_IN` 135, `POD_Z_T_OUT` 110, `UPRIGHT_LEN` 120, `UPRIGHT_Y_F` 25.4, `UPRIGHT_Y_R` −167.6, `UPRIGHT_X` = `POD_IN_X` − `PLATE_T` − `CH_W`/2, `UPRIGHT_Z0` = `DECK_Z` − `PLATE_T` − `UPRIGHT_LEN`, `DECK_Z` 223.175 (now a typed value), `DECK_Y_R` −191.8.

Other variables still in the file from earlier work: `WEB_IN_X`, `WHEEL_CORE_T` 12, `HUB_T` 10, `PB_L`, `SHIM_T` 1, `SHIM_N`, `COLLAR_T` 9.5, `PULLEY_W` 12.1, `ECLIP_OFF` 4, `GRID` 8, `BORE_PITCH` 24, `CH_W` 48, `CH_WALL` 2.5, `M4_CLEAR_D` 4.3, belly/deck/pod-cutout variables, and `TURRET_X`. The rail-only ones can be deleted once nothing uses them.

## Next steps (build order)

1. Confirm or redo the variables (above). Then **sync** them into every design file (see "Technique").
2. Strip `10_Chassis`: delete the rails, the 8 quad blocks and the 144 mm uprights, with their joints and joint origins. Keep the belly and deck plates until they are reworked.
3. Model 4 pod plates in `03_Sheet` as their own files: `10-PodPlate-In-L/R` and `10-PodPlate-Out-L/R` (or one file per type with an L/R mirror). Each needs:
   - bearing holes (14 mm press fit) at both axles
   - slotted motor face holes and a gearbox boss clearance hole
   - standoff holes, and upright holes on the goBILDA 8 mm grid
   - countersinks for the outer-face screws
   - 6061 material.
4. Delete the old front-right corner in `20_Drivetrain`. Build 4 wheel stacks per the layout, choosing the wheel hand so the rollers form an X seen from above. Clock each REX bore to the axle: the rotation test showed pulley with local Y → world −Z and collar with local X → world +Y have ≈0 interference.
5. Add the 4 motors, the pulleys on the motor shafts, and the 55T belts.
6. Add the goBILDA standoffs between the plates, the 120 mm uprights, the rear and front cross channels, and the flanged belly brace. Redo the deck holes for the new upright X.
7. Checkpoint C ■:
   - interference
   - ≥ 0.5 mm static and ≥ 3 mm moving clearance
   - wheel to shell ≥ 3 mm
   - mass and CG (set vendor parts to aluminium; they import as steel)
   - exploded assembly sheet.
8. Still owed from earlier: odometry pods and Pinpoint (C4); the turret bolt pattern on the deck (F1); battery cradle sized from the REV STEP.

## Technique and Fusion gotchas (important)

- **Units:** the Fusion API works in cm; multiply by 10 for mm.
- **Placement:** use `docs/cad/tools/fusion_helpers.py`. Load it in a script with `exec(open(path).read(), g)`. Then `g['place'](root, dataFile, name, ex, ey, ez, ref_local_mm, tx_expr, ty_expr, tz_expr)` inserts a referenced part and rigid-joints it so local X/Y/Z map to world axes (e.g. `'+Y','-X','+Z'`) and the local reference point lands on the parameter expressions. It brute-forces the joint origin's flip and angle and checks the resulting transform. `g['vendor'](app, name, robot_folder)` finds a vendor file, retrying because folder listings are flaky.
- **Joints, the better way:** the user wants parts connected the way they physically assemble. Consider joints on real geometry (`JointGeometry.createByCurve` on a bearing or bore circle, a face to a face) instead of root joint origins with offsets.
- **Variable sync:** Fusion's built-in derive link to `00_Variables` failed to update through the API and broke a file once, so it was removed. Each design file now holds **copies** of all user parameters, pushed by script: read `00_Variables` user parameters (name, expression, unit, comment, value), add any that are missing by value, then set the expressions. Re-run after every change. Then refresh referenced files: `DocumentReference.getLatestVersion()` on out-of-date references.
- **Freezes and timeouts:** whole-assembly `analyzeInterference`, loops of `measureMinimumDistance` over the wheel (223 bodies), and long open/save scripts time out the MCP and leave Fusion busy, which queues further calls. Keep scripts small, save often, check interference **per small group** (e.g. axle-stack parts plus the rails ran in 1 s), and leave the wheel out of big checks.
- **Inserting:** set `occ.isGroundToParent = False` before jointing an inserted part. A file saved moments ago may fail to insert until its upload finishes; retry.
- **Sketches:** `addTwoPointRectangle` adds no horizontal/vertical constraints, so add them. A new driving dimension fails as "over constrained" when the point already sits at exactly the same value as another dimensioned point: draw it slightly off (jitter), then set the expression. Check `isFullyConstrained`.
- **Bounding boxes:** occurrence bounding boxes can read 0 until computed, and nested vendor bodies may report untransformed coordinates. Body bounding boxes on the top-level occurrence are reliable.
- **Rail lesson:** goBILDA 1120 channel has no holes in its ends (standing it on another channel needs a `1201-0043-0002` quad block), and channel grid holes sit at bore ± 8 mm, with bores every 24 mm.
- **Parts and stack lesson:** goBILDA's `2110-0608-0002` hub-shaft is designed to span both walls of a 1120 channel. The YJ 312 is 116.6 mm from gearbox face to back end, plus a 23.5 mm output shaft, Ø52.3 body.

## Status (2026-11-15, fifth chat): C4 → K under delegated authority (decisions #27+)

New tools: `vendor_import.py` (STEP → 01_Vendor, ground sub-occurrences, save), `probe.py` (region occupants from the
checkc cache), `asm_check.py` (`module`, `check`, `summary`, `support` for any subset), `c4.py`, `shot_sim.py`.
Vendor STEPs imported + grounded this chat: goBILDA 3110-0001-0002 (4-Bar pod, 0° pose), 3613-0014-0072, 5203-2402-0005,
5203-2402-0001, 3208-0004-0001, 2000-0025-0003, 3628-0032-0082, 2302-0014-0064, 2802-0004-0016/-0020/-0025;
REV 31-1302, 31-1595, 31-1153, 31-1387, 11-1105, 11-1855, 11-1271, 31-1557, 31-1505, 31-1462. REV URL pattern:
`https://www.revrobotics.com/content/cad/<SKU>.STEP`. Measured: Gecko 72 × **24** wide; battery pack 113.4 × 90.5 × 23
(+33.8 mm lead); turret 3208: bearing Ø144.4 Z 0–14.2, ring gear 176T top Z 20.2, 64T pinion centre 96 from the axis.

### ■ C5 (odometry + battery)
- Built: `25_Odometry` (2 × 3110-0001-0002 on `03_Sheet/25-PodBracket` formed 5052 L, Pinpoint on the belly, 24 goBILDA
  fasteners), `02_Printed/10-BatteryCradle` (PETG, 3 walls + floor, 4 × M4) in `10_Chassis`, battery in `70_Electronics`,
  belly halves re-cut (46 × 44 pod windows, 12 new holes, solid rings).
- Checks: 0 overlaps (39 new parts vs 28 neighbours, 1833 pairs; only screw threads in nuts / the pod's tapped Mount);
  nothing floats (41 / 41 new + belly parts jointed and touching); pod wheels touch Z 0.0; envelope unchanged 432.4 ×
  364.1 × 225.4.
- Changed values: `POD_FWD_X` 91.4 → 80, `POD_CUT_W/L` 46 / 44, `BATT_L/W/H` 113.4 / 90.5 / 23, `BATT_Y` −164,
  Pinpoint (−45, −90). **Pinpoint offsets for the code** (tracking centre = robot centre, CAD +Y forward, +X right):
  forward (X-encoder) pod 80 mm right of centre → `xOffset` −80 mm; strafe (Y-encoder) pod 30.5 mm behind centre →
  `yOffset` −30.5 mm.
- Decision #27 logged.
- **Stray-part lesson (user spotted "a random goBILDA pod in the middle"):** `vendor_import.ground_all` first looped over
  `comp.occurrences` while setting `isGroundToParent`; setting it reorders the collection so some were skipped, and
  setting `isGrounded` afterwards un-set others. Un-grounded sub-parts are *drawn* at the referencing assembly's origin
  while their transform chain (used by `checkc` / `asm_check`) is correct, so the checks passed. Fixed: one-at-a-time
  loop, no `isGrounded`. Pod 3110-0001-0002 and Pinpoint 3110-0002-0001 re-grounded (v2). New `tools/stray.py`
  `strays(design)` compares drawn vs chain position for every leaf: 1301 leaves, 0 strays in 99_Robot_Top (v12).
  **Every other vendor file imported this chat (5203-0005/-0001, 3208, 2000-0025-0003, 3613, REV ×10) must be opened
  top-level, `vendor_import.audit(app)`, saved, before first use; run `strays` after every vendor insert.**
- User confirmed: exactly two odometry pods + goBILDA Pinpoint (matches the build).

### ■ D4 (intake, decision #28)
- Built: `30_Intake` (v4) = 2 × `03_Sheet/30-IntakePlate`, roller 2106-4008-3360 in 2 × 1611 bearings, 7 Gecko + 7 × 1309
  hubs, `02_Printed/30-VectorHub-LH/-RH` ×2 each, YJ 1150 on the right tower, 2 × 3414 pulleys, 68T belt, spacers.
  `10-PodPlate-In-F` v3 (+3 holes), `10-WheelGuard-FR/-FL` (inside ear trimmed to Y 140), `10_Chassis` v44,
  `99_Robot_Top` v14. New tools: `intake.py`, `ballpath.py`, `sweep.py`, helpers `kill / place_matrix / rex_scan /
  reclock` in `fusion_helpers.py`.
- Checks: 0 overlaps (32 parts vs 33 neighbours, 1552 pairs; only nominal REX fits, belt lands, Gecko on its hub pilot
  31 mm³ = Ø32 in Ø32); belt ≥ 3 mm from guard / plates; tower 1.0 above the brace flange (static); strays 0 / 1382;
  Ø71 ball at X 0 / 60 / 110 passes Y 260 → 128 touching only Gecko / vectoring wheels.
- Changed: `ROLLER_Y` 171, `GECKO_W` 24, `SLOTS` 11, `INT_MOTOR_Y/Z` 133 / 195.23, `INT_BELT_X` 160.65, `IP_*`, `VEC_*`,
  `REX_AF` 7.1, `REX_D` 8.1. YJ 1150 (5203-2402-0005) face plane local y 92.855; its shaft hex is 3.5° off the 3414
  pulley's (pulley re-clocked, held by an as-built joint to the motor). 336 shaft frame: axis Y, ±168, e-clip y −164.7…−164.0;
  needs the 90°-turned triple ('+Z','-X','-Y') to match the REX bores.
- Still owed for D (go in with J / K): guide walls + throat sensor P21 (on the shell wall), intake-plate M4 bolts + motor
  face screws + Gecko-to-hub screws (fasteners last, §13.5), retention of the motor pulley (goBILDA collar or clamping
  pulley), 3 mm vectoring-roller pins (not a goBILDA part: open item).
- Lesson: goBILDA 2106-4008-LLLL length code is 0.1 mm (0320 = 32 mm, 3360 = 336 mm). `d.save(msg)` through the API works
  for a document opened top-level with `app.documents.open(dataFile)`.

### E / F in progress (decisions #29, #30 logged in the spec) — resume notes
- Scripts ready: `tools/transfer.py` (build_wall / build_bracket / build_frame / build_front / build_hub / build_belt2,
  VARS not yet pushed to 00_Variables), `tools/chassis_ek.py` (VARS pushed: FB_Z0 100, FB_Z1 135, TURRET_*, SERVO_*,
  ENC_*, WALL_BRKT_X, SW_*, GROMMET_*; hooks `deck_extra` / `brace_extra` used by `halves.deck_half` / `brace_half`).
- Rebuilt + saved: `10-FrontBrace-R/-L` (Z 100–135 + bracket hole X ±65.05, Z 117.5), `10-DeckPlate-Half` (8 race
  holes (±31.1, 1.55 / −128.55), (±65.05, −32.4 / −94.6); servo cutout 41 × 21 at (74.95, 11.45) turned 45°; encoder
  plate holes (65.05, 29.8), (93.3, 1.55); switch holes (154 / 170, −170); grommet Ø12 (90, −180)), `10-PodPlate-In-F`
  (brace holes Z 110 / 125), `10-WheelGuard-FR/-FL` (inside ear r 84, clipped at Y 140).
- `INT_BELT_X` now 161.4 (belt ≥ 3 mm from the bigger ear): **30_Intake still needs** sync, a 0.5 shim 2807-0811-0500
  after the 6 mm spacer, and the motor pulley re-seated (`reclock` −3.5°) — not done yet.
- `10_Chassis`: params synced + refs refreshed; the 16 old front-brace fasteners (FbScr / FbNut / FbSplScr / FbSplNut)
  are being removed and must be re-placed with `fasteners.place_batch(chassis_list + splice_list filtered on 'Fb')`,
  then MCP save, then refresh 99_Robot_Top.
- Vendor STEPs downloaded, not yet imported: 3414-4008-0016, 2106-4008-2400, 2106-4008-1120, 2800-0004-0020
  (scratchpad dl/gb). goBILDA HTD 9 mm belts that exist (teeth): 43 45 49 53 55 59 63 64 68 72 74 76 78 82 84 85 89 92 94
  97 101 104 107 112 116 120 130 140 149 160 168 178; REX HTD pulleys with a STEP: 16T, 24T.
- Turret 3208 STEP (local, Z from the bearing bottom −0.2): outer race Ø144.4 Z −0.2…10.1 with 8 × Ø4 through holes at
  (±68, ±24), (±24, ±68), c'bore Ø7.2; inner race Z 0.8…14.2; ring gear 2325-0105-0176 Z 13…20.2; 64T 2302 at (96, 0)
  Z 13…19; servo plate 1231-0048-0001 X 72…115, Y ±28, Z 0…8; 6 × 2800-0004-0008 at (±56, 0), (±28, ±48.5).
  Servo 2000-0025-0003: spline at local (−10, 0), case top z 12.8, body z −27.2…0, x ±20, y ±10.
- Planned next: E parts → 40_Transfer; F: turret + servo + `50-EncoderPlate` + TurretPlate / stops; G after
  `shot_sim` (45° hood wins everywhere; 108–120 in only reach ±2.6–2.9 % at 45°, 40° reaches ±3.2 % at 120 in → propose
  `HOOD_MIN` 40 in #32); H hubs on the rear uprights; I ramp; J shell; K.

### ■ E4 (transfer, decisions #29 + #32) — done 2026-11-16 (sixth chat)
- **Connector lesson:** the session had no Fusion MCP tools, but Fusion's own MCP server was listening on
  `http://127.0.0.1:27182/mcp` (streamable HTTP). `tools/fmcp_client.py` talks to it directly
  (`python fmcp_client.py exec script.py [ro]`, `save`, `open <fileId>`); `tools/fmcp_prelude.py` is prepended to each
  script (`load()`, `activate()`, `refresh_refs()`, `new_part()`, `close_untitled()`). With this client a call may run
  up to 600 s (the 60 s limit was the chat connector's). Paths inside scripts: forward slashes only.
- Finished D leftovers: `30_Intake` v5 (params synced, belt plane 161.4, `RollerShim-Belt` 2807-0811-0500 after
  `RollerSpacer6`, motor pulley moved +0.75 keeping its clocking). Intake check: only the known nominal fits.
- Vendor imports (grounded, v1): 3414-4008-0016, 2106-4008-2400, 2106-4008-1120, 2800-0004-0020. Belts modelled (#14):
  3412-0009-0225 (45T, 16:24, CD 62.2), 3412-0009-0520 (104T, 24:24, CD 200).
- New parts: `03_Sheet/40-ChannelWall` (255 × 205, used L / R), `40-WallBracket`, `10-FrontSplice`;
  `02_Printed/40-InclineFrame` (83 × 212 × 97), `40-ChimneyFront` v3, `40-TubingHub`.
- `40_Transfer` v5 = 104 occurrences (`tools/transfer_asm.py`: stage1 place(), stage2 REX seating by overlap scan, stage3
  belts, `fastener_items` 54 fasteners). Shaft A 240 mm from X −167.45 to +72.55 (left tower bearing `BrgA-T` in
  IntakePlate-L, 6 mm spacer + 0.5 shim, 24T at −161.4), shaft C 112 mm −58.8 … +53.2, e-clips on the right outside the
  wall bearings. Hubs at X ±10 / ±30 with 1520-4012-0080 between them, 1522-0010-0040 + 2807-0811-1000 to the bearings.
  Transfer motor YJ 1150 mirrored on the left tower, 16T pulley clocked 33.5° (scan), 6 × 2802-0004-0008 face screws.
- **#32** (ball hit the front brace): relief in `10-FrontBrace-R/-L` v3, `10-FrontSplice` + 8 fasteners moved in
  `10_Chassis` v46; `WALL_DROP` 16; `CF_Z0` 175 / `CF_HOLE_ZA` 182 / `CF_NUT_IN` 8. `00_Variables` v37.
- Checks in `99_Robot_Top` v15 (6 subassemblies, 1532 leaves): transfer 104 parts vs 201 neighbours, 26 260 pairs →
  0 real overlaps (14 nominal fits ≤ 0.22 mm³: shafts in bearings, REX bores, belt lands, motor face on the plate);
  nothing floats (104 / 104); strays 0; finger sweep of both shafts (0–75°) ≥ 3 mm from every fixed part; Ø71 ball at
  X 0 / ±6 from Y 128 up the incline, along the chimney floor and up through the deck bore to Z 250: touches only
  Geckos and tubing fingers, nearest fixed part = channel walls 0.5 (at X ±6) and chimney front 3.7. Envelope
  432.4 × 421.2 × 225.4.
- Lessons: `transfer._inside` clashed with `web._inside` (renamed `_inside_poly`); a second `transform2` on an inserted
  occurrence does not hold (delete + insert again at the final matrix: `transfer_asm._seat`); `ballpath.run` can throw
  an ASM volume error when the sphere is tangent to a part (pass `skip=('40-InclineFrame',)`); looping
  `documentReferences` while calling `getLatestVersion()` skips entries (use `refresh_refs`).
- **Still owed:** deck-bracket foot screws (4 × 2800-0004-0020 + nylock: they are the turret race screws, phase F);
  gate sensor P22 (REV-31-1505) on the chimney front; intake-plate M4 bolts, intake motor face screws, Gecko hub screws,
  guide walls + throat sensor P21 (J / K); 3 mm vectoring-roller pins (not goBILDA: open item).

### ■ Intake redo (#34, #35) — done 2026-11-16 (seventh chat)
- Full-width roller (2106-4008-4320) at Y 188 in `30-SidePlate` L/R + both intake plates; 7 Geckos at 0 / ±64.25 /
  ±128.5 / ±182.5 (gap ≤ 53.97); funnels `30-Funnel-R/-L` from the drivetrain sides to the channel; front cover
  `80-FrontCover-R/-L` + `80-CoverSplice` with BEYOND PI. `30_Intake` v14 (62 occurrences), `99_Robot_Top` saved.
- Checks: intake 62 parts vs 124 neighbours → only nominal fits (REX shaft/hubs/bearings, belts, Gecko on hub pilot);
  nothing floats; strays 0; envelope 446.8 × 438.9 × 225.4 (limit 449.5). Off-centre balls (start X 60 / 120 / 178)
  slide along the funnel into the channel while touching Geckos the whole way; nothing else within 0.5 mm.
- Lessons: several copies of an assembly are open as references; `activate()` / `refresh_refs()` must pick the
  top-level one (`fmcp_prelude.is_top`), or edits land in a copy that never saves. The 4320 STEP shaft needs a 30°
  turn to match the 1611 REX bores (scan against the bearings). Fusion path text on these planes comes out turned
  180° about Y: build it as tool bodies, mirror about X 0 and about its centre height, then combine-cut (`cover._engrave`).
  `kill()` on a part removes as-built fasteners hosted on it too (re-place them).
- Open: roller contact ends Y 144, ~17 mm before tubing contact (watch in testing); intake-plate bolts at Y 132
  Z 84 / 118 still unmodelled (guard holes are there now).

### ■ Intake / transfer / enclosure round (#36-#39) — 2026-11-16 (seventh chat, continued)
- Fusion slows to minutes per call once ~100 documents are open (every part loads as a reference copy). After a
  restart use `fmcp_prelude.open_top()` to open only the files a step needs; delete `%TEMP%/fmcp_session.txt` after a
  Fusion restart (old MCP session id -> HTTP 404).
- As-built joints do NOT follow when their host moves through a parameter change (place() joints do): after changing
  ROLLER_Y / TR_S3_* the shaft, hubs, pulleys and belts had to be killed and re-seated (`intake2.seat`,
  `transfer2_asm.stage2/3`). Check for 'orphan' occurrences (no joint) after kills and delete them.
- New tools: `battery2.py`, `funnel.py` (curved face + shell), `cover.py` (nectar bar, `_engrave` mirrored text),
  `covers.py` (front top plate, side skins, clamp-screw swaps), `transfer2.py` + `transfer2_asm.py` (J back plate, walls,
  4-shaft chain), `plan5-8` style search is in this chat only (shaft placement: coverage of the ball-centre path with
  squeeze 3-16 mm, deck and roller sweeps, catalog belt CDs).

### Resume here → phase F (turret, decision #30)
Order: insert 3208-0004-0001 on the deck turned `TURRET_ANG` 45° (audit the vendor file top-level first: it was never
opened top-level, same for 2000-0025-0003 and the REV files) → 8 race screws 2800-0004-0020 + nylocks (the 4 at
X ±65.05 clamp the transfer deck brackets) → servo 2000-0025-0003 through the deck cutout → `03_Sheet/50-EncoderPlate`
+ Through Bore REV-11-1271 → `50-TurretPlate`, stops → ■ F3. Then G (after `shot_sim`, propose `HOOD_MIN` 40 as #33),
H, I, J, K. Turret STEP frame and servo frame are in the E / F notes above.
