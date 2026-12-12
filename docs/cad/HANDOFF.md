# Robot CAD handoff — 2026-11-18 (end of the ninth chat: phase G done)

**Read in this order:** this file → `docs/cad/CAD-BUILD-SPEC.md` §0A decision log (#1–#63; #45–#60 are the ninth chat, #61-#63 the tenth) →
`docs/cad/memory.md` (deep history; where it disagrees with this file, this file wins).

## 1. State in one paragraph

FTC 26123 robot, Autodesk Fusion, hub "FTC 26123 BeyondPi" → project **FTC** → folder **26123-BIOBUZZ-Robot**.
Built, checked and saved in `99_Robot_Top`: chassis (10), drivetrain (20), odometry (25), intake (30), transfer (40),
turret (50), **shooter + hood + gate + Limelight (phase G, all in `50_Turret`)**, electronics so far (70: battery,
Control Hub space, cable ring keep-out). **Next: phase H electronics**, then I flower ramp, J shell (rear / top / rear
door), K final checks. Nothing is committed to git (`docs/cad/` is untracked). Printed parts are orange
(`02_Printed/*`), sheet parts stay aluminium (`03_Sheet/*`, the team has a CNC; bent ones are 5052).

## 2. Hard rules (from the user, never break)

1. Start inside 18 × 18 × 18 in: `ENV_START` 449.5 mm. Turret parts stay within r 161.25 of the turret axis at every
   angle; robot top now Z 444.7 (Limelight).
2. **goBILDA hardware only** (official vendor STEPs; belts modelled from catalog sizes, #14). 8 motors + 8 servos max.
   Current motors: 4 drive, intake, transfer, **1 flywheel** (#53) = 7. Servos: turret, hood, gate (+ flower ramp).
3. Every made part ≤ 256 mm, its own file in `02_Printed/` or `03_Sheet/`, driven by `00_Variables`.
4. Split parts join with goBILDA M4 (2802 + 2812 nylocks) through a real joint, stiff enough not to flex.
5. Zero interference (static ≥ 0.5 mm, moving ≥ 3 mm); intended contacts only (bolted faces, shafts in bearings,
   belts on pulleys, gear mesh, sliding guides).
6. Nothing floats: every part jointed and touching its mount; vendor sub-occurrences grounded (`vendor_import`).
7. Drivetrain follows Brogan Pratt's parallel-plate pod design.
8. Guards only where something isn't already guarded.
9. **Every Fusion call under 1 minute; small calls, save after each step.** After a timeout: one read-only state
   check; if that fails, stop and tell the user.
10. The user wants proposals before big builds, then fast, efficient execution with short progress notes.
11. **Before building any new part, decide print vs CNC and say why** (criteria in §7 step 3); existing parts get a one-time review the user approves first.

## 3. How to drive Fusion

- Use the Fusion MCP connector (`fusion_mcp_execute`, featureType `script`; `fusion_mcp_read` for documents /
  screenshots). If it is missing, Fusion's own MCP server is on `http://127.0.0.1:27182/mcp`: `docs/cad/tools/fmcp_client.py`
  with `fmcp_prelude.py` prepended (`timeout 55`; after a Fusion restart delete `%TEMP%/fmcp_session.txt`).
- Every script: `exec(open('C:/GitHub/BIOBUZZ_26-27/docs/cad/tools/fmcp_prelude.py').read())`, then
  `g = load('fusion_helpers', 'geom_check', ...)`. Prelude helpers (`open_top`, `activate`, `refresh_refs`, `is_top`,
  `robot_folder`) are not visible inside loaded modules: pass them in (`g['open_top'] = open_top`).
- **Open only what a step needs. Close `99_Robot_Top` while editing a sub-assembly** (edits with 99 open time out).
  Open 99 only to refresh references + save, or for robot-wide checks, then close it.
- New / changed part → save part → open the sub-assembly → `refresh_refs` → save → open 99 → `refresh_refs` → save.
  Saves upload asynchronously: refresh again a few seconds later if a reference still shows the old version.
- Build parts in a fresh document without the slow parameter sync: set `g['UM']` to 00_Variables' unitsManager and use
  `shooter_g4.new_doc_part` / `shooter.rebuild`. `new_part` (with `sync_params`) takes ~20 s per part.
- Part files keep their own (possibly stale) parameter copies: builders must read 00_Variables (`guard.SRC`, `UM`).

## 4. Lessons (cost time)

- `kill(name)` removes a joint + its occurrence; joints whose *other* occurrence was killed vanish too, leaving
  **orphans** (parts no joint holds). After any kill: delete or re-joint occurrences that no joint holds
  (e.g. the intake's Gecko hubs were jointed *to* the Gecko).
- `checkc` caches world bodies in `sys.modules['_bb_cache']` across calls: clear `C.d = {}` after moving parts.
- Revolute / slider motion on existing joints: `rollTo(True)` the joint's timeline object, `setAs...Motion`, then
  `timeline.moveToEnd()`. Nested-proxy edge geometry reads in local space; use it only for `JointGeometry`.
- `screw_matrix` assumes axis-aligned shanks; tilted screws need their own matrix (`shooter_g4.place_ll_screws`).
- As-built joints don't follow parameter changes; `place()` joints do. REX parts: clock by overlap scan once per SKU
  and reuse the angle (`shooter.place_jobs` cache in `%TEMP%/shooter_clock.json`).
- Earlier lessons (path text mirrored, feature-mirror of base features fails, `evaluateExpression` returns cm, ...):
  see the chat-8 notes in `memory.md`.

## 5. What exists (decisions → files)

| Area | Key facts | Files / scripts |
|---|---|---|
| Chassis / drive / odometry | Brogan Pratt pods (#9–#24), 4 × YJ 312 vertical + miter; braces, belly, deck halves; **flat-wall wheel guards** (#57) | `10_Chassis`, `20_Drivetrain`, `25_Odometry`; `guard.py` (`rebuild_guard`, `SRC`) |
| Intake (#34, #37, **#58**) | Roller 2106-4008-4320 (Y 180.5, Z 92); 3 Gecko 72 (X 0, ±64.25) + **4 vectoring wheels `30-VectorWheel-R/-L` at X ±122.4 (#60) and ±186.1 (#59): remix of AMGD's Printables design (CC BY 4.0, credit AMGD), 2 printed halves + 8 printed rollers + 2 × M4, scaled ×1.175 to Ø62 × 36, at X ±186.1, printed 1/2"-hex→REX sleeve, REX spacers for axial retention**; print files: `02_Printed/30-VecWheelHalf-R/-L`, `30-VecWheelRoller`, `30-VecWheelSleeve` + STLs in `docs/cad/print/vectoring_wheel/`; funnels (**#61: `30-Funnel-R` face ends at `FUN_R_YA` 164, left at 128 = anti-clog asymmetry; not simulated, see spec #61**), front cover with nectar bar | `30_Intake`; `intake_vec2.py` (imports `docs/cad/third_party/amgd_vectored_intake_wheel/*.STEP`), `intake2.py`, `funnel.py`, `cover.py` |
| Transfer (#38) | Back plate + 3 tubing shafts on one YJ 1150; tubing hubs printed, fingers = bought 3/8" surgical tubing (silicone rubber in CAD) | `40_Transfer`; `transfer2*.py` |
| Turret (#40–#44) | ServoBlock drive, Through Bore encoder, `50-TurretPlate` (webbed, #49), stop post ±170 | `turret_f.py`, `turret.py` |
| Shooter (#45–#47, #53, #55, #56) | Flywheel shaft 2106-4008-1680 at turret-local (y 68.5, Z 296.2): **2 × Hogback 72 mm 50A** (3626-0014-0072) + 2 × steel 3628 flywheels; **one YJ 6000** at (y -110, Z 334.2), 97T belt (3412-0009-0485, modelled); side plates `55-SidePlate-R/-L` (6 mm PETG-CF) + 3 `55-Tie` | `shooter.py` (`jobs`, `customs`, `place_jobs`, `fastener_items_g`) |
| Hood (#47, #56) | 6 passive rollers Ø19 (`56-HoodRoller`, PETG-CF + 1 mm TPU) on R 112 round the flywheel axis → **4.5 mm squeeze** at every roller; hood pivots on the rearmost roller's shaft (2106-4008-1440), 0..8.5 deg; servo 2 + 1906 hub + 48T pinion → printed sector 3:1; hard-stop bosses on the right plate | `shooter.py`, `56-*` |
| Gate (#54) | **Printed PETG-CF slider** (4 mm) caps the ball column at Z 262–266; servo 3 (spline down) + 1906 hub + printed crank r 27 = scotch yoke, **54 mm stroke** (open: 10.5 mm clear of the balls); slides through a window in `55-SidePlate-R`; `55-GateMount` | `shooter_g4.py` (gate section) |
| Limelight (#50) | Limelight 3A (official STEP) at 50 deg pitch on `55-LimelightMount` across the top of the shooter, top Z 446.3 | `shooter_g4.py` |
| Cables / hub (#51, #52) | Limelight USB-C → corridor outside the left belt → turret exit (-88, -110) → **fixed cable ring** r 128–158, Z 231.2–251 → anchor (81.2, 38) → Ø16 deck hole → right-angle USB-A on the Control Hub USB 3.0 port. **Control Hub REV-31-1595** reserved upright right of the transfer (X 64–93.6, Y -19–124, Z 76–179, ports up), grounded, no mount yet | `05_KeepOut/KO-*`, `70_Electronics`, `shooter_g4.py` |
| Colours | Printed parts orange (`paint.py`, `ORANGE`), tubing tan, metal grey | `paint.py` |

**Motion in `50_Turret`** (drive with right-click → Drive Joints, or a Motion Study; leave all at 0 for checks):
`TurretPlate` revolute ±170°; `ShPivShaft` (hood) −8.5..0° (negative = open); `ShGateHub` 0..180° linked
(`GateLink`, linear) to `ShGateSlider` 0..54 mm (exact at 0 / 90 / 180°).

**Last checks (all in the model):** shooter + gate + Limelight vs 50_Turret: 0 real overlaps; hood 0 / 4 / 8.5°: 0
overlaps (contacts only at the hard stops); gate 0–180° every 30°: 0 overlaps, moving gaps ≥ 3 mm except the sliding
fits; turret at any angle: clear of the stop post, inside r 161.25; cable ring + Control Hub vs the whole robot: 0;
wheel guards: 0 overlaps, ≥ 3 mm to wheels / intake wheels; vectoring wheels: 0 overlaps, belt 3.3, funnel 10.3, cover 9.9 mm.

## 6. Open items

- **Manufacturing review pending (§7 step 3): decide print vs CNC for every part, starting with the turret plate.**
- **Gate redesign pending (user request, see §7 step 2):** current printed slider is not held and falls when retracted.
- **Phase H (started, #62):** Expansion Hub REV-31-1153 is placed at the rear (box X -111..32, Y -184..-154.5, Z 68..171, ports up; clearances: battery 1.0-1.5, turret shaft 3.5-4.5, servo 4.5-6, beam 4.5-6, 1801 plate 6-8 mm, so the 20 mm hub rule is not met; joint `ExpHub` in 70_Electronics), **mounted by `02_Printed/70-HubTray-EH` (#63: 3 M3 + ear bolted to the rear-left 1120 channel; builder `tools/hubtray.py`, `HT_*` variables), tray checked 0 overlaps; clearance check done with the padded-box boolean test (see #62).** Left-of-transfer was rejected (belts). Remaining below (still open: Control Hub tray, cable-ring tray, deck grommet, hub-tray flex check).
- **Phase H:** Control Hub mount (M3 into its holes, standoffs / printed tray on the transfer wall brackets or pod
  plate); **Expansion Hub** location (8 motors need it; rear behind the uprights is the likely spot); printed
  cable-ring tray (≤ 256 mm segments on the deck / front-top plate, overhangs the deck at the rear); grommet in the
  deck hole; shooter motor / servo leads to the turret exit; battery / switch wiring.
- Web the shooter side plates (`web.py`; they are solid, ~155 cm³ each) and lighten `55-LimelightMount` (92 cm³).
- Hood sector teeth are box-approximated (2 mm³ nominal mesh): make true involute MOD 0.8 teeth before printing.
- Hood torque goes through printed hex holes on the pivot shaft (add 1309 hubs on the arms if they wear); hood stop
  faces are plain PETG (TPU pads optional).
- Not modelled: wheel-to-hub screws (Gecko, Hogback, steel flywheels) and the 2 × M4 (≈ 2802-0004-0035 + nylock) through each vectoring wheel's halves.
- Unused now: `intake_vec.py` (own print-in-place wheel, superseded by #59).
- CNC: export DXFs + a cut list for the `03_Sheet` parts (bend lines for the 5052 parts) when the team asks.
- Encoder shaft axial retention (collar optional); intake-plate bolts at Y 132 not modelled.
- Unused files (ask before deleting): `10-BatteryShim`, `10-BatterySpacer`, `10-SideSkin-*`, `30-VectorHub-*`,
  `50-EncoderBracket`, `40-ChannelWall` (old), `3412-0009-0535` (old 107T belt), `2106-4008-1200`, `SH_M2_*` variables.

- **Intake anti-clog (#61)** is unverified dynamically: test two balls on the real robot; fallback `FUN_R_YA` 150-156 or a guide lip at the face end (funnel.py `FUN_R_*`).

## 7. Next chat — order (user-set direct next steps, 2026-11-19; **no Fusion edits were made for these, they are notes only**)

1. Connect (§3); open `00_Variables` + the sub-assembly being edited only.
2. **Redo the gate (#54) — FIRST, user request.** The printed slider (scotch yoke, `55-GateMount`, window in `55-SidePlate-R`)
   has nothing really holding it in place and, once pulled back, it drops under gravity. Replace it with a
   mechanism **attached directly to a small servo** (no free-sliding part): e.g. a printed gate arm / flap fixed on a
   servo spline (servo 3 + 1906 hub or the servo's own horn) that swings into / out of the ball column at Z 262–266
   and is held in both positions by the servo itself. Needs: propose 2–3 options with numbers first (swing arc, ball
   clearance open >= 10 mm like #54, servo choice and mount on the side plate, hard stops), user OK, then build in small
   calls, re-run the gate checks (open / closed, moving gaps >= 3 mm, nothing else touches the ball column), save,
   log as #64+. The old slider, `GateLink` / `ShGateSlider` motion and the window cut in the side plate go away.
3. **Manufacturing review of EVERY made part — print or CNC (user request, 2026-11-19; applies to all steps, notes only, no Fusion edits made).**
   Currently some structural parts are printed (e.g. `50-TurretPlate`, shooter side plates `55-SidePlate-R/-L`, `55-LimelightMount`,
   `70-HubTray-EH`, the funnels, guards) and others are sheet / CNC (`03_Sheet/*`). The user is not sure the split is right
   (turret plate may be better CNC, or printed may be fine). Do this as a pass over `02_Printed/*` and `03_Sheet/*` and,
   from now on, as a check on **every new part before it is built**: for each part decide print vs CNC and record it.
   Criteria to weigh: stiffness / flex under load (turret plate carries the whole shooter and rotates +/-170 deg),
   precision of bearing / hole fits, strength and creep (screw joints, heat near motors / flywheel), weight, size limit
   (<= 256 mm for printed; the team's CNC bed), part count and joints, cost / lead time and re-spin speed (printing
   is fast to iterate), tooling (flat plates, bent 5052 sheet are CNC-friendly; ribbed / curved / hollow parts like the
   funnels are print-friendly), and material available (PETG-CF vs 6061 / 5052). Output: a table in the spec (part,
   current process, recommended process, reason, effort to switch) for the user to approve before any part is
   remodelled; log as a decision (#66+). Do not change parts until the user approves the table.
4. **Phase H (remaining):** Control Hub tray (#63 did the Expansion Hub tray `70-HubTray-EH`), cable-ring tray,
   deck-hole grommet, shooter motor / servo leads, battery / switch wiring, hub-tray flex check (add a second
   support to the rear brace if it flexes). Hubs: 20 mm to moving parts is NOT met at the rear (accepted, #62).
5. **Phase I — flower ramp (spec §10 steps I1–I2):** I1 insert the tube + bearings, model `60-Arm-L/-R`,
   `60-BarHalf` x2, `60-Splice`, `60-StopBlock` x2 (dimensions from `mini_flower_wedge.scad`); I2 insert the Axon
   MAX+ + GT2 belt, Stowed / Deployed configurations, swing reach <= 602 at every angle. Then J shell, K final checks.
6. Intake anti-clog (#61): test two balls on the real robot (fallbacks in §6).
7. Log decisions as #64+ in the spec §0A and update this file at the end of each chat.
