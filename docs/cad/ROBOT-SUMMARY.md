# FTC 26123 BIOBUZZ robot: self-contained CAD summary

Written 2026-11-26 so the CAD work can continue in a different repo. It is built from `docs/cad/HANDOFF.md`
(2026-11-19), `docs/cad/CAD-BUILD-SPEC.md` (rules, variables, decision log #1-#66) and a read-only look at the open Fusion
model on 2026-11-21. Where two sources disagree, the later decision wins. Nothing here is committed to git; the original
files are in `docs/cad/` of the old repo.

**Bring these to the new repo:** `docs/cad/` entirely, especially `tools/` (Python builders and the Fusion MCP client),
`third_party/amgd_vectored_intake_wheel/*.STEP`, `print/vectoring_wheel/` STLs, `mini_flower_wedge.scad` (flower ramp
dimensions), `HANDOFF.md`, `CAD-BUILD-SPEC.md`, `memory.md`. The Fusion data itself lives in the cloud, not in the repo.

---

## 1. What the robot is and does

FTC team 26123 "BEYOND PI" robot for the 2026-27 game (balls called **POLLEN**, Ø71 mm, and **NECTAR**, Ø91 mm; targets
with tags called **HIVE**; a **flower ramp** scoring/reach mechanism). It scores POLLEN and must refuse NECTAR.

Ball path, front to back:

1. **Intake:** a full-width roller with 3 Gecko wheels plus 4 printed vectoring wheels sweeps POLLEN in. The wheels and
   curved funnels push balls toward the centre. A **nectar bar** on the front cover stops NECTAR (91 mm) 10 mm before it
   reaches a Gecko; POLLEN (71 mm) passes.
2. **Transfer:** a solid back plate (24° incline curving into a vertical wall) with **three shafts of surgical-tubing
   fingers**, all driven by one motor. The fingers squeeze the ball against the plate so it can't roll back, lifting it
   to about Z 208, up through the turret bore.
3. **Turret:** a goBILDA gear-driven turret (2.75:1) rotates ±170°, driven by a ServoBlock + continuous servo, with a
   REV Through Bore encoder reading the ring.
4. **Shooter:** on the turret plate. A flywheel shaft carries 2 Hogback 72 mm traction wheels and 2 steel flywheels,
   driven by **one** YJ 6000 motor through a 97T belt. **6 passive hood rollers** squeeze the ball (4.5 mm) against the
   wheels; the hood tilts 0-8.5° on a servo with a 3:1 printed sector gear. A **gate** caps the ball column so the top ball
   isn't pushed into the flywheel while intaking.
5. **Limelight 3A** (50° pitch, top of the shooter) finds the HIVE tags for aiming.
6. **Flower ramp (phase I, NOT built yet):** a tube with two arms and a bar that swings out in front (Axon MAX+ servo,
   GT2 belt), stowed inside the start cube.

Drive: 4 mecanum wheels (GripForce 104 mm) in **Brogan M. Pratt's parallel-plate pod design**
(youtube.com/watch?v=lda5uDpmjEA), with 4 vertical YJ 312 motors and miter gears. Odometry: goBILDA Pinpoint plus two
4-bar pods.

---

## 2. Hard constraints

### From the team (never break)

| # | Rule |
|---|---|
| 1 | **Start size:** inside 18 × 18 × 18 in in every axis. Model value `ENV_START` = 449.5 mm (17.7 in; the legal limit is 457.2). The turret may spin to any angle, so turret parts stay within r 161.25 mm of the turret axis. Robot top is currently Z 444.7 (Limelight top 446.3 in turret-local numbers). **Reach:** `ENV_REACH` 602 mm (23.7 in) total length with the ramp anywhere in its swing (not yet checkable: ramp not built). |
| 2 | **goBILDA hardware only** (official vendor STEPs; REV for electronics, Limelight, Axon). **Max 8 motors, 8 servos.** Now 7 motors: 4 drive, intake, transfer, 1 flywheel. Servos: turret, hood, gate (+ flower ramp Axon later). Blinkin LED driver and Servo Hub are optional. |
| 3 | Every part we make is **≤ 256 mm** (Bambu A1 bed; spec `PRINT_MAX` 250), its own file in `02_Printed` (3D print) or `03_Sheet` (CNC aluminium), and driven by the variables in `00_Variables`. |
| 4 | Split parts join with goBILDA M4 screws (2802 series + 2812 nylocks) through a real joint (overlap or splice plate, ≥ 2 screws, metal behind it), stiff enough not to flex. |
| 5 | **Zero interference:** static clearance ≥ 0.5 mm, moving ≥ 3 mm (`MOVE_CLEAR`). Only intended contact (bolted faces, shafts in bearings, belts on pulleys, gear mesh, sliding guides). Parts on a bearing's inner race are exempt against that bearing's own plate (#21). |
| 6 | Nothing floats: every part is jointed and touching its mount; imported vendor sub-occurrences are grounded to their parent. |
| 7 | Drivetrain follows Brogan Pratt's parallel-plate pod video. |
| 8 | Guards only where something isn't already guarded; no double guards. |
| 9 | Every Fusion call under 1 minute, small steps, save after each step. After a timeout: one read-only state check; if that fails, stop and tell the user. Never loop pings. |
| 10 | The user wants proposals before big builds, then fast execution with short progress notes. |
| 11 | Before building any new part, decide print vs CNC and say why. Existing parts get a one-time review the user approves first (#66). |

### From the build spec (rules for the CAD builder)

- Never model a purchased part by hand; import the vendor STEP of the exact SKU. goBILDA publishes no belt STEPs, so
  belts are modelled from catalog sizes (#14).
- Everything is parameterised (named variables in `00_Variables`, derived values as formulas). Units mm and degrees.
  Changing one number should rebuild the whole robot.
- "Proper way" (spec 0B): shafts in real bearings with retention, belts tensioned by slotted mounts, goBILDA screws with
  nylock / captive nut / tapped hole, electronics on their own mounting holes, servos used within rated travel with hard
  stops before the servo limit. No zip ties, tape, hot glue or friction fits as structure; no workarounds.
- Keep it simple: fewest parts that do the job; prefer a fixed part to a moving mechanism.
- The CAD agent may propose changes but must **ask first** (format: "Change #N: spec says / proposed / why / affects /
  options A, B, C") and log them. Never change without asking: the start size and reach limits, the motor and servo
  count, use of vendor CAD, and anything affecting game-rule legality.
- Spec cites game rules (R102-R105, R5xx, R6xx, G-rules, e.g. 20 A fuse R601, wire gauge R609, motor count R503). The
  game manual is not in this summary: check the manual for exact wording.
- Check order, repeated after every step: interference scan of the module just built plus every module it touches;
  moving parts through their full travel (turret every 10° from -170 to 170, hood positions, gate open and closed, ramp
  every 10°).

---

## 3. Fusion setup

- Hub "FTC 26123 BeyondPi" → project **FTC** → folder **26123-BIOBUZZ-Robot** (also folders `01_Vendor`-style `goBILDA`,
  `REV`, `Limelight`, `FlowerIntake`, `02_Printed`, `03_Sheet`, `05_KeepOut`). Top assembly `99_Robot_Top`.
- Sub-assemblies: `10_Chassis`, `20_Drivetrain`, `25_Odometry`, `30_Intake`, `40_Transfer`, `50_Turret` (contains shooter,
  hood, gate, Limelight), `70_Electronics`; planned `60_FlowerRamp`, `80_Shell`. `00_Variables` holds every parameter.
  A file `FTC-FlowerIntake` also exists in folder `FlowerIntake` (not inspected).
- Naming: `<asm#>-<part>-<variant>`, mirror pairs end `-L` / `-R`. Printed parts orange, sheet parts aluminium (bent ones
  5052), tubing tan, metal grey.
- **Coordinates (top assembly):** origin on the floor under the robot's rotation centre, **+X right, +Y front (intake
  side), +Z up**. Turret drawn at 0°, shooting toward +Y. Turret-local frame: origin (0, -63.5, `TURRET_ORIGIN_Z` 243.575).

### How to drive Fusion

- Preferred: the Fusion MCP connector (`fusion_mcp_execute` with featureType `script`, `fusion_mcp_read` for documents and
  screenshots). If missing, Fusion's own MCP server is at `http://127.0.0.1:27182/mcp`, used through
  `docs/cad/tools/fmcp_client.py` with `fmcp_prelude.py` prepended (run with `timeout 55`; after a Fusion restart delete
  `%TEMP%/fmcp_session.txt`).
- Every script starts with `exec(open('.../docs/cad/tools/fmcp_prelude.py').read())` then
  `g = load('fusion_helpers', 'geom_check', ...)`. Helpers `open_top`, `activate`, `refresh_refs`, `is_top`, `robot_folder`
  are not visible inside loaded modules: pass them in (`g['open_top'] = open_top`).
- **Open only what a step needs. Close `99_Robot_Top` while editing a sub-assembly** (edits with 99 open time out). Open 99
  only to refresh references and save, or for robot-wide checks, then close it.
- Changed part → save part → open the sub-assembly → `refresh_refs` → save → open 99 → `refresh_refs` → save. Saves
  upload asynchronously; refresh again a few seconds later if a reference still shows the old version.
- Build parts in a fresh document without the slow parameter sync: set `g['UM']` to 00_Variables' unitsManager and use
  `shooter_g4.new_doc_part` / `shooter.rebuild`. `new_part` with `sync_params` takes about 20 s per part.
- Part files keep stale parameter copies: builders must read 00_Variables (`guard.SRC`, `UM`).
- Read-only scripts (`readOnly: true`) work even while a command dialog is open. Large outputs get saved to a file; keep
  prints short.

### Lessons that cost time

- `kill(name)` removes a joint plus its occurrence; joints whose other occurrence was killed vanish too, leaving
  **orphans**. After any kill, delete or re-joint orphans.
- `checkc` caches world bodies in `sys.modules['_bb_cache']`: clear `C.d = {}` after moving parts.
- Revolute / slider motion on existing joints: `rollTo(True)` the joint's timeline object, `setAs...Motion`, then
  `timeline.moveToEnd()`.
- `screw_matrix` assumes axis-aligned shanks; tilted screws need their own matrix (`shooter_g4.place_ll_screws`).
- As-built joints don't follow parameter changes; `place()` joints do. REX parts: clock by overlap scan once per SKU and
  reuse the angle (`shooter.place_jobs` cache in `%TEMP%/shooter_clock.json`).
- Path text can mirror, feature-mirror of base features fails, `evaluateExpression` returns cm (see `memory.md`).

### Builder scripts (in `docs/cad/tools/`)

`chassis*.py`, `deck.py`, `brace.py`, `pod_plate.py`, `guard.py` (wheel guards, `SRC`), `drive_u1.py`, `wheel_stack.py`,
`intake2.py`, `intake_vec2.py` (imports the AMGD STEPs), `funnel.py` (`FUN_R_*`), `cover.py`, `transfer2*.py`,
`turret.py`, `turret_f.py`, `shooter.py` (`jobs`, `customs`, `place_jobs`, `fastener_items_g`), `shooter_g4.py` (gate,
Limelight), `hubtray.py` (`HT_*`), `web.py` (truss webbing), `paint.py`, `vendor_import.py`, `geom_check.py`, `checkc.py`,
`asm_check.py`, `shot_sim.py` + `shot_table.json`. Unused: `intake_vec.py`.

---

## 4. Sub-assemblies: what each is, key numbers, decisions

### 10_Chassis (decisions #9, #16-#25, #57)

Two parallel-plate drive pods per Brogan Pratt, **not** goBILDA rails (the early rail design was superseded by #9).
Inside and outside 3.175 mm 6061 plates (`10-PodPlate-In/-Out`, split F/R to fit 256 mm with offset seams so the opposite
plate splices each seam) on goBILDA 1501 standoffs (`POD_GAP` 60). Pod outer faces at X about ±214. Cross-bracing: bent
5052 U's `10-BellyPlate` (Z 14.8-40), `10-RearBrace` (Y -212, Z 58-98), `10-FrontBrace` (Z 100-135 with a centre ball relief
and `10-FrontSplice`), deck halves `10-DeckPlate-Half` (one file used twice, mirror-symmetric features only) at deck top
Z 223.175, splice plates 6061, four 1120-0004-0120 U-channel uprights (X ±100..148, two front, two rear) with
1201-0043-0002 quad blocks. Battery in printed `10-BatteryCradle` (plain tray 225 × 46 inside, strap slots for goBILDA
1209 cinch strap, fits both team packs 3100-0012-0020 and 14-0014). **Wheel guards #57:** one flat 3 mm vertical wall per
wheel (printed PETG-CF, 4 files), 3.5 mm off the wheel, bolted to the pod plates. Printed parts take hits so a plate isn't
damaged. Every sheet part is webbed with a triangular truss (#22).
Key numbers: wheelbase 240, wheel Ø104, wheel centre X about ±188.8, belly top Z 18.

### 20_Drivetrain (#24)

4 × YJ 312 (5203-2402-0019) **vertical** against each inside plate on a 1113-0001-0048 L-channel, output through a 2320
clamping miter pair (mounting distance 20) onto a cross-shaft (2106-4008-0800) in 1611 flanged bearings, 24T pulley, HTD5
belts (front 68T 3412-0009-0340, rear 55T 3412-0009-0275). Vertical motors keep the middle clear for balls (lane X ±97.5
empty floor to deck). Wheel axles 2106-4008-0720. Fallback miter 2317 (2320 was sold out 2026-11-15).

### 25_Odometry (#27)

goBILDA 3110-0001-0002 4-bar pods on `25-PodBracket` (bent 5052 L); forward pod wheel at (80, -55.9), strafe pod at
(-91.4, -30.5); Pinpoint 3110-0002-0001 on the belly at (-45, -90).

### 30_Intake (#28, #34, #35, #37, #58-#61)

- Roller **2106-4008-4320** (432 mm REX) at Y 180.5, Z 92, in 1611 bearings in `30-SidePlate` (X ±214..217, Z 30-120,
  solid, 6061) and `30-IntakePlate/-L` (inboard of each pod inside plate, X ±144..148, motor towers; intake YJ 1150 at
  (150, 195.2) right, transfer YJ 1150 at (-150, 195.2) left), belted 24T pulleys with 68T belt.
- **3 Gecko 72 (3613-0014-0072) at X 0, ±64.25** (hubs 1309-0016-4008) and **4 vectoring wheels** `30-VectorWheel-R/-L` at
  X ±122.4 and ±186.1: remix of AMGD's "Vectored Intake Wheels for FRC" (Printables, **CC BY 4.0, credit AMGD**), 2 printed
  halves + 8 printed rollers + 2 × M4, scaled ×1.175 to Ø62 × 36, mirrored for the left, printed 1/2"-hex→REX sleeve. They
  reach 10 mm into a ball (Geckos 15). Every gap between wheels ≤ 53.97 mm so a ball is always touched.
- **Funnels** `30-Funnel-R/-L` (printed, curved face 45° at the mouth, 5 mm shell). **Asymmetry #61 (team 21229 idea):** the
  right face ends at `FUN_R_YA` **164** and the left at `FUN_Y0` **128**, so balls from opposite sides don't reach the 84 mm
  channel mouth together and wedge. Unverified on a real robot; fallbacks: `FUN_R_YA` 150-156 or a guide lip.
- Front cover `80-FrontCover-R/-L` (printed PETG, split at X 0, "BEYOND PI" engraved, nectar bar at Z 74.5, face Y
  220.75-224.75, Z 114-150) joined by `80-CoverSplice`; front-top plates `10-FrontTop-Half/-L` + splice cover motors and
  belts (#39).
- Extents: X ±223, Y 1..225. Front edge sits Y 224-225; whole robot about 447 mm of the 457.2 limit.

### 40_Transfer (#29, #38)

`40-InclineFrame` (24° incline, R 90 blend into a vertical wall at Y -99 under the turret bore), channel walls
`40-ChannelWall-F/-R` + `40-WallSplice` (6061 sheet, bearings, inner faces X ±42), 3 `40-WallBracket`, printed
`40-ChimneyFront`. Three tubing shafts: S1 (128, 123), S2 (55, 156), S3 (-3.14, 178.93), tubing hubs `40-TubingHub`
(3/8" surgical tubing fingers, 27 mm and 41 mm, modelled as silicone). One YJ 1150 → 16T:24T 43T belt → drive shaft D
(83.5, 166.7) → 49T to S1, 59T to S3, S3 → 49T to S2. Swept coverage: a centred ball is pushed from the roller to Z about
212 with no gap. Also the S3 throw gives about 1.2 m/s into the shooter lead-in; there is no separate feed stage (#48).

### 50_Turret (#30, #40-#44, #49)

goBILDA 3208-0004-0001 gear-driven turret (modelled as `-TurretOnly`), ring bolted to the deck, `TURRET_ORIGIN_Z` 243.575.
Drive: ServoBlock 3202-0001-2501 hanging under the deck + Dual Mode servo 2000-0025-0003 at azimuth -60°, mirror 240° for
the **second 64T driving the REV Through Bore encoder** (printed `50-EncoderPlug` fills the deck hole, `50-EncoderSleeve`
1/2"-hex adapter, `50-GearSpacer`). `50-TurretPlate` Ø217 × 8 mm printed PETG-CF, webbed (75 pockets, -17 %), carries the
shooter, rotates ±170° (hard stop post `50-StopPost`). Pinion tips pass 3.0 mm from a pad edge (set by goBILDA geometry).
Sweep -170..170: tab meets the post at exactly ±170, rim 3.32 mm elsewhere.

### Shooter, hood, gate, Limelight (inside 50_Turret; #45-#56)

- **Flywheel** shaft 2106-4008-1680 at turret-local (y 68.5, Z 296.2) in 1611 bearings in `55-SidePlate-R/-L` (6 mm PETG-CF,
  inner faces X ±56). 2 × Hogback 72 mm 50A (3626-0014-0072, hard wheel on purpose so the ball takes the squeeze) at X
  ±13.75, plus 2 × steel flywheels 3628-0032-0082, 1309 hubs. **One** YJ 6000 (5203-2402-0001) on the left plate at (y -110,
  Z 334.2), 24T:24T on a **97T belt 3412-0009-0485** (centre distance 182.5, face holes slotted ±1.5 for tension). Slower
  spin-up accepted to free a motor (#53). Plates stand on 4 ring-gear screws and 3 printed `55-Tie`.
- **Hood:** 6 `56-HoodRoller` (Ø19 = PETG-CF core + 1 mm TPU, 2 × 1611 each) on R 112 around the flywheel axis; hood pivots on
  the rearmost roller's shaft (2106-4008-1440), arms `56-HoodArm-R/-L`; opens 0..8.5° (negative = open); Dual Mode servo 2 +
  1906 hub + 2302 48T pinion → printed `56-HoodSector` 3:1; hard stops are two bosses on the right plate. Squeeze 4.5 mm
  at every roller (tune on the rig). Launch angle range chosen by `shot_sim` (#45): hood 40/60.
- **Gate (#54, redesign pending #64):** printed PETG-CF slider (4 mm) caps the ball column at Z 262-266 so the top ball is
  held below the flywheel grip (centre ≤ 226.5); servo 3 + 1906 hub + printed crank (r 27) = scotch yoke, 54 mm stroke
  (open: 10.5 mm clear of balls) through a window in `55-SidePlate-R`; `55-GateMount`. **Problem:** nothing really holds the
  slider and it falls under gravity when retracted.
- **Limelight 3A** (official STEP) on `55-LimelightMount` across the top of the shooter, 50° pitch (sees 29-71° above
  horizontal, so HIVE tags stay in view up close), 4 × 2802-0004-0008 into its M4 threads, top Z 446.3.
- **Motion in 50_Turret** (drive with right-click → Drive Joints or a Motion Study; leave at 0 for checks): `TurretPlate`
  revolute ±170°; `ShPivShaft` (hood) -8.5..0°; `ShGateHub` 0..180° linked (`GateLink`) to `ShGateSlider` 0..54 mm.

### 70_Electronics (#27, #36, #51, #52, #62, #63)

- Battery in the `10-BatteryCradle` at the rear.
- **Expansion Hub REV-31-1153** upright at the rear (box X -111..32, Y -184..-154.5, Z 68..171, ports up) on printed
  `02_Printed/70-HubTray-EH` (PETG-CF, 3 M3 × 20 into integral 10 mm bosses + a left ear bolted to the rear-left 1120
  channel with 4 × 2802-0004-0016 + nylocks). The 20 mm margin to moving parts is **not met** (shaft 3.5-4.5 mm, servo 4.5-6;
  accepted by the user in #62/#63). Tray is not FEA-checked; add a second support on the rear brace if it flexes.
- **Control Hub REV-31-1595** space reserved upright right of the transfer (X 64-93.6, Y -19..124, Z 76-179, ports up),
  grounded, no mount yet.
- **Cables:** Limelight USB-C → 10 mm corridor outside the left belt → turret exit (-88, -110) → fixed **cable ring**
  r 128-158, Z 231.2-251 (keep-outs `KO-CableRing`, `KO-LimelightCable`, in `05_KeepOut`) → anchor (81.2, 38) → Ø16 deck hole
  → right-angle USB-A on the Control Hub USB 3.0 port. Only the RS485 link between the hubs is long (about 300 mm).
- Main power switch REV-31-1387 and Blinkin / Servo Hub placements from the spec (switch on the deck at the rear right,
  27.5 × 10.6 mm cutout, finger hole through the top cover) are **not built yet**.

### Not built yet

`60_FlowerRamp` (parts: `60-Arm-L/-R`, `60-BarHalf` ×2, `60-Splice`, `60-StopBlock` ×2, 1/2" tube 432 mm, Axon MAX+, GT2 belt; swing
reach ≤ 602 mm, `RAMP_STOW_DEG` -153, arm radius 157.5, bar 370 × 40 × 8 with a 15° knife edge, dims in
`mini_flower_wedge.scad`); `80_Shell` (rear, top cover, rear door, signs); phase K final checks.

---

## 5. Decision log, condensed (full text in the spec, section 0A; #46-#66 are the latest)

| # | Date | Decision |
|---|---|---|
| 1-8 | 11-14/15 | Early goBILDA rail chassis choices (rail 312, uprights 144, belly plate width, belted rear motors, pillow blocks). **All superseded by #9.** |
| 9 | 11-15 | Switch to Brogan Pratt parallel-plate pods: 3.175 mm 6061 plates, 1611 flanged bearings, YJ 312 1:1 HTD5 belts. |
| 10-15 | 11-15 | Pod gap 60 via 1501-0006-0600 standoffs; REX spacer / shim stack order; button-head 2802-0004-0008 where height is tight; moving clearances ≥ 3 mm. |
| 14 | 11-15 | Belts modelled from catalog dims (goBILDA publishes no STEPs). |
| 16-21 | 11-15 | Bent 5052 belly and braces (6061-T6 cracks at tight bends), bolt-row positions, checkerboard upright bolts, fastener-direction rule between pod plates. |
| 22 | 11-15 | Every sheet part webbed with a triangular truss (user). |
| 23 | 11-15 | **Every made part ≤ 256 mm**, so plates and braces split and are spliced (user). |
| 24 | 11-15 | **Vertical drive motors** with miter gears, to keep the ball lane clear. |
| 25, 57 | 11-15 / 18 | Wheel guards: first curved printed, then **flat walls** (too complex before). |
| 26 | 11-15 | Ground every sub-occurrence of imported vendor parts. |
| 27 | 11-15 | Odometry pods, Pinpoint and battery re-placed to real sizes. |
| 28, 34 | 11-15/16 | Intake: full-width roller Ø on a 432 mm shaft, side plates, funnels, 7 Geckos spaced ≤ 53.97 mm. |
| 29, 38 | 11-15/16 | Transfer: first two shafts, then **solid back plate + 3 tubing shafts on one motor** (user). |
| 30 | 11-15 | Turret drive servo and encoder at 45° to clear drive motors. |
| 32 | 11-16 | Front brace relief and splice; deeper wall drop. |
| 35, 37 | 11-16 | Front cover with "BEYOND PI" and nectar bar. |
| 36 | 11-16 | Battery cradle accepts both team packs with a strap. |
| 39 | 11-17 | Side skins removed; front-top plate covers motors and belts. |
| 40, 41 | 11-17 | Turret drive = ServoBlock + goBILDA servo; encoder = second 64T + REV Through Bore. |
| 42-44 | 11-17 | Turret plate Ø217 × 8, fasteners, checks passed (0 overlaps). |
| 45 | 11-17 | Hood range 40-60° from the shot simulation. |
| 46, 53 | 11-17 | Flywheel layout; **single YJ 6000 + 97T belt** (supersedes the two-motor 107T belt). |
| 47, 56 | 11-17 | Hood = 6 passive rollers; squeeze lowered from 6 to **4.5 mm**. |
| 48, 54 | 11-17 | No separate feed stage; gate added (supersedes #50's "no gate"). |
| 49 | 11-17 | Phase G fasteners and checks: 0 real overlaps in 14 301 pairs. |
| 50, 51 | 11-17 | Limelight on its mount; USB cable routed through a fixed cable ring. |
| 52, 62 | 11-17 / 18 | Control Hub reserved right of the transfer; **Expansion Hub at the rear**. |
| 55 | 11-17 | Hogback 72 mm 50A traction wheels (non-compliant on purpose). |
| 58-60 | 11-18 | Vectoring wheels: print-in-place (#58) → **AMGD remix scaled ×1.175 at X ±186.1** (#59) → second pair at ±122.4 (#60). |
| 61 | 11-18 | **Right funnel face ends at Y 164, left at 128** (anti-clog asymmetry). |
| 63 | 11-18 | Printed Expansion Hub tray on the rear-left 1120 channel. |
| 64 | 11-19 | **Pending:** gate redesign onto a servo-held arm. |
| 65 | 11-19 | **Pending:** work order = gate, rest of phase H, phase I, J, K. |
| 66 | 11-19 | **Pending:** print-vs-CNC review table of every part, approved by the user before any remodelling. |

---

## 6. Checks completed (all on 2026-11-17/18 unless noted)

- Drivetrain checkpoint C (2026-11-15): 0 interferences (4 corners, 12 wheel positions, all fasteners, 4 motor units, 4
  guards); 413/413 parts jointed; envelope 432.4 × 364.1 × 225.4 mm; drivetrain + chassis 6.91 kg, CG (0, -16.2, 42.3).
- Shooter (126 parts) vs `50_Turret`: 0 real overlaps in 14 301 pairs. Hood at 0 / 4 / 8.5°: 0 overlaps, contact only at the
  two hard stops.
- Gate 0-180° every 30°: 0 overlaps; moving gaps ≥ 3 mm except the sliding fits.
- Turret at any angle: clear of the stop post and inside r 161.25.
- Cable ring and Control Hub vs the whole robot: 0 hits.
- Wheel guards: 0 overlaps, ≥ 3 mm to wheels and intake wheels. Vectoring wheels: 0 overlaps (belt 3.3, funnel 10.3, cover
  9.9 mm). Funnel R vs whole robot: channel wall 2.25, pod plate 3.17, incline 4.7, guard 6.1 mm.
- Model size read on 2026-11-21: X ±223, Y about -222 to 225, Z 444.7 (all inside 449.5 / 457.2).

## 7. Open items

1. **Gate redesign (first, #64):** replace the free slider with a gate arm on a servo spline (held by the servo in both
   positions), propose 2-3 options with numbers first (swing arc, ≥ 10 mm open clearance like #54, servo choice and mount,
   hard stops), user OK, build in small calls, re-run gate checks, save, log as #67+. Remove old slider, `GateLink` /
   `ShGateSlider` motion, the side-plate window and the crank.
2. **Print-vs-CNC review (#66):** table of part, current process, recommended, reason, effort to switch. Criteria:
   stiffness / flex (turret plate carries the shooter and rotates ±170°), precision of bearing and hole fits, strength /
   creep / heat near motors and flywheel, weight, ≤ 256 mm size, part and joint count, cost and lead time and re-spin
   speed, shape (flat or bent plate = CNC; ribbed, curved or hollow = print), material (PETG-CF vs 6061 / 5052). Do not
   change parts until the user approves.
3. **Phase H remaining:** Control Hub tray, cable-ring tray (≤ 256 mm segments, overhangs the deck at the rear), deck-hole
   grommet, shooter motor and servo leads to the turret exit, battery and switch wiring, Expansion Hub tray flex check.
4. **Phase I flower ramp, then J shell, then K final checks** (start-cube sweep, reach ≤ 602 over the ramp swing, print fit,
   exact parts, parameter test of `BALL_D`, `GECKO_D`, `WHEEL_X`, `HOOD_SQUEEZE`, ball path, NECTAR blocked,
   battery lock test, power switch reach).
5. **Pending change request (from this chat):** the user said they switched the **chassis sides to goBILDA U-channel** and
   wants the intake to adapt (same funnel and vectoring-wheel asymmetry, same entry into the transfer, stay inside
   18 in). The saved model on 2026-11-21 did **not** show this (chassis sides were still pod plates, the only 1120 channel
   was the four uprights). Re-inspect the model after the user saves it, then refit the intake side plates, funnels and
   vectoring wheels to the new side width and re-run clearance, overlap and 457.2 mm checks.
6. **Minor:**
   - Web the shooter side plates (about 155 cm³ each, solid) and lighten `55-LimelightMount` (92 cm³).
   - Hood sector teeth are box-approximated; make true involute MOD 0.8 teeth before printing.
   - Not modelled: wheel-to-hub screws (Gecko, Hogback, steel flywheels), the 2 × M4 through each vectoring wheel's halves.
   - Hood torque goes through printed hex holes on the pivot shaft (add 1309 hubs if they wear); hood stop faces are plain PETG.
   - Encoder shaft retention (collar optional); intake-plate bolts at Y 132 not modelled.
   - CNC export (DXF plus cut list with bend lines for 5052 parts) when the team asks.
   - Unused files, ask before deleting: `10-BatteryShim`, `10-BatterySpacer`, `10-SideSkin-*`, `30-VectorHub-*`,
     `50-EncoderBracket`, old `40-ChannelWall`, `3412-0009-0535`, `2106-4008-1200`, `SH_M2_*` variables, `intake_vec.py`.
   - The goBILDA Dual Mode turret and hood servos are untested under load; leave room for an Axon MAX+ swap.
7. **Intake anti-clog (#61):** test two balls on the real robot.

## 8. Known differences between old docs and the real model

- The spec's section 9 motor table (two flywheel motors, 8 motors) is outdated: the build uses **7 motors** (one flywheel motor).
- Spec section 5 positions for chassis, intake, transfer and shooter are superseded by the decision log; trust the log and the
  Fusion model, not the old placement tables.
- The Fusion model is the source of truth; `HANDOFF.md` wins over `memory.md`, and the decision log wins over the spec body.
