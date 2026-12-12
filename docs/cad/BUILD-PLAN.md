# Robot CAD: plan to finish (after the drivetrain, 2026-11-15)

Follows `CAD-BUILD-SPEC.md` §12 (build order), §10 (final checks), §14 (tests), §0A/0B/0D (rules) and the user rules in
`DRIVETRAIN-HANDOFF.md`. Steps A–C3 are done (pods replaced the rail design, #9–#26). What is left: **C4–C5, then D → K**.

## Rules every step follows

- One mechanism at a time, in small Fusion calls (< 60 s, ≤ 16 deletes / 20 inserts per call), save and confirm the version
  went up before closing anything.
- Every made part: own file in `02_Printed/` or `03_Sheet/`, ≤ 256 mm (printed parts ≤ 250, §10.8), driven by `00_Variables`,
  webbed if it is a plate, split parts joined with goBILDA M4 through a real joint.
- Purchased parts: official vendor STEP for the exact SKU, imported once into `01_Vendor/`, **sub-parts grounded right
  after import** (#26). goBILDA hardware only.
- After each step: interference of the new module + its neighbours (`checkc.corner`-style, cached world bodies),
  `checkc.support_chunk` (nothing floats), part sizes, one or two lines of status.
- At each ■ checkpoint: short report (built / checks / changed values / decisions). Per §0A the team approves spec changes;
  the delegated authority given for the drivetrain should be re-confirmed for D–K (otherwise changes are asked, not applied).
- Log every decision in §0A, update `00_Variables`, `memory.md`, the handoff file.

## Phase C (finish): odometry + battery — ■ C5

| Step | Work | Check |
|---|---|---|
| C4a | Import P11 Pinpoint (have), P12 4-Bar pods 3110-0001-000x (confirm SKU on gobilda.com) | Ground sub-parts |
| C4b | Mount pods through the belly windows (forward pod (91.4, −55.9), strafe pod (−91.4, −30.5)); pod brackets as goBILDA parts or a `03_Sheet` bracket bolted to the belly | Pod wheels touch Z 0 with their spring preload; clear the L-channels (X ≥ 99.65) and belts |
| C4c | Pinpoint on the belly top at (−91.4, −22.9); record both pod offsets for the code | Offsets written to memory.md + TeamCode constants list |
| C4d | Battery: import REV-31-1302, model `02_Printed/10-BatteryCradle` (3 walls, 4 × M4 to the belly), lift-out path through the rear | Battery clears the rear brace (Z 58–98) on the way out; ≥ 1 mm cradle gap |
| C5 | §10 checks 1 and 4 on chassis + drive + odometry + battery | ■ Report |

## Phase D: intake (30) — ■ D4

Known conflicts to solve first (spec §5 was written for the old rail chassis):
- The front guards reach Y 149.9 at |X| 151–211: guide walls must start ≥ 6.5 mm further forward (§11).
- Outer vectoring slots (X ±147…173, Y 136.7–208.7, Z 56–128) sit in front of the pods: check against the front guards
  and the front plate ends (Y 140).
- **Intake motor at (Y 121.9, Z 121.9) passes through the front brace web (Y 120–123, Z 85–131).** Move it (above the
  brace, Z ≥ 160, or ahead of it) and re-route its chain; propose as #27.

| Step | Work | Check |
|---|---|---|
| D1 | Import P4 YJ 1150 (5203-2402-0005), P7 Gecko 3613-0014-0072, P21 color sensor; roller shaft (Y 172.7, Z 91.4) in bearings | Shaft supported at both ends by real bearings in metal (not the shell) |
| D2 | `30-VectorHub-LH` (+ mirror RH), 9 Gecko + 4 vectoring, `SLOT_PITCH` from the Gecko STEP | Slot centres per §5; clear of guards ≥ 3 mm moving |
| D3 | Intake motor + #25 chain + sprockets at the new position | Chain clears wheels, guards, brace |
| D4 | Temporary front-wall footprint (curl + guide curve) + Ø71 sphere from the corner | Sphere reaches a vectoring wheel; NECTAR Ø91 blocked under the tube ■ Report |

## Phase E: transfer (40) — ■ E4

- Same motor-position conflict as the intake motor (spec puts both at (Y 121.9, Z 121.9)): place the transfer motor
  clear of the front brace and the drive motors (cans at X ≥ 97.5, Y −101…+8, Z 138–208).
- E1 incline frame + polycarbonate walls (X ±44.5, inner 84) · E2 `40-TubingHub` once, patterned · E3 chimney ribs/walls
  lined up with the deck bore (0, −63.5) · E4 transfer motor, belts, chain, gate sensor.
- Check: Ø71 sphere passes intake → incline → chimney → bore, touching only roller, tubing, grip mat ■ Report.

## Phase F: turret (50) — ■ F3

- Import P8 3208-0004-0001, P9 (have type), P20, P23; set `TURRET_ORIGIN_Z` from the real STEP.
- Turret servo 64T gear and Through Bore pinion mesh **≥ 45° from the X axis** (now (±83.1, −15.5) hits the motor cans).
- `50-TurretPlate`, `50-StopPost`, `50-StopDog`; rotation limited ±170°.
- Check: interference every 10° from −170° to +170° (configurations or rotated copies like `checkc.wheel`) ■ Report.

## Phase G: shooter + hood (55, 56) — ■ G4

- Before modelling: run the §14.2 shot simulation (script in `tools/`) to fix hood range and flywheel rpm.
- G1 side plates + motor mount (each ≤ 250, split if needed) · G2 flywheel shaft, contact wheels, steel flywheels P13,
  2 flywheel motors P5, belts · G3 hood shell + sector, roller ×7, pinion bracket, hood servo · G4 gate + servo, Limelight 3A.
- Checks: swing keeps the robot ≤ 449.5 at every turret angle; hood 45/55/75° clean; 6 mm squeeze; gate covers the bore ■.

## Phase H: electronics (70) — ■ H3

- Hub frame + `03_Sheet/70-HubTray` bolted to the rear uprights + belly. **Verify the hubs at Y −205.7, Z 81–185 against
  the rear brace web (Y −212…−208.8, Z 58–98)**; move up/forward if they touch.
- Hubs on standoffs (M3 per vendor holes), clips, cable combs, battery, switch pocket (162.6, −188.0), Blinkin, Servo Hub.
- Checks: ports ≥ 15 mm clear, switch reachable through the cover hole, ≥ 20 mm from moving parts ■.

## Phase I: flower ramp (60) — ■ I2

- Tube + bearings in metal, `60-Arm`, `60-BarHalf` (from `mini_flower_wedge.scad`), splice, stop blocks, Axon + GT2 belt;
  stowed/deployed positions.
- Checks: reach ≤ 602 at every 10° of the swing; clear of the front guards and intake ■.

## Phase J: shell (80) — ■ J3

- Front walls L/R (curl + guide wall, moved forward per D), rear walls, lower rear, hinges, latches, top cover, rear door,
  sign plates; every piece ≤ 250, every seam over metal, goBILDA M4 joints.
- Checks: wheels ≥ 3 mm to the shell (§10.9); rear guards stay inside the rear-corner arc; door clears hub ports 15 mm ■.

## Phase K: final — ■ K1

- All §10 checks 1–16 in `99_Robot_Top`, plus §14.1 tests: mass/CG (≤ 90 mm high, within 25 mm of centre), tip-over
  ≥ 45°, FEA on the listed printed parts, hex-key access on every screw, print fit of every `02_Printed` file.
- §14.3: update `tools/auton/sim-calibration.json` (size, 312 rpm on 104 mm, shot table) and run the path checks.
- Final report with the full §0A decision log; list the §14.4 test prints to make first.

## Tooling to add as we go

- `ballpath.py`: Ø`BALL_D` / Ø`NECTAR_D` sphere stepped along a path, min gap to every part (D4, E4, K).
- `sweep.py`: rotated-copy interference for turret (every 10°), hood (45/55/75°), gate, ramp (every 10°), reusing the
  `checkc` cache.
- `shot_sim.py` (§14.2) and a mass/CG + tip-over report extending `checkc.mass_cg` with real materials.
