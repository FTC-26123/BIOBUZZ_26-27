# Drivetrain handoff (2026-11-15, fourth chat): drivetrain DONE through Checkpoint C

> **Superseded:** start from `docs/cad/HANDOFF.md` (2026-11-16). This file is the drivetrain history only.

**Next chat:** read this file, then `docs/cad/memory.md`, then the decision log in `docs/cad/CAD-BUILD-SPEC.md` §0A (#1–#25).
The drivetrain (pods, motors, belts, chassis plates, braces, deck, wheel guards, every fastener) is built, checked and
saved. Next work is the next mechanism in spec §12 (odometry pods C4, then intake), not more drivetrain.

## Hard rules (never break)

1. Robot **starts inside 18 × 18 × 18 in** (working limit `ENV_START` 449.5 mm). Later expansion: 24 in forward, 29 in up.
2. Brogan Pratt parallel-plate pods (#9). **goBILDA hardware only**, official vendor CAD (belts = approved exception #14).
3. **Every made part ≤ 256 × 256 × 256 mm** (`PART_MAX`, #23), its own file in `02_Printed/` or `03_Sheet/`, driven by `00_Variables`.
4. **A split part joins with goBILDA screws through a real joint** (lap, splice plate, tab, standoff pair). goBILDA M4
   `2802-0004-00LL` button heads + `2812-0004-0007` nylocks, or goBILDA tapped holes; holes `M4_CLEAR_D` 4.3.
5. **Webbed plates (#22)**, solid rings at every hole / bearing / mount footprint (`web.py`).
6. Zero interference: static ≥ 0.5 mm, moving ≥ `MOVE_CLEAR` 3 mm (bearing-race exemption #21, now also covering the
   2106 e-clip against its bearing's own plate).
7. Motor / servo count 8 + 8 (R503) and game rules are untouchable.
8. **Nothing floats**: every part is held by a joint and physically touches what it mounts to (`checkc.support_chunk`).

## What changed this chat

- **U1 (#24) motors vertical:** YJ 312 standing on a goBILDA `1113-0001-0048` L-channel bolted to each inside plate,
  `2320-4008-0024` clamping miter pair (1:1) onto a cross-shaft (`2106-4008-0800`) in flanged bearings in both pod plates,
  24T pulley in the belt plane. Front belt 68T `3412-0009-0340` (modelled, #14), rear 55T. Ball lane X ±97.5 is empty from
  the floor to the deck. Front upright moved to Y 33.4, deck front edge 57.4. Wheel axles → `2106-4008-0720` flipped
  (the e-clip that ships on every 2106 shaft was inside the outside bearing on all 4 old axles).
- **Step 2:** `10_Chassis` rebuilt from v17 in batches (old 108 fasteners, 10 standoffs, 8 whole plates deleted;
  8 split pod plates, 16 standoffs, 13 split/splice parts, 160 fasteners placed).
- **U2 (#25) wheel guards:** `02_Printed/10-WheelGuard-FR/-FL/-RR/-RL` (PETG-CF), ears on both plates.
- **Floating sub-parts fixed:** goBILDA STEP imports had free (un-grounded) sub-occurrences (YJ encoder cap, hub clamp
  screws, gear straps, pulley rings, shaft e-clips, wheel rollers). In a referencing assembly Fusion drew them at the
  origin, under the floor. Every such vendor file now has its sub-occurrences grounded (`isGroundToParent`,
  `isGrounded`): 1309, 2106-0720/-0800, 2320, 3414, 3625 ×2, 5203 (all v2). Do this for every new vendor import.

## State in Fusion (hub "FTC 26123 BeyondPi" → project FTC → `26123-BIOBUZZ-Robot`)

| File | Version | State |
|---|---|---|
| `00_Variables` | v23 | All variables through #25 (`MOTOR_*`, `MITER_MD`, `LCH_OFF`, `GEAR_GAP`, `BELT_*_F`, `STO_Z_M`, `GUARD_*`, check variables) |
| `03_Sheet/10-PodPlate-In-F/-In-R` | v2 | Cross-shaft bearing + 4 L-channel bolt holes per motor |
| `03_Sheet/10-PodPlate-Out-F/-Out-R` | v3 | Cross-shaft bearing + 2 guard bolt holes per wheel |
| `03_Sheet/10-BellyPlate-L/-R` | v3 | YJ notches removed, bottom standoff holes at the new seam |
| `03_Sheet/10-DeckPlate-Half` | v2 | Front edge at the moved front upright |
| `02_Printed/10-WheelGuard-FR/FL/RR/RL` | v2 / v2 / v3 / v3 | #25 |
| `10_Chassis` | v41 | Rebuilt: 225 occurrences, all jointed |
| `20_Drivetrain` | v32 | 4 wheel stacks, 4 motor units, 4 belts, 16 hub + 56 motor / L-channel fasteners |
| `99_Robot_Top` | v9 | Holds both (joint glyphs and sheet-part seam planes hidden for screenshots) |
| Superseded (leave, don't use) | — | `10-PodPlate-In/-Out`, `10-BellyPlate`, `10-RearBrace`, `10-FrontBrace`, `10-DeckPlate` |

## Scripts (`docs/cad/tools/`)

Load with `exec(open(p).read(), g)`. **Name clash:** `brace.py` and `pod_plate.py` both define `_pt`; never load both
into one namespace (pod plates: `fusion_helpers, web, pod_plate`; belly/deck/braces: `fusion_helpers, web, brace, halves`).
New: `drive_u1.py` (`motor_unit(parts=...)`, `seat_search` / `apply_seat` for REX clocking + miter mesh, `belt_u1`,
`fastener_list`), `guard.py` (`build_guard`, `place_guards`, `fastener_list`), `checkc.py` (cached world bodies in
`sys.modules['_bb_cache']` across MCP calls; `corner`, `wheel`, `fastener_chunk`, `support_chunk`, `mass_cg`; call
`reset()` / clear the cache after any model change), `chassis_fasteners_batch.py`.

## Checkpoint C (passed, details in memory.md)

Full numbers in memory.md (fourth-chat status). Interference 0 everywhere (4 corners, 12 wheel positions, 124 right-half + centre fasteners, 4 motor units, 4 guards).
Nothing floats (413 / 413). Envelope 432.4 × 364.1 × 225.4 mm. Every made part ≤ 249.2 mm.

## Open items for later steps

- Shell (#80) not modelled: the rear guards sit 1.5 mm inside the shell's rear-corner arc, the front guards reach Y 149.9
  where spec §5 puts the intake guide walls (Y ≥ 143.5 for |X| > 181.6): move the guide walls ≥ 6.5 mm forward when the
  intake is built.
- Turret servo / Through Bore (spec §5 50_Turret) hang under the deck near (±83, −15.5); the motor cans now occupy
  X ≥ 97.5, Y −101 … +8, Z 138–208. Mesh those pinions at ≥ 45° from the X axis.
- 2320 miter gear showed "Sold Out" on gobilda.com (2026-11-15). Fallback: 2317 (MOD 0.8, 24T, same 20 mm mounting distance).
- Vendor parts imported as steel: `checkc.mass_cg` uses per-SKU densities + catalog masses instead of editing vendor files.

## Fusion lessons (read before scripting)

- Saving: MCP `document save` on the **active** document. A document that is open only as a reference (child) "saves"
  without uploading: open the file top-level with the MCP `document open` + fileId, edit there, save. Confirm
  `latestVersionNumber` went up in a later call before closing.
- `um.evaluateExpression(e, 'mm')` returns **cm**: multiply by 10.
- Insert every fastener / moved vendor part with `addByInsert(file, M)`, set `transform2 = M`, then an as-built joint.
  Setting `transform2` on an occurrence whose joint you just deleted does not hold (it snaps to identity).
- `place(..., clock=)` rotates about the part's ez only. To turn a shaft group about its own axis use `apply_seat`.
- Nested vendor bodies report stale coordinates in proxies (`boundingBox`) and `analyzeInterference`: use
  `geom_check.world_bodies` / `checkc.wb`.
- Calls must finish in < 60 s; a timed-out call keeps running and queues the next ones. Deletes in `10_Chassis` cost
  ~1–2 s each: ≤ 16 per call. A 99_Robot_Top reference refresh after vendor-file updates can take minutes.
