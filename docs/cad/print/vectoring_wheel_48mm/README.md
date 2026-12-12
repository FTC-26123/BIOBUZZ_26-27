# 48 mm vectoring (mecanum) intake wheel — PLA print set

Remix of "8mm Rex FTC Vectored Intake Wheels" by D Bro (Printables, CC BY 4.0 — credit D Bro, and Mathijs for the
original "FTC Vectored Intake Wheels"). Scaled ×0.8746 to **Ø48.0 mm × 25.1 mm wide** to match the goBILDA
48 mm Gecko Wheel (3613-4008-0048). The Gecko is 16 mm wide; this wheel stays wider so the 45° rollers keep their
shape. The bore fits the 8 mm REX shaft: a hex **7.40 mm across flats**, opened from the shaft's nominal 7.00 for PLA
(a 7.20 test hub did not fit on our P1S).

| File | Per wheel | Notes |
|---|---|---|
| `30-VecWheel48-Half-L.stl` | 2 (left-hand wheel) | both halves are the same part; turn the second one 180° |
| `30-VecWheel48-Half-R.stl` | 2 (right-hand wheel) | mirror of Half-L |
| `30-VecWheel48-Roller.stl` | 8 | Ø9.6 × 22.7 mm, Ø4.0 bore, runs on Ø3.3 printed pins |
| 2802-0004-0020 M4 × 20 SHCS | 2 | head sits in the round counterbore |
| M4 nylock nut (2812-0004-0007) | 2 | press into the hex pocket of the other half |

STEP files for each part and the assembled wheels (`-Assembly-L/-R.step`) are next to the STLs.


## Assembly
1. Press an M4 nylock into the hex pocket of each half.
2. Put 8 rollers on one half's pins.
3. Close with the second half turned 180°, so each screw head meets a nut on the other side.
4. Two M4 × 20 screws. The tip sits 0.2 mm past the nut top and 0.8 mm below the outer face.

## Printing (PLA)
- Print each half **flat outer face down**. The pins lean at 45°, so no supports are needed.
- Print the rollers standing on end.
- 4 walls, 20–30 % gyroid, 0.2 mm layers. Use 100 % infill or 6 walls on the halves if the pins break.
- Fits: rollers have 0.35 mm gap to the halves and 0.35 mm radial clearance on the pins. The M4 holes are plain 4.0 mm (unthreaded),
  the counterbore is 8.0 mm and the nut pocket is 7.25 mm across flats.
- The REX hex is 7.40 mm across flats (0.2 mm per side over the shaft). Print the halves at 0.2 mm, 4 walls, with no XY hole compensation.

## Rebuild
`docs/cad/tools/build_vecwheel48.py <source_dir> <out_dir>` (needs CadQuery). Source STEPs are in
`docs/cad/third_party/dbro_8mm_rex_vectored_wheel/`. Only the source L half and roller are used. The source R file
and assembly were exported about 7 % oversize and their screw holes don't line up.
