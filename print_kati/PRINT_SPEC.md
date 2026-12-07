# KATI (PeraBots, Design 4 "Pocket"): 3D print job

One complete robot is 23 printed parts, one of each file. Every part is already **oriented for printing**: the flat
face is on the bed and the part is turned for the least support. **Do not re-orient or "auto-orient" the parts.**

| Folder | What |
|---|---|
| `plates/plate_1.3mf`, `plates/plate_2.3mf` | The 23 parts packed on two 220 x 220 mm plates (fits most printers). Open in OrcaSlicer, Bambu Studio, PrusaSlicer or Cura. `plate_N.png` = top view. |
| `plates/all_parts_oriented.3mf` | All 23 parts, oriented, not arranged (arrange them on your own bed size) |
| `stl/KATI_NN_*.stl` | The same parts one by one, oriented |
| `parts.json` | Per part: size, bed contact area, remaining support area |
| `KATI_assembled_reference.3mf` | Reference only, do not print from it: the 23 printed parts where they sit in the assembled robot |

## Material and settings (any printer with a 0.4 mm nozzle)

| Setting | Value | Why |
|---|---|---|
| Material | **PETG** (PLA+ acceptable) | Arm, gears and motor mounts take load and heat from motors |
| Nozzle / layer height | 0.4 mm / **0.20 mm** (0.16 mm for plate 2 if time allows: gears, jaws) | |
| Walls | **4** | Screws self-tap into 2.5-2.6 mm pilot holes: walls must reach the thread |
| Top / bottom layers | 5 / 4 | |
| Infill | **40 % gyroid** (50 % for 08 pedestal, 11 wrist, 14-15 gears if set per part) | |
| Supports | **Tree, auto, threshold 38 deg** | Most parts need none (table below) |
| Brim | **5 mm** on 18/19 jaws, 08 pedestal, 22 camera case (tall, small footprint); 13 pinion | |
| XY hole / contour compensation | **0** (off) | Clearances are already designed in: motor cradles +0.25 mm, pilots for self-tapping M3 |
| Elephant-foot compensation | 0.1-0.15 mm | Keeps the bottom edges of the cradles and base slots to size |
| Scale | **100 %** | All units are millimetres |

## Parts and supports

| # | Part | Size (mm) | Support needed |
|---|---|---|---|
| 01 | base | 111 x 96 x 32 | yes (inside the vertical bay, ~17 cm2) |
| 02 | electronics deck | 103 x 90 x 12 | no (tiny) |
| 03 | electronics spine | 85 x 12 x 42 | no (tiny) |
| 04 | top cover (roof down) | 69 x 90 x 73 | yes (~8 cm2, side tab holes and inside shelf) |
| 05, 06 | motor cradle L, R | 32 x 18 x 13 | no (tiny) |
| 07 | caster mount | 21 x 37 x 10 | no (tiny) |
| 08 | arm pedestal | 26 x 41 x 53 | yes, small (~1 cm2) |
| 09, 10 | boom lower (servo), boom upper | 38 x 9 x 15 | no |
| 11 | wrist | 47 x 70 x 24 | yes (~5 cm2) |
| 12 | hand top bridge | 27 x 30 x 6 | no (tiny) |
| 13 | hand pinion 12T | 14 x 14 x 7 | no |
| 14, 15 | hand gear L, R 20T | 41 x 22 x 5 | no |
| 16, 17 | hand idler link L, R | 34 x 8 x 3 | no |
| 18, 19 | jaw L, R | 34 x 14 x 52 | no (tiny); brim |
| 20 | camera pan base | 22 x 35 x 19 | no |
| 21 | camera pan-tilt yoke | 66 x 36 x 39 | yes (~2.5 cm2) |
| 22 | camera case | 23 x 32 x 52 | yes, small (~2 cm2); brim |
| 23 | camera cover | 34 x 48 x 6 | no |

"tiny" = a few small overhangs (hole tops, chamfers) under 0.7 cm2 that print fine as bridges; auto supports may still
add a few small trees there, which is fine.

## Estimate

About **220 cm3 of solid part**; at 4 walls and 40 % infill roughly **190-220 g of PETG** including supports (one 1 kg
spool is plenty, with spare for reprints). Expect about 8-11 h for plate 1 and 6-8 h for plate 2 on a typical
bed-slinger at standard speeds (faster on a Bambu/Klipper printer).

## After printing

- Remove supports from 01 base, 04 top cover, 11 wrist, 21 yoke, 22 camera case; clean the holes with a 2.5 mm drill
  by hand if a pilot hole is closed.
- 05/06 motor cradles: the N20 motor should slide in by hand. If tight, sand lightly; do not force.
- Hardware: M3 only (see `tools/circuit/shopping.html`); servo tabs, horns and the hand pinion use the screws that come
  in each servo's bag.

Generated 8 Dec 2026 from `cad/chassis_optimized` (make_option4_compact.py and the shared camera / hand parts); the
orientation search tried 24 axis-aligned and the natural resting poses of each part and kept the one with the least
support area (weighted by height), with at least 25 mm2 on the bed.
