# KATI — Custom PCB Carrier & DIY UV/CNC PCB Machine

This folder holds the **KiCad 10** carrier PCB project for **KATI** (**Team Data_LABS · UOC PD · PeraBots 2026**) plus three interactive Three.js 3D CAD viewers for the PCB stackup, the `15 × 18 cm` UV exposure box, and the 2-in-1 OpenBuilds `2020` V-Slot UV + PCB Auto-Driller.

---

## 1. Project Files & 3D Viewers

| File | Purpose | Command |
|---|---|---|
| `perabots-carrier.kicad_pro` | KiCad 10 PCB project (`DevEBox STM32H743VIT6` + custom `ESP32_CAM_AI_Thinker` symbol/footprint) | Open in KiCad 10 |
| `view_pcb_3d.py` | 3D viewer of the compact `76 × 78 mm` double-sided pressed PCB | `python3 view_pcb_3d.py --port 8890` |
| `view_uv_box_3d.py` | 3D viewer of the standalone `15 × 18 cm` UV PCB exposure box | `python3 view_uv_box_3d.py --port 8891` |
| `view_cnc_uv_drill_3d.py` | 3D viewer of the Single-`2020` OpenBuilds V-Slot UV + PCB Auto-Driller (uses real STLs from `racklift5`) | `python3 view_cnc_uv_drill_3d.py --port 8892` |

---

## 2. Joint & Plate Recommendations (Why Each Part Was Chosen)

* **Base Corners & Gantry Upright Bases → Triangular `20`-Series Corner Angle Brackets (`Rs. 130`, Duino.lk):**
  The wide `20 × 20 mm` gusset triangle resists twisting/racking when the X-gantry moves or the Z-drill plunges.
* **Tight Clearance / Inside 90° Joints → `20`-Series Inside Hidden L-Type Internal Connectors (`Rs. 412 / 10 pcs`, AliExpress):**
  Slides completely inside the T-slot (`26 × 25 × 9.5 mm`, `M5 × 6` grub screws) with zero protrusion so V-wheels get maximum travel right up to the corners. *(Insert into T-slots before closing the final bar!)*
* **Rear 3D UV Cage Corners → `2020` 3-Way End Corner Connectors (`Rs. 290`, Duino.lk):**
  Cleanly locks 3 perpendicular `2020` rails at the 4 rear UV-station corners.
* **Carriage Plates → Universal V-Slot Gantry Plate `20–80 mm` (`127 × 88 × 3.0 mm`, `6063-T5`, `Rs. 412`, AliExpress):**
  Pre-drilled for `2020` (`G = 39.70 mm`), `2040` (`F = 59.70 mm`), `2060` (`E = 79.70 mm`), `2080` (`D = 99.70 mm`), `7.10 mm` eccentric spacer holes (`M`), and `5.10 mm` M5 holes (`P`). Great for Y-bed, X-carriage, and Z-carriage!

---

## 3. Lean Modular Single-`2020` V-Slot Cut List (~2.2 m Total → Buy just 3 × 1 m `2020` Bars!)

Zero wasted rear cage — one compact **`340 × 280 × 235 mm`** frame with a **4-thumbscrew Quick-Swap Z-Carriage** (`1. PCB Drill` / `2. UV Cure`) and **2 × OpenBuilds Gantry Plates** under the Y-bed:

| Piece | Length | Qty | Location |
|---|---:|---:|---|
| Base Left / Right Side Rails | `280 mm` | 2 | Base frame |
| Base Front / Rear Crossbars | `300 mm` | 2 | Base frame |
| Y-Axis Bed Guide Rails | `240 mm` | 2 | Dual Y rails under moving PCB bed |
| Gantry Upright Columns | `215 mm` | 2 | Left & right vertical X-gantry pillars |
| X-Axis Gantry Bridge | `300 mm` | 1 | Horizontal X bridge |
| Z-Axis Vertical Slide | `150 mm` | 1 | Vertical Z-axis (4-thumbscrew quick-swap head) |

---

## 4. Saved Shopping List & Product Links

### A. Frame, Brackets & Plates (Duino.lk & AliExpress)
| Item | Spec / Variant | Qty | Unit Price (LKR) | Shop / Link |
|---|---|---:|---:|---|
| **2020 V-Slot Aluminum Extrusion (1 m)** *(or 2040 Rs. 4,390)* | `20 × 20 mm`, 1000 mm | 4 | ~2,400 | [Duino.lk (2040 ref)](https://www.duino.lk/product/v-slot-2040-aluminum-extrusion/) |
| **Corner Angle Bracket Connector (20 series)** | `20 × 20 mm` cast aluminum 90° | 8–12 | 130.00 | [Duino.lk](https://www.duino.lk/product/corner-angle-bracket-connector/) |
| **3-Way End Corner Bracket Connector (2020)** | `2020` Silver/Black, M4 grub screws | 4 | 290.00 | [Duino.lk](https://www.duino.lk/product/3-way-end-corner-bracket-connector/) *(AliExpress 4-pack: Rs. 1,947.64)* |
| **Inside Hidden L-Type Internal Connector (20-M5)** | `26 × 25 × 9.5 mm`, `M5 × 6` set screws | 10-pack | 412.22 / lot | AliExpress (`20-M5 Silver`, 10 pcs) |
| **Universal V-Slot Gantry Plate (`20–80 mm` / `20 mm`)** | `6063-T5` Black (2× Y-bed + 1× X + 1× Z) | 4 | 412.22 | AliExpress (`20-80mm` / `20mm`) |
| **M5 20-Series Hammer Drop-In T-Nut** | `M5`, 20 series | 40–50 | 32.00 | [Duino.lk](https://www.duino.lk/product/m5-20-series-slot-t-nut-connector/) |
| **M5 × 8 mm / 10 mm Hex Socket Bolts** | `M5` (matches T-nuts — skip M4!) | 40–50 | ~15.00 | Duino.lk / local hardware |
| **Delrin V-Wheels + Eccentric Spacers (6 mm)** | `24 mm` OD, 625ZZ bearing (8 Y + 4 X + 4 Z) | 16 wheels + 8 ecc. | — | Duino.lk / AliExpress |

### B. Motion & Drill Head
| Item | Spec | Qty | Notes |
|---|---|---:|---|
| **NEMA 17 Stepper Motor** | `17HS4401` (40 mm, 1.7A, 0.45 N·m) | 3 | X, Y, Z axes (open-loop is plenty for PCB drilling) |
| **Stepper Drivers** | `TMC2209` or `DRV8825` | 3 | 1/16 microstepping |
| **300mm T8 Lead Screw Set (`CNC4759`)** | `8 mm` T8 (Pitch `2 mm`, Lead `8 mm`) + Flanged Copper Nut + `5→8 mm` Helical Coupler + `2 × KP08` Pillow Bearing Blocks (`Rs. 2,950` each @ Duino.lk) | 3 sets | Cut 1 set to `150 mm` for Z-axis! |
| **Spindle + Chuck + Bits** | `775` DC motor + `42 mm` clamp + `ER11` collet + `0.8 / 1.0 mm` carbide bits | 1 set | Always use `ER11` collet (brass grub chucks snap carbide bits) |

### C. UV Exposure Lamp (`15 × 18 cm` Dotboard) & ESP32-CAM Tools (Tronic.lk)
| Item | Code / Spec | Qty | Unit Price (LKR) | Shop / Link |
|---|---|---:|---:|---|
| **UV LED 390–395 nm 3 mm Purple** | `LE0051` (3.0V, THT) | 48 | 20.00 | Tronic.lk (`Rs. 960` for 48) |
| **Dotboard (Perfboard)** | `15 × 18 cm` (`2.54 mm` pitch) | 1 | ~580.00 | Local shop (`6 × 8` grid @ 8-hole / `20.32 mm` spacing) |
| **150 Ω Resistors (1/4 W)** | 16 strings × (3 LEDs + `150 Ω`) on 12V (~320 mA) | 16 | ~5.00 | Any shop |
| **Blue UV Dry Film Photoresist + OHP Film + Washing Soda (`Na2CO3`)** | Negative UV film | 1 roll | — | Local shop / Daraz |
| **ESP32-CAM Adapter Board** | `MD0699` (USB-to-Serial + 5V reg + IO0 button) | 1 | 450.00 | [Tronic.lk](https://tronic.lk/product/esp32-cam-adapter-board) |
