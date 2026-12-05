# Mechanical FEA Validation & Topology Optimization Report

> Generated via 3D 8-node hexahedral (H8) anisotropic linear-elastic FEA (`fea_engine.py`).
> All optimized STLs live in `chassis_optimized/`; original `chassis/*.stl` files are untouched.

## Phase 2 — Anisotropic FDM Material Properties
- **Material:** FDM PLA (Ender-6, 0.2 mm layers, 3 walls, 25-30% infill)
- **Moduli:** `E_xy = 2600 MPa` (in-plane), `E_z = 2100 MPa` (build direction), `G_xz = 820 MPa`, `nu_xy = 0.35`
- **Failure limits:** `sigma_y,xy = 38 MPa` (yield), `sigma_UTS,xy = 45 MPa` (Rankine brittle), `sigma_z,layer = 20 MPa` (interlayer tension)
- **Dynamic shock factor:** `3g` (`29.43 m/s²`), target `FoS >= 2.5`

## Phase 4–7 — Structural FEA: Original vs. Topology Optimized

| Part | Mass Orig → Opt (0.55 fill) | Δ Mass | Orig vM / σ₁ / σ_z (MPa) | Opt vM / σ₁ / σ_z (MPa) | Disp Orig → Opt (mm) | FoS Orig → Opt | Verdict |
|---|---:|---:|---|---|---:|---:|---|
| `claw_finger_left` | 6.8 → 5.6 g | -18.3% | 5.59 / 8.21 / 4.63 | 6.08 / 8.27 / 4.53 | 0.475 → 0.846 | 4.3 → 4.4 | Acceptable under stated assumptions |
| `claw_carriage` | 14.0 → 10.5 g | -25.2% | 0.63 / 0.62 / 0.15 | 0.63 / 0.62 / 0.15 | 0.081 → 0.093 | 60.0 → 60.3 | Acceptable under stated assumptions |
| `lift_mast_right` | 3.9 → 3.4 g | -14.8% | 1.28 / 1.31 / 0.81 | 1.34 / 1.41 / 0.90 | 0.023 → 0.033 | 24.7 → 22.2 | Acceptable under stated assumptions |
| `lift_mast_left` | 3.2 → 2.9 g | -9.9% | 0.85 / 1.03 / 0.27 | 1.17 / 1.06 / 0.37 | 0.024 → 0.031 | 43.8 → 32.6 | Acceptable under stated assumptions |
| `lift_link` | 1.0 → 0.9 g | -12.1% | 3.84 / 3.57 / 1.11 | 4.21 / 3.74 / 1.16 | 0.613 → 0.682 | 9.9 → 9.0 | Acceptable under stated assumptions |
| `electronics_deck_A` | 29.9 → 20.3 g | -32.2% | 1.03 / 1.46 / 0.43 | 1.38 / 1.90 / 0.54 | 0.079 → 0.146 | 30.9 → 23.7 | Acceptable under stated assumptions |
| `electronics_deck_B` | 29.8 → 23.5 g | -21.3% | 1.23 / 1.75 / 0.53 | 1.62 / 2.24 / 0.64 | 0.087 → 0.159 | 25.7 → 20.1 | Acceptable under stated assumptions |
| `base_A` | 38.5 → 35.6 g | -7.7% | 0.26 / 0.26 / 0.09 | 0.28 / 0.27 / 0.09 | 0.011 → 0.011 | 145.2 → 135.7 | Acceptable under stated assumptions |
| `base_B` | 38.6 → 31.2 g | -19.3% | 0.35 / 0.33 / 0.10 | 0.41 / 0.39 / 0.11 | 0.013 → 0.014 | 107.9 → 93.8 | Acceptable under stated assumptions |
| `camera_pivot` | 1.4 → 1.3 g | -6.3% | 0.23 / 0.12 / 0.06 | 0.35 / 0.22 / 0.08 | 0.002 → 0.003 | 167.8 → 108.1 | Acceptable under stated assumptions |
| `motor_cradle` | 3.3 → 3.3 g | +0.0% | 0.19 / 0.10 / 0.03 | 0.19 / 0.10 / 0.03 | 0.001 → 0.001 | 205.2 → 205.2 | Acceptable under stated assumptions |

## Phase 5 — Mesh Convergence (`claw_finger_left`)

| Mesh | Elements | Nodes | Max von Mises (MPa) | Max Disp (mm) | FoS |
|---|---:|---:|---:|---:|---:|
| Coarse (2.2 mm) | 1142 | 1980 | 7.13 | 0.788 | 4.3 |
| Medium (1.6 mm) | 3246 | 4864 | 7.78 | 0.628 | 3.3 |
| Fine   (1.2 mm) | 6976 | 9657 | 7.76 | 0.579 | 3.0 |

## Euler Buckling Check (`lift_link`, `L = 68.6 mm`, `P = 10.0 N`)
- **Original:** `I_min = 15.75 mm⁴`, `P_cr = 85.9 N` (**FoS = 8.6**)
- **Optimized:** `I_min = 11.41 mm⁴`, `P_cr = 62.2 N` (**FoS = 6.2**)

## Full-Robot Mass, Center of Gravity & Collision Verification
- **Collision check (Layouts A & B + all 107 fasteners, threshold 0.05 mm³):** Layout A = `0`, Layout B = `0`
- **Layout A:** Total `479.4 g → 459.3 g` (`-20.1 g`), Printed `126.1 g → 106.0 g` (`-15.9%`), CoG `x: +6.62 → +6.33 mm`, Caster load `11.8 → 13.7 g`, Max payload before forward tip `10.0 → 11.6 g`
- **Layout B:** Total `479.4 g → 458.1 g` (`-21.3 g`), Printed `126.1 g → 104.8 g` (`-16.9%`), CoG `x: +3.97 → +3.58 mm`, Caster load `34.5 → 36.2 g`, Max payload before forward tip `29.3 → 30.7 g`

![FEA Stress Heatmaps](fea_report.png)
