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
| `lift_mast_right` | 3.9 → 3.4 g | -14.8% | 1.28 / 1.31 / 0.81 | 1.34 / 1.41 / 0.90 | 0.023 → 0.033 | 24.7 → 22.2 | Acceptable under stated assumptions |
| `lift_mast_left` | 3.2 → 2.9 g | -9.9% | 0.85 / 1.03 / 0.27 | 1.17 / 1.06 / 0.37 | 0.024 → 0.031 | 43.8 → 32.6 | Acceptable under stated assumptions |
| `lift_link` | 1.0 → 0.9 g | -12.1% | 3.84 / 3.57 / 1.11 | 4.21 / 3.74 / 1.16 | 0.613 → 0.682 | 9.9 → 9.0 | Acceptable under stated assumptions |
| `electronics_deck_C` | 34.1 → 23.5 g | -31.1% | 0.93 / 1.23 / 0.66 | 1.14 / 1.44 / 0.81 | 0.054 → 0.087 | 30.2 → 24.7 | Acceptable under stated assumptions |
| `base_C` | 37.6 → 34.3 g | -8.9% | 0.52 / 0.62 / 0.19 | 0.52 / 0.63 / 0.19 | 0.029 → 0.030 | 72.3 → 72.0 | Acceptable under stated assumptions |
| `camera_pivot` | 1.4 → 1.3 g | -6.3% | 0.23 / 0.12 / 0.06 | 0.35 / 0.22 / 0.08 | 0.002 → 0.003 | 167.8 → 108.1 | Acceptable under stated assumptions |
| `motor_cradle` | 3.1 → 3.1 g | +0.0% | 0.19 / 0.09 / 0.03 | 0.19 / 0.09 / 0.03 | 0.001 → 0.001 | 203.8 → 203.8 | Acceptable under stated assumptions |

## Phase 5 — Mesh Convergence (`lift_mast_right`)

| Mesh | Elements | Nodes | Max von Mises (MPa) | Max Disp (mm) | FoS |
|---|---:|---:|---:|---:|---:|
| Coarse (2.6 mm) | 262 | 654 | 0.79 | 0.021 | 48.2 |
| Medium (2.0 mm) | 457 | 1058 | 1.34 | 0.033 | 22.2 |
| Fine   (1.5 mm) | 1561 | 2709 | 0.76 | 0.016 | 49.2 |

## Euler Buckling Check (`lift_link`, `L = 68.6 mm`, `P = 10.0 N`)
- **Original:** `I_min = 15.75 mm⁴`, `P_cr = 85.9 N` (**FoS = 8.6**)
- **Optimized:** `I_min = 11.41 mm⁴`, `P_cr = 62.2 N` (**FoS = 6.2**)

## Full-Robot Mass, Center of Gravity & Collision Verification
- **Collision check (one build, every fastener, threshold 0.05 mm³):** `0` collisions
- **with cover:** total `640.4 g`, printed `168.0 g`, CoG `x = +3.33 mm`, caster load `48.2 g`, max payload before forward tip `41.9 g`
- **without cover:** total `584.7 g`, printed `116.4 g`, CoG `x = +6.01 mm`, caster load `18.8 g`, max payload before forward tip `17.8 g`

![FEA Stress Heatmaps](fea_report.png)
