# Stress-Tested & Topology-Optimized Chassis (`chassis_optimized/`)

> **One build only.** The robot is the topology-optimized chassis + the Optimus geared 4-bar gripper + the
> dot-board electronics layout. The Normal / Optimized-claw variants and electronics layouts A / B were removed
> (they remain in git history). Printable STLs: `chassis_optimized/*.stl` + `chassis_optimized/optimus_gripper/*.stl`
> (regenerate: `python chassis_optimized/make_optimized.py`). Viewer: `python chassis_optimized/make_viewer_tabs.py`
> (writes both `robot_assembly.html` files). Collision check: `uv run chassis/check_collisions.py --fasteners`.


This directory contains the **FEA-validated, topology-optimized** printed parts and interactive **two-tab 3D viewer** (`robot_assembly.html`), built without modifying any STL files in `chassis/`.

## Interactive Two-Tab 3D Viewer
Open **`robot_assembly.html`** in any browser:
- **`Normal` tab:** displays the baseline validated parts from `chassis/`.
- **`Topology Optimized` tab:** displays the stress-tested, topology-optimized parts from `chassis_optimized/` with live FEA stress, displacement, Factor of Safety, and mass/CoG comparison metrics.

## Scripts & Workflow
Run from the repo root (requires `uv` with Python 3.12, or Python with `manifold3d`, `numpy`, `scipy`, `matplotlib`):

```bash
# 1. Export all optimized STLs, run 3D anisotropic FEA (Original vs Optimized),
#    mesh convergence, Euler buckling, collision check, and mass/CoG comparison:
uv run --python 3.12 chassis_optimized/run_fea_validation.py

# 2. Rebuild the two-tab interactive viewer:
uv run --python 3.12 chassis_optimized/make_viewer_tabs.py
```

## Engineering Methodology (7 Phases)
1. **Geometry inspection:** Manifold integrity (`NoError`), mounting bosses, thin walls, and load interfaces verified before any material removal.
2. **Anisotropic FDM PLA properties:** Conservative Ender-6 PLA (`0.2 mm` layers, 3 walls, 25–30% infill): `E_xy = 2600 MPa`, `E_z = 2100 MPa`, `G_xz = 820 MPa`, `sigma_y,xy = 38 MPa`, `sigma_UTS,xy = 45 MPa`, `sigma_z,layer = 20 MPa` (weak build-direction interlayer adhesion evaluated along each part's actual print-bed orientation).
3. **Physics-based load cases:** Real component masses converted via `F = m · g` (`g = 9.81 m/s²`) with a **`3g` dynamic shock factor**, `5.0 N` lateral finger clamping load, and claw cantilever bending couples.
4. **3D H8 Finite Element Analysis (`fea_engine.py`):** Exact 8-node hexahedral brick elements with `2×2×2` Gauss-Legendre integration, transversely isotropic elasticity, and equilibrium verification (`||ΣF + ΣR|| < 1e-9 N`).
5. **Structural evaluation & mesh convergence:** Reports max von Mises stress, max principal stress (`σ₁`, Rankine brittle criterion), max interlayer tension (`σ_z,print`), max displacement, equivalent strain, and Factor of Safety (`FoS`), plus coarse/medium/fine mesh convergence.
6. **Engineering classification:** Small, thin, or safety-critical parts (`motor_cradle`, `caster`, `lift_spacer`, `camera_pocket`, `camera_cover`, `camera_tower`) are FEA-validated and **intentionally preserved solid**. High-mass webs (`electronics_deck_A/B`, `base_A/B`, `claw_carriage`, `claw_finger_left/right`, `lift_mast_left/right`, `lift_link`, `lift_link_servo`, `camera_pivot`) are topology-optimized using rounded Warren-truss and 45° self-supporting diamond cutouts (zero print supports).
7. **Re-validation:** Every optimized STL is re-analyzed under the exact same FEA load cases, checked for Euler buckling (`lift_link`), verified for **0 collisions** (Layouts A & B + all 107 fasteners), and compared for mass & Center of Gravity in `FEA_VALIDATION_REPORT.md` and `fea_report.png`.
