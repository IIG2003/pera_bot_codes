# Stress-Tested & Topology-Optimized Chassis (`chassis_optimized/`)

> **One build only.** The robot is the topology-optimized chassis + the Optimus geared 4-bar gripper + the
> dot-board electronics layout. The Normal / Optimized-claw variants and electronics layouts A / B were removed
> (they remain in git history). Printable STLs: `chassis_optimized/*.stl` + `chassis_optimized/optimus_gripper/*.stl`
> (regenerate: `python chassis_optimized/make_optimized.py`). Viewer: `python chassis_optimized/make_viewer_tabs.py`
> (writes both `robot_assembly.html` files). Collision check: `uv run chassis/check_collisions.py --fasteners`.

## Optimus Hand: fasteners and travel

Reworked after two reference arms: the RC Servo Robot Arm (printables 217054, CC BY-NC 4.0) for captive nuts,
and the Vector Concept robot arm claw (public domain) for clamped pivot stacks.

| Joint | Bolt (cut from the kit's M3×20) | Nut |
|---|---|---|
| Lift link → side ear ×4 | M3×12 from outside | nyloc, captive in a hex pocket in the ear's 4 mm inner pad |
| Master gear pivot ×2 | M3×14 up from under the base (head in a 1.2 mm counterbore) | plain nut, captive in the top bridge |
| Idler pivot ×2 | M3×16 down from the top bridge | plain nut, captive in the base underside |
| Jaw outer pivot ×2 | M3×12 down through the drive arm | nyloc, slides into a side slot in the jaw |
| Jaw inner pivot ×2 | M3×14 down through the idler link | nyloc, captive in a pocket under the idler boss |

Hex pockets are 5.8 mm across flats (nut 5.5 + 0.3). The gear pivots clamp a fixed boss stack and the gears turn
between the bosses, so they take plain nuts; joints that turn on the bolt keep nylocs.

Travel is 10..60 deg (jaw gap 21.6..57.6 mm). The base plate is notched along the jaw sweep (0.4 mm clear).
The pinion meshes at 106 deg round master L with its tooth phase solved (zero overlap at every angle); at the old
97 deg the master's crank arm ran through the pinion past ~52 deg. A wider opening needs the pinion further back,
which puts the grip servo into the camera with the arm down. The pinion screw has an access hole under the base.
`check_collisions.py --fasteners` reports 0 collisions and exempts no gear pair.

## Lift drive (one MG90S on the left lower link)

Only the left lower lift link is driven; the other three links are free hinges, which can only push along
their own length. So the right half of the hand's weight has to cross the Optimus base plate to the left
ear. `run_lift_drive_fea.py` (worst case: right ear carries nothing, hand + 50 g block, 3 g bump):

| Base plate | Right-ear droop at 3 g | Hand tilt | FoS |
|---|---:|---:|---:|
| 7.5 x 3 mm rear beam only | 7.8 mm | 3.6 deg | 3.0 |
| + 14 mm deep T-beam web, ear to ear, 14 mm ds_f window (current) | 2.2 mm (about 0.7 mm at rest) | 1.05 deg | 6.4 |

The web sits at x = -1.5..1.6, behind the block (pickup check still clear). With the hand lowered it is 0.8 mm in
front of the ds_f chip, so it has a 14 mm window in the middle for the laser (mid-span the deck plate carries
the load). The top edge of the ds_f cone still grazes the underside of the hand plate 35 mm out when lowered
(it always did): bench-test that ds_f reads the block, not the plate.

Servo torque (links horizontal, worst point): hand + 50 g block needs about 71 N.mm, about 3x below the
MG90S stall torque (216 N.mm); a 150 g block needs 138 N.mm (1.6x), which lifts but runs the servo hot.

The MG90S output spline, its single-arm horn (white) and the screws are modelled: the centre screw goes
through the link's 5.5 mm access hole into the spline, and 2 small bag screws go through the horn arm into
the link's 1.5 mm pilot holes (fit them before pushing the horn onto the spline). Viewer colours: MG90S
black, SG90 blue.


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
