#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
#     "scipy",
#     "matplotlib",
# ]
# ///
"""Complete 7-Phase Mechanical Engineering Validation & Topology Optimization Report.

Performs:
  Phase 1: Geometry integrity inspection
  Phase 2: Anisotropic FDM PLA material assignment (with print-bed Z orientation)
  Phase 3: Physics-based load cases (F = m*g with 3g dynamic shock + servo/grip loads)
  Phase 4-5: 3D H8 FEA on ORIGINAL parts + mesh convergence study
  Phase 6: Engineering classification & optimization selection
  Phase 7: Re-FEA on TOPOLOGY-OPTIMIZED parts, Euler buckling check, collision
           check, mass/CoG comparison, stress heatmap figure, and Markdown report.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent
CHASSIS_DIR = OUT.parent / 'chassis'
for p in (str(OUT), str(CHASSIS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import analyze_mass as am
import check_collisions as cc
import fea_engine as fe
import make_camera as cam
import make_chassis as ch
import make_claw as claw
import make_optimized as opt

MAT = fe.FDMMaterial()
G_ACC = 9.81
SHOCK = 3.0       # 3g dynamic bump / drop / acceleration factor


def define_cases():
    """Return list of FEA benchmark definitions for (Original, Optimized) pairs."""
    # Helper: circular region around (x, y)
    def near_xy(x0, y0, r):
        return lambda c: ((c[:, 0] - x0) ** 2 + (c[:, 1] - y0) ** 2) <= r ** 2

    def near_xz(x0, z0, r):
        return lambda c: ((c[:, 0] - x0) ** 2 + (c[:, 2] - z0) ** 2) <= r ** 2

    def any_mask(fns):
        def _f(c):
            m = np.zeros(len(c), dtype=bool)
            for fn in fns:
                m |= fn(c)
            return m
        return _f

    cases = []

    # 1. Claw Finger Left (prints flat: bed Z = finger Z -> print_z_axis=2)
    #    Fixed at horn root (x<=16, z>=10); Load: 5.0 N lateral clamping + 1.5 N vertical 3g payload at hook tip (x>=50)
    cases.append(dict(
        key='claw_finger_left',
        orig=claw.make_finger(1),
        opt=opt.make_finger_opt(1),
        voxel=(1.8, 1.5, 1.8),
        print_z_axis=2,
        load_case='5.0 N lateral tip grip + 1.5 N vertical (3g payload) bending/shear',
        fixed_fn=lambda c: (c[:, 0] <= 16.5) & (c[:, 2] >= 10.0),
        loads=[(lambda c: (c[:, 0] >= 51.0) & (c[:, 1] <= -4.0), np.array([0.0, 5.0, -1.5]))],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 2. Claw Carriage (prints upside down on servo plates: bed Z = -Z -> print_z_axis=2)
    #    Fixed at 4 parallelogram pivot bores (C_OFF=(30.5, 18.5) & (30.5, 30.5) on |y|>=57)
    #    Load: 3g downward on both SG90 servos + fingers + 50g piece (~3.0 N total) + 3.0 N outward reaction on servo plates
    cx, cz0 = claw.C_OFF
    cz1 = cz0 + claw.LINK_H
    cases.append(dict(
        key='claw_carriage',
        orig=claw.make_carriage(),
        opt=opt.make_carriage_opt(),
        voxel=(2.4, 3.0, 2.4),
        print_z_axis=2,
        load_case='3g claw+50g payload (-3.0 N Z) + finger clamping reaction on servo plates',
        fixed_fn=lambda c: (np.abs(c[:, 1]) >= 57.5) & (near_xz(cx, cz0, 5.0)(c) | near_xz(cx, cz1, 5.0)(c)),
        loads=[
            (lambda c: (c[:, 2] >= 32.5) & (c[:, 1] > 10.0), np.array([0.0, 1.5, -1.5])),
            (lambda c: (c[:, 2] >= 32.5) & (c[:, 1] < -10.0), np.array([0.0, -1.5, -1.5])),
        ],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 3. Lift Mast Right (prints flat on mast plate: bed Z = Y -> print_z_axis=1)
    #    Fixed at 2 M3 flange bolt bosses (25,-42.5) & (41,-46.0) at z<=64.5
    #    Load: cantilever claw bending couple (+8.0 N tension upper pivot z=100, -8.0 N comp lower pivot z=88, -2.5 N shear)
    cases.append(dict(
        key='lift_mast_right',
        orig=claw.make_mast(-1),
        opt=opt.make_mast_opt(-1),
        voxel=(2.0, 2.0, 2.0),
        print_z_axis=1,
        load_case='Claw 3g cantilever couple (+8 N upper / -8 N lower pivot) + -2.5 N shear',
        fixed_fn=lambda c: (c[:, 2] <= 64.5) & (near_xy(25.0, -42.5, 6.0)(c) | near_xy(41.0, -46.0, 6.0)(c)),
        loads=[
            (lambda c: (c[:, 1] <= -50.5) & near_xz(claw.PIV_X, claw.PIV_Z + claw.LINK_H, 5.0)(c), np.array([8.0, 0.0, -1.25])),
            (lambda c: (c[:, 1] <= -50.5) & near_xz(claw.PIV_X, claw.PIV_Z, 5.0)(c), np.array([-8.0, 0.0, -1.25])),
        ],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 4. Lift Mast Left (prints flat on mast plate: bed Z = -Y -> print_z_axis=1)
    cases.append(dict(
        key='lift_mast_left',
        orig=claw.make_mast(1),
        opt=opt.make_mast_opt(1),
        voxel=(2.0, 2.0, 2.0),
        print_z_axis=1,
        load_case='Claw 3g cantilever couple + MG90S stall torque reaction on servo mount',
        fixed_fn=lambda c: (c[:, 2] <= 64.5) & (near_xy(25.0, 42.5, 6.0)(c) | near_xy(41.0, 46.0, 6.0)(c)),
        loads=[
            (lambda c: (c[:, 1] >= 50.5) & near_xz(claw.PIV_X, claw.PIV_Z + claw.LINK_H, 5.0)(c), np.array([8.0, 0.0, -1.25])),
            (lambda c: (c[:, 1] >= 50.5) & (c[:, 0] >= 22.0) & (c[:, 0] <= 46.0) & (c[:, 2] >= 80.0) & (c[:, 2] <= 96.0),
             np.array([-8.0, 0.0, -1.25])),
        ],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 5. Lift Link (prints flat on side face: bed Z = Y -> print_z_axis=1)
    #    Fixed at mast pivot (x<=4); Load: 10.0 N axial compression + 1.5 N transverse bending at carriage pivot (x>=64)
    cases.append(dict(
        key='lift_link',
        orig=claw.make_link(False),
        opt=opt.make_link_opt(False),
        voxel=(2.2, 1.0, 1.4),
        print_z_axis=1,
        load_case='10.0 N axial compression + 1.5 N transverse bending (3g peak)',
        fixed_fn=lambda c: c[:, 0] <= 4.0,
        loads=[(lambda c: c[:, 0] >= claw.LINK_L - 4.0, np.array([-10.0, 0.0, -1.5]))],
        gravity=None,
    ))

    # 6. Electronics Deck A (prints flat: bed Z = Z -> print_z_axis=2)
    #    Fixed at 4 deck-to-base lugs (-48,+-59) & (+14,+-59) + base wall rim contact
    #    Load: 3g gravity + STM32 (-0.55 N) + camera (-1.4 N) + claw masts (-4.0 N)
    lug_masks = [near_xy(lx, s * ch.LUG_Y, 6.0) for lx in ch.LUG_X for s in (1, -1)]
    cases.append(dict(
        key='electronics_deck_A',
        orig=ch.make_deck2('A'),
        opt=opt.make_deck2_opt('A'),
        voxel=(3.6, 3.6, 1.5),
        print_z_axis=2,
        load_case='3g self-weight + STM32 (-0.55 N) + camera (-1.4 N) + claw masts (-4.0 N)',
        fixed_fn=any_mask(lug_masks),
        loads=[
            (lambda c: (c[:, 0] >= -58) & (c[:, 0] <= -18) & (np.abs(c[:, 1]) <= 34), np.array([0.0, 0.0, -0.55])),
            (lambda c: (c[:, 0] >= 16) & (c[:, 0] <= 43) & (np.abs(c[:, 1]) <= 36), np.array([0.0, 0.0, -1.40])),
            (lambda c: (c[:, 0] >= 17) & (c[:, 0] <= 44) & (np.abs(c[:, 1]) >= 38) & (np.abs(c[:, 1]) <= 54), np.array([0.0, 0.0, -4.00])),
        ],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 7. Electronics Deck B (heavier deck: 105 g battery on deck -> -3.1 N at 3g!)
    cases.append(dict(
        key='electronics_deck_B',
        orig=ch.make_deck2('B'),
        opt=opt.make_deck2_opt('B'),
        voxel=(3.6, 3.6, 1.5),
        print_z_axis=2,
        load_case='3g self-weight + 2x18650 battery (-3.1 N) + STM32 + camera + claw masts (-4.0 N)',
        fixed_fn=any_mask(lug_masks),
        loads=[
            (lambda c: (c[:, 0] >= -65) & (c[:, 0] <= 12) & (np.abs(c[:, 1]) <= 22), np.array([0.0, 0.0, -3.10])),
            (lambda c: (c[:, 0] >= -55) & (c[:, 0] <= 13) & (c[:, 1] >= 28) & (c[:, 1] <= 68), np.array([0.0, 0.0, -0.55])),
            (lambda c: (c[:, 0] >= 16) & (c[:, 0] <= 43) & (np.abs(c[:, 1]) <= 36), np.array([0.0, 0.0, -1.40])),
            (lambda c: (c[:, 0] >= 17) & (c[:, 0] <= 44) & (np.abs(c[:, 1]) >= 38) & (np.abs(c[:, 1]) <= 54), np.array([0.0, 0.0, -4.00])),
        ],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 8. Base A (prints deck-down: bed Z = -Z -> print_z_axis=2)
    #    Fixed at 4 motor cradle holes + 2 rear caster holes (at floor bottom z<=26.5)
    #    Load: 3g deck weight (-10.0 N on top lugs/walls) + 3g floor battery (-3.1 N) + line sensor bump (-1.0 N)
    base_supports = ([near_xy(x, y, 6.0) for x, y in ch.CRADLE_HOLES]
                     + [near_xy(x, y, 6.0) for x, y in ch.CASTER_HOLES])
    cases.append(dict(
        key='base_A',
        orig=ch.make_base('A'),
        opt=opt.make_base_opt('A'),
        voxel=(4.2, 4.2, 3.0),
        print_z_axis=2,
        load_case='3g deck load (-10.0 N on top rim) + floor battery (-3.1 N) + crossbar (-1.0 N)',
        fixed_fn=lambda c: (c[:, 2] <= 28.5) & any_mask(base_supports)(c),
        loads=[
            (lambda c: c[:, 2] >= 55.0, np.array([0.0, 0.0, -10.0])),
            (lambda c: (c[:, 2] <= 29.0) & (c[:, 0] >= -50) & (c[:, 0] <= 27) & (np.abs(c[:, 1]) <= 21), np.array([0.0, 0.0, -3.1])),
            (lambda c: (c[:, 2] <= 29.0) & (c[:, 0] >= 28) & (np.abs(c[:, 1]) <= 35), np.array([0.0, 0.0, -1.0])),
        ],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 9. Base B (battery on deck -> full -13.1 N deck load on top rim)
    cases.append(dict(
        key='base_B',
        orig=ch.make_base('B'),
        opt=opt.make_base_opt('B'),
        voxel=(4.2, 4.2, 3.0),
        print_z_axis=2,
        load_case='3g full deck+battery load (-13.1 N on top rim) + crossbar (-1.0 N)',
        fixed_fn=lambda c: (c[:, 2] <= 28.5) & any_mask(base_supports)(c),
        loads=[
            (lambda c: c[:, 2] >= 55.0, np.array([0.0, 0.0, -13.1])),
            (lambda c: (c[:, 2] <= 29.0) & (c[:, 0] >= 28) & (np.abs(c[:, 1]) <= 35), np.array([0.0, 0.0, -1.0])),
        ],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 10. Camera Pivot (prints flat on pivot plate: bed Z = Y -> print_z_axis=1)
    cases.append(dict(
        key='camera_pivot',
        orig=cam.make_pivot(),
        opt=opt.make_pivot_opt(),
        voxel=(1.8, 1.5, 1.6),
        print_z_axis=1,
        load_case='3g camera cradle vertical+lateral shock (1.5 N Z + 1.0 N X) at pivot bore',
        fixed_fn=lambda c: (c[:, 2] <= 63.0) & any_mask([near_xy(x, y, 5.5) for x, y in ch.CAM_PIVOT_HOLES])(c),
        loads=[(lambda c: (c[:, 1] <= 32.5) & near_xz(cam.AX, cam.AZ, 5.0)(c), np.array([1.0, 0.0, -1.5]))],
        gravity=np.array([0.0, 0.0, -SHOCK * G_ACC]),
    ))

    # 11. Motor Cradle (preserved solid — Phase 1-6 validation under 3g wheel impact: 7.5 N upward)
    cases.append(dict(
        key='motor_cradle',
        orig=ch.make_cradle(),
        opt=None,   # preserved solid
        voxel=(1.8, 1.8, 1.6),
        print_z_axis=2,
        load_case='3g wheel impact (+7.5 N upward on motor channel) — validation only (preserved solid)',
        fixed_fn=lambda c: (c[:, 2] >= 23.0) & any_mask([near_xy(ch.AXLE_X + sx, sum(ch.CRADLE_Y)/2, 5.0) for sx in (-11.2, 11.2)])(c),
        loads=[(lambda c: (np.abs(c[:, 0] - ch.AXLE_X) <= 6.5) & (c[:, 2] <= 16.5), np.array([0.0, 0.0, 7.5]))],
        gravity=None,
    ))

    return cases


def euler_buckling_link():
    """Analytical Euler buckling safety check on the slender lift_link (L = 68.6 mm)."""
    L = claw.LINK_L
    P_app = 10.0  # N (worst-case 3g axial compression)
    # Original rectangular cross-section: b = 7.0 mm, t = 3.0 mm -> I_min = b * t^3 / 12
    I_orig = 7.0 * (3.0 ** 3) / 12.0
    # Optimized I-beam / recessed channel: outer 7 x 3 mm minus 3.4 x 1.0 mm recess on one side
    # Compute exact I_y about neutral axis of the C-channel section (b_web=3.4, t_web=2.0; two flanges 1.8 x 3.0)
    A1, y1 = 2 * (1.8 * 3.0), 1.5
    A2, y2 = 3.4 * 2.0, 1.0
    yc = (A1 * y1 + A2 * y2) / (A1 + A2)
    I_opt = (2 * (1.8 * 3.0 ** 3 / 12.0 + 1.8 * 3.0 * (y1 - yc) ** 2)
             + (3.4 * 2.0 ** 3 / 12.0 + 3.4 * 2.0 * (y2 - yc) ** 2))
    # Pinned-pinned K = 1.0, conservative E = E_xy (axial fiber along print X)
    P_cr_orig = (math.pi ** 2) * MAT.E_xy * I_orig / (L ** 2)
    P_cr_opt = (math.pi ** 2) * MAT.E_xy * I_opt / (L ** 2)
    return dict(
        L_mm=L, P_applied_N=P_app,
        I_orig_mm4=I_orig, P_cr_orig_N=P_cr_orig, fos_buckling_orig=P_cr_orig / P_app,
        I_opt_mm4=I_opt, P_cr_opt_N=P_cr_opt, fos_buckling_opt=P_cr_opt / P_app,
    )


def mesh_convergence_study():
    """Phase 5 mesh refinement check on claw_finger_left (coarse -> medium -> fine)."""
    m = claw.make_finger(1)
    rows = []
    for label, vox in (('Coarse (2.2 mm)', (2.2, 1.8, 2.2)),
                       ('Medium (1.6 mm)', (1.6, 1.3, 1.6)),
                       ('Fine   (1.2 mm)', (1.2, 1.0, 1.2))):
        occ, origin, dxyz = fe.voxelize_manifold(m, vox)
        r = fe.solve_fea(
            'claw_finger_left', label, occ, origin, dxyz, MAT, print_z_axis=2,
            fixed_fn=lambda c: (c[:, 0] <= 16.5) & (c[:, 2] >= 10.0),
            loads=[(lambda c: (c[:, 0] >= 51.0) & (c[:, 1] <= -4.0), np.array([0.0, 5.0, -1.5]))],
            gravity_vec=np.array([0.0, 0.0, -SHOCK * G_ACC]),
        )
        rows.append(dict(mesh=label, elems=r.n_elements, nodes=r.n_nodes,
                         max_vm_mpa=r.max_von_mises_mpa, max_disp_mm=r.max_disp_mm, fos=r.fos_overall))
    return rows


def check_optimized_collisions():
    """Verify 0 collisions on the fully assembled topology-optimized robot (Layouts A & B + fasteners)."""
    # Temporarily swap constructors in make_chassis / make_claw / make_camera modules in memory
    orig_fns = (ch.make_base, ch.make_deck2, claw.make_mast, claw.make_carriage, claw.make_finger, claw.make_link, cam.make_pivot)
    try:
        ch.make_base = opt.make_base_opt
        ch.make_deck2 = opt.make_deck2_opt
        claw.make_mast = opt.make_mast_opt
        claw.make_carriage = opt.make_carriage_opt
        claw.make_finger = opt.make_finger_opt
        claw.make_link = opt.make_link_opt
        cam.make_pivot = opt.make_pivot_opt
        cam.camera_swept.cache_clear()
        results = {}
        for L in ('A', 'B'):
            hits = cc.run_checks(L, threshold=0.05, step=5.0, include_all=False, check_fasteners=True)
            results[L] = len(hits)
            for ctx, na, nb, v, bb in hits:
                print(f'  [OPT COLLISION {L}] {na} <-> {nb} ({v:.2f} mm^3) @ {ctx}')
        return results
    finally:
        (ch.make_base, ch.make_deck2, claw.make_mast, claw.make_carriage,
         claw.make_finger, claw.make_link, cam.make_pivot) = orig_fns
        cam.camera_swept.cache_clear()


def compare_mass_and_cog(fill=0.55):
    """Compare full-robot mass, CoG, caster load, and max payload (Normal vs Optimized)."""
    out = {}
    orig_fns = (ch.make_base, ch.make_deck2, claw.make_mast, claw.make_carriage, claw.make_finger, claw.make_link, cam.make_pivot)
    for tag, swap in (('normal', False), ('optimized', True)):
        if swap:
            ch.make_base = opt.make_base_opt
            ch.make_deck2 = opt.make_deck2_opt
            claw.make_mast = opt.make_mast_opt
            claw.make_carriage = opt.make_carriage_opt
            claw.make_finger = opt.make_finger_opt
            claw.make_link = opt.make_link_opt
            cam.make_pivot = opt.make_pivot_opt
        out[tag] = {}
        for L in ('A', 'B'):
            items = am.collect_items(L, claw.THETA_U, claw.FINGER_CLOSED, cam.TILT_LINE, fill, 0.0)
            m_tot, com, I_tot = am.aggregate(items)
            printed_g = sum(it['mass_g'] for it in items if it['category'] == 'printed')
            wl, wr, wc = am.support_loads(m_tot, com)
            r_bar = claw.bar_pos(claw.THETA_D)
            items_d = am.collect_items(L, claw.THETA_D, claw.FINGER_CLOSED, cam.TILT_FAR, fill, 0.0)
            m0, com0, _ = am.aggregate(items_d)
            m_max = m0 * (ch.AXLE_X - com0[0]) / ((r_bar[0] + 27.0) - ch.AXLE_X)
            out[tag][L] = dict(
                total_g=round(m_tot, 1), printed_g=round(printed_g, 1),
                cog_mm=[round(float(v), 2) for v in com],
                caster_load_g=round(float(wc), 1),
                max_payload_g=round(float(m_max), 1),
            )
        if swap:
            (ch.make_base, ch.make_deck2, claw.make_mast, claw.make_carriage,
             claw.make_finger, claw.make_link, cam.make_pivot) = orig_fns
    return out


def plot_fea_heatmaps(fea_pairs, out_path: Path):
    """Render side-by-side Original vs Optimized FEA von Mises stress scatter/projection maps."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    pick = [
        ('claw_finger_left', (0, 2), 'x (mm)', 'z (mm)', 'Claw Finger (5 N grip + 3g)'),
        ('claw_carriage', (1, 2), 'y (mm)', 'z (mm)', 'Claw Carriage (3g + grip)'),
        ('lift_mast_right', (0, 2), 'x (mm)', 'z (mm)', 'Lift Mast R (3g couple)'),
        ('electronics_deck_A', (0, 1), 'x (mm)', 'y (mm)', 'Electronics Deck A (3g)'),
        ('base_B', (0, 1), 'x (mm)', 'y (mm)', 'Base B (3g deck load)'),
    ]
    fig, axes = plt.subplots(len(pick), 2, figsize=(12, 3.2 * len(pick)))
    for row, (key, (a0, a1), xl, yl, title) in enumerate(pick):
        r_orig, r_opt = fea_pairs[key]
        vmax = max(r_orig.max_von_mises_mpa, r_opt.max_von_mises_mpa, 0.5)
        for col, (tag, r) in enumerate((('Normal', r_orig), ('Topology Optimized', r_opt))):
            ax = axes[row, col]
            # Sort ascending so highest-stress elements draw on top
            order = np.argsort(r.elem_vm)
            c = r.elem_centers[order]
            sc = ax.scatter(c[:, a0], c[:, a1], c=r.elem_vm[order], cmap='turbo',
                            s=12, vmin=0.0, vmax=vmax, marker='s', edgecolors='none')
            ax.set_aspect('equal')
            ax.set_xlabel(xl, fontsize=8); ax.set_ylabel(yl, fontsize=8)
            ax.set_title(f'{title} — {tag}\nmax vM={r.max_von_mises_mpa:.2f} MPa, disp={r.max_disp_mm:.3f} mm, FoS={r.fos_overall:.1f}',
                         fontsize=9)
            ax.grid(alpha=0.2)
            cb = fig.colorbar(sc, ax=ax, fraction=0.046, pad=0.04)
            cb.set_label('von Mises (MPa)', fontsize=7)
    fig.tight_layout()
    plt.savefig(out_path, dpi=120)
    print(f'Saved FEA stress comparison -> {out_path}')


def main():
    t0 = time.time()
    print('=== Phase 1-3: Exporting optimized STLs & running 3D anisotropic FEA ===')
    opt.export_all_stls()

    print('\n=== Phase 4-5 & 7: Running 3D H8 FEA (Original vs Topology Optimized) ===')
    cases = define_cases()
    fea_pairs = {}
    table_rows = []
    for cs in cases:
        key = cs['key']
        occ_o, orig_o, dxyz_o = fe.voxelize_manifold(cs['orig'], cs['voxel'])
        r_orig = fe.solve_fea(
            key, cs['load_case'], occ_o, orig_o, dxyz_o, MAT, cs['print_z_axis'],
            cs['fixed_fn'], cs['loads'], cs['gravity'],
        )
        m_orig_g = cs['orig'].volume() / 1000.0 * MAT.density_g_cm3 * MAT.fill_factor
        if cs['opt'] is not None:
            occ_n, orig_n, dxyz_n = fe.voxelize_manifold(cs['opt'], cs['voxel'])
            r_opt = fe.solve_fea(
                key + '_opt', cs['load_case'], occ_n, orig_n, dxyz_n, MAT, cs['print_z_axis'],
                cs['fixed_fn'], cs['loads'], cs['gravity'],
            )
            m_opt_g = cs['opt'].volume() / 1000.0 * MAT.density_g_cm3 * MAT.fill_factor
            delta_pct = 100.0 * (m_opt_g - m_orig_g) / m_orig_g
            fea_pairs[key] = (r_orig, r_opt)
            print(f'  {key:20s} | Orig: vM={r_orig.max_von_mises_mpa:5.2f} MPa, disp={r_orig.max_disp_mm:.3f} mm, FoS={r_orig.fos_overall:5.1f} '
                  f'| Opt ({delta_pct:+5.1f}%): vM={r_opt.max_von_mises_mpa:5.2f} MPa, disp={r_opt.max_disp_mm:.3f} mm, FoS={r_opt.fos_overall:5.1f}')
        else:
            r_opt = r_orig
            m_opt_g = m_orig_g
            delta_pct = 0.0
            print(f'  {key:20s} | Preserved solid (Phase 6): vM={r_orig.max_von_mises_mpa:5.2f} MPa, '
                  f'disp={r_orig.max_disp_mm:.3f} mm, FoS={r_orig.fos_overall:5.1f}')

        table_rows.append(dict(
            part=key, load_case=cs['load_case'], optimized=(cs['opt'] is not None),
            mass_orig_g=round(m_orig_g, 2), mass_opt_g=round(m_opt_g, 2), delta_pct=round(delta_pct, 1),
            orig_vm_mpa=round(r_orig.max_von_mises_mpa, 2), opt_vm_mpa=round(r_opt.max_von_mises_mpa, 2),
            orig_p1_mpa=round(r_orig.max_principal_mpa, 2), opt_p1_mpa=round(r_opt.max_principal_mpa, 2),
            orig_z_mpa=round(r_orig.max_z_layer_mpa, 2), opt_z_mpa=round(r_opt.max_z_layer_mpa, 2),
            orig_disp_mm=round(r_orig.max_disp_mm, 3), opt_disp_mm=round(r_opt.max_disp_mm, 3),
            orig_fos=round(r_orig.fos_overall, 1), opt_fos=round(r_opt.fos_overall, 1),
            classification=r_opt.classification,
            eq_err_n=round(float(np.linalg.norm(r_opt.applied_force_n + r_opt.reaction_force_n)), 6),
        ))

    print('\n=== Phase 5: Mesh Convergence Study (claw_finger_left) ===')
    conv = mesh_convergence_study()
    for c in conv:
        print(f'  {c["mesh"]:16s}: elems={c["elems"]:5d}, max_vM={c["max_vm_mpa"]:5.2f} MPa, '
              f'disp={c["max_disp_mm"]:.3f} mm, FoS={c["fos"]:.1f}')

    buck = euler_buckling_link()
    print(f'\n=== Buckling Check (lift_link, L={buck["L_mm"]:.1f} mm, P={buck["P_applied_N"]:.1f} N) ===')
    print(f'  Original:  P_cr = {buck["P_cr_orig_N"]:6.1f} N (FoS = {buck["fos_buckling_orig"]:.1f})')
    print(f'  Optimized: P_cr = {buck["P_cr_opt_N"]:6.1f} N (FoS = {buck["fos_buckling_opt"]:.1f})')

    print('\n=== Collision Check on Fully Assembled Optimized Robot (with fasteners) ===')
    col_res = check_optimized_collisions()
    print(f'  Layout A collisions: {col_res["A"]}, Layout B collisions: {col_res["B"]}')

    print('\n=== Full-Robot Mass & Center of Gravity Comparison ===')
    mc = compare_mass_and_cog(fill=MAT.fill_factor)
    for L in ('A', 'B'):
        n, o = mc['normal'][L], mc['optimized'][L]
        dm = o['total_g'] - n['total_g']
        dp = 100.0 * (o['printed_g'] - n['printed_g']) / n['printed_g']
        print(f'  Layout {L}: Total {n["total_g"]} g -> {o["total_g"]} g ({dm:+.1f} g) | '
              f'Printed {n["printed_g"]} g -> {o["printed_g"]} g ({dp:+.1f}%) | '
              f'CoG x: {n["cog_mm"][0]:+.2f} -> {o["cog_mm"][0]:+.2f} mm | '
              f'Max payload: {n["max_payload_g"]} -> {o["max_payload_g"]} g')

    plot_fea_heatmaps(fea_pairs, OUT / 'fea_report.png')

    summary = dict(
        material=MAT.__dict__,
        shock_factor=SHOCK,
        parts=table_rows,
        convergence=conv,
        buckling=buck,
        collisions=col_res,
        mass_cog=mc,
    )
    (OUT / 'fea_summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')

    # Write detailed Markdown report
    lines = [
        '# Mechanical FEA Validation & Topology Optimization Report',
        '',
        '> Generated via 3D 8-node hexahedral (H8) anisotropic linear-elastic FEA (`fea_engine.py`).',
        '> All optimized STLs live in `chassis_optimized/`; original `chassis/*.stl` files are untouched.',
        '',
        '## Phase 2 — Anisotropic FDM Material Properties',
        f'- **Material:** {MAT.name}',
        f'- **Moduli:** `E_xy = {MAT.E_xy:.0f} MPa` (in-plane), `E_z = {MAT.E_z:.0f} MPa` (build direction), `G_xz = {MAT.G_xz:.0f} MPa`, `nu_xy = {MAT.nu_xy}`',
        f'- **Failure limits:** `sigma_y,xy = {MAT.sigma_y_xy:.0f} MPa` (yield), `sigma_UTS,xy = {MAT.sigma_uts_xy:.0f} MPa` (Rankine brittle), `sigma_z,layer = {MAT.sigma_z_layer:.0f} MPa` (interlayer tension)',
        f'- **Dynamic shock factor:** `{SHOCK:g}g` (`{SHOCK*G_ACC:.2f} m/s²`), target `FoS >= 2.5`',
        '',
        '## Phase 4–7 — Structural FEA: Original vs. Topology Optimized',
        '',
        '| Part | Mass Orig → Opt (0.55 fill) | Δ Mass | Orig vM / σ₁ / σ_z (MPa) | Opt vM / σ₁ / σ_z (MPa) | Disp Orig → Opt (mm) | FoS Orig → Opt | Verdict |',
        '|---|---:|---:|---|---|---:|---:|---|',
    ]
    for r in table_rows:
        lines.append(
            f'| `{r["part"]}` | {r["mass_orig_g"]:.1f} → {r["mass_opt_g"]:.1f} g | {r["delta_pct"]:+.1f}% '
            f'| {r["orig_vm_mpa"]:.2f} / {r["orig_p1_mpa"]:.2f} / {r["orig_z_mpa"]:.2f} '
            f'| {r["opt_vm_mpa"]:.2f} / {r["opt_p1_mpa"]:.2f} / {r["opt_z_mpa"]:.2f} '
            f'| {r["orig_disp_mm"]:.3f} → {r["opt_disp_mm"]:.3f} '
            f'| {r["orig_fos"]:.1f} → {r["opt_fos"]:.1f} | {r["classification"]} |'
        )
    lines += [
        '',
        '## Phase 5 — Mesh Convergence (`claw_finger_left`)',
        '',
        '| Mesh | Elements | Nodes | Max von Mises (MPa) | Max Disp (mm) | FoS |',
        '|---|---:|---:|---:|---:|---:|',
    ]
    for c in conv:
        lines.append(f'| {c["mesh"]} | {c["elems"]} | {c["nodes"]} | {c["max_vm_mpa"]:.2f} | {c["max_disp_mm"]:.3f} | {c["fos"]:.1f} |')
    lines += [
        '',
        '## Euler Buckling Check (`lift_link`, `L = 68.6 mm`, `P = 10.0 N`)',
        f'- **Original:** `I_min = {buck["I_orig_mm4"]:.2f} mm⁴`, `P_cr = {buck["P_cr_orig_N"]:.1f} N` (**FoS = {buck["fos_buckling_orig"]:.1f}**)',
        f'- **Optimized:** `I_min = {buck["I_opt_mm4"]:.2f} mm⁴`, `P_cr = {buck["P_cr_opt_N"]:.1f} N` (**FoS = {buck["fos_buckling_opt"]:.1f}**)',
        '',
        '## Full-Robot Mass, Center of Gravity & Collision Verification',
        f'- **Collision check (Layouts A & B + all 107 fasteners, threshold 0.05 mm³):** Layout A = `{col_res["A"]}`, Layout B = `{col_res["B"]}`',
    ]
    for L in ('A', 'B'):
        n, o = mc['normal'][L], mc['optimized'][L]
        dp = 100.0 * (o['printed_g'] - n['printed_g']) / n['printed_g']
        lines.append(
            f'- **Layout {L}:** Total `{n["total_g"]} g → {o["total_g"]} g` (`{o["total_g"]-n["total_g"]:+.1f} g`), '
            f'Printed `{n["printed_g"]} g → {o["printed_g"]} g` (`{dp:+.1f}%`), '
            f'CoG `x: {n["cog_mm"][0]:+.2f} → {o["cog_mm"][0]:+.2f} mm`, '
            f'Caster load `{n["caster_load_g"]} → {o["caster_load_g"]} g`, '
            f'Max payload before forward tip `{n["max_payload_g"]} → {o["max_payload_g"]} g`'
        )
    lines += ['', '![FEA Stress Heatmaps](fea_report.png)', '']
    (OUT / 'FEA_VALIDATION_REPORT.md').write_text('\n'.join(lines), encoding='utf-8')
    print(f'\nDone in {time.time() - t0:.1f} s -> {OUT / "FEA_VALIDATION_REPORT.md"}')


if __name__ == '__main__':
    main()
