#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
#     "matplotlib",
# ]
# ///
"""Real mass distribution, Center of Gravity (CoG), wheel loads, and inertia analyzer.

Uses exact signed-tetrahedron mesh integration for every 3D-printed part and
fastener, combined with real component masses for bought electronics, servos,
motors, wheels, and batteries. Computes CoG, support-triangle stability, wheel vs
caster weight split, tipping payload limit, and Webots-ready inertia tensors for
Layout A and Layout B across claw poses.

Run:
    uv run --python 3.12 chassis/analyze_mass.py
    uv run --python 3.12 chassis/analyze_mass.py --fill 0.55 --piece-mass 40 --plot
"""
import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import make_camera as cam
import make_chassis as ch
import make_claw as claw
from fasteners import Kit
from layouts import LAYOUTS, layout_fasteners, layout_parts
from make_viewer import carriage_fasteners, chassis_fasteners

PLA_DENSITY = 1.24e-3        # g / mm^3 (1.24 g/cm^3)
STEEL_DENSITY = 7.85e-3      # g / mm^3 (7.85 g/cm^3)

# Real-world component masses (grams) — adjust if you weigh your exact hardware
BOUGHT_MASS_G = {
    '2x18650 battery holder': 105.0,    # 2 x 45 g 18650 cells + 15 g holder
    'wheel L': 14.0,                    # 40 mm wheel + rubber tire
    'wheel R': 14.0,
    'motor L': 12.0,                    # N20 6V gear motor + magnetic encoder
    'motor R': 12.0,
    'caster ball': 8.4,                 # 1/2" (12.7 mm) steel ball
    'lift servo (MG90S)': 13.4,         # metal-gear micro servo
    'camera tilt servo (SG90)': 9.0,
    'finger servo L': 9.0,
    'finger servo R': 9.0,
    'STM32H743 board': 18.0,            # DevEBox STM32H743VIT6
    'ESP32-CAM': 10.0,                  # ESP32-CAM + OV3660 module
    'ToF vl53v2': 1.8,                  # purple CJVL53L0XV2
    'ToF gy530': 1.5,                   # blue GY-530
    'ToF gy530_r': 1.5,                 # blue GY-530 (mirrored)
    'line sensor board': 6.0,           # red 8-bit line hunting sensor (MD0167)
    '2S BMS': 4.0,
    'TB6612FNG motor driver': 3.0,
    'buck 5 V logic (MP1584)': 4.0,
    'buck 5 V servos (MP1584)': 4.0,
    'PCF8574 I/O expander': 4.5,
    'MPU-6050 IMU': 2.5,
    'start button': 1.5,
    'calibrate button': 1.5,
    'blue LED': 0.5,
    'green LED': 0.5,
    'tilt servo horn': 0.6,
}

TOF_KIND = {t[0]: t[4] for t in ch.TOF}


def mesh_props(m):
    """Exact volume (mm^3), centroid (mm), and unit-density inertia tensor about centroid (mm^5)."""
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3]
    f = np.asarray(mesh.tri_verts, dtype=np.int64)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    cross = np.cross(b, c)
    vol6 = np.einsum('ij,ij->i', a, cross)            # 6 * signed tetrahedron volume
    total_vol = vol6.sum() / 6.0
    if abs(total_vol) < 1e-12:
        bb = np.array(m.bounding_box())
        return 0.0, 0.5 * (bb[:3] + bb[3:]), np.zeros((3, 3))
    com = np.einsum('i,ij->j', vol6, a + b + c) / (24.0 * total_vol)

    # Shift vertices to CoM and compute exact covariance matrix C_ij = int(x_i * x_j dV)
    a, b, c = a - com, b - com, c - com
    # For tetrahedron (0, a, b, c): int(x_i x_j dV) = (vol6 / 120) * (2(a_i a_j + b_i b_j + c_i c_j)
    #   + (a_i b_j + b_i a_j + a_i c_j + c_i a_j + b_i c_j + c_i b_j))
    s = a + b + c
    C = np.zeros((3, 3), dtype=np.float64)
    for i in range(3):
        for j in range(i, 3):
            term = a[:, i] * a[:, j] + b[:, i] * b[:, j] + c[:, i] * c[:, j] + s[:, i] * s[:, j]
            val = np.dot(vol6, term) / 120.0
            C[i, j] = C[j, i] = val
    I_unit = np.trace(C) * np.eye(3) - C
    return float(total_vol), com, I_unit


def module_root(name: str) -> str:
    if ' (' in name and name.endswith(')'):
        sub = name.rsplit(' (', 1)[1][:-1]
        if sub in {'pcb', 'camera', 'metal', 'chips', 'headers', 'pins',
                   'pcb_black', 'pcb_blue', 'pcb_red', 'pcb_green',
                   'holder', 'cells', 'cap', 'led_blue', 'led_green'}:
            return name.rsplit(' (', 1)[0]
    return name


def collect_items(layout: str, theta: float, phi: float, tilt: float, fill: float, piece_mass: float = 0.0):
    """Return list of dicts: {name, category, mass_g, com (mm), I_local (g*mm^2)}."""
    items = []

    def add_mesh(name, category, m, mass_g=None, density=None):
        vol, com, I_unit = mesh_props(m)
        if mass_g is None:
            mass_g = vol * density
        rho_eff = (mass_g / vol) if vol > 1e-9 else 0.0
        items.append(dict(name=name, category=category, mass_g=float(mass_g), com=com, I_local=I_unit * rho_eff))

    pla_rho = PLA_DENSITY * fill

    # 1. Printed static parts
    for name, m in ch.printed_parts(layout).items():
        add_mesh(name, 'printed', m, density=pla_rho)
    add_mesh('lift mast L', 'printed', claw.make_mast(1), density=pla_rho)
    add_mesh('lift mast R', 'printed', claw.make_mast(-1), density=pla_rho)
    spacer = claw.make_spacer()
    for s, dz, lbl in ((1, claw.LINK_H, 'lift spacer L upper'),
                       (-1, claw.LINK_H, 'lift spacer R upper'),
                       (-1, 0.0, 'lift spacer R lower')):
        sp = spacer.rotate([-90 if s > 0 else 90, 0, 0]).translate([claw.PIV_X, s * claw.MAST_Y[1], claw.PIV_Z + dz])
        add_mesh(lbl, 'printed', sp, density=pla_rho)
    add_mesh('camera tower', 'printed', cam.make_tower(), density=pla_rho)
    add_mesh('camera pivot', 'printed', cam.make_pivot(), density=pla_rho)

    # 2. Bought static chassis / drive / sensors
    for name, m in ch.bought_parts():
        if name.startswith('ToF '):
            kind = TOF_KIND[name[4:]]
            add_mesh(f'{name} ({kind})', 'sensor', m, mass_g=BOUGHT_MASS_G[f'ToF {kind}'])
        elif name == 'line sensor board':
            add_mesh('line sensor board (8-bit red)', 'sensor', m, mass_g=BOUGHT_MASS_G['line sensor board'])
        else:
            cat = 'drive' if name.startswith(('wheel', 'motor', 'caster')) else 'bought'
            add_mesh(name, cat, m, mass_g=BOUGHT_MASS_G[name])
    add_mesh('lift servo (MG90S)', 'servo', claw.lift_servo(), mass_g=BOUGHT_MASS_G['lift servo (MG90S)'])
    add_mesh('camera tilt servo (SG90)', 'servo', cam.tilt_servo(), mass_g=BOUGHT_MASS_G['camera tilt servo (SG90)'])

    # 3. Layout electronics (grouped per module so mass applies once to the whole module)
    grouped = {}
    for name, m, _ in layout_parts(layout):
        root = module_root(name)
        grouped.setdefault(root, []).append(m)
    for root, ms in grouped.items():
        cat = 'battery' if 'battery' in root else 'electronics'
        add_mesh(root, cat, ch.union(ms), mass_g=BOUGHT_MASS_G[root])

    # 4. Camera tilt assembly
    esp_parts = []
    for name, m, _ in cam.tilt_parts():
        pm = cam.pose(m, tilt)
        if name.startswith('ESP32-CAM'):
            esp_parts.append(pm)
        elif name in ('camera pocket', 'camera cover'):
            add_mesh(name, 'printed', pm, density=pla_rho)
        else:
            add_mesh(name, 'servo', pm, mass_g=BOUGHT_MASS_G[name])
    add_mesh('ESP32-CAM (OV3660)', 'sensor', ch.union(esp_parts), mass_g=BOUGHT_MASS_G['ESP32-CAM'])

    # 5. Moving claw & lift mechanism
    for name, m in claw.moving_scene(theta, phi):
        if name.startswith('finger servo'):
            add_mesh(name, 'servo', m, mass_g=BOUGHT_MASS_G[name])
        else:
            add_mesh(name, 'printed', m, density=pla_rho)

    # 6. Fasteners (exact steel volume; nylon cable ties negligible ~0.3 g)
    kit = Kit()
    chassis_fasteners(kit)
    cam.camera_fasteners(kit)
    layout_fasteners(layout, kit)
    steel_solids = [m for g, _, m in kit.items if g != 'battery ties']
    steel_solids += [cam.pose(m, tilt) for _, m in cam.tilt_fasteners()]
    r_bar = claw.bar_pos(theta)
    steel_solids += [claw.at(m, r_bar) for _, m in carriage_fasteners()]
    add_mesh('fasteners (screws, nuts, standoffs)', 'fasteners', ch.union(steel_solids), density=STEEL_DENSITY)

    # 7. Optional carried 50 mm cube piece in claw
    if piece_mass > 0:
        piece = ch.box(r_bar[0] + 2, r_bar[0] + 52, -25, 25, max(0.0, r_bar[1] - 21.0), max(0.0, r_bar[1] - 21.0) + 50.0)
        add_mesh(f'carried piece ({piece_mass:g} g)', 'payload', piece, mass_g=piece_mass)

    return items


def aggregate(items):
    total_mass = sum(it['mass_g'] for it in items)
    com = sum(it['mass_g'] * it['com'] for it in items) / total_mass
    I_tot = np.zeros((3, 3), dtype=np.float64)
    for it in items:
        r = it['com'] - com
        I_tot += it['I_local'] + it['mass_g'] * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return total_mass, com, I_tot


def support_loads(total_mass, com):
    """Static load split across rear caster (x=-48, y=0) and left/right wheels (x=+8, y=+-62.5)."""
    xa, xc, wy = ch.AXLE_X, ch.CASTER_X, ch.WHEEL_Y
    # Moments about axle: W_caster * (xa - xc) = total_mass * (xa - com[0])
    w_caster = total_mass * (xa - com[0]) / (xa - xc)
    w_axle = total_mass - w_caster
    # Moments about x-axis: (w_L - w_R) * wy = total_mass * com[1]
    w_left = 0.5 * w_axle + total_mass * com[1] / (2.0 * wy)
    w_right = 0.5 * w_axle - total_mass * com[1] / (2.0 * wy)
    return w_left, w_right, w_caster


def print_report(layout: str, fill: float, piece_mass: float, verbose: bool):
    print(f'======================================================================')
    print(f'MASS & CENTER OF GRAVITY ANALYSIS — LAYOUT {layout} ({LAYOUTS[layout]["label"]})')
    print(f'PLA effective fill factor: {fill:.2f} (solid = 1.00; 3 walls + 25-30% infill ~ 0.55)')
    print(f'======================================================================')

    poses = [
        ('Claw raised (stowed), line tilt 50 deg', claw.THETA_U, claw.FINGER_CLOSED, cam.TILT_LINE, 0.0),
        ('Claw lowered (empty), far tilt 34 deg', claw.THETA_D, claw.FINGER_OPEN, cam.TILT_FAR, 0.0),
        (f'Claw lowered + {piece_mass:g}g piece', claw.THETA_D, claw.FINGER_CLOSED, cam.TILT_FAR, piece_mass),
        (f'Claw raised  + {piece_mass:g}g piece', claw.THETA_U, claw.FINGER_CLOSED, cam.TILT_FAR, piece_mass),
    ]

    results = {}
    for idx, (label, th, phi, tilt, pm) in enumerate(poses):
        items = collect_items(layout, th, phi, tilt, fill, pm)
        m_tot, com, I_gmm2 = aggregate(items)
        wl, wr, wc = support_loads(m_tot, com)
        results[label] = (m_tot, com, I_gmm2, (wl, wr, wc), items)

        if idx == 0:
            # Category breakdown
            by_cat = {}
            for it in items:
                by_cat[it['category']] = by_cat.get(it['category'], 0.0) + it['mass_g']
            print('\nMass breakdown by subsystem (stowed, no payload):')
            for cat, mg in sorted(by_cat.items(), key=lambda kv: -kv[1]):
                print(f'  {cat:14s}: {mg:6.1f} g  ({100 * mg / m_tot:4.1f}%)')
            print(f'  {"TOTAL":14s}: {m_tot:6.1f} g  (100.0%)')

            if verbose:
                print('\nTop parts by mass (stowed):')
                for it in sorted(items, key=lambda d: -d['mass_g']):
                    c = it['com']
                    print(f'  {it["name"]:38s} {it["mass_g"]:6.1f} g   CoG=({c[0]:+5.1f}, {c[1]:+5.1f}, {c[2]:5.1f}) mm')

    print('\nCenter of Gravity & Wheel/Caster Load Distribution (axle at x = +8.0 mm, caster at x = -48.0 mm):')
    for label, (m_tot, com, I_gmm2, (wl, wr, wc), _) in results.items():
        status = 'STABLE' if wc > 0 else 'TIPS FORWARD!'
        print(f'  {label}:')
        print(f'    Mass = {m_tot:5.1f} g | CoG = (x={com[0]:+5.1f}, y={com[1]:+5.1f}, z={com[2]:5.1f}) mm '
              f'[dx from axle: {com[0] - ch.AXLE_X:+5.1f} mm]')
        print(f'    Loads: Wheel L {wl:5.1f} g ({100*wl/m_tot:4.1f}%), Wheel R {wr:5.1f} g ({100*wr/m_tot:4.1f}%), '
              f'Caster {wc:5.1f} g ({100*wc/m_tot:4.1f}%) -> {status}')

    # Compute max payload before forward tipping (caster load -> 0) for raised & lowered
    for name, th in (('lowered', claw.THETA_D), ('raised', claw.THETA_U)):
        items0 = collect_items(layout, th, claw.FINGER_CLOSED, cam.TILT_FAR, fill, 0.0)
        m0, com0, _ = aggregate(items0)
        r_bar = claw.bar_pos(th)
        x_piece = r_bar[0] + 27.0                     # centre of 50 mm cube
        # m0 * (AXLE_X - com0[0]) = m_max * (x_piece - AXLE_X)
        m_max = m0 * (ch.AXLE_X - com0[0]) / (x_piece - ch.AXLE_X)
        print(f'  Max payload before forward tip (claw {name}, piece at x={x_piece:.0f} mm): {m_max:.0f} g')

    # Webots Physics snippet for stowed pose (SI units: kg, m, kg*m^2)
    m_tot, com, I_gmm2, _, _ = results[poses[0][0]]
    I_si = I_gmm2 * 1e-9                              # g*mm^2 -> kg*m^2
    print('\nWebots Physics (stowed, SI units):')
    print(f'  mass          {m_tot / 1000:.4f}  # kg')
    print(f'  centerOfMass  [{com[0]/1000:.4f}, {com[1]/1000:.4f}, {com[2]/1000:.4f}]  # m')
    print(f'  inertiaMatrix [{I_si[0,0]:.6f}, {I_si[1,1]:.6f}, {I_si[2,2]:.6f}, '
          f'{I_si[0,1]:.6f}, {I_si[0,2]:.6f}, {I_si[1,2]:.6f}]  # Ixx Iyy Izz Ixy Ixz Iyz (kg*m^2)\n')
    return results


def plot_cog(all_results, out_path: Path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5.2))
    # Support triangle (top view: x forward, y left)
    tri_x = [ch.AXLE_X, ch.AXLE_X, ch.CASTER_X, ch.AXLE_X]
    tri_y = [ch.WHEEL_Y, -ch.WHEEL_Y, 0.0, ch.WHEEL_Y]
    ax1.fill(tri_x, tri_y, color='#dce8f8', alpha=0.6, label='Support triangle')
    ax1.plot(tri_x, tri_y, color='#3f74c9', lw=1.5)
    ax1.axvline(ch.AXLE_X, color='#888', ls='--', lw=1, label='Wheel axle (x=+8)')
    ax1.plot([ch.DECK2_X[0], ch.DECK2_X[1], ch.DECK2_X[1], ch.DECK2_X[0], ch.DECK2_X[0]],
             [-ch.DECK2_Y, -ch.DECK2_Y, ch.DECK2_Y, ch.DECK2_Y, -ch.DECK2_Y], color='#aaa', ls=':', lw=1)

    ax2.axvline(ch.AXLE_X, color='#888', ls='--', lw=1, label='Wheel axle (x=+8)')
    ax2.axvline(ch.CASTER_X, color='#aaa', ls=':', lw=1, label='Caster (x=-48)')
    ax2.axhline(ch.WALL_TOP + ch.TOP_T, color='#3f74c9', ls=':', lw=1, label='Deck top (z=61)')
    ax2.axhline(ch.DECK_Z1, color='#6a9ae2', ls=':', lw=1, label='Base floor (z=28)')

    colors = {'A': '#1f77b4', 'B': '#d62728'}
    markers = ['o', 's', '^', 'D']
    for L, res in all_results.items():
        for (label, (_, com, _, _, _)), mk in zip(res.items(), markers):
            short = f'{L}: {label.split(",")[0]}'
            ax1.scatter(com[0], com[1], c=colors[L], marker=mk, s=70, zorder=5, label=short)
            ax2.scatter(com[0], com[2], c=colors[L], marker=mk, s=70, zorder=5, label=short)

    ax1.set_title('Top view: CoG inside wheel/caster support triangle')
    ax1.set_xlabel('x (mm, forward)'); ax1.set_ylabel('y (mm, left)')
    ax1.set_xlim(-75, 55); ax1.set_ylim(-80, 80); ax1.set_aspect('equal'); ax1.grid(alpha=0.3)
    ax1.legend(fontsize=7.5, loc='lower left')

    ax2.set_title('Side view: CoG height & forward-tip margin')
    ax2.set_xlabel('x (mm, forward)'); ax2.set_ylabel('z (mm, up)')
    ax2.set_xlim(-75, 55); ax2.set_ylim(0, 110); ax2.set_aspect('equal'); ax2.grid(alpha=0.3)
    ax2.legend(fontsize=7.5, loc='upper left')

    fig.tight_layout()
    plt.savefig(out_path, dpi=120)
    print(f'Saved CoG plot -> {out_path.name}')


def main():
    ap = argparse.ArgumentParser(description='Compute real mass distribution, CoG, wheel loads, and inertia.')
    ap.add_argument('--layout', choices=sorted(LAYOUTS), help='Analyze one layout (default: A and B)')
    ap.add_argument('--fill', type=float, default=0.55,
                    help='Effective PLA fill fraction vs solid (default: 0.55 for 3 walls + 25-30%% infill)')
    ap.add_argument('--piece-mass', type=float, default=40.0,
                    help='Carried 50 mm cube mass in grams for payload CoG check (default: 40 g)')
    ap.add_argument('--verbose', '-v', action='store_true', help='Print per-part mass and CoG table')
    ap.add_argument('--plot', action='store_true', help='Save CoG diagram to chassis/mass_cog.png')
    args = ap.parse_args()

    layouts = [args.layout] if args.layout else sorted(LAYOUTS)
    all_res = {}
    for L in layouts:
        all_res[L] = print_report(L, args.fill, args.piece_mass, args.verbose)
    if args.plot:
        plot_cog(all_res, HERE / 'mass_cog.png')


if __name__ == '__main__':
    main()
