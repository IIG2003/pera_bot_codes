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
the one build (optimized chassis, Optimus Hand, dot board, top cover) across hand poses.

Run:
    uv run --python 3.12 chassis/analyze_mass.py
    uv run --python 3.12 chassis/analyze_mass.py --fill 0.55 --piece-mass 40 --plot [--no-cover]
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
from make_viewer import chassis_fasteners
sys.path.insert(0, str(HERE.parent / 'chassis_optimized'))

PLA_DENSITY = 1.24e-3        # g / mm^3 (1.24 g/cm^3)
STEEL_DENSITY = 7.85e-3      # g / mm^3 (7.85 g/cm^3)

# Real-world component masses (grams) — adjust if you weigh your exact hardware
# Bought parts in the one current build, matched by name prefix (typical module masses, +-10 %)
BOUGHT_MASS_G = [
    ('2x18650 battery holder', 105.0),   # 2 x 45 g cells + 15 g holder
    ('wheel', 12.0),                     # RB0003 43 x 19 mm wheel, per wheel
    ('motor', 11.0),                     # GA12-N20 50:1 + Hall encoder, per motor
    ('caster ball', 15.0),               # RB0265 12D: housing, stud, steel ball
    ('lift servo (MG90S)', 13.4),
    ('optimus grip servo (MG90S)', 13.4),
    ('camera tilt servo (SG90)', 9.0),
    ('tilt servo horn', 0.6),
    ('ESP32-CAM', 12.0),                 # board + OV3660 + antenna
    ('ToF', 1.7),                        # per VL53L0X breakout
    ('line sensor board', 3.1),          # Pololu QTR-8RC
    ('2S BMS', 6.0),                     # MD0909
    ('buck 5 V', 20.0),                  # XL4015 CC/CV (MD0788) with toroid
    ('TB6612FNG', 3.0),
    ('MPU-6050', 2.5),
    ('OLED', 3.0),
    ('5-way joystick', 5.0),             # MD1073
    ('carrier PCB', 45.0),               # 7x9 dot board + DevEBox + 2 AMS1117 + KY-016 + headers + solder
]
WIRES_G = 30.0                           # ~70 Dupont leads + power wiring (not modelled)
COVER = True
COVER_FILL = 0.9                         # the top cover is nearly all perimeters (thin walls)


def bought_mass(name):
    for k, g in BOUGHT_MASS_G:
        if name.startswith(k):
            return k, g
    return None, None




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


def piece_x(theta):
    """x of the carried 50 mm block's centre (between the jaw pads at the grip angle)."""
    import math
    import make_optimus_gripper as og
    return claw.bar_pos(theta)[0] + og.X_MAS + og.L_ARM * math.cos(math.radians(og.ALPHA_GRIP)) + 5.0


def collect_items(layout: str, theta: float, alpha: float, tilt: float, fill: float, piece_mass: float = 0.0,
                  cover: bool = True):
    """Return list of dicts: {name, category, mass_g, com (mm), I_local (g*mm^2)}. Uses the same part list as
    check_collisions.py (optimized chassis, Optimus Hand, top cover, dot board)."""
    import check_collisions as cc
    import make_optimus_gripper as og
    items = []

    def add_mesh(name, category, m, mass_g=None, density=None):
        vol, com, I_unit = mesh_props(m)
        if mass_g is None:
            mass_g = vol * density
        rho_eff = (mass_g / vol) if vol > 1e-9 else 0.0
        items.append(dict(name=name, category=category, mass_g=float(mass_g), com=com, I_local=I_unit * rho_eff))

    pla_rho = PLA_DENSITY * fill
    scene = [(n, m) for n, m in cc.collect_static(layout) if cover or n != 'top cover']
    scene += cc.moving_scene(theta, alpha)
    scene += [(n, cam.pose(m, tilt)) for n, m, _ in cam.tilt_parts()]

    # group bought sub-parts per module (one mass per module), printed parts by volume
    groups = {}
    for n, m in scene:
        key, g = bought_mass(n)
        if key is None:
            groups.setdefault(('printed', n), []).append(m)
        else:
            root = key                                       # one mass per module (all its sub-parts)
            if n.startswith('ToF'):
                root = n.split(' (')[0]                      # per sensor
            elif n.startswith(('wheel', 'motor')):
                root = ' '.join(n.split()[:2])               # per side
            groups.setdefault(('bought', root, g), []).append(m)
    for k, ms in groups.items():
        m = ch.union(ms)
        if k[0] == 'printed':
            rho = PLA_DENSITY * COVER_FILL if k[1].startswith('top cover') else pla_rho
            add_mesh(k[1], 'printed', m, density=rho)
        else:
            cat = ('drive' if k[1].startswith(('wheel', 'motor', 'caster')) else
                   'servo' if 'servo' in k[1] else 'battery' if 'battery' in k[1] else 'electronics')
            add_mesh(k[1], cat, m, mass_g=k[2])

    # fasteners: exact steel volume
    kit = Kit()
    chassis_fasteners(kit)
    cam.camera_fasteners(kit)
    layout_fasteners(layout, kit)
    if cover:
        import make_top_cover as tc
        tc.cover_fasteners(kit)
    steel = [m for _, _, m in kit.items]
    steel += [cam.pose(m, tilt) for _, m in cam.tilt_fasteners()]
    r_bar = claw.bar_pos(theta)
    steel += [claw.at(m, r_bar) for _, m in og.optimus_carriage_fasteners()]
    import math
    a = math.radians(alpha)
    jx, jy = og.X_MAS + og.L_ARM * math.cos(a), og.Y_MAS + og.L_ARM * math.sin(a)
    steel += [claw.at(og.optimus_jaw_fasteners(s_).translate([jx, s_ * jy, 0]), r_bar) for s_ in (1, -1)]
    add_mesh('fasteners (screws, nuts, standoffs)', 'fasteners', ch.union(steel), density=STEEL_DENSITY)

    add_mesh('Dupont wires + power wiring (estimate)', 'wiring', ch.box(-50, 0, -30, 30, 65, 85), mass_g=WIRES_G)

    if piece_mass > 0:
        xp = piece_x(theta)
        z0 = max(0.0, r_bar[1] - 21.0)
        add_mesh(f'carried piece ({piece_mass:g} g)', 'payload', ch.box(xp - 25, xp + 25, -25, 25, z0, z0 + 50.0),
                 mass_g=piece_mass)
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
    print(f'MASS & CENTER OF GRAVITY ANALYSIS — LAYOUT {layout} ({LAYOUTS[layout]["label"]})'
          f'{"" if COVER else " — WITHOUT the top cover"}')
    print(f'PLA effective fill factor: {fill:.2f} (solid = 1.00; 3 walls + 25-30% infill ~ 0.55)')
    print(f'======================================================================')

    import make_optimus_gripper as og
    poses = [
        ('Hand raised (stowed), line tilt 50 deg', claw.THETA_U, og.ALPHA_CLOSED, cam.TILT_LINE, 0.0),
        ('Hand lowered (empty), far tilt 34 deg', claw.THETA_D, og.ALPHA_OPEN, cam.TILT_FAR, 0.0),
        (f'Hand lowered + {piece_mass:g}g piece', claw.THETA_D, og.ALPHA_GRIP, cam.TILT_FAR, piece_mass),
        (f'Hand raised  + {piece_mass:g}g piece', claw.THETA_U, og.ALPHA_GRIP, cam.TILT_FAR, piece_mass),
    ]

    results = {}
    for idx, (label, th, phi, tilt, pm) in enumerate(poses):
        items = collect_items(layout, th, phi, tilt, fill, pm, COVER)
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

    print(f'\nCenter of Gravity & Wheel/Caster Load Distribution (axle at x = {ch.AXLE_X:+.1f} mm, caster at x = {ch.CASTER_X:+.1f} mm):')
    for label, (m_tot, com, I_gmm2, (wl, wr, wc), _) in results.items():
        status = 'STABLE' if wc > 0 else 'TIPS FORWARD!'
        print(f'  {label}:')
        print(f'    Mass = {m_tot:5.1f} g | CoG = (x={com[0]:+5.1f}, y={com[1]:+5.1f}, z={com[2]:5.1f}) mm '
              f'[dx from axle: {com[0] - ch.AXLE_X:+5.1f} mm]')
        print(f'    Loads: Wheel L {wl:5.1f} g ({100*wl/m_tot:4.1f}%), Wheel R {wr:5.1f} g ({100*wr/m_tot:4.1f}%), '
              f'Caster {wc:5.1f} g ({100*wc/m_tot:4.1f}%) -> {status}')

    # Compute max payload before forward tipping (caster load -> 0) for raised & lowered
    for name, th in (('lowered', claw.THETA_D), ('raised', claw.THETA_U)):
        items0 = collect_items(layout, th, og.ALPHA_GRIP, cam.TILT_FAR, fill, 0.0, COVER)
        m0, com0, _ = aggregate(items0)
        x_piece = piece_x(th)                         # centre of the 50 mm block between the jaws
        # m0 * (AXLE_X - com0[0]) = m_max * (x_piece - AXLE_X)
        m_max = m0 * (ch.AXLE_X - com0[0]) / (x_piece - ch.AXLE_X)
        print(f'  Max payload before forward tip (hand {name}, piece at x={x_piece:.0f} mm): {m_max:.0f} g')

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
    ax2.axvline(ch.CASTER_X, color='#aaa', ls=':', lw=1, label=f'Caster (x={ch.CASTER_X:.0f})')
    ax2.axhline(ch.WALL_TOP + ch.TOP_T, color='#3f74c9', ls=':', lw=1, label='Deck top (z=61)')
    ax2.axhline(ch.DECK_Z1, color='#6a9ae2', ls=':', lw=1, label='Base floor (z=28)')

    colors = {'A': '#1f77b4', 'B': '#d62728', 'C': '#2ca02c'}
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
    ap.add_argument('--layout', choices=sorted(LAYOUTS), help='Analyze one layout (default: all, i.e. C)')
    ap.add_argument('--no-cover', action='store_true', help='Leave the top cover off')
    ap.add_argument('--fill', type=float, default=0.55,
                    help='Effective PLA fill fraction vs solid (default: 0.55 for 3 walls + 25-30%% infill)')
    ap.add_argument('--piece-mass', type=float, default=40.0,
                    help='Carried 50 mm cube mass in grams for payload CoG check (default: 40 g)')
    ap.add_argument('--verbose', '-v', action='store_true', help='Print per-part mass and CoG table')
    ap.add_argument('--plot', action='store_true', help='Save CoG diagram to chassis/mass_cog.png')
    args = ap.parse_args()

    global COVER
    COVER = not args.no_cover
    layouts = [args.layout] if args.layout else sorted(LAYOUTS)
    all_res = {}
    for L in layouts:
        all_res[L] = print_report(L, args.fill, args.piece_mass, args.verbose)
    if args.plot:
        plot_cog(all_res, HERE / 'mass_cog.png')


if __name__ == '__main__':
    main()
