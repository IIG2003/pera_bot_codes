#!/usr/bin/env python3
"""Option 1 (current build: two side lift arms, low tilt camera) vs Option 2 (Mars Rover: centred backhoe boom,
pan-tilt mast camera), measured from the models: mass, centre of gravity, tipping limits, servo lift capacity,
lift height / reach, camera floor visibility, height.

Masses: printed parts by volume (PLA 1.24 g/cm3 x 0.55 fill; the thin-walled top cover 0.9), fasteners by steel
volume, bought parts from typical module masses (analyze_mass.BOUGHT_MASS_G), +30 g wiring.
Run:  python compare_options.py
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (str(HERE), str(HERE.parent / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import analyze_mass as am
import check_collisions as cc
import make_camera as cam
import make_chassis as ch
import make_claw as claw
import make_option2_cam as o2
import make_optimus_gripper as og
import run_option2_audit as au

G = 9.81
MG90S_STALL = 216.0          # N.mm (2.2 kg.cm at 4.8 V)
EXTRA_BOUGHT = [('pan servo', 9.0), ('tilt servo', 9.0), ('pan horn', 0.4), ('lift horn', 0.6)]


def bought(name):
    n = name.replace('Option 2 ', '').replace('o2 ', '').replace('optimus ', '')
    for k, g in EXTRA_BOUGHT:
        if k in n:
            return g
    if 'grip servo' in n:
        return 13.4
    if n.startswith('camera:') or n.startswith('camera: '):
        n = n.split(':', 1)[1].strip()
    if n.startswith('ESP32-CAM'):
        return 'ESP32-CAM'
    k, g = am.bought_mass(n)
    return g if k is None else (k, g)


def weigh(parts):
    """[(name, solid)] -> (mass g, CoG mm); bought modules counted once per module."""
    m_tot, mom, seen = 0.0, np.zeros(3), set()
    for n, solid in parts:
        vol, com, _ = am.mesh_props(solid)
        if vol <= 0:
            continue
        if n.startswith('fastener'):
            g = vol * am.STEEL_DENSITY
        else:
            b = bought(n)
            if b == 'ESP32-CAM':
                key, g = 'ESP32-CAM', 12.0
            elif isinstance(b, tuple):
                key, g = b
                key = n.split(' (')[0] if key in ('ToF', 'wheel', 'motor') else key
            elif b is not None:
                key, g = n, b
            else:
                key = None
                g = vol * am.PLA_DENSITY * (0.9 if 'top cover' in n else 0.55)
            if key is not None:
                if key in seen:
                    continue
                seen.add(key)
        m_tot += g
        mom += g * np.asarray(com)
    m_tot += 30.0                                   # wiring
    mom += 30.0 * np.array([-25.0, 0.0, 75.0])
    return m_tot, mom / m_tot


def option1_parts(theta, alpha, tilt=cam.TILT_LINE):
    kit_parts = []
    from fasteners import Kit
    from layouts import layout_fasteners
    from make_viewer import chassis_fasteners
    import make_top_cover as tc
    kit = Kit(); chassis_fasteners(kit); cam.camera_fasteners(kit); layout_fasteners('C', kit); tc.cover_fasteners(kit)
    kit_parts = [(f'fastener [{g}]', m) for g, _, m in kit.items]
    r = claw.bar_pos(theta)
    a = math.radians(alpha)
    jx, jy = og.X_MAS + og.L_ARM * math.cos(a), og.Y_MAS + og.L_ARM * math.sin(a)
    return (cc.collect_static('C') + cc.moving_scene(theta, alpha) + kit_parts
            + [(n, cam.pose(m, tilt)) for n, m, _ in cam.tilt_parts()]
            + [('fastener [gripper]', claw.at(m, r)) for _, m in og.optimus_carriage_fasteners()]
            + [('fastener [jaw]', claw.at(og.optimus_jaw_fasteners(s).translate([jx, s * jy, 0]), r)) for s in (1, -1)])


def option2_parts(theta, alpha, tilt=cam.TILT_LINE):
    return au.static_parts() + au.moving_parts(theta, alpha) + au.camera_parts(0.0, tilt)


def floor_view(lens, tilt, obstacles, pan=0.0, n=(13, 9)):
    t = math.radians(tilt)
    fwd = np.array([math.cos(t), 0, -math.sin(t)]); up = np.array([math.sin(t), 0, math.cos(t)]); left = np.array([0, 1.0, 0])
    if pan:
        c, s = math.cos(math.radians(pan)), math.sin(math.radians(pan))
        rot = lambda v: np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])
        fwd, up, left = rot(fwd), rot(up), rot(left)
    th = math.tan(cam.HFOV / 2); tv = th / cam.ASPECT
    clear = tot = 0
    for i in range(n[0]):
        for j in range(n[1]):
            d = fwd + ((i / (n[0] - 1)) * 2 - 1) * th * left + ((j / (n[1] - 1)) * 2 - 1) * tv * up
            tot += 1
            if d[2] >= 0:
                continue
            q = lens + d * (-lens[2] / d[2])
            if not cam.blocked(lens, q, obstacles):
                clear += 1
    return 100.0 * clear / tot


if __name__ == '__main__':
    rows = {}
    for name, parts_fn, th_d, th_u, bar, link_l, piv_x in (
            ('Option 1 (current)', option1_parts, claw.THETA_D, claw.THETA_U, claw.bar_pos, claw.LINK_L, claw.PIV_X),
            ('Option 2 (Mars Rover)', option2_parts, o2.THETA2_D, o2.THETA2_U, o2.bar_pos2, o2.LINK_L2, o2.PIV2_X)):
        r = {}
        m_low, c_low = weigh(parts_fn(th_d, og.ALPHA_GRIP, cam.TILT_FAR))
        m_up, c_up = weigh(parts_fn(th_u, og.ALPHA_CLOSED, cam.TILT_LINE))
        r['mass'] = m_low
        r['cog_low'], r['cog_up'] = c_low, c_up
        # block between the jaws (gripping 46 deg)
        xb = bar(th_d)[0] + og.X_MAS + og.L_ARM * math.cos(math.radians(og.ALPHA_GRIP)) + 5.0
        r['block_x'] = xb
        r['tip_payload'] = m_low * (ch.AXLE_X - c_low[0]) / (xb - ch.AXLE_X)
        r['brake_g_low'] = (ch.AXLE_X - c_low[0]) / c_low[2]
        r['side_g_up'] = 69.5 / c_up[2]
        r['lift'] = bar(th_u)[1] - bar(th_d)[1]
        r['jaw_bottom_low'] = bar(th_d)[1] + og.Z_JAW_BOT
        r['jaw_bottom_up'] = bar(th_u)[1] + og.Z_JAW_BOT
        # what the lift servo carries: hand / wrist / jaws / gears / grip servo / their bolts + half of the links
        mv = [(n, m) for n, m in (cc.moving_scene(th_d, og.ALPHA_GRIP) if name.startswith('Option 1') else au.moving_parts(th_d, og.ALPHA_GRIP))]
        hand = [(n, m) for n, m in mv if not n.startswith(('link', 'o2 boom', 'o2 lift horn', 'lift servo horn', 'fastener [lift', 'fastener [o2 boom'))]
        hm, hc = weigh(hand)
        hm -= 30.0                                  # weigh() adds wiring
        r['hand_mass'] = hm
        arm = link_l                                # worst case: links horizontal
        r['payload_stall'] = MG90S_STALL / (G * arm) * 1000 - hm
        r['payload_safe'] = 0.5 * MG90S_STALL / (G * arm) * 1000 - hm
        # camera floor view, line tilt, hand lowered / raised
        if name.startswith('Option 1'):
            lens = lambda t: cam.lens_pos(t)
            obs_low = [m for _, m in cc.moving_scene(th_d, og.ALPHA_OPEN)]
            obs_up = [m for _, m in cc.moving_scene(th_u, og.ALPHA_CLOSED)]
        else:
            def lens(t):
                p = cam.lens_pos(t)
                return np.array([p[0] + o2.DX_CAM2, p[1], p[2] + o2.DZ_CAM2])
            obs_low = [m for n, m in au.moving_parts(th_d, og.ALPHA_OPEN)]
            obs_up = [m for n, m in au.moving_parts(th_u, og.ALPHA_CLOSED)]
        r['view_low'] = floor_view(lens(cam.TILT_LINE), cam.TILT_LINE, obs_low)
        r['view_up'] = floor_view(lens(cam.TILT_LINE), cam.TILT_LINE, obs_up)
        allp = parts_fn(th_u, og.ALPHA_CLOSED)
        r['height'] = max(m.bounding_box()[5] for _, m in allp)
        r['n_parts'] = len({n.split(':')[0] for n, _ in allp})
        rows[name] = r
        print(f'{name}: done', flush=True)

    keys = [('mass', 'Total mass (g)', '{:.0f}'), ('hand_mass', 'Mass the lift servo carries (g)', '{:.0f}'),
            ('lift', 'Lift height (mm)', '{:.1f}'), ('jaw_bottom_low', 'Jaw bottom lowered (mm)', '{:.1f}'),
            ('jaw_bottom_up', 'Jaw bottom raised (mm)', '{:.1f}'), ('block_x', 'Block centre when gripped, x (mm)', '{:.0f}'),
            ('payload_safe', 'Block the lift servo carries, 50 % stall (g)', '{:.0f}'),
            ('payload_stall', 'Block at MG90S stall (g)', '{:.0f}'),
            ('tip_payload', 'Block before tipping forward, lowered (g)', '{:.0f}'),
            ('brake_g_low', 'Braking before the nose dips, lowered (g)', '{:.2f}'),
            ('side_g_up', 'Sideways tip, hand raised (g)', '{:.2f}'),
            ('view_low', 'Camera open floor, hand lowered (%)', '{:.0f}'),
            ('view_up', 'Camera open floor, hand raised (%)', '{:.0f}'),
            ('height', 'Overall height (mm)', '{:.0f}')]
    print(f'\n{"":46s}' + ''.join(f'{n:>24s}' for n in rows))
    for k, label, fmt in keys:
        print(f'{label:46s}' + ''.join(f'{fmt.format(r[k]):>24s}' for r in rows.values()))
    for n, r in rows.items():
        print(f'{n}: CoG lowered (x, z) = ({r["cog_low"][0]:+.1f}, {r["cog_low"][2]:.1f}), raised (x, z) = ({r["cog_up"][0]:+.1f}, {r["cog_up"][2]:.1f})')
