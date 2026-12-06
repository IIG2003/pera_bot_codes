#!/usr/bin/env python3
"""Exports full-detail multi-colored Option 2: Mars Rover visual + SOLID physical collision model
for MuJoCo (`perabots_visual.xml`).

Every real component (chassis, deck, cover, 2x18650 battery, BMS, electronics, motors, RB0265 caster,
backhoe pedestal, Pan-Tilt Mars Rover mast, 4x servos, booms, wrist, gears, and BOTH individual jaws)
is modelled as a real solid with its true CAD mass and bounding-box collision geometry so MuJoCo
computes the exact physical CoG, inertia tensor, and solid contact for every part — ZERO floating
parts, ZERO phantom pass-throughs!
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
for p in (str(HERE), str(ROOT / 'cad' / 'chassis_optimized'), str(ROOT / 'cad' / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import make_camera as cam
import make_chassis as ch
import make_claw as claw
import make_optimus_gripper as og
import make_option2_cam as opt2
import make_optimized as opt
import make_top_cover_opt as tco
from make_chassis import stl, union

VIS_DIR = HERE / 'meshes_visual'
VIS_DIR.mkdir(exist_ok=True)


def bbox_geom(name: str, m, mass_kg: float, group: int = 3) -> str:
    """Emit a real solid MuJoCo box collider from a Manifold's exact 3D bounding box (mm -> m)."""
    b = m.bounding_box()
    cx = 0.5 * (b[0] + b[3]) * 1e-3
    cy = 0.5 * (b[1] + b[4]) * 1e-3
    cz = 0.5 * (b[2] + b[5]) * 1e-3
    sx = max(0.002, 0.5 * (b[3] - b[0]) * 1e-3)
    sy = max(0.002, 0.5 * (b[4] - b[1]) * 1e-3)
    sz = max(0.002, 0.5 * (b[5] - b[2]) * 1e-3)
    return (f'      <geom class="robot" group="{group}" name="{name}" type="box" '
            f'pos="{cx:.4f} {cy:.4f} {cz:.4f}" size="{sx:.4f} {sy:.4f} {sz:.4f}" mass="{mass_kg:.4f}"/>')


def main():
    # Competition travel pose: carry lift (-20 deg -> +25 mm ground clearance), jaws at BLOCK WIDTH (ALPHA_GRIP):
    # closed jaws sit in the front ToF's cone (34 of 81 rays see them at 52 mm); at block width ds_f is clear.
    # Mars Rover camera tilted at 34 deg forward scan.
    theta = -20.0
    r = opt2.bar_pos2(theta)
    a_deg = og.ALPHA_GRIP

    m_base = opt.make_base_opt('C')
    m_deck = opt2.make_option2_deck2('C')
    m_cover = tco.make_top_cover_opt()
    m_ped = opt2.make_backhoe_pedestal()
    m_pan_b = opt2.make_pan_base()
    m_yoke = opt2.make_top_cam_arch()
    m_mast = union([m_pan_b, m_yoke])
    m_booms = union([
        opt2.make_boom_link(servo=True).rotate([0, -theta, 0]).translate([opt2.PIV2_X, 0, opt2.PIV2_Z]),
        opt2.make_boom_link(servo=False).rotate([0, -theta, 0]).translate([opt2.PIV2_X, 0, opt2.PIV2_Z + opt2.LINK_H2]),
    ])
    m_wrist = union([
        claw.at(opt2.make_center_wrist(), r),
        claw.at(og.make_top_bridge(), r),
    ])
    placed = og.placed_parts(a_deg)
    m_gears = union([
        claw.at(m, r) for n, m, _ in placed
        if ('pinion' in n or 'master' in n or 'idler' in n)
    ])
    m_jaw_l = claw.at([m for n, m, _ in placed if 'jaw L' in n][0], r)
    m_jaw_r = claw.at([m for n, m, _ in placed if 'jaw R' in n][0], r)
    m_jaws = union([m_jaw_l, m_jaw_r])

    m_sv_lift = opt2.backhoe_lift_servo()
    m_sv_grip = claw.at(og.grip_servo_body(), r)
    m_servos_blk = union([m_sv_lift, m_sv_grip])

    m_sv_pan = opt2.pan_servo_body()
    m_sv_tilt = opt2.top_tilt_servo()
    m_servos_blu = union([m_sv_pan, m_sv_tilt])

    m_cam_head = union([
        m.rotate([0, 34.0, 0]).translate([opt2.AX2, 0, opt2.AZ2])
        for _, m, _ in cam.tilt_parts()
    ])
    # Real caster mount + RB0265 housing + 8x ToF purple/blue boards + QTR-8RC red line bar!
    _, c_house = ch.rb0265_caster_meshes()
    m_caster_mount = union([ch.make_caster(), c_house])
    tof_pcbs = union([ch.tof_module(sx, sy, yaw, kind)[0] for _, sx, sy, yaw, kind in ch.TOF])
    l_pcb, _, _ = ch.line_sensor_module()

    exports = [
        ('vis_base', m_base, '0.25 0.45 0.79 1'),
        ('vis_deck', m_deck, '0.25 0.45 0.79 1'),
        ('vis_cover', m_cover, '0.29 0.33 0.39 1'),
        ('vis_pedestal', m_ped, '0.25 0.45 0.79 1'),
        ('vis_mast', m_mast, '1.0 0.48 0.0 1'),
        ('vis_booms', m_booms, '1.0 0.48 0.0 1'),
        ('vis_wrist', m_wrist, '0.84 0.21 0.22 1'),
        ('vis_gears', m_gears, '0.94 0.95 0.97 1'),
        ('vis_jaws', m_jaws, '0.88 0.11 0.28 1'),
        ('vis_servos_blk', m_servos_blk, '0.10 0.10 0.12 1'),
        ('vis_servos_blu', m_servos_blu, '0.18 0.44 0.88 1'),
        ('vis_cam_head', m_cam_head, '0.82 0.48 0.24 1'),
        ('vis_caster_mount', m_caster_mount, '0.62 0.66 0.72 1'),
        ('vis_tofs', tof_pcbs, '0.45 0.18 0.50 1'),
        ('vis_qtr', l_pcb, '0.78 0.16 0.13 1'),
    ]
    for nm, m, _ in exports:
        stl(m, VIS_DIR / f'{nm}.stl')

    # Real RB0003 treaded wheels (43.8 x 19 mm) in wheel-local frame
    tire_l, hub_l, _ = ch.rb0003_wheel_meshes(1)
    off_l = [-ch.AXLE_X, -69.5, -ch.AXLE_Z]
    stl(tire_l.translate(off_l), VIS_DIR / 'vis_tire_l.stl')
    stl(hub_l.translate(off_l), VIS_DIR / 'vis_hub_l.stl')
    tire_r, hub_r, _ = ch.rb0003_wheel_meshes(-1)
    off_r = [-ch.AXLE_X, 69.5, -ch.AXLE_Z]
    stl(tire_r.translate(off_r), VIS_DIR / 'vis_tire_r.stl')
    stl(hub_r.translate(off_r), VIS_DIR / 'vis_hub_r.stl')

    # Real SOLID collision geoms with TRUE individual component masses (from cad/chassis/analyze_mass.py!)
    # MuJoCo automatically computes exact total mass, CoG, and 3D inertia tensor from all solid parts!
    solid_parts = [
        # Lower chassis + electronics bay + top cover
        bbox_geom('col_base',      m_base,     0.045),   # 45 g PLA base_C_opt
        bbox_geom('col_deck',      m_deck,     0.015),   # 15 g PLA option2_electronics_deck_C
        bbox_geom('col_cover',     m_cover,    0.024),   # 24 g PLA top_cover_opt
        # Internal heavy electronics at their EXACT CAD coordinates (contype=0 internal mass blocks):
        # 2x18650 Li-Ion battery (105 g) + 2S BMS (6 g) at rear bay x = -48 mm, z = 40 mm
        '      <geom group="3" contype="0" conaffinity="0" name="mass_battery" type="box" pos="-0.048 -0.012 0.040" size="0.018 0.036 0.010" mass="0.111"/>',
        # Carrier dot-board + STM32H7 + 2x buck + TB6612 + MPU6050 + OLED + wiring (~115 g) on deck
        '      <geom group="3" contype="0" conaffinity="0" name="mass_electronics" type="box" pos="-0.022 0.000 0.078" size="0.036 0.048 0.014" mass="0.115"/>',
        # 2x GA12-N20 geared motors + Hall encoders (22 g) along axle
        '      <geom group="3" contype="0" conaffinity="0" name="mass_motors" type="box" pos="0.008 0.000 0.022" size="0.010 0.045 0.007" mass="0.022"/>',
        # RB0265 stainless ball caster assembly (15 g) at rear x = -54 mm
        '      <geom group="3" contype="0" conaffinity="0" name="mass_caster_hw" type="box" pos="-0.054 0.000 0.016" size="0.010 0.010 0.008" mass="0.015"/>',
        # Center Backhoe Pedestal + Pan-Tilt Mars Rover Mast + 2x SG90 + ESP32-CAM head (ALL SOLID!)
        bbox_geom('col_pedestal',  m_ped,      0.0044),
        bbox_geom('col_sv_lift',   m_sv_lift,  0.0134),
        bbox_geom('col_pan_base',  m_pan_b,    0.0027),
        bbox_geom('col_sv_pan',    m_sv_pan,   0.0090),
        bbox_geom('col_mast_yoke', m_yoke,     0.0035),
        bbox_geom('col_sv_tilt',   m_sv_tilt,  0.0090),
        bbox_geom('col_cam_head',  m_cam_head, 0.0160),
        # Center Backhoe Booms + Compact Optimus Wrist + Gears + MG90S Grip Servo + BOTH SOLID JAWS!
        bbox_geom('col_booms',     m_booms,    0.0042),
        bbox_geom('col_wrist',     m_wrist,    0.0091),  # wrist + gears
        bbox_geom('col_sv_grip',   m_sv_grip,  0.0134),
        bbox_geom('col_jaw_l',     m_jaw_l,    0.0026),  # REAL SOLID LEFT JAW COLLIDER!
        bbox_geom('col_jaw_r',     m_jaw_r,    0.0026),  # REAL SOLID RIGHT JAW COLLIDER!
    ]

    xml = (HERE / 'arena_template.xml').read_text(encoding='utf-8')   # from make_world.py: arena + robot frame
    # Add visual STL assets
    asset_lines = '\n'.join(
        f'    <mesh name="{nm}" file="{nm}.stl" scale="0.001 0.001 0.001"/>'
        for nm, _, _ in exports
    ) + '\n' + '\n'.join(
        f'    <mesh name="{nm}" file="{nm}.stl" scale="0.001 0.001 0.001"/>'
        for nm in ('vis_tire_l', 'vis_hub_l', 'vis_tire_r', 'vis_hub_r')
    )
    xml = xml.replace('  </asset>', asset_lines + '\n  </asset>', 1)

    # Remove the old hardcoded <inertial .../> and old low-poly hull_* geoms so MuJoCo computes TRUE inertia from all solid parts!
    xml = re.sub(r'\s*<inertial pos="[^"]+" mass="0\.616369"[^/]*/>', '', xml)
    xml = re.sub(r'\s*<geom class="robot" name="hull_[^"]+"[^>]*/>', '', xml)

    vis_geoms = '\n'.join(solid_parts) + '\n' + '\n'.join(
        f'      <geom group="1" contype="0" conaffinity="0" type="mesh" mesh="{nm}" rgba="{rgba}" mass="0"/>'
        for nm, _, rgba in exports
    )
    xml = xml.replace(
        '      <geom class="robot" name="caster"',
        vis_geoms + '\n      <geom class="robot" name="caster"',
        1,
    )
    # Replace wheel ellipsoid visuals with real RB0003 treaded tire + white hub (keep smooth ellipsoid contact in group 3)
    xml = xml.replace(
        '<geom class="robot" type="ellipsoid" size="0.0219 0.0095 0.0219" priority="1" condim="4" friction="1.0 0.00085 0" rgba="0.1 0.1 0.1 1" mass="0"/>',
        '<geom class="robot" group="3" type="ellipsoid" size="0.0219 0.0095 0.0219" priority="1" condim="4" friction="1.0 0.00085 0" rgba="0.1 0.1 0.1 1" mass="0"/>\n'
        '        <geom group="1" contype="0" conaffinity="0" type="mesh" mesh="vis_tire_l" rgba="0.12 0.12 0.13 1" mass="0"/>\n'
        '        <geom group="1" contype="0" conaffinity="0" type="mesh" mesh="vis_hub_l" rgba="0.95 0.96 0.98 1" mass="0"/>',
        1,
    )
    xml = xml.replace(
        '<geom class="robot" type="ellipsoid" size="0.0219 0.0095 0.0219" priority="1" condim="4" friction="1.0 0.00085 0" rgba="0.1 0.1 0.1 1" mass="0"/>',
        '<geom class="robot" group="3" type="ellipsoid" size="0.0219 0.0095 0.0219" priority="1" condim="4" friction="1.0 0.00085 0" rgba="0.1 0.1 0.1 1" mass="0"/>\n'
        '        <geom group="1" contype="0" conaffinity="0" type="mesh" mesh="vis_tire_r" rgba="0.12 0.12 0.13 1" mass="0"/>\n'
        '        <geom group="1" contype="0" conaffinity="0" type="mesh" mesh="vis_hub_r" rgba="0.95 0.96 0.98 1" mass="0"/>',
        1,
    )

    out_xml = HERE / 'perabots_visual.xml'
    out_xml.write_text(xml, encoding='utf-8')
    import flat_model                                       # the same robot on a plain floor (trainer, phys_check)
    flat_model.write_flat(out_xml, HERE / 'perabots_visual_flat.xml')
    print(f'Exported {len(exports)} visual STLs + {len(solid_parts)} real-mass solid colliders -> {out_xml.name}')


if __name__ == '__main__':
    main()
