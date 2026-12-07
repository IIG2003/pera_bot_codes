#!/usr/bin/env python3
"""Design 3 "Slim" (124 mm) for the physics simulator: the real CAD parts with their masses -> MuJoCo.

  sim/physics/perabots_d3.xml        Design 3 in the arena (from arena_template.xml, see make_world.py)
  sim/physics/perabots_d3_flat.xml   the same robot on a plain floor + maze test cells (trainer, checks)
  sim/physics/meshes_d3/*.stl        visual meshes (robot frame, mm)

Robot frame = CAD frame of cad/chassis_optimized/make_option3_slim.py: x forward, y left, z up (mm -> m).
The arm, the jaws and the camera mast MOVE: each is its own body with joints (arm_lift / arm_lift2 hinges for the
two booms, hand_x / hand_z slides for the 4-bar's hand, jaw_*_x / jaw_*_y slides, cam_pan / cam_tilt hinges). The
joints are stiff springs: stm32_sim moves their spring targets to the servo angles the firmware commands (TIM2 / TIM3
CCR pulses), anything else (the trainer) keeps the exported pose. Exported pose = the boot pose (arm stowed +62,
jaws closed, camera tilt 34). The camera's own view is blocked by these parts in the simulator (they are hit by its
rays), like on the real robot.

Masses: printed parts from their CAD volume (PLA 1.24 g/cm3 x 0.35 effective infill, the same estimate as
make_option3_slim.py's audit); bought parts at their CAD positions with their datasheet / measured masses.
Run:  cd cad/chassis && cadpy ../../sim/physics/export_design3.py
"""
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
for p in (str(HERE), str(ROOT / 'cad' / 'chassis_optimized'), str(ROOT / 'cad' / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np

import flat_model
import make_camera as cam
import make_chassis as ch
import make_optimus_gripper as og
import make_option2_cam as opt2
import make_option3_slim as d3
from make_chassis import stl, union

NAME = 'd3'                  # output names: perabots_<NAME>.xml, meshes_<NAME>/ (export_design4.py sets 'd4')
VIS = HERE / 'meshes_d3'
THETA = d3.THETA3_U          # travel: stowed (+62 deg)
ALPHA = og.ALPHA_CLOSED      # jaws closed (10 deg, 37 mm outer width, 0 mm3 ds_f 25-deg cone hit!)
TILT = 34.0                  # camera tilt at boot (deg, down)
PLA = 0.00124 * 0.35         # g per mm^3 (printed, with infill)
WHEEL_MASS = 0.012
WHEEL_R = 21.9               # true tyre radius (mm)
QTR_X = 41.3 + d3.LINE3_DX   # line sensor row moved 8 mm inward on Design 3 (export_design4.py overrides)
QTR_Z = 5.9
QTR_Y = [28.0 - 8.0 * i for i in range(8)]   # D1 left .. D8 right
TOF_ORDER = ['ds_f', 'ds_fl45', 'ds_fr45', 'ds_fl70', 'ds_fr70', 'ds_l', 'ds_r', 'ds_b']

# bought parts: (name, mass kg, where) - "where" is a CAD solid (its bounding box) or an explicit box
BOUGHT = {   # prefix of a make_option3_slim.option3_electronics() name -> mass (kg)
    '2x18650 battery': 0.105, '2S BMS': 0.006, 'TB6612FNG': 0.004, 'XL4015': 0.015,
    'carrier PCB 70x90 + STM32H743': 0.045, 'MPU-6050': 0.003, 'OLED': 0.005, '5-way joystick': 0.005,
}


def f(v):
    return ' '.join(f'{x:.5g}' for x in v)


def box_of(m):
    b = m.bounding_box()
    c = np.array([(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2]) / 1000.0
    s = np.maximum(np.array([(b[3] - b[0]) / 2, (b[4] - b[1]) / 2, (b[5] - b[2]) / 2]) / 1000.0, 0.002)
    return c, s


def solid(name, m, mass_kg, collide=True):
    c, s = box_of(m)
    cls = 'class="robot" group="3"' if collide else 'group="3" contype="0" conaffinity="0"'
    return f'      <geom {cls} name="{name}" type="box" pos="{f(c)}" size="{f(s)}" mass="{mass_kg:.5f}"/>'


def main():
    VIS.mkdir(exist_ok=True)
    tl, hl, _ = d3.slim_wheels(1)
    tr, hr, _ = d3.slim_wheels(-1)
    base, deck, canopy, caster = d3.make_slim_base(), d3.make_slim_deck(), d3.make_slim_canopy(), d3.make_slim_caster()
    ped, pan_b, pan_sv, arch = d3.slim_pedestal(), d3.slim_pan_base(), d3.slim_pan_servo(), d3.slim_top_cam_arch()
    lift_sv = d3.slim_lift_servo()
    line = union(list(d3.slim_line_sensor()))
    cradles = union([d3.slim_cradle(1), d3.slim_cradle(-1)])
    motors = union([m.translate([0.0, -d3.MOTOR3_DY, 0.0]) for _, m, _ in ch.n20_motor_meshes(1)] +
                   [m.translate([0.0, d3.MOTOR3_DY, 0.0]) for _, m, _ in ch.n20_motor_meshes(-1)])
    blo = d3.make_slim_boom(True).rotate([0, -THETA, 0]).translate([d3.PIV3_X, 0, d3.PIV3_Z])
    bhi = d3.make_slim_boom(False).rotate([0, -THETA, 0]).translate([d3.PIV3_X, 0, d3.PIV3_Z + d3.LINK_H3])
    bx, bz = d3.bar_pos3(THETA)
    a = math.radians(ALPHA)
    dx, dy = og.X_MAS + og.L_ARM * math.cos(a), og.Y_MAS + og.L_ARM * math.sin(a)
    at = lambda m: m.translate([bx, 0.0, bz])
    wrist = at(union([opt2.make_center_wrist(), og.make_top_bridge()]))
    grip_sv = at(og.grip_servo_body())
    jaw_l = at(d3.make_slim_jaw(1).translate([dx, dy, 0.0]))
    jaw_r = at(d3.make_slim_jaw(-1).translate([dx, -dy, 0.0]))
    cam_head = union([m.rotate([0, TILT, 0]).translate([d3.AX3, 0, d3.AZ3]) for _, m, _ in cam.tilt_parts()])
    hand = union([wrist, grip_sv])
    tofs = union([ch.tof_module(sx, sy, yaw, kind)[0] for _, sx, sy, yaw, kind in d3.TOF3])
    elec = d3.option3_electronics()

    # ---- visual meshes
    vis = [('d3_base', base, '0.25 0.45 0.79 1'), ('d3_deck', deck, '0.25 0.45 0.79 1'),
           ('d3_canopy', canopy, '0.29 0.33 0.39 1'), ('d3_caster', caster, '0.62 0.66 0.72 1'),
           ('d3_pedestal', union([ped, pan_b]), '1.0 0.48 0.0 1'),
           ('d3_servos_blk', lift_sv, '0.10 0.10 0.12 1'), ('d3_servos_blu', pan_sv, '0.18 0.44 0.88 1'),
           ('d3_tofs', tofs, '0.45 0.18 0.50 1'), ('d3_line', line, '0.78 0.16 0.13 1'),
           ('d3_motors', union([motors, cradles]), '0.55 0.55 0.58 1')]
    for nm, m, _ in vis:
        stl(m, VIS / f'{nm}.stl')
    # moving bodies: (body, parent, pos in parent (mm), joints, [(mesh name, posed mesh, rgba)], [(mass name, posed solid, kg or None = PLA)])
    # every mesh / solid is posed in the robot frame and shifted by the body's robot-frame origin
    PAN = (d3.PAN3_X, d3.PAN3_Y, 0.0)
    moving = [
        ('boom_lo', 'robot', (d3.PIV3_X, 0.0, d3.PIV3_Z), [('arm_lift', 'hinge', '0 -1 0', math.radians(THETA), 5.0, 0.05)],
         [('d3_boom_lo', blo, '1.0 0.48 0.0 1')], [('col_boom_lo', blo, None)]),
        ('boom_hi', 'robot', (d3.PIV3_X, 0.0, d3.PIV3_Z + d3.LINK_H3), [('arm_lift2', 'hinge', '0 -1 0', math.radians(THETA), 5.0, 0.05)],
         [('d3_boom_hi', bhi, '1.0 0.48 0.0 1')], [('col_boom_hi', bhi, None)]),
        ('hand', 'robot', (0.0, 0.0, 0.0), [('hand_x', 'slide', '1 0 0', bx / 1000, 3000.0, 15.0),
                                            ('hand_z', 'slide', '0 0 1', bz / 1000, 3000.0, 15.0)],
         [('d3_wrist', wrist, '0.84 0.21 0.22 1'), ('d3_grip_servo', grip_sv, '0.10 0.10 0.12 1')],
         [('mass_wrist', wrist, None), ('mass_grip_servo', grip_sv, 0.0134)]),   # mass only: its box filled the jaws' gap
        ('jaw_l', 'hand', (0.0, 0.0, 0.0), [('jaw_l_x', 'slide', '1 0 0', dx / 1000, 1500.0, 8.0),
                                            ('jaw_l_y', 'slide', '0 1 0', dy / 1000, 1500.0, 8.0)],
         [('d3_jaw_l', jaw_l, '0.88 0.11 0.28 1')], [('mass_jaw_l', jaw_l, None)]),
        ('jaw_r', 'hand', (0.0, 0.0, 0.0), [('jaw_r_x', 'slide', '1 0 0', dx / 1000, 1500.0, 8.0),
                                            ('jaw_r_y', 'slide', '0 1 0', -dy / 1000, 1500.0, 8.0)],
         [('d3_jaw_r', jaw_r, '0.88 0.11 0.28 1')], [('mass_jaw_r', jaw_r, None)]),
        ('cam_pan', 'robot', PAN, [('cam_pan', 'hinge', '0 0 1', 0.0, 2.0, 0.02)],
         [('d3_arch', arch, '1.0 0.48 0.0 1')], [('col_arch', arch, None)]),
        ('cam_tilt', 'cam_pan', (d3.AX3, 0.0, d3.AZ3), [('cam_tilt', 'hinge', '0 1 0', math.radians(TILT), 2.0, 0.02)],
         [('d3_cam', cam_head, '0.82 0.48 0.24 1')], [('mass_cam', cam_head, 0.026)]),   # ESP32-CAM + OV3660 + tilt SG90
    ]
    origin = {'robot': (0.0, 0.0, 0.0)}
    for b, par, pos, *_ in moving:
        origin[b] = pos
    for b, par, pos, _, meshes, _ in moving:
        for nm, m, _ in meshes:
            stl(m.translate([-pos[0], -pos[1], -pos[2]]), VIS / f'{nm}.stl')
    wy = d3.WHEEL3_Y
    stl(tl.translate([-ch.AXLE_X, -wy, -ch.AXLE_Z]), VIS / 'd3_tire_l.stl')
    stl(tr.translate([-ch.AXLE_X, wy, -ch.AXLE_Z]), VIS / 'd3_tire_r.stl')

    # ---- masses: printed (volume) + bought (CAD position)
    parts = []
    printed = [('col_base', base), ('col_deck', deck), ('col_canopy', canopy), ('col_pedestal', ped), ('col_mast', pan_b),
               ('col_caster', caster)]
    total = 0.0
    for nm, m in printed:
        g = m.volume() * PLA
        total += g
        parts.append(solid(nm, m, g / 1000.0, collide=nm not in ('col_caster',)))
    bought = [('mass_lift_servo', lift_sv, 0.0134), ('mass_pan_servo', pan_sv, 0.009),
              ('mass_motors', union([motors, cradles]), 0.024), ('mass_tofs', tofs, 0.008), ('mass_line', line, 0.004)]
    for nm, m, kg in bought:
        total += kg * 1000
        parts.append(solid(nm, m, kg, collide=False))
    for prefix, kg in BOUGHT.items():
        ms = [m for n, m, _, _ in elec if prefix in n]
        if ms:
            total += kg * 1000
            parts.append(solid('mass_' + re.sub(r'[^a-z0-9]+', '_', prefix.lower()).strip('_'), union(ms), kg, collide=False))
    # wiring, screws, nuts, standoffs, headers: ~30 g spread over the deck
    parts.append(f'      <geom group="3" contype="0" conaffinity="0" name="mass_wiring" type="box" pos="-0.035 0 0.075" size="0.040 0.040 0.010" mass="0.030"/>')
    total += 30
    parts.append(f'      <geom group="3" contype="0" conaffinity="0" name="mass_caster_ball" type="sphere" pos="{d3.CASTER3_X / 1000:.4f} 0 0.0064" size="0.0064" mass="0.008"/>')
    total += 8

    # ---- the robot body (replaces the template's robot frame)
    rw = WHEEL_R / 1000.0
    ball_r = (ch.BALL_D / 2.0 + (WHEEL_R - ch.WHEEL_R)) / 1000.0
    L = ['    <body name="robot" pos="0 0 0">', '      <freejoint name="robot_free"/>']
    L += parts
    L += [f'      <geom group="1" contype="0" conaffinity="0" type="mesh" mesh="{nm}" rgba="{rgba}" mass="0"/>' for nm, _, rgba in vis]
    L.append(f'      <geom class="robot" name="caster" type="sphere" size="{ball_r:.5g}" pos="{d3.CASTER3_X / 1000:.5g} 0 {ball_r:.5g}" '
             'condim="1" priority="1" mass="0" rgba="0.8 0.8 0.85 1"/>')
    L.append('      <site name="imu" pos="0.0125 0.022 0.065"/>')
    tof = {t[0]: t for t in d3.TOF3}
    for i, n in enumerate(TOF_ORDER):
        _, sx, sy, yaw, _ = tof[n]
        L.append(f'      <site name="tof{i + 1}" pos="{f([sx / 1000, sy / 1000, ch.TOF_Z / 1000])}" euler="0 0 {yaw}" size="0.002"/>  <!-- {n} -->')
    for i, y in enumerate(QTR_Y):
        L.append(f'      <site name="qtr{i + 1}" pos="{f([QTR_X / 1000, y / 1000, QTR_Z / 1000])}" size="0.002"/>')
    L.append(f'      <site name="cam" pos="{f([d3.AX3 / 1000, 0, d3.AZ3 / 1000])}" euler="0 34 0" size="0.003"/>')
    hw = ch.WHEEL_W / 2000.0
    Iw_axis, Iw_rad = 0.5 * WHEEL_MASS * rw ** 2, WHEEL_MASS * (3 * rw ** 2 + (2 * hw) ** 2) / 12.0
    for side, s, mesh in (('left', 1, 'd3_tire_l'), ('right', -1, 'd3_tire_r')):
        L += [f'      <body name="wheel_{side}" pos="{f([ch.AXLE_X / 1000, s * wy / 1000, rw])}">',
              f'        <joint name="wheel_{side}" type="hinge" axis="0 1 0" damping="0" armature="0"/>',
              f'        <inertial pos="0 0 0" mass="{WHEEL_MASS}" diaginertia="{f([Iw_rad, Iw_axis, Iw_rad])}"/>',
              f'        <geom class="robot" group="3" type="ellipsoid" size="{rw:.5g} {hw:.5g} {rw:.5g}" priority="1" condim="4" '
              f'friction="1.0 0.00085 0" rgba="0.1 0.1 0.1 1" mass="0"/>',
              f'        <geom group="1" contype="0" conaffinity="0" type="mesh" mesh="{mesh}" rgba="0.12 0.12 0.13 1" mass="0"/>',
              '      </body>']
    def body_xml(b, ind):
        _, par, pos, joints, meshes, solids = next(x for x in moving if x[0] == b)
        po = origin[par]
        out = [f'{ind}<body name="{b}" pos="{f([(pos[i] - po[i]) / 1000 for i in range(3)])}">']
        for jn, kind, axis, ref, k, damp in joints:
            if kind == 'hinge':   # MJCF angles are in degrees (compiler default); qpos stays in radians
                ref = math.degrees(ref)
            out.append(f'{ind}  <joint name="{jn}" type="{kind}" axis="{axis}" ref="{ref:.6g}" springref="{ref:.6g}" '
                       f'stiffness="{k}" damping="{damp}" armature="0.0001"/>')
        for nm, m, kg in solids:
            mm = m.translate([-pos[0], -pos[1], -pos[2]])
            g = mm.volume() * PLA / 1000.0 if kg is None else kg
            nonlocal_total[0] += g * 1000
            out.append(ind + solid(nm, mm, g, collide=(kg is None and not nm.startswith('mass_'))).strip())
        for nm, _, rgba in meshes:   # the camera head is group 2: the camera's own rays start inside it
            grp = 2 if nm == 'd3_cam' else 1
            out.append(f'{ind}  <geom group="{grp}" contype="0" conaffinity="0" type="mesh" mesh="{nm}" rgba="{rgba}" mass="0"/>')
            if nm in ('d3_jaw_l', 'd3_jaw_r'):
                # only the finger PAD collides: a thin box around the inner face over the finger's lowest 40 mm. The whole
                # part's convex hull includes its linkage, which wrapped around the piece (pushed it ahead on the
                # approach, dragged it away after release)
                mm_ = next(mm for n_, mm, _ in meshes if n_ == nm).translate([-pos[0], -pos[1], -pos[2]]).to_mesh()
                V = np.asarray(mm_.vert_properties)[:, :3]
                left = nm.endswith('_l')
                zlo = V[:, 2].min()
                low = V[V[:, 2] < zlo + 40.0]
                yin = low[:, 1].min() if left else low[:, 1].max()          # the inner face
                band = low[(low[:, 1] < yin + 6.0)] if left else low[(low[:, 1] > yin - 6.0)]
                lo, hi = band.min(axis=0), band.max(axis=0)
                c, sz = (lo + hi) / 2000.0, np.maximum((hi - lo) / 2000.0, 0.0015)
                out.append(f'{ind}  <geom class="robot" group="3" name="col_{nm[3:]}" type="box" pos="{f(c)}" size="{f(sz)}" mass="0" '
                           f'condim="4" friction="1.2 0.05 0.0001"/>')
        for c in [x[0] for x in moving if x[1] == b]:
            out += body_xml(c, ind + '  ')
        out.append(f'{ind}</body>')
        return out
    nonlocal_total = [0.0]
    for b in [x[0] for x in moving if x[1] == 'robot']:
        L += body_xml(b, '      ')
    total += nonlocal_total[0]
    L.append('    </body>')
    # the robot's own parts never touch each other (the arm bodies overlap the base where they are mounted)
    rbodies = ['robot', 'wheel_left', 'wheel_right'] + [x[0] for x in moving]
    excl = [f'    <exclude body1="{a}" body2="{b}"/>' for i, a in enumerate(rbodies) for b in rbodies[i + 1:]]

    xml = (HERE / 'arena_template.xml').read_text(encoding='utf-8')
    xml = xml.replace('meshdir="meshes_visual"', f'meshdir="meshes_{NAME}"')
    mnames = [v[0] for v in vis] + ['d3_tire_l', 'd3_tire_r'] + [nm for x in moving for nm, _, _ in x[4]]
    meshes = '\n'.join(f'    <mesh name="{nm}" file="{nm}.stl" scale="0.001 0.001 0.001"/>' for nm in mnames)
    xml = xml.replace('  </asset>', meshes + '\n  </asset>', 1)
    xml = re.sub(r'    <body name="robot" pos="0 0 0">.*?\n    </body>\n', '\n'.join(L) + '\n', xml, count=1, flags=re.S)
    xml = xml.replace('<mujoco model="perabots">', f'<mujoco model="perabots_{NAME}">', 1)
    xml = xml.replace('</mujoco>', '  <contact>\n' + '\n'.join(excl) + '\n  </contact>\n</mujoco>', 1)
    # grasp assist for stm32_sim (phys_mujoco.cpp): the piece is welded to the hand while the jaws are closed on it
    xml = xml.replace('</mujoco>', '  <equality>\n    <weld name="grasp_piece_blue" body1="hand" body2="piece_blue" active="false"/>\n'
                      '    <weld name="grasp_piece_green" body1="hand" body2="piece_green" active="false"/>\n  </equality>\n</mujoco>', 1)
    out = HERE / f'perabots_{NAME}.xml'
    out.write_text(xml, encoding='utf-8')
    flat_model.write_flat(out, HERE / f'perabots_{NAME}_flat.xml')
    print(f'{NAME}: {len(mnames)} meshes, {len(moving)} moving bodies, robot ~{total + 2 * WHEEL_MASS * 1000:.0f} g -> {out.name}, perabots_{NAME}_flat.xml')


if __name__ == '__main__':
    main()
