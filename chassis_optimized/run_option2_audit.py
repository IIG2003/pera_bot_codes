#!/usr/bin/env python3
"""Full collision audit of Option 2 (Mars Rover: centred backhoe boom + pan-tilt mast), built from
make_option2_cam.py, against everything else on the robot.

  static   option-1-only parts removed (side masts, spacers, side lift servo, low camera tower / pivot /
           tilt servo, their fasteners); Option 2 deck, pedestal, lift servo, pan base, pan servo and
           static fasteners added; top cover, dot board, OLED, joystick, MPU, all 8 ToF, base, wheels...
  moving   boom links + horn + compact wrist + the whole Optimus Hand (jaws / gears / servo / bolts) over
           the full slider range -45..+45 deg, jaws closed and open
  camera   pan yoke + tilt servo + camera head over pan -90..+90 x tilt 0..80, against the static parts and
           against the hand / boom (raised and lowered)
Run:  python run_option2_audit.py
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (str(HERE), str(HERE.parent / 'chassis')):
    if p not in sys.path:
        sys.path.insert(0, p)

import check_collisions as cc
import make_camera as cam
import make_claw as claw
import make_option2_cam as o2
import make_optimus_gripper as og
from fasteners import Kit
from layouts import layout_fasteners
from make_viewer import chassis_fasteners

OPTION1_ONLY = ('lift mast', 'lift spacer', 'lift servo (MG90S)', 'camera tower', 'camera pivot',
                'camera tilt servo (SG90)', 'electronics deck')
# Fasteners that are meant to overlap what they fasten (self-tapping into printed parts, through servo tabs modelled
# without holes, into a servo spline). Tab-screw positions were checked to lie outside the servo bodies.
O2_MATES = {
    'fastener [o2 boom]': ('o2 boom lower', 'o2 lift servo (MG90S)', 'o2 lift horn'),
    'fastener [o2 pan]': ('o2 pan servo (SG90)', 'o2 tilt servo (SG90)', 'o2 pan-tilt yoke', 'o2 pan horn'),
    'fastener [o2 static]': ('o2 pan base', 'o2 pan servo (SG90)', 'o2 backhoe pedestal', 'o2 lift servo (MG90S)'),
    'fastener [o2 camera]': ('o2 camera: camera pocket', 'o2 camera: tilt servo horn'),
    'fastener [gripper]: M2×8 servo tab screw': ('optimus grip servo (MG90S)', 'o2 compact wrist'),   # through the tab, into the shelf
}
_orig_mate = cc.is_expected_fastener_mate


def _o2_mate(fastener_name, part_name):
    for pre, parts in O2_MATES.items():
        if fastener_name.startswith(pre) and part_name in parts:
            return True
    if part_name == 'o2 electronics deck':                 # the same deck rules as the option-1 deck
        return _orig_mate(fastener_name, 'electronics deck')
    return _orig_mate(fastener_name, part_name)


cc.is_expected_fastener_mate = _o2_mate
THETAS = np.arange(o2.THETA2_D, o2.THETA2_U + 0.1, 4.0)


def static_parts():
    out = [(n, m) for n, m in cc.collect_static('C') if not n.startswith(OPTION1_ONLY)]
    out += [('o2 electronics deck', o2.make_option2_deck2('C')), ('o2 backhoe pedestal', o2.make_backhoe_pedestal()),
            ('o2 lift servo (MG90S)', o2.backhoe_lift_servo()), ('o2 pan base', o2.make_pan_base()),
            ('o2 pan servo (SG90)', o2.pan_servo_body())]
    kit = Kit()
    chassis_fasteners(kit)
    layout_fasteners('C', kit)
    import make_top_cover as tc
    tc.cover_fasteners(kit)
    out += [(f'fastener [{g}]: {lbl}', m) for g, lbl, m in kit.items if not g.startswith(OPTION1_ONLY)]
    out.append(('fastener [o2 static]: pedestal / mast / lift servo', o2.option2_static_fasteners()))
    out.append(('fastener [o2 static]: pan servo ear screws', o2.pan_servo_ear_screws()))
    return out


def moving_parts(theta, alpha):
    r = o2.bar_pos2(theta)
    boom = lambda m, up: m.rotate([0.0, -theta, 0.0]).translate([o2.PIV2_X, 0.0, o2.PIV2_Z + (o2.LINK_H2 if up else 0)])
    out = [('o2 boom lower', boom(o2.make_boom_link(servo=True), False)),
           ('o2 lift horn', boom(o2.backhoe_lift_horn(), False)),
           ('fastener [o2 boom]: horn centre + arm screws', boom(o2.option2_boom_fasteners(), False)),
           ('o2 boom upper', boom(o2.make_boom_link(servo=False), True)),
           ('o2 compact wrist', claw.at(o2.make_center_wrist(), r)),
           ('fastener [o2 wrist]: pivot bolts + nylocs', claw.at(o2.option2_wrist_fasteners(), r))]
    out += [(n, claw.at(m, r)) for n, m, _ in og.placed_parts(alpha) if n != 'optimus base']
    out += [(f'fastener [gripper]: {lbl}', claw.at(m, r)) for lbl, m in og.optimus_carriage_fasteners()
            if 'lift' not in lbl]                                     # the side-ear lift bolts are gone in Option 2
    a = math.radians(alpha)
    jx, jy = og.X_MAS + og.L_ARM * math.cos(a), og.Y_MAS + og.L_ARM * math.sin(a)
    out += [(f'fastener [gripper]: jaw {t} pivots', claw.at(og.optimus_jaw_fasteners(s).translate([jx, s * jy, 0]), r))
            for s, t in ((1, 'L'), (-1, 'R'))]
    return out


def camera_parts(pan, tilt):
    def pan_it(m):
        return m.translate([-o2.PAN_X, -o2.PAN_Y, 0]).rotate([0, 0, pan]).translate([o2.PAN_X, o2.PAN_Y, 0])
    out = [('o2 pan-tilt yoke', pan_it(o2.make_top_cam_arch())), ('o2 tilt servo (SG90)', pan_it(o2.top_tilt_servo())),
           ('o2 pan horn', pan_it(o2.pan_horn())),
           ('fastener [o2 pan]: pan horn screw + tilt servo tab screws', pan_it(o2.pan_turning_fasteners()))]
    for lbl, m in cam.tilt_fasteners():
        out.append((f'fastener [o2 camera]: {lbl}', pan_it(m.rotate([0.0, tilt, 0.0]).translate([o2.AX2, 0.0, o2.AZ2]))))
    for n, m, _ in cam.tilt_parts():
        out.append((f'o2 camera: {n}', pan_it(m.rotate([0.0, tilt, 0.0]).translate([o2.AX2, 0.0, o2.AZ2]))))
    return out


def report(title, hits):
    worst = {}
    for ctx, a, b, v, bb in hits:
        k = (a, b)
        if k not in worst or v > worst[k][0]:
            worst[k] = (v, ctx, bb)
    print(f'\n== {title}: {len(worst)} colliding pairs')
    for (a, b), (v, ctx, bb) in sorted(worst.items(), key=lambda kv: -kv[1][0]):
        print(f'  {v:8.1f} mm3  {a}  <->  {b}   @ {ctx}   bbox x{bb[0]:.0f}..{bb[3]:.0f} y{bb[1]:.0f}..{bb[4]:.0f} z{bb[2]:.0f}..{bb[5]:.0f}')
    return worst


if __name__ == '__main__':
    st = static_parts()
    new_static = [p for p in st if p[0].startswith(('o2 ', 'fastener [o2'))]
    old_static = [p for p in st if not p[0].startswith(('o2 ', 'fastener [o2'))]
    h1 = cc.check_pairs(new_static, old_static, 0.5, False, context='static') + cc.check_pairs(new_static, None, 0.5, False, context='static')
    report('Option 2 static parts vs the rest of the robot', h1)

    h2 = []
    for th in THETAS:
        for a_name, a in (('closed', og.ALPHA_CLOSED), ('open', og.ALPHA_OPEN)):
            mv = moving_parts(th, a)
            h2 += cc.check_pairs(mv, st, 0.5, False, context=f'lift {th:+.0f} jaws {a_name}')
            if th in (o2.THETA2_D, 0.0, o2.THETA2_U) or abs(th - o2.THETA2_U) < 1e-6:
                h2 += cc.check_pairs(mv, None, 0.5, False, context=f'internal, lift {th:+.0f} jaws {a_name}')
    report('Boom + wrist + hand (lift -45..+45, jaws closed / open) vs static', h2)

    h3 = []
    for pan in (-90.0, -45.0, 0.0, 45.0, 90.0):
        for tilt in (0.0, 20.0, 40.0, 60.0, 80.0):
            cp = camera_parts(pan, tilt)
            h3 += cc.check_pairs(cp, st, 0.5, False, context=f'pan {pan:+.0f} tilt {tilt:.0f}')
            for th in (o2.THETA2_D, 0.0, o2.THETA2_U):
                h3 += cc.check_pairs(cp, moving_parts(th, og.ALPHA_OPEN), 0.5, False, context=f'pan {pan:+.0f} tilt {tilt:.0f} lift {th:+.0f}')
    report('Pan-tilt camera (pan -90..+90, tilt 0..80) vs static and vs boom / hand', h3)
    print(f'\nlift range {o2.THETA2_D:+.0f}..{o2.THETA2_U:+.0f} deg: bar z {o2.bar_pos2(o2.THETA2_D)[1]:.1f} -> {o2.bar_pos2(o2.THETA2_U)[1]:.1f}, '
          f'lift {o2.bar_pos2(o2.THETA2_U)[1] - o2.bar_pos2(o2.THETA2_D)[1]:.1f} mm')
