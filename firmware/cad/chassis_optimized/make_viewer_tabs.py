#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "manifold3d",
#     "numpy",
# ]
# ///
"""Generates chassis_optimized/robot_assembly.html with TWO interactive tabs:
  1. Normal             — original validated chassis from chassis/
  2. Topology Optimized — FEA stress-tested & topology-optimized parts from chassis_optimized/

Both tabs share the exact same camera orbit, layouts A/B, exploded view,
camera tilt, claw lift, fingers, X-ray, hardware view, and competition scenes.
Also displays live FEA stress, displacement, Factor of Safety, and mass/CoG
comparison metrics loaded from fea_summary.json.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent
CHASSIS_DIR = OUT.parent / 'chassis'
for p in (str(OUT), str(CHASSIS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import make_camera as cam
import make_chassis as ch
import make_claw as claw
import make_optimus_gripper as og
import make_option2_cam as opt2
import make_option3_slim as opt3
import make_option4_compact as opt4
import make_optimized as opt
import make_viewer as mv
from fasteners import Kit
from layouts import ITEMS, LAYOUTS, layout_fasteners, layout_parts


MG90S_COL = '#141414'      # metal-gear MG90S: black case
SG90_COL = '#2f6fe0'       # SG90: blue case

def build_parts():
    """Build combined parts list with `variant` = 'normal' | 'optimized' | None (shared)."""
    parts = []
    part = mv.part
    explode = mv.explode
    PRINTED, BOUGHT, MOVING, STEEL = mv.PRINTED, mv.BOUGHT, mv.MOVING, mv.STEEL
    DECK_UP = mv.DECK_UP

    # --- Printed parts that differ between Normal and Topology Optimized ---
    # Note: variant can be a string or list of variants (so 'optimus' shares the optimized chassis!)
    for L in LAYOUTS:
        parts.append(part('base', ch.make_base(L), PRINTED, kind='printed', layout=L, variant='normal'))
        parts.append(part('base (topology optimized)', opt.make_base_opt(L), PRINTED, kind='printed', layout=L, variant=['optimized', 'optimus'], ex=explode('base')))
        parts.append(part('electronics deck', ch.make_deck2(L), PRINTED, kind='printed', layout=L, variant='normal'))
        parts.append(part('electronics deck (topology optimized)', opt.make_deck2_opt(L), PRINTED, kind='printed', layout=L, variant=['optimized', 'optimus'], ex=explode('electronics deck')))

    for s, tag in ((1, 'L'), (-1, 'R')):
        parts.append(part(f'lift mast {tag}', claw.make_mast(s), PRINTED, kind='printed', variant='normal'))
        parts.append(part(f'lift mast {tag} (topology optimized)', opt.make_mast_opt(s), PRINTED, kind='printed', variant=['optimized', 'optimus'], ex=explode(f'lift mast {tag}')))

    parts.append(part('camera pivot', cam.make_pivot(), PRINTED, kind='printed', variant='normal'))
    parts.append(part('camera pivot (topology optimized)', opt.make_pivot_opt(), PRINTED, kind='printed', variant=['optimized', 'optimus'], ex=explode('camera pivot')))

    # Claw moving printed parts (Normal vs Optimized)
    parts.append(part('claw carriage', claw.make_carriage(), MOVING, 'carriage', kind='printed', variant='normal'))
    parts.append(part('claw carriage (topology optimized)', opt.make_carriage_opt(), MOVING, 'carriage', kind='printed', variant='optimized', ex=explode('claw carriage')))
    for s in (1, -1):
        tag = 'L' if s > 0 else 'R'
        parts.append(part(f'finger {tag}', claw.make_finger(s), MOVING, 'finger', kind='printed', side=s, variant='normal'))
        parts.append(part(f'finger {tag} (topology optimized)', opt.make_finger_opt(s), MOVING, 'finger', kind='printed', side=s, variant='optimized', ex=explode(f'finger {tag}')))

    # --- Optimus Geared 4-Bar Parallel Gripper (variant='optimus', live gear-meshed 4-bar!) ---
    parts.append(part('optimus base plate', og.make_base_plate(), '#d63031', 'carriage', kind='printed', variant='optimus', ex=explode('claw carriage')))
    parts.append(part('optimus top bridge', og.make_top_bridge(), '#d63031', 'carriage', kind='printed', variant='optimus', ex=(explode('claw carriage')[0], 0, 26)))
    parts.append(part('optimus grip servo (MG90S)', og.grip_servo_body(), MG90S_COL, 'carriage', kind='bought', variant='optimus', ex=(explode('claw carriage')[0], 0, -24)))
    parts.append(part('optimus pinion (12T)', og.make_pinion(), '#e5e7eb', 'opt_rot', kind='printed', variant='optimus',
                      piv=[og.X_PIN, og.Y_PIN, og.Z_GEAR_Z0], ratio=-(og.Z_MAS / og.Z_PIN), phase=og.PIN_PHASE,
                      ex=(explode('claw carriage')[0], 0, 8)))
    for s, tag in ((1, 'L'), (-1, 'R')):
        parts.append(part(f'optimus master gear {tag} (20T)', og.make_master_gear(s), '#f1f5f9', 'opt_rot', kind='printed', variant='optimus',
                          piv=[og.X_MAS, s * og.Y_MAS, og.Z_GEAR_Z0], ratio=float(s), phase=0.0,
                          ex=(explode('claw carriage')[0], s * 10, 10)))
        parts.append(part(f'optimus idler link {tag}', og.make_idler_link(), '#cbd5e1', 'opt_rot', kind='printed', variant='optimus',
                          piv=[og.X_IDL, s * og.Y_IDL, og.Z_IDL_Z0], ratio=float(s), phase=0.0,
                          ex=(explode('claw carriage')[0] + 8, s * 12, 18)))
        parts.append(part(f'optimus parallel jaw {tag}', og.make_jaw(s), '#e11d48', 'opt_jaw', kind='printed', side=s, variant='optimus',
                          ex=(explode('claw carriage')[0] + 18, s * 22, 0)))

    for var, mk_link in (('normal', claw.make_link), (['optimized', 'optimus'], opt.make_link_opt)):
        lk, slk = mk_link(False), mk_link(True)
        suffix = '' if var == 'normal' else ' (topology optimized)'
        for s in (1, -1):
            for up in (False, True):
                m = slk if (s > 0 and not up) else lk
                nm = f'lift link {"L" if s > 0 else "R"} {"upper" if up else "lower"}'
                parts.append(part(nm + suffix, m if s > 0 else m.mirror([0, 1, 0]),
                                  MOVING, 'link', kind='printed', side=s, upper=up, variant=var, ex=explode(nm)))

    # MG90S horn on the lift servo spline, bolted under the left lower link (turns with it)
    parts.append(part('lift servo horn', claw.lift_horn(), '#f2f2f2', 'link', kind='bought', side=1, upper=False,
                      variant=None, ex=explode('lift link L lower')))
    parts.append(part('screws: lift horn', ch.union([m for _, m in claw.lift_horn_screws()]), STEEL, 'link',
                      kind='fastener', side=1, upper=False, variant=None, ex=explode('lift link L lower')))

    # --- Shared printed parts (FEA-validated and intentionally preserved solid) ---
    cradle = ch.make_cradle()
    spacer = claw.make_spacer()
    for n, m in (('motor cradle L', cradle), ('motor cradle R', cradle.mirror([0, 1, 0])),
                 ('caster', ch.make_caster()), ('camera tower', cam.make_tower())):
        parts.append(part(n, m, PRINTED, kind='printed', variant=None))
    for s, dz in ((1, claw.LINK_H), (-1, claw.LINK_H), (-1, 0.0)):
        sp = spacer.rotate([-90 if s > 0 else 90, 0, 0]).translate([claw.PIV_X, s * claw.MAST_Y[1], claw.PIV_Z + dz])
        parts.append(part(f'lift spacer {"L" if s > 0 else "R"}', sp, PRINTED, kind='printed', variant=None))

    # --- Shared bought parts, exact sensors, RB0003 43x19mm wheels, RB0265 steel ball caster, servos, electronics ---
    for n, m in ch.bought_parts():
        if (n.startswith('ToF ') or n == 'line sensor board' or n.startswith('wheel ') or n.startswith('caster ball')
                or n.startswith('motor ')):
            continue
        parts.append(part(n, m, BOUGHT, variant=None))
    for p_ in mv.n20_parts(part, explode):
        p_['variant'] = None
        parts.append(p_)
    c_ball, c_house = ch.rb0265_caster_meshes()
    parts.append(part('RB0265 12D steel ball (Ø12mm)', c_ball, '#e2e8f0', ex=explode('caster'), variant=None))
    parts.append(part('RB0265 12D housing + M5 stud', c_house, '#94a3b8', ex=explode('caster'), variant=None))
    for s, side in ((1, 'L'), (-1, 'R')):
        tire, hub, shaft = ch.rb0003_wheel_meshes(s)
        ex_w = explode(f'wheel {side}')
        parts.append(part(f'wheel {side} tire (RB0003 43x19mm)', tire, '#1e1e1e', ex=ex_w, variant=None))
        parts.append(part(f'wheel {side} white hub (3mm D-hole)', hub, '#f1f5f9', ex=ex_w, variant=None))
        parts.append(part(f'motor {side} 3mm D-shaft', shaft, STEEL, ex=explode(f'motor {side}'), variant=None))
    for name, sx, sy, yaw, kind in ch.TOF:
        pcb, chip = ch.tof_module(sx, sy, yaw, kind)
        col = '#6a2c70' if kind == 'vl53v2' else '#1b6ca8'
        label = 'CJVL53L0XV2' if kind == 'vl53v2' else 'GY-530'
        parts.append(part(f'ToF {name} ({label})', pcb, col, ex=explode(f'ToF {name}'), variant=None))
        parts.append(part(f'ToF {name} (chip)', chip, '#1a1a1a', ex=explode(f'ToF {name}'), variant=None))
        conn = ch.TOF_CONN.get(name, 'dupont')
        hp, hpins, plug = ch.tof_header(sx, sy, yaw, kind, conn)
        parts.append(part(f'ToF {name} (6-pin header)', hp, '#1c1c1c', ex=explode(f'ToF {name}'), variant=None))
        parts.append(part(f'ToF {name} (pins)', hpins, '#d9b44a', ex=explode(f'ToF {name}'), variant=None))
        parts.append(part(f'ToF {name} ({"Dupont plug" if conn == "dupont" else "soldered wires"})', plug,
                          '#2b2b2b' if conn == 'dupont' else '#d9dde2', ex=explode(f'ToF {name}'), variant=None))
    l_pcb, l_sens, l_pins = ch.line_sensor_module()
    parts.append(part('line sensor board (red PCB)', l_pcb, '#c02820', ex=explode('line sensor board'), variant=None))
    parts.append(part('line sensor board (IR + header)', l_sens, '#1c1c1c', ex=explode('line sensor board'), variant=None))
    parts.append(part('line sensor board (pins)', l_pins, '#d9b44a', ex=explode('line sensor board'), variant=None))

    parts.append(part('lift servo (MG90S)', claw.lift_servo(), MG90S_COL, variant=None))       # MG90S: black
    parts.append(part('camera tilt servo (SG90)', cam.tilt_servo(), SG90_COL, variant=None))   # SG90: blue

    for L in LAYOUTS:
        lv = {name: z for name, _, _, _, z, _ in ITEMS[L]}
        for n, m, c in layout_parts(L):
            base_name = n.split(' (')[0] if not n.startswith('buck') else n[:n.index(')') + 1]
            z = lv.get(base_name, 'deck')
            up = 35 if z == 'floor' else DECK_UP + (55 if z == 'stm32' else 60 if not isinstance(z, str) else 40)
            parts.append(part(n, m, c, kind='elec', layout=L, ex=(0, 0, up), variant=None))

    for n, m, c in cam.tilt_parts():
        parts.append(part(n, m, c, 'tilt', kind='printed' if n in ('camera pocket', 'camera cover') else 'bought',
                          ex=explode('camera'), variant=None))
    for label, m in cam.tilt_fasteners():
        parts.append(part(label, m, STEEL, 'tilt', kind='fastener', ex=explode('camera'), variant=None))

    for s, fs in zip((1, -1), claw.finger_servos(np.zeros(2))):
        parts.append(part(f'finger servo {"L" if s > 0 else "R"} (SG90)', fs, '#3a3f48', 'carriage', variant=['normal', 'optimized']))
    for label, m in mv.carriage_fasteners():
        parts.append(part(label, m, STEEL, 'carriage', kind='fastener', ex=explode('claw carriage'), variant=['normal', 'optimized']))
    for label, m in og.optimus_carriage_fasteners():
        parts.append(part(label, m, STEEL, 'carriage', kind='fastener', ex=explode('claw carriage'), variant='optimus'))
    for s, tag in ((1, 'L'), (-1, 'R')):
        parts.append(part(f'optimus jaw {tag} M3 pivot bolts & nyloc nuts', og.optimus_jaw_fasteners(s), STEEL,
                          'opt_jaw', kind='fastener', side=s, variant='optimus',
                          ex=(explode('claw carriage')[0] + 18, s * 22, 6)))

    import make_top_cover as tc                     # removable top cover (hidden by its checkbox / the hw view)
    import make_top_cover_opt as tco
    parts.append(part('top cover', tco.make_top_cover_opt(), '#4b5563', kind='printed', variant=['optimized', 'optimus']))

    kit = Kit()
    mv.chassis_fasteners(kit)
    cam.camera_fasteners(kit)
    tc.cover_fasteners(kit)
    common_counts = kit.bom()
    for g, m in kit.by_group().items():
        ex = explode('electronics deck') if g == 'deck to base' else explode(g)
        parts.append(part(f'screws: {g}', m, STEEL, kind='fastener', ex=ex, variant=None))

    moving_counts = {}
    for label, _ in cam.tilt_fasteners() + mv.carriage_fasteners():
        moving_counts[label] = moving_counts.get(label, 0) + 1

    bom = {}
    for L in LAYOUTS:
        lk = Kit()
        layout_fasteners(L, lk)
        for g, m in lk.by_group().items():
            z = 'floor' if (L == 'A' and g == 'battery ties') else 'deck'
            parts.append(part(f'screws: {g}', m, STEEL, kind='fastener', layout=L,
                              ex=(0, 0, 35 if z == 'floor' else DECK_UP + 45), variant=None))
        counts = dict(common_counts)
        for label, n in list(moving_counts.items()) + lk.bom():
            counts[label] = counts.get(label, 0) + n
        bom[L] = dict(
            label=LAYOUTS[L]['label'], note=LAYOUTS[L]['note'],
            printed=[f'base_{L}.stl', f'electronics_deck_{L}.stl', 'motor_cradle.stl × 2', 'caster.stl',
                     'lift_mast_left.stl, lift_mast_right.stl', 'lift_link.stl × 3, lift_link_servo.stl',
                     'lift_spacer.stl × 3', 'claw_carriage.stl', 'claw_finger_left.stl, claw_finger_right.stl',
                     'camera_tower.stl', 'camera_pivot.stl', 'camera_pocket.stl', 'camera_cover.stl'],
            electronics=[f'{n} × {q}' if q > 1 else n for n, q in mv.BOUGHT_COMMON]
                        + mv.bom_electronics(L),
            fasteners=[f'{label} × {n}' for label, n in sorted(counts.items())],
        )

    # Keep Optimus Hand parts + tag side-arm & low-cam parts as 'optimus' only, and add Option 2 Center Backhoe + Top Cam!
    center_cam_names = {'camera tower', 'camera pivot (topology optimized)', 'camera tilt servo (SG90)'}
    keep = lambda v: v is None or v == 'optimus' or (isinstance(v, list) and 'optimus' in v)
    filtered = []
    for p_ in parts:
        if not keep(p_.get('variant')):
            continue
        nm = p_['name'].lower()
        is_opt1_only = (
            p_.get('group') in ('tilt', 'link')
            or p_['name'] in center_cam_names
            or 'lift mast' in nm
            or nm.startswith('mast ')
            or 'lift servo' in nm
            or 'lift spacer' in nm
            or 'lift-ear' in nm
            or 'lift ear' in nm
            or nm == 'optimus base plate'
            or nm.startswith('electronics deck')
            or nm.startswith('screws: lift')
            or nm.startswith('screws: camera')
        )
        if is_opt1_only:
            continue                     # Option 1 only (side lift arm, low camera)
        # Wide 153 mm chassis, caster, line sensor, full-length jaws, electronics & ALL Design-2 screw groups belong to 'option2' ONLY!
        # Shared parts across Design 2 & Design 3: Optimus gear deck (pinion, master gears, idler links, top bridge, grip servo, wrist).
        is_wide_opt2_only = (
            nm.startswith('base')
            or nm == 'top cover'
            or nm == 'caster'
            or nm.startswith('rb0265')
            or nm.startswith('line sensor')
            or nm.startswith('optimus parallel jaw')
            or nm.startswith('motor ')
            or nm.startswith('wheel ')
            or nm.startswith('tof ')
            or p_.get('kind') == 'elec'
            or nm.startswith('screws:')
        )
        if is_wide_opt2_only:
            continue                     # Design 2 (153 mm wide) decommissioned — keep only shared Optimus gear deck!
        filtered.append(dict(p_, variant=None))

    # Shared center wrist + Mars Rover Pan-Tilt camera head (used by Design 3 & Design 4; Design 2 wide chassis decommissioned!)
    filtered.append(part('compact center wrist', opt2.make_center_wrist(), '#d63638', 'carriage', kind='printed',
                         ex=explode('claw carriage'), variant=None))
    filtered.append(part('wrist M3 pivot bolts & nylocs', opt2.option2_wrist_fasteners(), STEEL, 'carriage',
                         kind='fastener', ex=explode('claw carriage'), variant=None))
    filtered.append(part('pan-tilt yoke (rotating)', opt2.make_top_cam_arch().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]),
                         '#ff7a00', 'pan2', kind='printed', ex=(0, 0, 70), variant=None))
    filtered.append(part('camera tilt servo (SG90)', opt2.top_tilt_servo().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]),
                         SG90_COL, 'pan2', kind='bought', ex=(0, 0, 70), variant=None))
    filtered.append(part('pan servo horn', opt2.pan_horn().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]), '#f2f2f2',
                         'pan2', kind='bought', ex=(0, 0, 70), variant=None))
    filtered.append(part('pan horn + tilt servo screws', opt2.pan_turning_fasteners().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]),
                         STEEL, 'pan2', kind='fastener', ex=(0, 0, 70), variant=None))
    filtered.append(part('camera horn screws', ch.union([m for _, m in cam.tilt_fasteners()]), STEEL, 'tilt2',
                         kind='fastener', ex=(10, 0, 78), variant=None))
    for n, m, c in cam.tilt_parts():
        filtered.append(part(f'{n} (pan-tilt)', m, c, 'tilt2',
                             kind='printed' if n in ('camera pocket', 'camera cover') else 'bought',
                             ex=(10, 0, 78), variant=None))

    # --- Design 3: Inward-Tucked Production Ultra-Slim 124 mm Mars Rover (0.0 mm3 collisions, -19 mm tighter front!) ---
    filtered.append(part('Design 3 slim base (102 mm body, recessed front)', opt3.make_slim_base(), PRINTED,
                         kind='printed', ex=explode('base'), variant='option3'))
    filtered.append(part('Design 3 slim electronics deck (102 mm)', opt3.make_slim_deck(), PRINTED,
                         kind='printed', ex=explode('electronics deck'), variant='option3'))
    filtered.append(part('Design 3 slim top cover (roof cockpit, zero wings)', opt3.make_slim_canopy(), '#4b5563',
                         kind='printed', ex=explode('top cover'), variant='option3'))
    filtered.append(part('Design 3 caster mount (RB0265, x=-68)', opt3.make_slim_caster(), PRINTED,
                         kind='printed', ex=explode('caster'), variant='option3'))
    c3_ball, c3_house = opt3.slim_caster_meshes()
    filtered.append(part('Design 3 RB0265 12D steel ball (Ø12mm)', c3_ball, '#e2e8f0', ex=explode('caster'), variant='option3'))
    filtered.append(part('Design 3 RB0265 12D housing + M5 stud', c3_house, '#94a3b8', ex=explode('caster'), variant='option3'))
    l3_pcb, l3_sens, l3_pins = opt3.slim_line_sensor()
    filtered.append(part('Design 3 line sensor board (red PCB, tucked -8mm)', l3_pcb, '#c02820', ex=explode('line sensor board'), variant='option3'))
    filtered.append(part('Design 3 line sensor board (IR + header)', l3_sens, '#1c1c1c', ex=explode('line sensor board'), variant='option3'))
    filtered.append(part('Design 3 line sensor board (pins)', l3_pins, '#d9b44a', ex=explode('line sensor board'), variant='option3'))
    # Design 3 dedicated inward-shifted pedestal, pan_base, 29 mm backhoe booms & compact tucked parallel jaws!
    filtered.append(part('Design 3 backhoe pedestal (shifted -6 mm)', opt3.slim_pedestal(), '#3f74c9', kind='printed',
                         ex=(0, 0, 48), variant='option3'))
    filtered.append(part('Design 3 fasteners (pedestal, mast & lift)', opt2.option2_static_fasteners().translate([opt3.DX3_FRONT, 0, 0]), STEEL,
                         kind='fastener', ex=(0, 0, 52), variant='option3'))
    filtered.append(part('Design 3 backhoe lift servo (MG90S)', opt3.slim_lift_servo(), '#2b303a', kind='bought',
                         ex=(0, -18, 48), variant='option3'))
    filtered.append(part('Design 3 backhoe boom lower (29 mm, +31% torque)', opt3.make_slim_boom(servo=True), '#ff7a00', 'link3', upper=False, kind='printed',
                         ex=(20, 0, 28), variant='option3'))
    filtered.append(part('Design 3 backhoe lift horn (MG90S)', opt2.backhoe_lift_horn(), '#f1f5f9', 'link3', upper=False, kind='bought',
                         ex=(20, -4, 28), variant='option3'))
    filtered.append(part('Design 3 lift horn screws', opt2.option2_boom_fasteners(), STEEL, 'link3', upper=False,
                         kind='fastener', ex=(20, -4, 28), variant='option3'))
    filtered.append(part('Design 3 backhoe boom upper (29 mm)', opt3.make_slim_boom(servo=False), '#ff7a00', 'link3', upper=True, kind='printed',
                         ex=(20, 0, 42), variant='option3'))
    filtered.append(part('Design 3 pan base (Mars Rover neck, -6 mm)', opt3.slim_pan_base(), '#ff7a00', kind='printed',
                         ex=(0, 0, 56), variant='option3'))
    filtered.append(part('Design 3 camera pan servo (SG90)', opt3.slim_pan_servo(), SG90_COL, kind='bought',
                         ex=(0, 0, 62), variant='option3'))
    filtered.append(part('Design 3 pan servo ear screws', opt2.pan_servo_ear_screws().translate([opt3.DX3_FRONT, 0, 0]), STEEL, kind='fastener',
                         ex=(0, 0, 62), variant='option3'))
    for s, tag in ((1, 'L'), (-1, 'R')):
        filtered.append(part(f'Design 3 compact parallel jaw {tag} (inward-tucked)', opt3.make_slim_jaw(s), '#e11d48', 'opt_jaw',
                             kind='printed', side=s, variant='option3', ex=(explode('claw carriage')[0] + 18, s * 22, 0)))
    for s, side in ((1, 'L'), (-1, 'R')):
        filtered.append(part(f'Design 3 motor cradle {side}', opt3.slim_cradle(s), PRINTED,
                             kind='printed', ex=explode(f'motor cradle {side}'), variant='option3'))
        ex_m = explode(f'motor {side}')
        for sub, m, c in ch.n20_motor_meshes(s):
            filtered.append(part(f'Design 3 motor {side} GA12-N20 {sub}', m.translate([0.0, -s * opt3.MOTOR3_DY, 0.0]),
                                 c, ex=ex_m, variant='option3'))
        tire, hub, shaft = opt3.slim_wheels(s)
        ex_w = explode(f'wheel {side}')
        filtered.append(part(f'Design 3 wheel {side} tire (RB0003 43x19mm)', tire, '#1e1e1e', ex=ex_w, variant='option3'))
        filtered.append(part(f'Design 3 wheel {side} white hub (3mm D-hole)', hub, '#f1f5f9', ex=ex_w, variant='option3'))
        filtered.append(part(f'Design 3 motor {side} 3mm D-shaft', shaft, STEEL, ex=ex_m, variant='option3'))
    for name, sx, sy, yaw, kind in opt3.TOF3:
        pcb, chip = ch.tof_module(sx, sy, yaw, kind)
        col = '#6a2c70' if kind == 'vl53v2' else '#1b6ca8'
        label = 'CJVL53L0XV2' if kind == 'vl53v2' else 'GY-530'
        ex_t = explode(f'ToF {name}')
        filtered.append(part(f'Design 3 ToF {name} ({label})', pcb, col, ex=ex_t, variant='option3'))
        filtered.append(part(f'Design 3 ToF {name} (chip)', chip, '#1a1a1a', ex=ex_t, variant='option3'))
        conn = opt3.TOF3_CONN.get(name, 'solder')
        hp, hpins, plug = ch.tof_header(sx, sy, yaw, kind, conn)
        filtered.append(part(f'Design 3 ToF {name} (6-pin header)', hp, '#1c1c1c', ex=ex_t, variant='option3'))
        filtered.append(part(f'Design 3 ToF {name} (pins)', hpins, '#d9b44a', ex=ex_t, variant='option3'))
        filtered.append(part(f'Design 3 ToF {name} (soldered wires)', plug, '#d9dde2', ex=ex_t, variant='option3'))
    for n, m, c, layer in opt3.option3_electronics():
        up = 35 if layer == 'floor' else (DECK_UP + 75 if layer == 'roof' else DECK_UP + 45)
        filtered.append(part(n, m, c, kind='elec', ex=(0, 0, up), variant='option3'))
    kit3 = opt3.option3_fasteners()
    for g, m in kit3.by_group().items():
        ex_f = explode('top cover') if 'top cover' in g else (explode('electronics deck') if g == 'deck to base' else (0, 0, 35))
        filtered.append(part(f'Design 3 screws: {g}', m, STEEL, kind='fastener', ex=ex_f, variant='option3'))

    # --- Design 4: Ultra-Compact "Pocket Rover" (90 mm body / 108 mm tire-to-tire / 161.5 mm stowed, 0.0 mm3 collisions!) ---
    filtered.append(part('Design 4 compact base (90 mm body, vertical bay)', opt4.make_compact_base(), PRINTED,
                         kind='printed', ex=explode('base'), variant='option4'))
    filtered.append(part('Design 4 compact electronics deck (90 mm)', opt4.make_compact_deck(), PRINTED,
                         kind='printed', ex=explode('electronics deck'), variant='option4'))
    filtered.append(part('Design 4 compact top cover (vertical bay + roof cockpit)', opt4.make_compact_canopy(), '#4b5563',
                         kind='printed', ex=explode('top cover'), variant='option4'))
    filtered.append(part('Design 4 caster mount (RB0265, x=-57)', opt4.make_compact_caster(), PRINTED,
                         kind='printed', ex=explode('caster'), variant='option4'))
    c4_ball, c4_house = opt4.compact_caster_meshes()
    filtered.append(part('Design 4 RB0265 12D steel ball (Ø12mm)', c4_ball, '#e2e8f0', ex=explode('caster'), variant='option4'))
    filtered.append(part('Design 4 RB0265 12D housing + M5 stud', c4_house, '#94a3b8', ex=explode('caster'), variant='option4'))
    l4_pcb, l4_sens, l4_pins = opt4.compact_line_sensor()
    filtered.append(part('Design 4 line sensor board (red PCB)', l4_pcb, '#c02820', ex=explode('line sensor board'), variant='option4'))
    filtered.append(part('Design 4 line sensor board (IR + header)', l4_sens, '#1c1c1c', ex=explode('line sensor board'), variant='option4'))
    filtered.append(part('Design 4 line sensor board (pins)', l4_pins, '#d9b44a', ex=explode('line sensor board'), variant='option4'))
    filtered.append(part('Design 4 backhoe pedestal (recessed over axle)', opt4.compact_pedestal(), '#3f74c9', kind='printed',
                         ex=(0, 0, 48), variant='option4'))
    filtered.append(part('Design 4 fasteners (pedestal, mast & lift)', opt2.option2_static_fasteners().translate([opt4.DX4_FRONT, 0, 0]), STEEL,
                         kind='fastener', ex=(0, 0, 52), variant='option4'))
    filtered.append(part('Design 4 backhoe lift servo (MG90S)', opt4.compact_lift_servo(), '#2b303a', kind='bought',
                         ex=(0, -18, 48), variant='option4'))
    filtered.append(part('Design 4 backhoe boom lower (29 mm)', opt4.make_compact_boom(servo=True), '#ff7a00', 'link4', upper=False, kind='printed',
                         ex=(20, 0, 28), variant='option4'))
    filtered.append(part('Design 4 backhoe lift horn (MG90S)', opt2.backhoe_lift_horn(), '#f1f5f9', 'link4', upper=False, kind='bought',
                         ex=(20, -4, 28), variant='option4'))
    filtered.append(part('Design 4 lift horn screws', opt2.option2_boom_fasteners(), STEEL, 'link4', upper=False,
                         kind='fastener', ex=(20, -4, 28), variant='option4'))
    filtered.append(part('Design 4 backhoe boom upper (29 mm)', opt4.make_compact_boom(servo=False), '#ff7a00', 'link4', upper=True, kind='printed',
                         ex=(20, 0, 42), variant='option4'))
    filtered.append(part('Design 4 pan base (Mars Rover neck, recessed)', opt4.compact_pan_base(), '#ff7a00', kind='printed',
                         ex=(0, 0, 56), variant='option4'))
    filtered.append(part('Design 4 camera pan servo (SG90)', opt4.compact_pan_servo(), SG90_COL, kind='bought',
                         ex=(0, 0, 62), variant='option4'))
    filtered.append(part('Design 4 pan servo ear screws', opt2.pan_servo_ear_screws().translate([opt4.DX4_FRONT, 0, 0]), STEEL, kind='fastener',
                         ex=(0, 0, 62), variant='option4'))
    for s, tag in ((1, 'L'), (-1, 'R')):
        filtered.append(part(f'Design 4 compact parallel jaw {tag}', opt4.make_compact_jaw(s), '#e11d48', 'opt_jaw',
                             kind='printed', side=s, variant='option4', ex=(explode('claw carriage')[0] + 18, s * 22, 0)))
    for s, side in ((1, 'L'), (-1, 'R')):
        filtered.append(part(f'Design 4 motor cradle {side}', opt4.compact_cradle(s), PRINTED,
                             kind='printed', ex=explode(f'motor cradle {side}'), variant='option4'))
        ex_m = explode(f'motor {side}')
        for sub, m, c in ch.n20_motor_meshes(s):
            filtered.append(part(f'Design 4 motor {side} GA12-N20 {sub}', m.translate([0.0, -s * opt4.MOTOR4_DY, 0.0]),
                                 c, ex=ex_m, variant='option4'))
        tire, hub, shaft = opt4.compact_wheels(s)
        ex_w = explode(f'wheel {side}')
        filtered.append(part(f'Design 4 wheel {side} tire (RB0003 43x19mm)', tire, '#1e1e1e', ex=ex_w, variant='option4'))
        filtered.append(part(f'Design 4 wheel {side} white hub (3mm D-hole)', hub, '#f1f5f9', ex=ex_w, variant='option4'))
        filtered.append(part(f'Design 4 motor {side} 3mm D-shaft', shaft, STEEL, ex=ex_m, variant='option4'))
    for name, sx, sy, yaw, kind in opt4.TOF4:
        pcb, chip = ch.tof_module(sx, sy, yaw, kind)
        col = '#6a2c70' if kind == 'vl53v2' else '#1b6ca8'
        label = 'CJVL53L0XV2' if kind == 'vl53v2' else 'GY-530'
        ex_t = explode(f'ToF {name}')
        filtered.append(part(f'Design 4 ToF {name} ({label})', pcb, col, ex=ex_t, variant='option4'))
        filtered.append(part(f'Design 4 ToF {name} (chip)', chip, '#1a1a1a', ex=ex_t, variant='option4'))
        conn = opt4.TOF4_CONN.get(name, 'solder')
        hp, hpins, plug = ch.tof_header(sx, sy, yaw, kind, conn)
        filtered.append(part(f'Design 4 ToF {name} (6-pin header)', hp, '#1c1c1c', ex=ex_t, variant='option4'))
        filtered.append(part(f'Design 4 ToF {name} (pins)', hpins, '#d9b44a', ex=ex_t, variant='option4'))
        filtered.append(part(f'Design 4 ToF {name} (soldered wires)', plug, '#d9dde2', ex=ex_t, variant='option4'))
    for n, m, c, layer in opt4.option4_electronics():
        up = 35 if layer == 'floor' else (DECK_UP + 85 if layer == 'roof' else DECK_UP + 45)
        filtered.append(part(n, m, c, kind='elec', ex=(0, 0, up), variant='option4'))
    kit4 = opt4.option4_fasteners()
    for g, m in kit4.by_group().items():
        ex_f = explode('top cover') if 'canopy' in g else (explode('electronics deck') if g == 'deck to base' else (0, 0, 35))
        filtered.append(part(f'Design 4 screws: {g}', m, STEEL, kind='fastener', ex=ex_f, variant='option4'))

    parts = filtered
    return parts, bom


def main():
    parts, bom = build_parts()
    geo = dict(
        camAxis=[cam.AX, cam.AZ], camAxis2=[opt2.AX2, opt2.AZ2], camAxis3=[opt3.AX3, opt3.AZ3], camAxis4=[opt4.AX4, opt4.AZ4],
        panAxis=[opt2.PAN_X, opt2.PAN_Y, opt2.PAN_Z], panAxis3=[opt3.PAN3_X, opt3.PAN3_Y, opt3.PAN3_Z], panAxis4=[opt4.PAN4_X, opt4.PAN4_Y, opt4.PAN4_Z],
        lens=list(cam.LENS), lensY=cam.LENS_Y, hfov=cam.HFOV, aspect=cam.ASPECT,
        tiltFar=cam.TILT_FAR, tiltLine=cam.TILT_LINE, tiltMax=cam.TILT_MAX,
        piv=[claw.PIV_X, claw.PIV_Z], linkH=claw.LINK_H, linkL=claw.LINK_L, cOff=list(claw.C_OFF),
        backhoe=dict(piv=[opt2.PIV2_X, opt2.PIV2_Z], linkH=opt2.LINK_H2, linkL=opt2.LINK_L2, cOff=list(opt2.C_OFF_2),
                     thetaD=opt2.THETA2_D, thetaU=opt2.THETA2_U),
        backhoe3=dict(piv=[opt3.PIV3_X, opt3.PIV3_Z], linkH=opt3.LINK_H3, linkL=opt3.LINK_L3, cOff=list(opt3.C_OFF_3),
                      thetaD=opt3.THETA3_D, thetaU=opt3.THETA3_U),
        backhoe4=dict(piv=[opt4.PIV4_X, opt4.PIV4_Z], linkH=opt4.LINK_H4, linkL=opt4.LINK_L4, cOff=list(opt4.C_OFF_4),
                      thetaD=opt4.THETA4_D, thetaU=opt4.THETA4_U),
        tof2=[[nm, sx, sy, yaw] for nm, sx, sy, yaw, _ in ch.TOF],
        tof3=[[nm, sx, sy, yaw] for nm, sx, sy, yaw, _ in opt3.TOF3],
        tof4=[[nm, sx, sy, yaw] for nm, sx, sy, yaw, _ in opt4.TOF4],
        tofZ=ch.TOF_Z,
        linkY=claw.LINK_Y[0], hinge=list(claw.HINGE),
        thetaD=opt3.THETA3_D, thetaU=opt2.THETA2_U,
        fingerOpen=math.degrees(claw.FINGER_OPEN), fingerClosed=math.degrees(claw.FINGER_CLOSED),
        optimus=dict(xMas=og.X_MAS, yMas=og.Y_MAS, lArm=og.L_ARM,
                     aClosed=og.ALPHA_CLOSED, aOpen=og.ALPHA_OPEN),
        layouts={L: v['label'] for L, v in LAYOUTS.items()},
    )
    ar = mv.arena()
    fea_path = OUT / 'fea_summary.json'
    fea = json.loads(fea_path.read_text(encoding='utf-8')) if fea_path.exists() else {}

    # Enhance the proven Three.js template from make_viewer.py with 3 tabs: Normal | Optimized | Optimus Gripper
    tpl = mv.TEMPLATE
    # 1. Add tab bar CSS + FEA badge CSS
    tab_css = """  .tabs { display:grid; grid-template-columns:1fr 1fr; gap:4px; background:var(--bg); padding:3px;
    border-radius:8px; border:1px solid var(--line); margin:6px 0 8px; }
  .tab { font:inherit; font-size:12px; font-weight:600; padding:6px 6px; border-radius:6px; border:0;
    background:transparent; color:var(--muted); cursor:pointer; text-align:center; }
  .tab.active { background:var(--accent); color:#ffffff; }
  #feaCard { background:var(--bg); border:1px solid var(--line); border-radius:7px; padding:7px 9px;
    font-size:11.5px; line-height:1.45; margin:6px 0 8px; }
  #feaCard b { color:var(--text); }
  #feaTbl { width:100%; border-collapse:collapse; font-size:11px; margin-top:4px; }
  #feaTbl th, #feaTbl td { border-bottom:1px solid var(--line); padding:3px 2px; text-align:right; }
  #feaTbl th:first-child, #feaTbl td:first-child { text-align:left; }
</style>"""
    tpl = tpl.replace('</style>', tab_css, 1)
    # the Normal claw carriage is gone: the Optimus base plate carries the same explode vector
    tpl = tpl.replace("const CARRIAGE_EX = PARTS.find(p => p.name === 'claw carriage').ex;",
                      "const CARRIAGE_EX = (PARTS.find(p => p.name === 'compact center wrist') || {ex: [0, 0, 0]}).ex;", 1)
    # one electronics layout only: drop the picker, keep its description
    tpl = tpl.replace('<div class="row"><label for="lay">Electronics layout</label>\n    <select id="lay"></select>',
                      '<div class="row"><label>Electronics</label>\n    <select id="lay" style="display:none"></select>', 1)

    # 2. Add the 3-tab switcher + FEA summary card right below the subtitle in #panel
    # page switcher (same pages as the circuit tools' bar) instead of the long text cards; the
    # build notes fold into a closed "About this build" drawer
    tab_html = """<nav id="pbnav" aria-label="PeraBots pages"></nav>
  <div class="tabs">
    <button class="tab" data-variant="option3">Design 3: Slim (124mm)</button>
    <button class="tab active" data-variant="option4">Design 4: Pocket (108mm)</button>
  </div>
  <div class="sub">Drag to orbit, scroll to zoom, right-drag to pan. Click a part to name it.</div>
  <details id="aboutBox"><summary>About this build</summary>
    <div id="feaCard"></div><div class="sub" id="layNote"></div></details>"""
    tpl = tpl.replace('<div class="sub">Drag to orbit, scroll to zoom, right-drag to pan. Click a part to name it.</div>', tab_html, 1)
    tpl = tpl.replace('    <div class="sub" id="layNote" style="margin:4px 0 0"></div>\n', '', 1)
    nav_css = """
  #pbnav { display:flex; flex-wrap:wrap; gap:4px; margin:2px 0 10px; }
  #pbnav a { font-size:13px; text-decoration:none; color:var(--text); border:1px solid var(--line);
    border-radius:6px; padding:6px 9px; }
  #pbnav a:hover { border-color:currentColor; }
  #pbnav a[aria-current=page] { background:#ff7a00; border-color:#ff7a00; color:#15181d; }
  #aboutBox { margin:8px 0 4px; } #aboutBox summary { cursor:pointer; font-weight:600; font-size:13px; }
  #aboutBox #feaCard { margin-top:6px; }
</style>"""
    tpl = tpl.replace('</style>', nav_css, 1)
    nav_js = """<script>
(() => {   // circuit pages live in tools/circuit: ../../ from cad/ (or firmware/cad/), ../firmware/ from the repo root
  const path = decodeURIComponent(location.pathname);
  const base = /\/cad\/[^/]+\/[^/]*$/.test(path) ? '../../tools/circuit/' : '../firmware/tools/circuit/';
  const pages = [['#', '3D assembly', true], [base + 'index.html', 'Wiring map'], [base + 'schematic.html', 'Schematic'],
                 [base + 'perfboard.html', 'Dot board'], [base + 'shopping.html', 'Shopping list']];
  document.getElementById('pbnav').innerHTML = pages.map(([h, t, cur]) =>
    '<a href="' + h + '"' + (cur ? ' aria-current="page"' : '') + '>' + t + '</a>').join('');
})();
</script>
</body>"""
    tpl = tpl.replace('</body>', nav_js, 1)
    # top cover + claw shadow + live camera POV checkboxes, plus Short lift (+14 mm) button
    lab = '<label><input type="checkbox" id="showBoards" checked> Electronics</label>'
    assert lab in tpl
    tpl = tpl.replace(lab, '<label><input type="checkbox" id="showCover" checked> Top cover</label>\n    ' + lab, 1)
    vlab = '<label><input type="checkbox" id="showView" checked> Camera view on the floor</label>'
    assert vlab in tpl
    tpl = tpl.replace(
        vlab,
        vlab + '\n    <label><input type="checkbox" id="showShadow" checked> Claw shadow on floor (<span style="color:#ff3b3b">red = blocked</span>)</label>'
        '\n    <label><input type="checkbox" id="showPip" checked> Live Camera POV (PiP)</label>'
        '\n    <label><input type="checkbox" id="showLidar" checked> Live 3D LiDAR Map (8× ToF + 20-ray Cam)</label>'
        '\n    <label><input type="checkbox" id="lidarOnly"> Robot-Perception Only (ghost real walls)</label>',
        1,
    )
    # Quick LiDAR Map launcher buttons right under Competition scene dropdown!
    scn_block = """  <div class="row"><label for="scn">Competition scene</label>
    <select id="scn">
      <option value="none">None (robot on a grid)</option>
    </select>
  </div>"""
    assert scn_block in tpl
    tpl = tpl.replace(
        scn_block,
        """  <div class="row"><label for="scn">Competition scene &amp; 3D LiDAR Map</label>
    <select id="scn">
      <option value="none">None (robot on a grid)</option>
    </select>
    <div class="btns">
      <button id="btnLidarT1">Trial 1 LiDAR</button>
      <button id="btnLidarT2">Trial 2 Maze LiDAR</button>
      <button id="btnLidarPov">Robot 3D POV</button>
      <button id="btnClearMap">Clear Map</button>
    </div>
    <div class="sub" style="margin:4px 0 0">Drive in arena: <b>I/K</b> fwd/back · <b>J/L</b> turn · <b>←/→</b> pan cam</div>
  </div>""",
        1,
    )
    tpl = tpl.replace(
        '<input id="lift" type="range" min="-45" max="45" step="0.5">',
        '<input id="lift" type="range" min="-48" max="63" step="0.5">',
        1,
    )
    tpl = tpl.replace(
        '<button data-lift="up">Raised</button><button data-lift="down">Lowered</button>',
        '<button data-lift="stowed">Travel: Stowed (+62°)</button>'
        '<button data-lift="ready">Trial 3: Ready (-48° Open)</button>'
        '<button data-lift="short">Short (-30°)</button>',
        1,
    )
    tpl = tpl.replace(
        "lift.value = b.dataset.lift === 'up' ? G.thetaU : G.thetaD; apply(); });",
        "if (b.dataset.lift === 'stowed') { lift.value = (variant === 'option4' && G.backhoe4) ? G.backhoe4.thetaU : ((variant === 'option3' && G.backhoe3) ? G.backhoe3.thetaU : G.thetaU); fing.value = G.fingerClosed; }\n"
        "  else if (b.dataset.lift === 'ready') { lift.value = (variant === 'option4' && G.backhoe4) ? G.backhoe4.thetaD : ((variant === 'option3' && G.backhoe3) ? G.backhoe3.thetaD : G.thetaD); fing.value = G.fingerOpen; }\n"
        "  else if (b.dataset.lift === 'short') { lift.value = -30; }\n"
        "  else { lift.value = b.dataset.lift === 'up' ? G.thetaU : G.thetaD; }\n"
        "  apply(); });",
        1,
    )
    tpl = tpl.replace(
        'tilt.value = G.tiltLine; lift.value = G.thetaU; fing.value = G.fingerClosed;',
        'tilt.value = G.tiltLine; lift.value = (G.backhoe3 ? G.backhoe3.thetaD : G.thetaD); fing.value = G.fingerOpen;',
        1,
    )
    # Fix height ruler dashed camera height line (was Option 1's 79 mm -> now real Mars Rover Mast 158.5 mm!)
    tpl = tpl.replace(
        'const ch = G.camAxis[1];     // dashed line at the camera\'s height',
        'const ch = (G.camAxis3 ? G.camAxis3[1] : G.camAxis[1]);     // dashed line at the Mars Rover camera height',
        1,
    )
    tpl = tpl.replace(
        'new THREE.Vector3(G.camAxis[0], ry, ch)',
        'new THREE.Vector3((G.camAxis3 ? G.camAxis3[0] : G.camAxis[0]), ry, ch)',
        1,
    )
    # PiP border overlay in bottom-right corner
    tpl = tpl.replace(
        '<div id="info">Camera at line-following tilt, claw raised</div>',
        '<div id="info">Camera at line-following tilt, claw short lift</div>\n'
        '<div id="pipBox" style="position:fixed;right:16px;bottom:16px;width:240px;height:180px;'
        'border:2px solid #22aa55;border-radius:8px;pointer-events:none;box-shadow:0 4px 16px rgba(0,0,0,.45);">'
        '<div id="pipLbl" style="position:absolute;top:4px;left:6px;font:600 11px/1.2 system-ui,sans-serif;'
        'color:#fff;background:rgba(0,0,0,.62);padding:2px 6px;border-radius:4px;">ESP32-CAM POV (OV3660)</div></div>',
        1,
    )

    # Add Camera Pan (-90..+90 deg) slider right below Camera tilt!
    pan_html = """  <div class="row"><label>Camera tilt <span id="tiltV"></span></label>
    <input id="tilt" type="range" min="0" max="85" step="0.5">
    <div class="btns"><button data-tilt="far">Far (34°)</button><button data-tilt="line" id="lineBtn">Line</button><button data-tilt="0">Ahead (0°)</button></div>
  </div>
  <div class="row" id="panRow"><label>Camera pan (Mars Rover) <span id="panV">0°</span></label>
    <input id="pan" type="range" min="-90" max="90" step="1" value="0">
    <div class="btns"><button data-pan="90">Left (+90°)</button><button data-pan="0">Center (0°)</button><button data-pan="-90">Right (-90°)</button></div>
  </div>"""
    tpl = tpl.replace("""  <div class="row"><label>Camera tilt <span id="tiltV"></span></label>
    <input id="tilt" type="range" min="0" max="85" step="0.5">
    <div class="btns"><button data-tilt="far">Far (34°)</button><button data-tilt="line" id="lineBtn">Line</button><button data-tilt="0">Ahead (0°)</button></div>
  </div>""", pan_html, 1)

    # 2b. Wire Optimus geared 4-bar parallel kinematics + Option 2 Center Backhoe Boom + Pan-Tilt Camera + Floor Occlusion Shadow + Live Camera POV
    tpl = tpl.replace(
        'const tiltGs = [], fingers = [], links = [], meshes = [], printed = [], exps = [], items = [];',
        'const tiltGs = [], fingers = [], optRots = [], optJaws = [], links = [], links2 = [], links3 = [], links4 = [], meshes = [], printed = [], exps = [], items = [];\n'
        'const panG = new THREE.Group(); if (G.panAxis) panG.position.set(G.panAxis[0], G.panAxis[1], 0); scene.add(panG);',
        1,
    )
    tpl = tpl.replace(
        """  } else if (p.group === 'link') {
    const h = new THREE.Group(); h.position.set(G.piv[0], p.side * G.linkY, G.piv[1] + (p.upper ? G.linkH : 0)); h.add(m); ex.add(h); scene.add(ex);
    links.push(h);""",
        """  } else if (p.group === 'link') {
    const h = new THREE.Group(); h.position.set(G.piv[0], p.side * G.linkY, G.piv[1] + (p.upper ? G.linkH : 0)); h.add(m); ex.add(h); scene.add(ex);
    links.push(h);
  } else if (p.group === 'link2') {
    const h = new THREE.Group(); h.position.set(G.backhoe.piv[0], 0, G.backhoe.piv[1] + (p.upper ? G.backhoe.linkH : 0)); h.add(m); ex.add(h); scene.add(ex);
    links2.push(h);
  } else if (p.group === 'link3') {
    const h = new THREE.Group(); h.position.set(G.backhoe3.piv[0], 0, G.backhoe3.piv[1] + (p.upper ? G.backhoe3.linkH : 0)); h.add(m); ex.add(h); scene.add(ex);
    links3.push(h);
  } else if (p.group === 'link4') {
    const h = new THREE.Group(); h.position.set(G.backhoe4.piv[0], 0, G.backhoe4.piv[1] + (p.upper ? G.backhoe4.linkH : 0)); h.add(m); ex.add(h); scene.add(ex);
    links4.push(h);""",
        1,
    )
    tpl = tpl.replace(
        'carriage.position.set(G.piv[0] + G.linkL * Math.cos(r) - G.cOff[0], 0, G.piv[1] + G.linkL * Math.sin(r) - G.cOff[1]);',
        "const bh = (typeof variant !== 'undefined' && variant === 'option4' && G.backhoe4) ? G.backhoe4 : ((typeof variant !== 'undefined' && variant === 'option3' && G.backhoe3) ? G.backhoe3 : ((typeof variant !== 'undefined' && variant === 'option2' && G.backhoe) ? G.backhoe : { piv: G.piv, linkL: G.linkL, cOff: G.cOff }));\n"
        "  let rb = r;\n"
        "  if (bh.thetaD !== undefined) rb = Math.max(rb, bh.thetaD * Math.PI / 180);\n"
        "  if (bh.thetaU !== undefined) rb = Math.min(rb, bh.thetaU * Math.PI / 180);\n"
        "  carriage.position.set(bh.piv[0] + bh.linkL * Math.cos(rb) - bh.cOff[0], 0, bh.piv[1] + bh.linkL * Math.sin(rb) - bh.cOff[1]);",
        1,
    )
    tpl = tpl.replace(
        'links.forEach(h => h.rotation.y = -r);',
        'links.forEach(h => h.rotation.y = -r);\n'
        '  const r2 = G.backhoe ? Math.min(G.backhoe.thetaU * D, Math.max(G.backhoe.thetaD * D, r)) : r;\n'
        '  const r3 = G.backhoe3 ? Math.min(G.backhoe3.thetaU * D, Math.max(G.backhoe3.thetaD * D, r)) : r;\n'
        '  const r4 = G.backhoe4 ? Math.min(G.backhoe4.thetaU * D, Math.max(G.backhoe4.thetaD * D, r)) : r;\n'
        '  links2.forEach(h => h.rotation.y = -r2);\n'
        '  links3.forEach(h => h.rotation.y = -r3);\n'
        '  links4.forEach(h => h.rotation.y = -r4);',
        1,
    )
    tpl = tpl.replace(
        """  if (p.group === 'tilt') {
    const t = new THREE.Group(); t.position.set(G.camAxis[0], 0, G.camAxis[1]); t.add(m); ex.add(t); scene.add(ex); tiltGs.push(t);""",
        """  if (p.group === 'tilt') {
    const t = new THREE.Group(); t.position.set(G.camAxis[0], 0, G.camAxis[1]); t.add(m); ex.add(t); scene.add(ex); tiltGs.push(t);
  } else if (p.group === 'pan2') {
    ex.add(m); panG.add(ex);
  } else if (p.group === 'tilt2') {
    const t = new THREE.Group(); t.position.set(G.camAxis2[0] - G.panAxis[0], -G.panAxis[1], G.camAxis2[1]); t.add(m); ex.add(t); panG.add(ex); tiltGs.push(t);""",
        1,
    )
    tpl = tpl.replace(
        'function rayDir(t, u, v) {\n  const th = Math.tan(G.hfov / 2), tv = th / G.aspect, x = 1, y = -u * th, z = v * tv;\n  const d = new THREE.Vector3(x * Math.cos(t) + z * Math.sin(t), y, -x * Math.sin(t) + z * Math.cos(t));\n  return d.normalize();\n}',
        'const Z_AX = new THREE.Vector3(0, 0, 1);\nfunction rayDir(t, u, v, panRad = 0) {\n  const th = Math.tan(G.hfov / 2), tv = th / G.aspect, x = 1, y = -u * th, z = v * tv;\n  const d = new THREE.Vector3(x * Math.cos(t) + z * Math.sin(t), y, -x * Math.sin(t) + z * Math.cos(t));\n  if (panRad) d.applyAxisAngle(Z_AX, panRad);\n  return d.normalize();\n}',
        1,
    )
    tpl = tpl.replace(
        'const lens = new THREE.Vector3(G.camAxis[0] + LX * Math.cos(t) + LZ * Math.sin(t), G.lensY, G.camAxis[1] - LX * Math.sin(t) + LZ * Math.cos(t));',
        "const isO4 = (typeof variant !== 'undefined' && variant === 'option4' && G.camAxis4);\n"
        "  const isO3 = !isO4 && (typeof variant !== 'undefined' && variant === 'option3' && G.camAxis3);\n"
        "  const isO2 = isO4 || isO3 || (typeof variant !== 'undefined' && variant === 'option2' && G.camAxis2);\n"
        "  const ca = isO4 ? G.camAxis4 : (isO3 ? G.camAxis3 : (isO2 ? G.camAxis2 : G.camAxis));\n"
        "  const pa = isO4 ? G.panAxis4 : (isO3 ? G.panAxis3 : G.panAxis);\n"
        "  const panRad = (isO2 && $('pan')) ? (+$('pan').value * D) : 0;\n"
        "  const lx0 = ca[0] + LX * Math.cos(t) + LZ * Math.sin(t), ly0 = G.lensY, lz0 = ca[1] - LX * Math.sin(t) + LZ * Math.cos(t);\n"
        "  const dxp = isO2 ? (lx0 - pa[0]) : 0, dyp = isO2 ? (ly0 - pa[1]) : 0;\n"
        "  const lens = isO2 ? new THREE.Vector3(pa[0] + dxp * Math.cos(panRad) - dyp * Math.sin(panRad), pa[1] + dxp * Math.sin(panRad) + dyp * Math.cos(panRad), lz0)\n"
        "                    : new THREE.Vector3(lx0, ly0, lz0);",
        1,
    )
    tpl = tpl.replace(
        'const d = rayDir(t, u, v), hz = Math.hypot(d.x, d.y);',
        'const d = rayDir(t, u, v, panRad), hz = Math.hypot(d.x, d.y);',
        1,
    )
    # Inject real-time red claw-occlusion shadow projection onto the green floor FOV patch
    old_uv_end = """  for (const c of [[-1, -1], [1, -1], [1, 1], [-1, 1], [0, 0]]) {
    viewG.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([lens, hit(c)]),
      new THREE.LineBasicMaterial({ color: 0x22aa55, transparent: true, opacity: c[0] === 0 ? 0.9 : 0.4 })));
  }
}"""
    new_uv_end = """  for (const c of [[-1, -1], [1, -1], [1, 1], [-1, 1], [0, 0]]) {
    viewG.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([lens, hit(c)]),
      new THREE.LineBasicMaterial({ color: 0x22aa55, transparent: true, opacity: c[0] === 0 ? 0.9 : 0.4 })));
  }
  window._occPct = 0;
  window._camPose = { lens: lens.clone(), look: rayDir(t, 0, 0, panRad) };
  if ($('showShadow') && $('showShadow').checked && items.length) {
    scene.updateMatrixWorld(true);
    const occBoxes = [];
    for (const { p, ex } of items) {
      if (!ex.visible) continue;
      if (p.group === 'tilt' || p.group === 'tilt2' || p.group === 'pan2' || p.kind === 'fastener') continue;
      const nm = (p.name || '').toLowerCase();
      if (nm.includes('cam') || nm.includes('top tilt') || nm.includes('pan')) continue;
      ex.traverse(o => {
        if (o.isMesh && o.visible && o.geometry) {
          if (!o.geometry.boundingBox) o.geometry.computeBoundingBox();
          occBoxes.push({ inv: o.matrixWorld.clone().invert(), box: o.geometry.boundingBox });
        }
      });
    }
    const wRay = new THREE.Ray(), lRay = new THREE.Ray(), hitV = new THREE.Vector3();
    const nu = 18, nv = 12;
    const verts = [];
    let blocked = 0, total = 0;
    for (let i = 0; i < nu; i++) {
      const u0 = -1 + 2 * i / nu, u1 = -1 + 2 * (i + 1) / nu, um = 0.5 * (u0 + u1);
      for (let j = 0; j < nv; j++) {
        const v0 = -1 + 2 * j / nv, v1 = -1 + 2 * (j + 1) / nv, vm = 0.5 * (v0 + v1);
        const d = rayDir(t, um, vm, panRad);
        const fPt = hit([um, vm]);
        const fDist = lens.distanceTo(fPt);
        total++;
        wRay.set(lens, d);
        let hitAny = false;
        for (let k = 0; k < occBoxes.length; k++) {
          lRay.copy(wRay).applyMatrix4(occBoxes[k].inv);
          if (lRay.intersectBox(occBoxes[k].box, hitV)) {
            const dist = hitV.distanceTo(lRay.origin);
            if (dist >= 14 && dist <= fDist - 1) { hitAny = true; break; }
          }
        }
        if (hitAny) {
          blocked++;
          const p00 = hit([u0, v0]), p10 = hit([u1, v0]), p11 = hit([u1, v1]), p01 = hit([u0, v1]);
          verts.push(
            p00.x, p00.y, 0.75, p10.x, p10.y, 0.75, p11.x, p11.y, 0.75,
            p00.x, p00.y, 0.75, p11.x, p11.y, 0.75, p01.x, p01.y, 0.75
          );
        }
      }
    }
    window._occPct = total ? Math.round(100 * blocked / total) : 0;
    if (verts.length) {
      const sg = new THREE.BufferGeometry();
      sg.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
      const sm = new THREE.MeshBasicMaterial({ color: 0xff2828, transparent: true, opacity: 0.58, side: THREE.DoubleSide, depthWrite: false });
      viewG.add(new THREE.Mesh(sg, sm));
    }
  }
}"""
    assert old_uv_end in tpl, 'Could not find updateView end in make_viewer.py TEMPLATE'
    tpl = tpl.replace(old_uv_end, new_uv_end, 1)
    # Show blocked % + LiDAR gap readout in #info and wire showShadow/showPip/showLidar/lidarOnly checkboxes + PiP camera render
    tpl = tpl.replace(
        "$('info').textContent = 'Camera at ' + mode + ', claw ' + (th > 40 ? 'raised' : th < -40 ? 'lowered' : 'moving');",
        "if (typeof updateLidar === 'function') updateLidar();\n"
        "  $('info').textContent = 'Camera at ' + mode + ', claw ' + (th >= 55 ? 'stowed' : th > 35 ? 'raised' : th < -40 ? 'lowered' : th <= -25 ? 'short lift' : 'moving')"
        " + ($('showShadow') && $('showShadow').checked ? '  ·  ' + (window._occPct || 0) + '% floor view blocked' : '')"
        " + (window._lidarHud ? '  ·  ' + window._lidarHud : '');",
        1,
    )
    tpl = tpl.replace(
        'tiltGs.forEach(g => g.rotation.y = t * D);',
        "tiltGs.forEach(g => g.rotation.y = t * D);\n"
        "  const pv = $('pan') ? +$('pan').value : 0;\n"
        "  panG.rotation.z = pv * D;\n"
        "  if ($('panV')) $('panV').textContent = (pv > 0 ? '+' : '') + pv + '°';",
        1,
    )
    tpl = tpl.replace(
        "[tilt, lift, fing, expl].forEach(e => e.addEventListener('input', apply));",
        "let _rafApply = 0;\nconst schedApply = () => { if (!_rafApply) _rafApply = requestAnimationFrame(() => { _rafApply = 0; apply(); }); };\n"
        "[tilt, $('pan'), lift, fing, expl].filter(Boolean).forEach(e => e.addEventListener('input', schedApply));\n"
        "document.querySelectorAll('[data-pan]').forEach(b => b.onclick = () => { $('pan').value = +b.dataset.pan; apply(); });\n"
        "// Keyboard teleop controls: Arrows = Pan/Tilt camera, W/S = Lift arm, A/D = Open/Close jaws, C = Center, I/J/K/L = Drive in Arena\n"
        "addEventListener('keydown', e => {\n"
        "  if (e.target && /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName)) return;\n"
        "  const clamp = (el, d) => { el.value = Math.max(+el.min, Math.min(+el.max, +el.value + d)); };\n"
        "  let used = true;\n"
        "  if (e.key === 'ArrowLeft' && $('pan')) clamp($('pan'), +5);\n"
        "  else if (e.key === 'ArrowRight' && $('pan')) clamp($('pan'), -5);\n"
        "  else if (e.key === 'ArrowUp') clamp(tilt, -3);\n"
        "  else if (e.key === 'ArrowDown') clamp(tilt, +3);\n"
        "  else if (e.key === 'w' || e.key === 'W') clamp(lift, +4);\n"
        "  else if (e.key === 's' || e.key === 'S') clamp(lift, -4);\n"
        "  else if (e.key === 'a' || e.key === 'A') clamp(fing, +4);\n"
        "  else if (e.key === 'd' || e.key === 'D') clamp(fing, -4);\n"
        "  else if (e.key === 'c' || e.key === 'C') { if ($('pan')) $('pan').value = 0; tilt.value = G.tiltLine; }\n"
        "  else if (arena.visible && window._robotPose && /^(i|k|j|l)$/i.test(e.key)) {\n"
        "    const k = e.key.toLowerCase(), p = window._robotPose;\n"
        "    if (k === 'i' || k === 'k') { const step = k === 'i' ? 0.030 : -0.030; p.x += step * Math.cos(p.yaw * D); p.y += step * Math.sin(p.yaw * D); }\n"
        "    else if (k === 'j') p.yaw += 8;\n"
        "    else if (k === 'l') p.yaw -= 8;\n"
        "    placeArena(p.x, p.y, p.yaw);\n"
        "  }\n"
        "  else used = false;\n"
        "  if (used) { e.preventDefault(); schedApply(); }\n"
        "});",
        1,
    )
    tpl = tpl.replace(
        "$('showView').onchange = apply;",
        "$('showView').onchange = apply;\n$('showShadow').onchange = apply;\n$('showPip').onchange = () => { $('pipBox').style.display = $('showPip').checked ? 'block' : 'none'; };",
        1,
    )
    tpl = tpl.replace(
        '(function loop() { requestAnimationFrame(loop); controls.update(); renderer.render(scene, camera); })();',
        """const pipCam = new THREE.PerspectiveCamera(2 * Math.atan(Math.tan(G.hfov / 2) / G.aspect) * 180 / Math.PI, G.aspect, 12, 3000);
pipCam.up.set(0, 0, 1);
(function loop() {
  requestAnimationFrame(loop);
  controls.update();
  const w = innerWidth, h = innerHeight;
  renderer.setScissorTest(false);
  renderer.setViewport(0, 0, w, h);
  renderer.render(scene, camera);
  if ($('showPip') && $('showPip').checked && window._camPose) {
    const pw = 240, ph = 180, pad = 16;
    const { lens, look } = window._camPose;
    pipCam.position.copy(lens).addScaledVector(look, 10);
    pipCam.lookAt(lens.clone().addScaledVector(look, 300));
    const prevVis = viewG.visible, prevLim = limitBox.visible, prevRul = ruler.visible;
    viewG.visible = false; limitBox.visible = false; ruler.visible = false;
    renderer.setScissorTest(true);
    renderer.setScissor(w - pw - pad, pad, pw, ph);
    renderer.setViewport(w - pw - pad, pad, pw, ph);
    renderer.clearDepth();
    renderer.render(scene, pipCam);
    renderer.setScissorTest(false);
    viewG.visible = prevVis; limitBox.visible = prevLim; ruler.visible = prevRul;
  }
})();""",
        1,
    )
    tpl = tpl.replace(
        """  } else if (p.group === 'finger') {
    const h = new THREE.Group(); h.position.set(G.hinge[0], p.side * G.hinge[1], 0); h.add(m); ex.add(h); carriage.add(ex);
    ex.userData.ex = p.ex.map((v, i) => v - CARRIAGE_EX[i]);
    fingers.push({ g: h, side: p.side });""",
        """  } else if (p.group === 'finger') {
    const h = new THREE.Group(); h.position.set(G.hinge[0], p.side * G.hinge[1], 0); h.add(m); ex.add(h); carriage.add(ex);
    ex.userData.ex = p.ex.map((v, i) => v - CARRIAGE_EX[i]);
    fingers.push({ g: h, side: p.side });
  } else if (p.group === 'opt_rot') {
    const h = new THREE.Group(); h.position.set(...p.piv); h.add(m); ex.add(h); carriage.add(ex);
    ex.userData.ex = p.ex.map((v, i) => v - CARRIAGE_EX[i]);
    optRots.push({ g: h, ratio: p.ratio, phase: p.phase });
  } else if (p.group === 'opt_jaw') {
    const h = new THREE.Group(); h.add(m); ex.add(h); carriage.add(ex);
    ex.userData.ex = p.ex.map((v, i) => v - CARRIAGE_EX[i]);
    optJaws.push({ g: h, side: p.side });""",
        1,
    )
    tpl = tpl.replace(
        'fingers.forEach(f => f.g.rotation.z = f.side * ph * D);',
        """fingers.forEach(f => f.g.rotation.z = f.side * ph * D);
  if (G.optimus) {
    const u = Math.max(0, Math.min(1, (ph - G.fingerClosed) / (G.fingerOpen - G.fingerClosed)));
    const aDeg = G.optimus.aClosed + u * (G.optimus.aOpen - G.optimus.aClosed);
    const aRad = aDeg * D;
    optRots.forEach(o => o.g.rotation.z = (o.ratio * aDeg + o.phase) * D);
    optJaws.forEach(j => j.g.position.set(
      G.optimus.xMas + G.optimus.lArm * Math.cos(aRad),
      j.side * (G.optimus.yMas + G.optimus.lArm * Math.sin(aRad)), 0));
  }""",
        1,
    )

    # 3. Add FEA details drawer next to the BOM drawer
    fea_drawer = """  <details id="bomBox"><summary style="cursor:pointer;font-weight:600;font-size:13px">Parts list for this layout</summary>
    <div id="bom" class="sub" style="margin-top:6px"></div></details>
  <details id="feaBox" style="margin-top:8px"><summary style="cursor:pointer;font-weight:600;font-size:13px">FEA stress &amp; optimization summary</summary>
    <div id="feaDetails" class="sub" style="margin-top:6px"></div></details>"""
    tpl = tpl.replace("""  <details id="bomBox"><summary style="cursor:pointer;font-weight:600;font-size:13px">Parts list for this layout</summary>
    <div id="bom" class="sub" style="margin-top:6px"></div></details>""", fea_drawer, 1)

    # 4. Inject FEA JSON constant and wire variant tab filtering into vis()
    tpl = tpl.replace('const BOM = /*BOM*/;', 'const BOM = /*BOM*/;\nconst FEA = /*FEA*/;', 1)
    old_vis = """let hw = false;
function vis() {
  const L = $('lay').value, showE = $('showBoards').checked, showS = $('showScrews').checked;
  for (const { p, ex } of items) {
    let v = !p.layout || p.layout === L;
    if (p.kind === 'elec') v = v && showE;
    if (p.kind === 'fastener') v = v && showS;
    if (hw && (p.group === 'carriage' || p.group === 'finger' || p.group === 'link')) v = false;
    ex.visible = v;
  }
  const b = BOM[L];
  $('layNote').textContent = b.note;
  const list = (t, a) => '<b>' + t + '</b><ul>' + a.map(x => '<li>' + x + '</li>').join('') + '</ul>';
  $('bom').innerHTML = list('Printed', b.printed) + list('Bought', b.electronics) + list('Screws, nuts, standoffs, ties', b.fasteners);
}"""
    new_vis = """let hw = false, variant = 'option4';
function renderFeaCard(L) {
  if (variant === 'option4') {
    $('feaCard').innerHTML =
      '<b>Design 4: Ultra-Compact "Pocket Rover" (90 mm body / 108 mm width)</b><br>' +
      'Stowed: <b>168.5 × 108.0 × 177.5 mm</b> (-16 mm shorter, -16 mm narrower vs D3!)<br>' +
      'Vertical 70×90 dot-board + sideways 2×18650 + 3D-printed BMS/XL4015/TB6612 mounts<br>' +
      'Spin dia: <b>189.7 mm</b> (24 mm/side in 238 mm cell!) · <b>0 sweep hits</b> · <b>0 collisions</b>';
    return;
  }
  if (variant === 'option3') {
    $('feaCard').innerHTML =
      '<b>Design 3: Production Ultra-Slim 124 mm Mars Rover</b><br>' +
      'Stowed: <b>184.5 × 124.0 × 177.5 mm</b> · Mass: <b>444.1 g</b> · CoG: <b>-16.4 mm</b> (zero nose-dive)<br>' +
      'Printed PCB card-slots + 4× M3 XL4015 wall · Roof OLED + Joystick · Seamless rear mesh<br>' +
      'Both Stowed (+62° Closed) &amp; Ready (-48° Open): <b>0 mm³ ds_f cone hit</b> · <b>0 collisions</b>';
    return;
  }
  if (variant === 'option2') {
    $('feaCard').innerHTML =
      '<b>Design 2: Mars Rover (153 mm wide) — Center Backhoe + Mastcam-Z</b><br>' +
      'Single-column Mastcam-Z neck at (40, 0, 126) mm (zero goalpost legs!)<br>' +
      'Track: <b>139 mm</b> · Width: <b>153 mm</b> · 238 mm spin clearance: <b>5.5 mm/side</b> · <b>0 collisions</b>';
    return;
  }
  if (variant === 'optimus') {
    $('feaCard').innerHTML =
      '<b>Optimus Geared 4-Bar Parallel Hand</b><br>' +
      '1× MG90S (12T→20T, 1.67× torque) · Printed: <b>16.9 g</b><br>' +
      'Parallel gap: <b>21.6 – 57.6 mm</b> (50 mm Cube &amp; Cyl)<br>' +
      'Every nut captive in a hex pocket · check_collisions: 0 hits';
    return;
  }
  if (!FEA || !FEA.mass_cog) { $('feaCard').textContent = 'Switch tabs to compare Normal, Optimized, and Optimus Hand.'; return; }
  const mc = FEA.mass_cog[variant][L];
  const mcN = FEA.mass_cog.normal[L], mcO = FEA.mass_cog.optimized[L];
  const dPrint = (100 * (mcO.printed_g - mcN.printed_g) / mcN.printed_g).toFixed(1);
  const minFos = Math.min(...FEA.parts.map(r => variant === 'optimized' ? r.opt_fos : r.orig_fos));
  const tag = variant === 'optimized' ? 'Topology Optimized (FEA validated)' : 'Normal (baseline)';
  $('feaCard').innerHTML =
    '<b>' + tag + '</b><br>' +
    'Total: <b>' + mc.total_g + ' g</b> · Printed: <b>' + mc.printed_g + ' g</b>' +
    (variant === 'optimized' ? ' (' + dPrint + '%)' : '') + '<br>' +
    'CoG x: <b>' + (mc.cog_mm[0] >= 0 ? '+' : '') + mc.cog_mm[0].toFixed(1) + ' mm</b> · Min FoS (3g): <b>' + minFos.toFixed(1) + '</b>';
  let rows = '<table id="feaTbl"><tr><th>Part</th><th>Δg</th><th>vM</th><th>FoS</th></tr>';
  for (const r of FEA.parts) {
    const vm = variant === 'optimized' ? r.opt_vm_mpa : r.orig_vm_mpa;
    const fos = variant === 'optimized' ? r.opt_fos : r.orig_fos;
    rows += '<tr><td>' + r.part.replace(/_/g, ' ') + '</td><td>' + (r.delta_pct ? r.delta_pct + '%' : 'solid') +
            '</td><td>' + vm.toFixed(1) + '</td><td>' + fos.toFixed(1) + '</td></tr>';
  }
  rows += '</table>';
  $('feaDetails').innerHTML = rows + '<div style="margin-top:4px">3D H8 anisotropic FDM PLA FEA (3g shock + grip/torque). Collisions: 0.</div>';
}
function matchVar(pv, cur) {
  if (!pv) return true;
  return Array.isArray(pv) ? pv.includes(cur) : pv === cur;
}
function vis() {
  const L = $('lay').value, showE = $('showBoards').checked, showS = $('showScrews').checked;
  for (const { p, ex } of items) {
    let v = (!p.layout || p.layout === L) && matchVar(p.variant, variant);
    if (p.kind === 'elec') v = v && showE;
    if (p.kind === 'fastener') v = v && showS;
    if (p.name === 'top cover' || p.name === 'screws: top cover' || p.name.includes('slim top cover') || p.name.includes('compact top cover')) v = v && $('showCover').checked && !hw;
    if (hw && (p.group === 'carriage' || p.group === 'finger' || p.group === 'link' || p.group === 'link2' || p.group === 'link3' || p.group === 'link4' || p.group === 'opt_rot' || p.group === 'opt_jaw')) v = false;
    ex.visible = v;
  }
  if (typeof panG !== 'undefined' && G.panAxis && G.panAxis3) {
    const pa = (variant === 'option4' && G.panAxis4) ? G.panAxis4 : ((variant === 'option3') ? G.panAxis3 : G.panAxis);
    panG.position.set(pa[0], pa[1], 0);
  }
  if (typeof limitBox !== 'undefined') limitBox.position.x = (variant === 'option4') ? -10.0 : ((variant === 'option3') ? -19.5 : 0.0);
  const b = BOM[L];
  $('layNote').textContent = b.note;
  const list = (t, a) => '<b>' + t + '</b><ul>' + a.map(x => '<li>' + x + '</li>').join('') + '</ul>';
  $('bom').innerHTML = list('Printed (' + (variant === 'normal' ? 'chassis/' : 'chassis_optimized/') + ')', b.printed)
                     + list('Bought', b.electronics) + list('Screws, nuts, standoffs, ties', b.fasteners);
  renderFeaCard(L);
}
$('showCover').onchange = vis;
document.querySelectorAll('.tab').forEach(btn => btn.onclick = () => {
  variant = btn.dataset.variant;
  document.querySelectorAll('.tab').forEach(b => b.classList.toggle('active', b === btn));
  vis();
  apply();
});"""
    assert old_vis in tpl, 'Could not find vis() block in make_viewer.py TEMPLATE'
    tpl = tpl.replace(old_vis, new_vis, 1)

    # Inject Live 3D Robot-Perspective LiDAR Map engine (8x VL53L0X + 20-ray OV3660 Virtual LiDAR + persistent 3D voxel map!)
    lidar_js = """
// ---- Live 3D Robot-Perspective LiDAR Map (8x VL53L0X + 20-ray OV3660 Virtual LiDAR + Persistent 3D Occupancy Voxels) ----
const ARENA_OBS = ARENA.filter(o => (o.box && o.box[2] > 8) || o.cyl).map(o => {
  const lum = 0.299 * o.c[0] + 0.587 * o.c[1] + 0.114 * o.c[2];
  return { t: o.t, box: o.box, cyl: o.cyl, dark: lum < 0.22, name: o.name || '' };
});
const arenaSolidMeshes = [];
arena.traverse(o => { if (o.isMesh) arenaSolidMeshes.push(o); });
const lidarG = new THREE.Group(); scene.add(lidarG);
const lidarMapG = new THREE.Group(); arena.add(lidarMapG);
const lidarHitCells = new Map(), lidarFreeCells = new Map();
const trailPts = [];
let trailLine = null;
const voxHitGeo = new THREE.BoxGeometry(22, 22, 54);
const voxHitMatDark = new THREE.MeshLambertMaterial({ color: 0xff2d55, emissive: 0x550818, transparent: true, opacity: 0.90 });
const voxHitMatWall = new THREE.MeshLambertMaterial({ color: 0xff8c1a, emissive: 0x441a00, transparent: true, opacity: 0.85 });
const voxFreeGeo = new THREE.PlaneGeometry(23, 23);
const voxFreeMat = new THREE.MeshBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.26, side: THREE.DoubleSide, depthWrite: false });
const hitOrbGeo = new THREE.SphereGeometry(5.5, 10, 10);
const hitOrbMat = new THREE.MeshBasicMaterial({ color: 0xff3b30 });
const camOrbMat = new THREE.MeshBasicMaterial({ color: 0xf43f5e });

function clearLidarMap() {
  lidarMapG.clear();
  lidarHitCells.clear();
  lidarFreeCells.clear();
  trailPts.length = 0;
  trailLine = null;
}
function raycastArena2D(ox, oy, dx, dy, maxR, zCheck, useDarkCap) {
  let bestT = maxR, hitDark = false, didHit = false;
  for (let i = 0; i < ARENA_OBS.length; i++) {
    const o = ARENA_OBS[i];
    if (o.box) {
      const hz = o.box[2] * 0.5;
      if (zCheck < o.t[2] - hz - 2 || zCheck > o.t[2] + hz + 2) continue;
      const hx = o.box[0] * 0.5, hy = o.box[1] * 0.5;
      const minX = o.t[0] - hx, maxX = o.t[0] + hx, minY = o.t[1] - hy, maxY = o.t[1] + hy;
      let tmin = 0, tmax = bestT;
      if (Math.abs(dx) < 1e-8) { if (ox < minX || ox > maxX) continue; }
      else {
        let t1 = (minX - ox) / dx, t2 = (maxX - ox) / dx;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
        tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2);
        if (tmin > tmax) continue;
      }
      if (Math.abs(dy) < 1e-8) { if (oy < minY || oy > maxY) continue; }
      else {
        let t1 = (minY - oy) / dy, t2 = (maxY - oy) / dy;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
        tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2);
        if (tmin > tmax) continue;
      }
      if (tmin > 1 && tmin < bestT) {
        if (useDarkCap && o.dark && tmin > 420) continue; // realistic VL53L0X matte-black range cap!
        bestT = tmin; hitDark = o.dark; didHit = true;
      }
    } else if (o.cyl) {
      const hz = o.cyl[1] * 0.5;
      if (zCheck < o.t[2] - hz - 2 || zCheck > o.t[2] + hz + 2) continue;
      const fx = ox - o.t[0], fy = oy - o.t[1], r = o.cyl[0];
      const b = 2 * (fx * dx + fy * dy), c = fx * fx + fy * fy - r * r;
      const disc = b * b - 4 * c;
      if (disc < 0) continue;
      const t1 = (-b - Math.sqrt(disc)) * 0.5;
      if (t1 > 1 && t1 < bestT) {
        if (useDarkCap && o.dark && t1 > 420) continue;
        bestT = t1; hitDark = o.dark; didHit = true;
      }
    }
  }
  return { dist: bestT, hit: didHit, dark: hitDark };
}
function addMapHit(wx, wy, dark) {
  const gx = Math.round(wx / 25), gy = Math.round(wy / 25), key = gx + ',' + gy;
  if (lidarHitCells.has(key)) return;
  const m = new THREE.Mesh(voxHitGeo, dark ? voxHitMatDark : voxHitMatWall);
  m.position.set(gx * 25, gy * 25, 28);
  lidarMapG.add(m);
  lidarHitCells.set(key, m);
}
function addMapFree(wx, wy) {
  const gx = Math.round(wx / 25), gy = Math.round(wy / 25), key = gx + ',' + gy;
  if (lidarFreeCells.has(key) || lidarHitCells.has(key)) return;
  const m = new THREE.Mesh(voxFreeGeo, voxFreeMat);
  m.position.set(gx * 25, gy * 25, 1.4);
  lidarMapG.add(m);
  lidarFreeCells.set(key, m);
}
function setSensorOnlyMode(only) {
  for (const m of arenaSolidMeshes) {
    m.material.transparent = only;
    m.material.opacity = only ? 0.08 : 1.0;
    m.material.depthWrite = !only;
  }
}
function updateLidar() {
  lidarG.clear();
  window._lidarHud = '';
  const show = $('showLidar') && $('showLidar').checked && arena.visible && window._robotPose && +expl.value < 2;
  lidarG.visible = show;
  lidarMapG.visible = show;
  if (!show) { setSensorOnlyMode(false); return; }
  setSensorOnlyMode($('lidarOnly') && $('lidarOnly').checked);

  const p = window._robotPose;
  const yawR = p.yaw * D, cy = Math.cos(yawR), sy = Math.sin(yawR);
  const wx0 = p.x * 1000, wy0 = p.y * 1000;
  const toWorld = (rx, ry) => [wx0 + cy * rx - sy * ry, wy0 + sy * rx + cy * ry];

  // Record breadcrumb trail in arena frame
  const lastT = trailPts.length ? trailPts[trailPts.length - 1] : null;
  if (!lastT || Math.hypot(wx0 - lastT.x, wy0 - lastT.y) > 15) {
    trailPts.push(new THREE.Vector3(wx0, wy0, 3.5));
    if (trailLine) lidarMapG.remove(trailLine);
    if (trailPts.length >= 2) {
      trailLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(trailPts),
        new THREE.LineBasicMaterial({ color: 0xfacc15 }));
      lidarMapG.add(trailLine);
    }
  }

  // 1. 8x Real VL53L0X Laser Beams (z = 45 mm, honoring 42 cm matte-black cap & 120 cm white wall cap)
  const tofs = (variant === 'option4' && G.tof4) ? G.tof4 : ((variant === 'option3' && G.tof3) ? G.tof3 : (G.tof2 || []));
  const zT = G.tofZ || 45;
  let minTof = 9999;
  for (const [nm, sx, sy0, tyaw] of tofs) {
    const rad = tyaw * D, rdx = Math.cos(rad), rdy = Math.sin(rad);
    const [sox, soy] = toWorld(sx, sy0);
    const wdx = cy * rdx - sy * rdy, wdy = sy * rdx + cy * rdy;
    const res = raycastArena2D(sox, soy, wdx, wdy, 1200, zT, true);
    const ex = sx + rdx * res.dist, ey = sy0 + rdy * res.dist;
    const col = res.hit ? (res.dist < 160 ? 0xff2222 : 0xff6b2b) : 0x22d3ee;
    lidarG.add(new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(sx, sy0, zT), new THREE.Vector3(ex, ey, zT)]),
      new THREE.LineBasicMaterial({ color: col })
    ));
    if (res.hit) {
      minTof = Math.min(minTof, res.dist);
      const orb = new THREE.Mesh(hitOrbGeo, hitOrbMat);
      orb.position.set(ex, ey, zT);
      lidarG.add(orb);
      const lbl = label(Math.round(res.dist / 10) + 'cm', 30);
      lbl.position.set(ex, ey, zT + 14);
      lidarG.add(lbl);
      addMapHit(sox + wdx * res.dist, soy + wdy * res.dist, res.dark);
    }
    for (let s = 50; s < res.dist - 25; s += 35) addMapFree(sox + wdx * s, soy + wdy * s);
  }

  // 2. 20-Ray OV3660 Camera Virtual LiDAR Fan (-33..+33 deg around current Camera Pan!)
  const panDeg = $('pan') ? +$('pan').value : 0;
  const NRAY = 20, HALF_FOV = 33.0, MAX_CAM = 680.0;
  const camDists = [], camAngs = [];
  const fanPts = [];
  for (let i = 0; i < NRAY; i++) {
    const aDeg = panDeg - HALF_FOV + (2 * HALF_FOV) * (i + 0.5) / NRAY;
    const aRad = aDeg * D, rdx = Math.cos(aRad), rdy = Math.sin(aRad);
    const [sox, soy] = toWorld(40, 0);
    const wdx = cy * rdx - sy * rdy, wdy = sy * rdx + cy * rdy;
    const res = raycastArena2D(sox, soy, wdx, wdy, MAX_CAM, 25, false); // camera sees black cubes cleanly at full 68 cm!
    camDists.push(res.dist); camAngs.push(aDeg);
    const ex = 40 + rdx * res.dist, ey = rdy * res.dist;
    fanPts.push(new THREE.Vector3(40, 0, 5), new THREE.Vector3(ex, ey, 5));
    if (res.hit) {
      const orb = new THREE.Mesh(hitOrbGeo, camOrbMat);
      orb.scale.set(0.65, 0.65, 0.65);
      orb.position.set(ex, ey, 10);
      lidarG.add(orb);
      addMapHit(sox + wdx * res.dist, soy + wdy * res.dist, res.dark);
    }
    for (let s = 80; s < res.dist - 20; s += 32) addMapFree(sox + wdx * s, soy + wdy * s);
  }
  lidarG.add(new THREE.LineSegments(
    new THREE.BufferGeometry().setFromPoints(fanPts),
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.45 })
  ));

  // 3. Widest Passable Corridor (>= 180 mm) matching esp32cam/src/vision_cv.cpp!
  const stepRad = (2 * HALF_FOV * D) / NRAY;
  let bestScore = -1, bestAng = panDeg, bestDepth = 0, bestI = 0, bestW = 1;
  for (let i = 0; i < NRAY; i++) {
    let minD = camDists[i];
    for (let j = i; j < NRAY; j++) {
      minD = Math.min(minD, camDists[j]);
      const span = (j - i + 1) * stepRad * minD;
      if (span >= 180) {
        const mid = 0.5 * (camAngs[i] + camAngs[j]);
        const score = minD - Math.abs(mid - panDeg) * 1.5;
        if (score > bestScore) { bestScore = score; bestAng = mid; bestDepth = minD; bestI = i; bestW = j - i + 1; }
      }
    }
  }
  if (bestDepth > 120) {
    const ar = bestAng * D, halfW = 75;
    const nx = -Math.sin(ar) * halfW, ny = Math.cos(ar) * halfW;
    const gx = 40 + Math.cos(ar) * bestDepth, gy = Math.sin(ar) * bestDepth;
    const cVerts = new Float32Array([
      40 + nx, ny, 3.0,  40 - nx, -ny, 3.0,  gx - nx, gy - ny, 3.0,
      40 + nx, ny, 3.0,  gx - nx, gy - ny, 3.0,  gx + nx, gy + ny, 3.0,
    ]);
    const cg = new THREE.BufferGeometry();
    cg.setAttribute('position', new THREE.BufferAttribute(cVerts, 3));
    lidarG.add(new THREE.Mesh(cg, new THREE.MeshBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.34, side: THREE.DoubleSide, depthWrite: false })));
    lidarG.add(new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(40, 0, 12), new THREE.Vector3(gx, gy, 12)]),
      new THREE.LineBasicMaterial({ color: 0x4ade80 })
    ));
    window._lidarHud = 'LiDAR Best Gap: ' + (bestAng >= 0 ? '+' : '') + bestAng.toFixed(0) + '° (' + Math.round(bestDepth / 10) + 'cm) · Map: ' + lidarHitCells.size + ' voxels';
  } else {
    window._lidarHud = 'LiDAR Tight! Min ToF: ' + Math.round(minTof / 10) + 'cm · Map: ' + lidarHitCells.size + ' voxels';
  }
}
VIEWS.lidar = [[-220, -55, 195], [270, 0, 45]];
$('showLidar').onchange = () => {
  if ($('showLidar').checked && !arena.visible) { $('scn').value = 'start'; setScene('start'); setView('lidar'); }
  else apply();
};
$('lidarOnly').onchange = apply;
$('btnLidarT1').onclick = () => { clearLidarMap(); $('showLidar').checked = true; $('scn').value = 'start'; setScene('start'); setView('lidar'); };
$('btnLidarT2').onclick = () => { clearLidarMap(); $('showLidar').checked = true; $('scn').value = 'maze'; setScene('maze'); setView('lidar'); };
$('btnLidarPov').onclick = () => { if (!arena.visible) { $('scn').value = 'start'; setScene('start'); } setView('lidar'); };
$('btnClearMap').onclick = () => { clearLidarMap(); apply(); };
"""
    tpl = tpl.replace(
        "function placeArena(x, y, yawDeg) {   // robot pose in the arena -> the arena moves the other way\n"
        "  const a = -yawDeg * D, c = Math.cos(a), s = Math.sin(a), X = x * 1000, Y = y * 1000;\n"
        "  arena.rotation.z = a;\n"
        "  arena.position.set(-(c * X - s * Y), -(s * X + c * Y), 0);\n"
        "}",
        "function placeArena(x, y, yawDeg) {   // robot pose in the arena -> the arena moves the other way\n"
        "  window._robotPose = { x, y, yaw: yawDeg };\n"
        "  const a = -yawDeg * D, c = Math.cos(a), s = Math.sin(a), X = x * 1000, Y = y * 1000;\n"
        "  arena.rotation.z = a;\n"
        "  arena.position.set(-(c * X - s * Y), -(s * X + c * Y), 0);\n"
        "}",
        1,
    )
    tpl = tpl.replace(
        "document.querySelectorAll('[data-view]').forEach(b => b.onclick = () => setView(b.dataset.view));",
        "document.querySelectorAll('[data-view]').forEach(b => b.onclick = () => setView(b.dataset.view));\n" + lidar_js,
        1,
    )
    tpl = tpl.replace(
        "  if (on) {\n    const sc = SCENES[k]; placeArena(...sc.pose);",
        "  if (on) {\n    if (typeof clearLidarMap === 'function') clearLidarMap();\n    const sc = SCENES[k]; placeArena(...sc.pose);",
        1,
    )
    # Hide lidarG & lidarMapG inside the bottom-right ESP32-CAM PiP so PiP stays a clean raw camera feed!
    tpl = tpl.replace(
        "const prevVis = viewG.visible, prevLim = limitBox.visible, prevRul = ruler.visible;\n"
        "    viewG.visible = false; limitBox.visible = false; ruler.visible = false;",
        "const prevVis = viewG.visible, prevLim = limitBox.visible, prevRul = ruler.visible, prevLid = lidarG.visible, prevMap = lidarMapG.visible;\n"
        "    viewG.visible = false; limitBox.visible = false; ruler.visible = false; lidarG.visible = false; lidarMapG.visible = false;",
        1,
    )
    tpl = tpl.replace(
        "viewG.visible = prevVis; limitBox.visible = prevLim; ruler.visible = prevRul;",
        "viewG.visible = prevVis; limitBox.visible = prevLim; ruler.visible = prevRul; lidarG.visible = prevLid; lidarMapG.visible = prevMap;",
        1,
    )

    # Fix raycasting click-to-name so hidden tab meshes aren't picked!
    tpl = tpl.replace(
        'const hits = ray.intersectObjects(meshes);',
        'const hits = ray.intersectObjects(meshes).filter(h => { let o = h.object; while (o) { if (!o.visible) return false; o = o.parent; } return true; });',
        1,
    )

    html = (tpl.replace('/*PARTS*/', json.dumps(parts)).replace('/*GEO*/', json.dumps(geo))
            .replace('/*ARENA*/', json.dumps(ar)).replace('/*SCENES*/', json.dumps(mv.SCENES))
            .replace('/*BOM*/', json.dumps(bom)).replace('/*FEA*/', json.dumps(fea)))

    for out_html in (OUT / 'robot_assembly.html', CHASSIS_DIR / 'robot_assembly.html'):
        out_html.write_text(html, encoding='utf-8')
        print(f'{len(parts)} parts (Optimus Hand build) -> {out_html} ({out_html.stat().st_size / 1e6:.2f} MB)')


if __name__ == '__main__':
    main()
