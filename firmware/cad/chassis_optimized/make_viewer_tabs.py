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
        filtered.append(dict(p_, variant='optimus' if is_opt1_only else None))

    # Option 2: Dedicated Clean Electronics Deck + Center Backhoe Boom + Compact Wrist + Mars Rover Mast!
    for L in LAYOUTS:
        filtered.append(part('Option 2 electronics deck (clean Mars Rover)', opt2.make_option2_deck2(L), PRINTED,
                             kind='printed', layout=L, ex=explode('electronics deck'), variant='option2'))
    filtered.append(part('Option 2 backhoe pedestal (center)', opt2.make_backhoe_pedestal(), '#3f74c9', kind='printed',
                         ex=(0, 0, 48), variant='option2'))
    filtered.append(part('Option 2 fasteners (pedestal, mast & lift)', opt2.option2_static_fasteners(), STEEL,
                         kind='fastener', ex=(0, 0, 52), variant='option2'))
    filtered.append(part('Option 2 backhoe lift servo (MG90S)', opt2.backhoe_lift_servo(), '#2b303a', kind='bought',
                         ex=(0, -18, 48), variant='option2'))
    filtered.append(part('Option 2 backhoe boom lower (servo driven)', opt2.make_boom_link(servo=True), '#ff7a00', 'link2', upper=False, kind='printed',
                         ex=(20, 0, 28), variant='option2'))
    filtered.append(part('Option 2 backhoe lift horn (MG90S)', opt2.backhoe_lift_horn(), '#f1f5f9', 'link2', upper=False, kind='bought',
                         ex=(20, -4, 28), variant='option2'))
    filtered.append(part('Option 2 backhoe boom upper', opt2.make_boom_link(servo=False), '#ff7a00', 'link2', upper=True, kind='printed',
                         ex=(20, 0, 42), variant='option2'))
    filtered.append(part('Option 2 compact center wrist', opt2.make_center_wrist(), '#d63638', 'carriage', kind='printed',
                         ex=explode('claw carriage'), variant='option2'))
    filtered.append(part('Option 2 wrist M3 pivot bolts & nylocs', opt2.option2_wrist_fasteners(), STEEL, 'carriage',
                         kind='fastener', ex=explode('claw carriage'), variant='option2'))
    filtered.append(part('Option 2 pan base (Mars Rover neck)', opt2.make_pan_base(), '#ff7a00', kind='printed',
                         ex=(0, 0, 56), variant='option2'))
    filtered.append(part('Option 2 camera pan servo (SG90)', opt2.pan_servo_body(), SG90_COL, kind='bought',
                         ex=(0, 0, 62), variant='option2'))
    filtered.append(part('Option 2 pan-tilt yoke (rotating)', opt2.make_top_cam_arch().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]),
                         '#ff7a00', 'pan2', kind='printed', ex=(0, 0, 70), variant='option2'))
    filtered.append(part('Option 2 camera tilt servo (SG90)', opt2.top_tilt_servo().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]),
                         SG90_COL, 'pan2', kind='bought', ex=(0, 0, 70), variant='option2'))
    # audit: the parts the Option 2 model was missing (screws, pan horn)
    filtered.append(part('Option 2 lift horn screws', opt2.option2_boom_fasteners(), STEEL, 'link2', upper=False,
                         kind='fastener', ex=(20, -4, 28), variant='option2'))
    filtered.append(part('Option 2 pan servo horn', opt2.pan_horn().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]), '#f2f2f2',
                         'pan2', kind='bought', ex=(0, 0, 70), variant='option2'))
    filtered.append(part('Option 2 pan horn + tilt servo screws', opt2.pan_turning_fasteners().translate([-opt2.PAN_X, -opt2.PAN_Y, 0]),
                         STEEL, 'pan2', kind='fastener', ex=(0, 0, 70), variant='option2'))
    filtered.append(part('Option 2 pan servo ear screws', opt2.pan_servo_ear_screws(), STEEL, kind='fastener',
                         ex=(0, 0, 62), variant='option2'))
    filtered.append(part('Option 2 camera horn screws', ch.union([m for _, m in cam.tilt_fasteners()]), STEEL, 'tilt2',
                         kind='fastener', ex=(10, 0, 78), variant='option2'))
    for n, m, c in cam.tilt_parts():
        filtered.append(part(f'Option 2 {n} (pan-tilt)', m, c, 'tilt2',
                             kind='printed' if n in ('camera pocket', 'camera cover') else 'bought',
                             ex=(10, 0, 78), variant='option2'))
    parts = filtered
    return parts, bom


def main():
    parts, bom = build_parts()
    geo = dict(
        camAxis=[cam.AX, cam.AZ], camAxis2=[opt2.AX2, opt2.AZ2], panAxis=[opt2.PAN_X, opt2.PAN_Y, opt2.PAN_Z],
        lens=list(cam.LENS), lensY=cam.LENS_Y, hfov=cam.HFOV, aspect=cam.ASPECT,
        tiltFar=cam.TILT_FAR, tiltLine=cam.TILT_LINE, tiltMax=cam.TILT_MAX,
        piv=[claw.PIV_X, claw.PIV_Z], linkH=claw.LINK_H, linkL=claw.LINK_L, cOff=list(claw.C_OFF),
        backhoe=dict(piv=[opt2.PIV2_X, opt2.PIV2_Z], linkH=opt2.LINK_H2, linkL=opt2.LINK_L2, cOff=list(opt2.C_OFF_2),
                     thetaD=opt2.THETA2_D),
        linkY=claw.LINK_Y[0], hinge=list(claw.HINGE),
        thetaD=claw.THETA_D, thetaU=claw.THETA_U,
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
                      "const CARRIAGE_EX = PARTS.find(p => p.name === 'optimus base plate').ex;", 1)
    # one electronics layout only: drop the picker, keep its description
    tpl = tpl.replace('<div class="row"><label for="lay">Electronics layout</label>\n    <select id="lay"></select>',
                      '<div class="row"><label>Electronics</label>\n    <select id="lay" style="display:none"></select>', 1)

    # 2. Add the 3-tab switcher + FEA summary card right below the subtitle in #panel
    # page switcher (same pages as the circuit tools' bar) instead of the long text cards; the
    # build notes fold into a closed "About this build" drawer
    tab_html = """<nav id="pbnav" aria-label="PeraBots pages"></nav>
  <div class="tabs" role="tablist">
    <button class="tab" id="tabOptimus" data-variant="optimus" role="tab">Current Build</button>
    <button class="tab active" id="tabOption2" data-variant="option2" role="tab">Option 2: Mars Rover</button>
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
                 [base + 'perfboard.html', 'Dot board'], [base + 'shopping.html', 'Shopping list'],
                 [base + 'concept_option2.html', 'Concept: Option 2']];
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
        '\n    <label><input type="checkbox" id="showPip" checked> Live Camera POV (PiP)</label>',
        1,
    )
    tpl = tpl.replace(
        '<button data-lift="up">Raised</button><button data-lift="down">Lowered</button>',
        '<button data-lift="up">Raised</button><button data-lift="short">Short (+14 mm)</button><button data-lift="down">Lowered</button>',
        1,
    )
    tpl = tpl.replace(
        "lift.value = b.dataset.lift === 'up' ? G.thetaU : G.thetaD; apply(); });",
        "lift.value = b.dataset.lift === 'up' ? G.thetaU : b.dataset.lift === 'short' ? -30 : G.thetaD; apply(); });",
        1,
    )
    tpl = tpl.replace(
        'tilt.value = G.tiltLine; lift.value = G.thetaU; fing.value = G.fingerClosed;',
        'tilt.value = G.tiltLine; lift.value = -30; fing.value = G.fingerClosed;',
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
        'const tiltGs = [], fingers = [], optRots = [], optJaws = [], links = [], links2 = [], meshes = [], printed = [], exps = [], items = [];\n'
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
    links2.push(h);""",
        1,
    )
    tpl = tpl.replace(
        'carriage.position.set(G.piv[0] + G.linkL * Math.cos(r) - G.cOff[0], 0, G.piv[1] + G.linkL * Math.sin(r) - G.cOff[1]);',
        "const bh = (typeof variant !== 'undefined' && variant === 'option2' && G.backhoe) ? G.backhoe : { piv: G.piv, linkL: G.linkL, cOff: G.cOff };\n"
        "  const rb = (bh === G.backhoe && bh.thetaD !== undefined) ? Math.max(r, bh.thetaD * Math.PI / 180) : r;   // Option 2 boom stops at -43 deg (ds_f screw)\n"
        "  carriage.position.set(bh.piv[0] + bh.linkL * Math.cos(rb) - bh.cOff[0], 0, bh.piv[1] + bh.linkL * Math.sin(rb) - bh.cOff[1]);",
        1,
    )
    tpl = tpl.replace(
        'links.forEach(h => h.rotation.y = -r);',
        'links.forEach(h => h.rotation.y = -r);\n  links2.forEach(h => h.rotation.y = -(G.backhoe && G.backhoe.thetaD !== undefined ? Math.max(r, G.backhoe.thetaD * Math.PI / 180) : r));',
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
        "const isO2 = (typeof variant !== 'undefined' && variant === 'option2' && G.camAxis2);\n"
        "  const ca = isO2 ? G.camAxis2 : G.camAxis;\n"
        "  const panRad = (isO2 && $('pan')) ? (+$('pan').value * D) : 0;\n"
        "  const lx0 = ca[0] + LX * Math.cos(t) + LZ * Math.sin(t), ly0 = G.lensY, lz0 = ca[1] - LX * Math.sin(t) + LZ * Math.cos(t);\n"
        "  const dxp = isO2 ? (lx0 - G.panAxis[0]) : 0, dyp = isO2 ? (ly0 - G.panAxis[1]) : 0;\n"
        "  const lens = isO2 ? new THREE.Vector3(G.panAxis[0] + dxp * Math.cos(panRad) - dyp * Math.sin(panRad), G.panAxis[1] + dxp * Math.sin(panRad) + dyp * Math.cos(panRad), lz0)\n"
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
    # Show blocked % in #info and wire showShadow/showPip checkboxes + PiP camera render
    tpl = tpl.replace(
        "$('info').textContent = 'Camera at ' + mode + ', claw ' + (th > 40 ? 'raised' : th < -40 ? 'lowered' : 'moving');",
        "$('info').textContent = 'Camera at ' + mode + ', claw ' + (th > 40 ? 'raised' : th < -40 ? 'lowered' : th <= -25 ? 'short lift' : 'moving')"
        " + ($('showShadow') && $('showShadow').checked ? '  ·  ' + (window._occPct || 0) + '% floor view blocked by claw/chassis' : '');",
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
        "// Keyboard teleop controls: Arrows = Pan/Tilt camera, W/S = Lift arm, A/D = Open/Close jaws, C = Center\n"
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
    new_vis = """let hw = false, variant = 'option2';
function renderFeaCard(L) {
  if (variant === 'option2') {
    $('feaCard').innerHTML =
      '<b>Option 2: Mars Rover — Center Backhoe Arm + Single-Column Mast</b><br>' +
      'Single-column Mastcam-Z neck at (40, 0, 126) mm (zero goalpost legs!)<br>' +
      'Center double-shear backhoe boom (no ±63 mm side arms) · <b>0 collisions</b>';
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
    if (p.name === 'top cover' || p.name === 'screws: top cover') v = v && $('showCover').checked && !hw;
    if (hw && (p.group === 'carriage' || p.group === 'finger' || p.group === 'link' || p.group === 'link2' || p.group === 'opt_rot' || p.group === 'opt_jaw')) v = false;
    ex.visible = v;
  }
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
