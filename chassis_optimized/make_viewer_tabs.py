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

    keep = lambda v: v is None or v == 'optimus' or (isinstance(v, list) and 'optimus' in v)
    parts = [dict(p_, variant=None) for p_ in parts if keep(p_.get('variant'))]   # one build: Optimus Hand
    return parts, bom


def main():
    parts, bom = build_parts()
    geo = dict(
        camAxis=[cam.AX, cam.AZ], lens=list(cam.LENS), lensY=cam.LENS_Y, hfov=cam.HFOV, aspect=cam.ASPECT,
        tiltFar=cam.TILT_FAR, tiltLine=cam.TILT_LINE, tiltMax=cam.TILT_MAX,
        piv=[claw.PIV_X, claw.PIV_Z], linkH=claw.LINK_H, linkL=claw.LINK_L, cOff=list(claw.C_OFF),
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
    tab_css = """  .tabs { display:grid; grid-template-columns:1fr 1fr 1fr; gap:4px; background:var(--bg); padding:3px;
    border-radius:8px; border:1px solid var(--line); margin:8px 0 6px; }
  .tab { font:inherit; font-size:11.5px; font-weight:600; padding:6px 4px; border-radius:6px; border:0;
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
    # top cover checkbox, next to the electronics toggle
    lab = '<label><input type="checkbox" id="showBoards" checked> Electronics</label>'
    assert lab in tpl
    tpl = tpl.replace(lab, '<label><input type="checkbox" id="showCover" checked> Top cover</label>\n    ' + lab, 1)

    # 2b. Wire Optimus geared 4-bar parallel kinematics into Three.js scene & apply()
    tpl = tpl.replace(
        'const tiltGs = [], fingers = [], links = [], meshes = [], printed = [], exps = [], items = [];',
        'const tiltGs = [], fingers = [], optRots = [], optJaws = [], links = [], meshes = [], printed = [], exps = [], items = [];',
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
    new_vis = """let hw = false, variant = 'optimus';
function renderFeaCard(L) {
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
    if (hw && (p.group === 'carriage' || p.group === 'finger' || p.group === 'link' || p.group === 'opt_rot' || p.group === 'opt_jaw')) v = false;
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
