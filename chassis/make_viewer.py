"""Interactive 3D view of the assembled robot: robot_assembly.html.

Every part is exported in its assembled place (moving parts in their own
frames), and the page moves them with sliders: camera tilt, claw lift and
fingers. It also switches between the electronics layouts (layouts.py), shows
every screw, nut and standoff, and lists the parts for the chosen layout.
Open the HTML in a browser (it loads three.js from a CDN).

Run:  python make_viewer.py   (after make_chassis.py, make_claw.py, make_camera.py)
"""
import base64
import json
import math
import re

import numpy as np

import make_camera as cam
import make_claw as claw
from fasteners import Kit, screw, nut, standoff, washer
from layouts import LAYOUTS, ITEMS, layout_parts, layout_fasteners
from make_chassis import (OUT, make_base, make_deck2, make_cradle, make_caster, bought_parts, frame,
                          tof_module, tof_header, TOF_CONN, line_sensor_module,
                          WALL_TOP, TOP_T, TOF, TOF_SPECS, TOF_Z, TOF_MOD_T, DECK_Z0, DECK_Z1, CRADLE_CB_D,
                          LINE_HOLE_X, LINE_HOLE_Y, LINE_Z0, LINE_T,
                          LUG_X, LUG_Y, CRADLE_HOLES, CASTER_HOLES, MAST_HOLES, AXLE_Z, MOTOR_H)

ROOT = OUT.parent
ARENA_FILES = [ROOT / 'protos' / 'FinalArena_official.proto', ROOT / 'protos' / 'FinalObstacles.proto',
               ROOT / 'worlds' / 'final_robot.wbt']
# Robot poses in the arena (world frame: x, y in metres, heading in degrees) for the scene menu
SCENES = {
    'line':  dict(label='Trial 3: following the entry line', pose=(2.22, 2.62, 90), tilt='line', lift='up'),
    'piece': dict(label='Trial 3: picking up the green piece', pose=(2.00, 2.774, -90), tilt='far', lift='down'),
    'maze':  dict(label='Trial 2: in the maze (blue tile)', pose=(0.47, 1.955, 0), tilt='far', lift='up'),
    'start': dict(label='Trial 1: start, obstacle field', pose=(2.315, 0.125, 180), tilt='far', lift='up'),
}
NUM = r'([-\d.e]+)'


def arena():
    """Every Box / Cylinder Solid of the official arena, obstacles and pieces (mm)."""
    out = []
    for f in ARENA_FILES:
        if not f.exists():
            continue
        for chunk in f.read_text(encoding='utf-8').split('Solid {')[1:]:
            chunk = chunk.split('boundingObject')[0]
            t = re.search(r'translation\s+' + r'\s+'.join([NUM] * 3), chunk)
            col = re.search(r'baseColor\s+' + r'\s+'.join([NUM] * 3), chunk)
            if not t or not col:
                continue
            name = re.search(r'name\s+"([^"]+)"', chunk)
            item = dict(t=[float(v) * 1000 for v in t.groups()], c=[float(v) for v in col.groups()],
                        name=name.group(1) if name else '')
            b = re.search(r'Box\s*\{\s*size\s+' + r'\s+'.join([NUM] * 3), chunk)
            cy = re.search(r'Cylinder\s*\{\s*height\s+' + NUM + r'\s+radius\s+' + NUM, chunk)
            if b:
                item['box'] = [float(v) * 1000 for v in b.groups()]
            elif cy:
                item['cyl'] = [float(cy.group(2)) * 1000, float(cy.group(1)) * 1000]
            else:
                continue
            out.append(item)
    if not out:
        existing = OUT / 'robot_assembly.html'
        if existing.exists():
            m = re.search(r'const ARENA = (\[.*?\]);', existing.read_text(encoding='utf-8'))
            if m:
                out = json.loads(m.group(1))
    return out


PRINTED, BOUGHT, MOVING, CAMERA, STEEL = '#3f74c9', '#9a9a9a', '#f08c26', '#e05a2a', '#b9c0ca'
DECK_UP = 70.0
TOF_YAW = {t[0]: t[3] for t in TOF}


def explode(name):
    """Where a named part moves in the exploded view (mm, robot frame)."""
    side = -1 if name.endswith(' R') or ' R ' in name or name.endswith('R (SG90)') else 1
    if name.startswith('ToF'):
        a = math.radians(TOF_YAW[name[4:]])
        return [35 * math.cos(a), 35 * math.sin(a), 0]
    table = {
        'base': (0, 0, 0), 'electronics deck': (0, 0, DECK_UP), 'top cover': (0, 0, DECK_UP + 75),
        'motor cradle': (0, 35 * side, -35), 'motor': (0, 35 * side, -35), 'wheel': (0, 80 * side, -35),
        'caster': (0, 0, -45), 'caster ball': (0, 0, -75), 'line sensor board': (45, 0, -30),
        'lift mast': (25, 40 * side, DECK_UP), 'lift spacer': (25, 55 * side, DECK_UP + 15), 'lift servo (MG90S)': (25, 80, DECK_UP),
        'camera tower': (40, -25, DECK_UP), 'camera pivot': (40, 25, DECK_UP), 'camera tilt servo (SG90)': (40, -60, DECK_UP),
        'camera': (95, 0, DECK_UP + 10),
        'claw carriage': (90, 0, DECK_UP + 30), 'finger': (120, 40 * side, DECK_UP + 30),
        'finger servo': (90, 25 * side, DECK_UP + 75), 'lift link': (55, 75 * side, DECK_UP + 15),
    }
    for k in sorted(table, key=len, reverse=True):          # longest matching name first
        if name.startswith(k) and (len(name) == len(k) or not name[len(k)].isalpha()):
            return list(table[k])
    return [0, 0, 0]


def mesh(m):
    msh = m.to_mesh()
    v = np.asarray(msh.vert_properties, np.float32)[:, :3]
    f = np.asarray(msh.tri_verts, np.uint32)
    return {'v': base64.b64encode(v.tobytes()).decode(), 'f': base64.b64encode(f.tobytes()).decode()}


def part(name, m, colour, group='static', kind='bought', layout=None, ex=None, **kw):
    ex = list(ex) if ex is not None else explode(name)
    ex[2] += 80.0                    # lift the exploded robot so the wheels and caster stay above the floor
    return dict(name=name, colour=colour, group=group, kind=kind, layout=layout, ex=ex, **kw, **mesh(m))


# ------------------------------------------------------------------ fasteners
def chassis_fasteners(kit):
    """Screws, nuts and standoffs that hold the chassis, claw masts and sensors together."""
    deck_top = WALL_TOP + TOP_T
    for lx in LUG_X:
        for s in (1, -1):
            kit.add('deck to base', 'M3 x 10 mm screw (self-tapping into the lug)', screw((lx, s * LUG_Y, deck_top), (0, 0, -1), 'M3', 10))
    zb = AXLE_Z - MOTOR_H / 2 - 2.8
    for x, y in CRADLE_HOLES:
        g = 'motor cradle L' if y > 0 else 'motor cradle R'
        kit.add(g, 'M3 x 16 mm screw', screw((x, y, DECK_Z1 - CRADLE_CB_D), (0, 0, -1), 'M3', 16))   # head flush in the counterbore
        kit.add(g, 'M3 nut', nut((x, y, zb), (0, 0, 1)))
    for x, y in CASTER_HOLES:
        kit.add('caster', 'M3 x 10 mm screw', screw((x, y, DECK_Z1), (0, 0, -1), 'M3', 10))
        kit.add('caster', 'M3 nut', nut((x, y, DECK_Z0 - 4), (0, 0, 1)))
    for x, y in MAST_HOLES:
        g = 'lift mast L' if y > 0 else 'lift mast R'
        kit.add(g, 'M3 x 10 mm screw', screw((x, y, WALL_TOP), (0, 0, 1), 'M3', 10))
        kit.add(g, 'M3 nut', nut((x, y, deck_top + 3), (0, 0, 1)))
    # mast pivots: 3 bolts (the 4th is the lift servo shaft)
    for s, dz in ((1, claw.LINK_H), (-1, claw.LINK_H), (-1, 0.0)):
        g = 'lift spacer L' if s > 0 else 'lift spacer R'
        kit.add(g, 'M3 x 20 mm screw', screw((claw.PIV_X, s * claw.MAST_Y[0], claw.PIV_Z + dz), (0, s, 0), 'M3', 20))
        kit.add(g, 'M3 nyloc nut', nut((claw.PIV_X, s * claw.LINK_Y[1], claw.PIV_Z + dz), (0, s, 0), nyloc=True))
    xc = claw.PIV_X - claw.SV_SHAFT + claw.SV_L / 2
    for d in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2):
        kit.add('lift servo (MG90S)', 'M2 x 8 mm self-tapping screw (servo bag)', screw((xc + d, claw.MAST_Y[0] - 2.5, claw.PIV_Z), (0, 1, 0), 'M2', 8))   # head on the 2.5 mm tab
    # VL53L0X modules: all M3 from tronic.lk (M3x8 for CJVL53L0XV2; M3x10 + 1 mm nylon washer for GY-530)
    for name, sx, sy, yaw, kind in TOF:
        d, t = frame(yaw)
        spec = TOF_SPECS[kind]
        th = spec['pad'][2]
        sz = spec['screw']
        slen = spec['length']
        wt = spec['washer']
        c = np.array([sx, sy, TOF_Z]) - d * TOF_MOD_T
        for u, dz in spec['holes']:
            p = c + t * u + np.array([0, 0, dz])
            if wt > 0:
                kit.add(f'ToF {name}', 'M3 nylon flat washer (1 mm)', washer(p + d * 1.6, d, 'M3', wt, od=4.8))
            kit.add(f'ToF {name}', f'{sz} x {slen} mm screw', screw(p + d * (1.6 + wt), -d, sz, slen))
            kit.add(f'ToF {name}', f'{sz} nut', nut(p - d * th, -d, sz))
    # 8-bit red line sensor board on 2 x M3x15 standoffs (tronic.lk) at (31.4, +-18.5) under crossbar
    for s in (1, -1):
        kit.add('line sensor board', 'M3 x 15 mm standoff (female-female)', standoff(LINE_HOLE_X, s * LINE_HOLE_Y, LINE_Z0 + LINE_T, DECK_Z0))
        kit.add('line sensor board', 'M3 x 6 mm screw', screw((LINE_HOLE_X, s * LINE_HOLE_Y, LINE_Z0), (0, 0, 1), 'M3', 6))
        kit.add('line sensor board', 'M3 x 6 mm screw', screw((LINE_HOLE_X, s * LINE_HOLE_Y, DECK_Z1), (0, 0, -1), 'M3', 6))


def carriage_fasteners():
    """Finger-servo tab screws and the 4 carriage pivots, carriage frame: [(label, solid)]."""
    hx, hy = claw.HINGE
    tab_y = hy + claw.SV_SHAFT - claw.SV_L / 2
    pz = claw.SERVO_FACE_Z + claw.SV_TAB_TOP
    out = []
    for s in (1, -1):
        for d in (-claw.SV_TAB_HOLES / 2, claw.SV_TAB_HOLES / 2):
            out.append(('M2 x 8 mm self-tapping screw (servo bag)', screw((hx, s * (tab_y + d), pz), (0, 0, -1), 'M2', 8)))
        for dz in (0, claw.LINK_H):
            p = (claw.C_OFF[0], s * claw.LINK_Y[1], claw.C_OFF[1] + dz)
            out.append(('M3 x 12 mm screw', screw(p, (0, -s, 0), 'M3', 12)))
            out.append(('M3 nyloc nut', nut((claw.C_OFF[0], s * claw.FRAME_Y[0], claw.C_OFF[1] + dz), (0, -s, 0), nyloc=True)))
    return out


BOUGHT_COMMON = [('GA12-N20 6 V 300 RPM 50:1 encoder motor (Tronic.lk RB0267)', 2), ('RB0003 43 x 19 mm wheel, 3 mm D-hole', 2), ('RB0265 12 mm steel ball caster, M5 stud', 1),
                 ('GY-VL53L0XV2 ToF module (purple)', 5), ('GY-530 VL53L0X ToF module (blue)', 3),
                 ('8-bit IR line hunting sensor (red)', 1), ('MG90S servo (claw lift)', 1),
                 ('SG90 servo (fingers)', 2), ('SG90 servo, standard 180 deg (camera tilt)', 1),
                 ('ESP32-CAM with OV3660', 1), ('2 x 18650 cells', 1), ('power switch + DC jack', 1)]


def n20_parts(part, explode):
    """Both GA12-N20 (RB0267) encoder motors as coloured sub-parts, plus their 10 mm D-shafts."""
    from make_chassis import n20_motor_meshes, n20_shaft
    out = []
    for s, side in ((1, 'L'), (-1, 'R')):
        ex = explode(f'motor {side}')
        for sub, m, c in n20_motor_meshes(s):
            out.append(part(f'motor {side} GA12-N20 {sub}', m, c, ex=ex))
    return out


def bom_electronics(L):
    """Bought electronics of layout L; the carrier PCB is listed with what is soldered on it."""
    from layouts import CARRIER_CONTENTS
    out = []
    for name, *_ in ITEMS[L]:
        out += CARRIER_CONTENTS if name == 'carrier PCB' else [name]
    return out


def main():
    parts, bom = [], {}
    # printed parts; the base and deck differ per layout
    for L in LAYOUTS:
        parts.append(part('base', make_base(L), PRINTED, kind='printed', layout=L))
        parts.append(part('electronics deck', make_deck2(L), PRINTED, kind='printed', layout=L))
    cradle = make_cradle()
    spacer = claw.make_spacer()
    for n, m in (('motor cradle L', cradle), ('motor cradle R', cradle.mirror([0, 1, 0])), ('caster', make_caster()),
                 ('lift mast L', claw.make_mast(1)), ('lift mast R', claw.make_mast(-1)),
                 ('camera tower', cam.make_tower()), ('camera pivot', cam.make_pivot())):
        parts.append(part(n, m, PRINTED, kind='printed'))
    for s, dz in ((1, claw.LINK_H), (-1, claw.LINK_H), (-1, 0.0)):        # spacers on the 3 bolted mast pivots
        sp = spacer.rotate([-90 if s > 0 else 90, 0, 0]).translate([claw.PIV_X, s * claw.MAST_Y[1], claw.PIV_Z + dz])
        parts.append(part(f'lift spacer {"L" if s > 0 else "R"}', sp, PRINTED, kind='printed'))

    for n, m in bought_parts():
        if n.startswith('ToF ') or n == 'line sensor board' or n.startswith('motor '):
            continue
        parts.append(part(n, m, '#222222' if n.startswith('wheel') else BOUGHT))
    parts += n20_parts(part, explode)
    for name, sx, sy, yaw, kind in TOF:
        pcb, chip = tof_module(sx, sy, yaw, kind)
        col = '#6a2c70' if kind == 'vl53v2' else '#1b6ca8'
        label = 'CJVL53L0XV2' if kind == 'vl53v2' else 'GY-530'
        parts.append(part(f'ToF {name} ({label})', pcb, col, ex=explode(f'ToF {name}')))
        parts.append(part(f'ToF {name} (chip)', chip, '#1a1a1a', ex=explode(f'ToF {name}')))
        conn = TOF_CONN.get(name, 'dupont')
        hp, hpins, plug = tof_header(sx, sy, yaw, kind, conn)
        parts.append(part(f'ToF {name} (6-pin header)', hp, '#1c1c1c', ex=explode(f'ToF {name}')))
        parts.append(part(f'ToF {name} (pins)', hpins, '#d9b44a', ex=explode(f'ToF {name}')))
        parts.append(part(f'ToF {name} ({"Dupont plug" if conn == "dupont" else "soldered wires"})', plug,
                          '#2b2b2b' if conn == 'dupont' else '#d9dde2', ex=explode(f'ToF {name}')))
    l_pcb, l_sens, l_pins = line_sensor_module()
    parts.append(part('line sensor board (red PCB)', l_pcb, '#c02820', ex=explode('line sensor board')))
    parts.append(part('line sensor board (IR + header)', l_sens, '#1c1c1c', ex=explode('line sensor board')))
    parts.append(part('line sensor board (pins)', l_pins, '#d9b44a', ex=explode('line sensor board')))
    parts.append(part('lift servo (MG90S)', claw.lift_servo(), '#3a3a3a'))
    parts.append(part('camera tilt servo (SG90)', cam.tilt_servo(), '#3a3f48'))

    # electronics, per layout
    for L in LAYOUTS:
        lv = {name: z for name, _, _, _, z, _ in ITEMS[L]}
        for n, m, c in layout_parts(L):
            base_name = n.split(' (')[0] if not n.startswith('buck') else n[:n.index(')') + 1]
            z = lv.get(base_name, 'deck')
            up = 35 if z == 'floor' else DECK_UP + (55 if z == 'stm32' else 60 if not isinstance(z, str) else 40)
            parts.append(part(n, m, c, kind='elec', layout=L, ex=(0, 0, up)))

    # camera: pocket, cover, ESP32-CAM and horn turn about the tilt axis
    for n, m, c in cam.tilt_parts():
        parts.append(part(n, m, c, 'tilt', kind='printed' if n in ('camera pocket', 'camera cover') else 'bought',
                          ex=explode('camera')))
    for label, m in cam.tilt_fasteners():
        parts.append(part(label, m, STEEL, 'tilt', kind='fastener', ex=explode('camera')))

    # claw: carriage frame (bar centre at the origin), fingers in hinge frames, links at their pivots
    parts.append(part('claw carriage', claw.make_carriage(), MOVING, 'carriage', kind='printed'))
    for s, fs in zip((1, -1), claw.finger_servos(np.zeros(2))):
        parts.append(part(f'finger {"L" if s > 0 else "R"}', claw.make_finger(s), MOVING, 'finger', kind='printed', side=s))
        parts.append(part(f'finger servo {"L" if s > 0 else "R"} (SG90)', fs, '#3a3f48', 'carriage'))
    for label, m in carriage_fasteners():
        parts.append(part(label, m, STEEL, 'carriage', kind='fastener', ex=explode('claw carriage')))
    link, slink = claw.make_link(), claw.make_link(servo=True)
    for s in (1, -1):
        for up in (False, True):
            m = slink if (s > 0 and not up) else link
            parts.append(part(f'lift link {"L" if s > 0 else "R"} {"upper" if up else "lower"}',
                              m if s > 0 else m.mirror([0, 1, 0]), MOVING, 'link', kind='printed', side=s, upper=up))

    # static fasteners, grouped by what they hold (they explode with it)
    kit = Kit()
    chassis_fasteners(kit)
    cam.camera_fasteners(kit)
    common_counts = kit.bom()
    for g, m in kit.by_group().items():
        ex = explode('electronics deck') if g == 'deck to base' else explode(g)
        parts.append(part(f'screws: {g}', m, STEEL, kind='fastener', ex=ex))
    moving_counts = {}
    for label, _ in cam.tilt_fasteners() + carriage_fasteners():
        moving_counts[label] = moving_counts.get(label, 0) + 1
    for L in LAYOUTS:
        lk = Kit()
        layout_fasteners(L, lk)
        for g, m in lk.by_group().items():
            z = 'floor' if (L == 'A' and g == 'battery ties') else 'deck'
            parts.append(part(f'screws: {g}', m, STEEL, kind='fastener', layout=L,
                              ex=(0, 0, 35 if z == 'floor' else DECK_UP + 45)))
        counts = dict(common_counts)
        for label, n in list(moving_counts.items()) + lk.bom():
            counts[label] = counts.get(label, 0) + n
        bom[L] = dict(
            label=LAYOUTS[L]['label'], note=LAYOUTS[L]['note'],
            printed=[f'base_{L}.stl', f'electronics_deck_{L}.stl', 'motor_cradle.stl × 2', 'caster.stl',
                     'lift_mast_left.stl, lift_mast_right.stl', 'lift_link.stl × 3, lift_link_servo.stl',
                     'lift_spacer.stl × 3', 'claw_carriage.stl', 'claw_finger_left.stl, claw_finger_right.stl',
                     'camera_tower.stl', 'camera_pivot.stl', 'camera_pocket.stl', 'camera_cover.stl'],
            electronics=[f'{n} × {q}' if q > 1 else n for n, q in BOUGHT_COMMON]
                        + bom_electronics(L),
            fasteners=[f'{label} × {n}' for label, n in sorted(counts.items())],
        )

    geo = dict(
        camAxis=[cam.AX, cam.AZ], lens=list(cam.LENS), lensY=cam.LENS_Y, hfov=cam.HFOV, aspect=cam.ASPECT,
        tiltFar=cam.TILT_FAR, tiltLine=cam.TILT_LINE, tiltMax=cam.TILT_MAX,
        piv=[claw.PIV_X, claw.PIV_Z], linkH=claw.LINK_H, linkL=claw.LINK_L, cOff=list(claw.C_OFF),
        linkY=claw.LINK_Y[0], hinge=list(claw.HINGE),
        thetaD=claw.THETA_D, thetaU=claw.THETA_U,
        fingerOpen=math.degrees(claw.FINGER_OPEN), fingerClosed=math.degrees(claw.FINGER_CLOSED),
        layouts={L: v['label'] for L, v in LAYOUTS.items()},
    )
    ar = arena()
    print(f'arena: {len(ar)} objects')
    html = (TEMPLATE.replace('/*PARTS*/', json.dumps(parts)).replace('/*GEO*/', json.dumps(geo))
            .replace('/*ARENA*/', json.dumps(ar)).replace('/*SCENES*/', json.dumps(SCENES))
            .replace('/*BOM*/', json.dumps(bom)))
    path = OUT / 'robot_assembly.html'
    path.write_text(html, encoding='utf-8')
    print(f'{len(parts)} parts -> {path.name} ({path.stat().st_size / 1e6:.1f} MB)')
    for L, b in bom.items():
        print(f'layout {L}: {sum(int(f.rsplit("× ", 1)[1]) for f in b["fasteners"])} fasteners')


TEMPLATE = r'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot Assembly</title>
<style>
  :root { --bg:#eef1f5; --panel:#ffffff; --text:#1d2430; --muted:#5b6575; --line:#d6dbe3; --accent:#e05a2a; }
  @media (prefers-color-scheme: dark) {
    :root:not([data-theme="light"]) { --bg:#14171c; --panel:#1e232b; --text:#e6e9ee; --muted:#9aa3b2; --line:#323946; }
  }
  :root[data-theme="dark"] { --bg:#14171c; --panel:#1e232b; --text:#e6e9ee; --muted:#9aa3b2; --line:#323946; }
  * { box-sizing:border-box; }
  html, body { margin:0; height:100%; background:var(--bg); color:var(--text);
    font:14px/1.4 system-ui, -apple-system, "Segoe UI", sans-serif; overflow:hidden; }
  #view { position:fixed; inset:0; }
  #panel { position:fixed; top:16px; left:16px; width:300px; max-width:calc(100vw - 32px);
    max-height:calc(100vh - 32px); overflow:auto; background:var(--panel); border:1px solid var(--line);
    border-radius:10px; padding:14px 16px; box-shadow:0 4px 18px rgba(0,0,0,.12); }
  h1 { font-size:16px; margin:0 0 2px; }
  .sub { color:var(--muted); font-size:12px; margin-bottom:10px; }
  .row { margin:10px 0; }
  .row label { display:flex; justify-content:space-between; font-weight:600; font-size:13px; }
  .row label span { font-weight:400; color:var(--muted); font-variant-numeric:tabular-nums; }
  input[type=range] { width:100%; accent-color:var(--accent); }
  .btns { display:flex; flex-wrap:wrap; gap:6px; margin-top:6px; }
  button { font:inherit; font-size:12px; padding:4px 9px; border-radius:6px; border:1px solid var(--line);
    background:transparent; color:var(--text); cursor:pointer; }
  button:hover { border-color:var(--accent); }
  select { width:100%; font:inherit; margin-top:4px; padding:4px 6px; border-radius:6px; border:1px solid var(--line); background:var(--panel); color:var(--text); }
  #bom ul { margin:2px 0 8px; padding-left:16px; } #bom b { color:var(--text); }
  .checks label { display:flex; align-items:center; gap:6px; font-size:13px; margin:4px 0; }
  hr { border:0; border-top:1px solid var(--line); margin:12px 0; }
  #info { position:fixed; bottom:16px; left:50%; transform:translateX(-50%); background:var(--panel);
    border:1px solid var(--line); border-radius:8px; padding:6px 12px; font-size:13px; pointer-events:none;
    max-width:calc(100vw - 32px); text-align:center; }
  #toggle { display:none; }
  @media (max-width:640px) {
    #panel { top:auto; bottom:56px; left:16px; max-height:45vh; }
    #panel.hidden { display:none; }
    #toggle { display:block; position:fixed; bottom:12px; left:16px; z-index:2; background:var(--panel); }
    #info { bottom:auto; top:12px; }
  }
</style>
</head>
<body>
<div id="view"></div>
<button id="toggle">Controls</button>
<div id="panel">
  <h1>Robot assembly</h1>
  <div class="sub">Drag to orbit, scroll to zoom, right-drag to pan. Click a part to name it.</div>

  <div class="row"><label for="lay">Electronics layout</label>
    <select id="lay"></select>
    <div class="sub" id="layNote" style="margin:4px 0 0"></div>
    <div class="btns"><button id="hwBtn">Electronics &amp; screws view</button></div>
  </div>
  <div class="row"><label for="scn">Competition scene</label>
    <select id="scn">
      <option value="none">None (robot on a grid)</option>
    </select>
  </div>
  <div class="row"><label>Exploded view <span id="explV"></span></label>
    <input id="expl" type="range" min="0" max="100" step="1" value="0">
    <div class="btns"><button id="explBtn">Explode / assemble</button><button id="fullBtn">Full screen</button></div>
  </div>
  <div class="row"><label>Camera tilt <span id="tiltV"></span></label>
    <input id="tilt" type="range" min="0" max="85" step="0.5">
    <div class="btns"><button data-tilt="far">Far (34°)</button><button data-tilt="line" id="lineBtn">Line</button><button data-tilt="0">Ahead (0°)</button></div>
  </div>
  <div class="row"><label>Claw lift <span id="liftV"></span></label>
    <input id="lift" type="range" min="-45" max="45" step="0.5">
    <div class="btns"><button data-lift="up">Raised</button><button data-lift="down">Lowered</button></div>
  </div>
  <div class="row"><label>Fingers <span id="fingV"></span></label>
    <input id="fing" type="range" step="0.5">
  </div>
  <hr>
  <div class="checks">
    <label><input type="checkbox" id="showView" checked> Camera view on the floor</label>
    <label><input type="checkbox" id="showBoards" checked> Electronics</label>
    <label><input type="checkbox" id="showScrews" checked> Screws, nuts and standoffs</label>
    <label><input type="checkbox" id="showLines" checked> Sample black lines</label>
    <label><input type="checkbox" id="xray"> X-ray (see-through printed parts)</label>
    <label><input type="checkbox" id="ruler" checked> Height ruler (mm)</label>
    <label><input type="checkbox" id="limit" checked> 20 × 20 × 20 cm size limit</label>
    <label><input type="checkbox" id="spin"> Auto-rotate</label>
  </div>
  <div class="btns" style="margin-top:10px">
    <button data-view="iso">3D</button><button data-view="side">Side</button>
    <button data-view="front">Front</button><button data-view="top">Top</button><button data-view="cam">Camera close-up</button><button data-view="eye">Robot's eye level</button><button data-view="arena">Whole arena</button>
  </div>
  <hr>
  <details id="bomBox"><summary style="cursor:pointer;font-weight:600;font-size:13px">Parts list for this layout</summary>
    <div id="bom" class="sub" style="margin-top:6px"></div></details>
  <hr>
  <div class="sub" style="margin:0">
    <span style="color:#3f74c9">■</span> printed &nbsp;<span style="color:#f08c26">■</span> claw &nbsp;
    <span style="color:#e05a2a">■</span> camera cradle &nbsp;<span style="color:#2e7d4f">■</span> electronics &nbsp;<span style="color:#b9c0ca">■</span> screws &nbsp;
    <span style="color:#9a9a9a">■</span> bought
  </div>
</div>
<div id="info">Camera at line-following tilt, claw raised</div>

<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<script>
const PARTS = /*PARTS*/;
const CARRIAGE_EX = PARTS.find(p => p.name === 'claw carriage').ex;
const G = /*GEO*/;
const ARENA = /*ARENA*/;
const SCENES = /*SCENES*/;
const BOM = /*BOM*/;
const D = Math.PI / 180;

function b64(s, T) { const b = atob(s), u = new Uint8Array(b.length); for (let i = 0; i < b.length; i++) u[i] = b.charCodeAt(i); return new T(u.buffer); }

const el = document.getElementById('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
el.appendChild(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(35, 1, 1, 12000);
camera.up.set(0, 0, 1);
const controls = new THREE.OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 0.75));
const sun = new THREE.DirectionalLight(0xffffff, 0.75); sun.position.set(150, -250, 400); scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.3); fill.position.set(-200, 200, 150); scene.add(fill);

function bg() {
  const dark = matchMedia('(prefers-color-scheme: dark)').matches;
  scene.background = new THREE.Color(dark ? 0x14171c : 0xeef1f5);
  floorMat.color.set(dark ? 0x2a2f38 : 0xfafafa);
}
const floorMat = new THREE.MeshLambertMaterial({ color: 0xfafafa });
const floor = new THREE.Mesh(new THREE.PlaneGeometry(700, 700), floorMat);
floor.position.set(80, 0, -0.2); scene.add(floor);
const grid = new THREE.GridHelper(700, 28, 0xb8bec8, 0xd8dde4); grid.rotation.x = Math.PI / 2; grid.position.set(80, 0, -0.1); scene.add(grid);
bg(); matchMedia('(prefers-color-scheme: dark)').addEventListener('change', bg);

// sample lines: one along the path, one across (20 mm wide, like the arena)
const lines = new THREE.Group();
const lineMat = new THREE.MeshBasicMaterial({ color: 0x111111 });
[[150, 0, 300, 20], [120, 0, 20, 240]].forEach(([x, y, w, h]) => {
  const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), lineMat); m.position.set(x, y, 0.05); lines.add(m);
});
scene.add(lines);

// groups for the moving parts
const tiltGs = [], fingers = [], links = [], meshes = [], printed = [], exps = [], items = [];
const carriage = new THREE.Group(); scene.add(carriage);

for (const p of PARTS) {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(b64(p.v, Float32Array), 3));
  g.setIndex(new THREE.BufferAttribute(b64(p.f, Uint32Array), 1));
  g.computeVertexNormals();
  const mat = new THREE.MeshPhongMaterial({ color: p.colour, flatShading: true, shininess: 25, side: THREE.DoubleSide });
  const m = new THREE.Mesh(g, mat); m.userData.name = p.name; meshes.push(m);
  if (p.kind === 'printed') printed.push(m);
  // explode wrapper: moves the part (and its moving frame) along p.ex
  const ex = new THREE.Group(); ex.userData.ex = p.ex; exps.push(ex);
  items.push({ p, ex });
  if (p.group === 'tilt') {
    const t = new THREE.Group(); t.position.set(G.camAxis[0], 0, G.camAxis[1]); t.add(m); ex.add(t); scene.add(ex); tiltGs.push(t);
  } else if (p.group === 'carriage') {
    ex.add(m); carriage.add(ex);
    ex.userData.ex = p.ex.map((v, i) => v - CARRIAGE_EX[i]);
  } else if (p.group === 'finger') {
    const h = new THREE.Group(); h.position.set(G.hinge[0], p.side * G.hinge[1], 0); h.add(m); ex.add(h); carriage.add(ex);
    ex.userData.ex = p.ex.map((v, i) => v - CARRIAGE_EX[i]);
    fingers.push({ g: h, side: p.side });
  } else if (p.group === 'link') {
    const h = new THREE.Group(); h.position.set(G.piv[0], p.side * G.linkY, G.piv[1] + (p.upper ? G.linkH : 0)); h.add(m); ex.add(h); scene.add(ex);
    links.push(h);
  } else { ex.add(m); scene.add(ex); }
}
// the carriage itself carries the claw parts; its own offset comes from the carriage part
const CARRIAGE_EX_V = new THREE.Vector3(...CARRIAGE_EX);

// camera view: frustum lines and the floor patch it sees
const viewG = new THREE.Group(); scene.add(viewG);
const fpMat = new THREE.MeshBasicMaterial({ color: 0x22aa55, transparent: true, opacity: 0.25, side: THREE.DoubleSide, depthWrite: false });
const fpLineMat = new THREE.LineBasicMaterial({ color: 0x22aa55 });
function rayDir(t, u, v) {
  const th = Math.tan(G.hfov / 2), tv = th / G.aspect, x = 1, y = -u * th, z = v * tv;
  const d = new THREE.Vector3(x * Math.cos(t) + z * Math.sin(t), y, -x * Math.sin(t) + z * Math.cos(t));
  return d.normalize();
}
function updateView(tiltDeg) {
  viewG.clear();
  const t = tiltDeg * D;
  const [LX, LZ] = G.lens;
  const lens = new THREE.Vector3(G.camAxis[0] + LX * Math.cos(t) + LZ * Math.sin(t), G.lensY, G.camAxis[1] - LX * Math.sin(t) + LZ * Math.cos(t));
  const far = 350, k = 10, edge = [];
  for (let i = 0; i <= k; i++) edge.push([-1 + 2 * i / k, -1]);
  for (let i = 0; i <= k; i++) edge.push([1, -1 + 2 * i / k]);
  for (let i = 0; i <= k; i++) edge.push([1 - 2 * i / k, 1]);
  for (let i = 0; i <= k; i++) edge.push([-1, 1 - 2 * i / k]);
  const hit = ([u, v]) => {
    const d = rayDir(t, u, v), hz = Math.hypot(d.x, d.y);
    if (d.z < -1e-6 && -lens.z / d.z * hz <= far) return lens.clone().addScaledVector(d, -lens.z / d.z);
    const q = lens.clone().addScaledVector(d, far / hz); q.z = 0; return q;
  };
  const pts = edge.map(hit).map(p => new THREE.Vector3(p.x, p.y, 0.3));
  const shape = new THREE.Shape(pts.map(p => new THREE.Vector2(p.x, p.y)));
  const patch = new THREE.Mesh(new THREE.ShapeGeometry(shape), fpMat); patch.position.z = 0.3; viewG.add(patch);
  viewG.add(new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(pts), fpLineMat));
  for (const c of [[-1, -1], [1, -1], [1, 1], [-1, 1], [0, 0]]) {
    viewG.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([lens, hit(c)]),
      new THREE.LineBasicMaterial({ color: 0x22aa55, transparent: true, opacity: c[0] === 0 ? 0.9 : 0.4 })));
  }
}

// competition arena (official layout), moved so the robot stays at the origin
const arena = new THREE.Group(); arena.visible = false; scene.add(arena);
const edgeMat = new THREE.LineBasicMaterial({ color: 0x6a717d, transparent: true, opacity: 0.7 });
for (const o of ARENA) {
  const lum = 0.299 * o.c[0] + 0.587 * o.c[1] + 0.114 * o.c[2];
  const col = new THREE.Color(...o.c.map(v => lum < 0.05 ? Math.max(v, 0.09) : v));
  let geo;
  if (o.box) geo = new THREE.BoxGeometry(...o.box);
  else { geo = new THREE.CylinderGeometry(o.cyl[0], o.cyl[0], o.cyl[1], 32); geo.rotateX(Math.PI / 2); }
  const m = new THREE.Mesh(geo, new THREE.MeshLambertMaterial({ color: col }));
  m.position.set(...o.t); m.userData.name = o.name.replace(/_/g, ' ');
  arena.add(m); meshes.push(m);
  if (!o.box || o.box[2] > 5) { const e = new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat); e.position.copy(m.position); arena.add(e); }
}
function placeArena(x, y, yawDeg) {   // robot pose in the arena -> the arena moves the other way
  const a = -yawDeg * D, c = Math.cos(a), s = Math.sin(a), X = x * 1000, Y = y * 1000;
  arena.rotation.z = a;
  arena.position.set(-(c * X - s * Y), -(s * X + c * Y), 0);
}

// height ruler beside the robot
const ruler = new THREE.Group(); scene.add(ruler);
function label(text, size = 40) {
  const cv = document.createElement('canvas'); cv.width = 256; cv.height = 64;
  const g = cv.getContext('2d'); g.font = 'bold 34px system-ui, sans-serif'; g.fillStyle = '#e05a2a';
  g.textBaseline = 'middle'; g.fillText(text, 4, 32);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(cv), depthTest: false }));
  sp.scale.set(size, size / 4, 1); return sp;
}
{
  const rx = -20, ry = -75, pts = [new THREE.Vector3(rx, ry, 0), new THREE.Vector3(rx, ry, 200)];
  for (let z = 0; z <= 200; z += 10) {
    const w = z % 50 === 0 ? 10 : 5;
    pts.push(new THREE.Vector3(rx, ry, z), new THREE.Vector3(rx - w, ry, z));
    if (z % 50 === 0 && z) { const l = label(z + ''); l.position.set(rx - 12, ry, z); ruler.add(l); }
  }
  ruler.add(new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: 0xe05a2a })));
  const ch = G.camAxis[1];     // dashed line at the camera's height
  const dl = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(rx, ry, ch), new THREE.Vector3(G.camAxis[0], ry, ch)]),
    new THREE.LineDashedMaterial({ color: 0xe05a2a, dashSize: 4, gapSize: 3 }));
  dl.computeLineDistances(); ruler.add(dl);
  const cl = label('camera ' + ch.toFixed(0), 44); cl.position.set(rx - 4, ry, ch + 7); ruler.add(cl);
}

// 20 x 20 x 20 cm size-limit box round the robot (rear of the deck to 200 mm ahead)
const limitBox = new THREE.Group(); scene.add(limitBox);
{
  const g = new THREE.BoxGeometry(200, 200, 200);
  const e = new THREE.LineSegments(new THREE.EdgesGeometry(g), new THREE.LineBasicMaterial({ color: 0xd04040 }));
  const f = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: 0xd04040, transparent: true, opacity: 0.05, depthWrite: false, side: THREE.DoubleSide }));
  [e, f].forEach(o => { o.position.set(-66 + 100, 0, 100); limitBox.add(o); });
  const l = label('200 mm limit', 64); l.position.set(-66 + 200, -100, 207); limitBox.add(l);
}

// controls
const $ = id => document.getElementById(id);
const tilt = $('tilt'), lift = $('lift'), fing = $('fing'), expl = $('expl');
tilt.max = G.tiltMax; lift.min = G.thetaD; lift.max = G.thetaU;
fing.min = G.fingerClosed; fing.max = G.fingerOpen;
tilt.value = G.tiltLine; lift.value = G.thetaU; fing.value = G.fingerClosed;
const startExploded = location.hash === '#exploded';
const startScene = (location.hash.match(/scene=(\w+)/) || [])[1] || null;
if (startExploded) expl.value = 100;

function apply() {
  const t = +tilt.value, th = +lift.value, ph = +fing.value;
  tiltGs.forEach(g => g.rotation.y = t * D);
  const k = +expl.value / 100;
  exps.forEach(e => e.position.set(...e.userData.ex.map(v => v * k)));
  const r = th * D;
  carriage.position.set(G.piv[0] + G.linkL * Math.cos(r) - G.cOff[0], 0, G.piv[1] + G.linkL * Math.sin(r) - G.cOff[1]);
  carriage.position.addScaledVector(CARRIAGE_EX_V, k);
  $('explV').textContent = k === 0 ? 'assembled' : Math.round(k * 100) + '%';
  links.forEach(h => h.rotation.y = -r);
  fingers.forEach(f => f.g.rotation.z = f.side * ph * D);
  $('tiltV').textContent = t.toFixed(1) + '° down';
  $('liftV').textContent = (th >= 0 ? '+' : '') + th.toFixed(1) + '°';
  $('fingV').textContent = ph <= G.fingerClosed + 0.5 ? 'closed' : ph >= G.fingerOpen - 0.5 ? 'open' : ph.toFixed(1) + '°';
  updateView(t);
  viewG.visible = $('showView').checked && k < 0.02;
  limitBox.visible = $('limit').checked && k < 0.02;
  const mode = Math.abs(t - G.tiltLine) < 1 ? 'line-following tilt' : Math.abs(t - G.tiltFar) < 1 ? 'far tilt (as in the sim)' : t.toFixed(0) + '° tilt';
  $('info').textContent = 'Camera at ' + mode + ', claw ' + (th > 40 ? 'raised' : th < -40 ? 'lowered' : 'moving');
}
[tilt, lift, fing, expl].forEach(e => e.addEventListener('input', apply));
let anim = null;
function animateExplode(to) {
  cancelAnimationFrame(anim);
  const from = +expl.value, t0 = performance.now();
  (function step(now) {
    const a = Math.min(1, (now - t0) / 700), e = a < .5 ? 2 * a * a : 1 - (-2 * a + 2) ** 2 / 2;
    expl.value = from + (to - from) * e; apply();
    if (a < 1) anim = requestAnimationFrame(step);
  })(t0);
}
$('explBtn').onclick = () => {
  const out = +expl.value <= 50;
  animateExplode(out ? 100 : 0);
  setView(out ? 'exploded' : 'iso');
};
$('fullBtn').onclick = () => document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen().catch(() => {});
document.addEventListener('fullscreenchange', () => $('fullBtn').textContent = document.fullscreenElement ? 'Exit full screen' : 'Full screen');
document.querySelectorAll('[data-tilt]').forEach(b => b.onclick = () => {
  tilt.value = b.dataset.tilt === 'far' ? G.tiltFar : b.dataset.tilt === 'line' ? G.tiltLine : 0; apply(); });
document.querySelectorAll('[data-lift]').forEach(b => b.onclick = () => {
  lift.value = b.dataset.lift === 'up' ? G.thetaU : G.thetaD; apply(); });
$('showView').onchange = apply;
let hw = false;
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
}
function setXray(on) { printed.forEach(m => { m.material.transparent = on; m.material.opacity = on ? 0.22 : 1; m.material.depthWrite = !on; }); }
for (const [k, v] of Object.entries(G.layouts)) { const o = document.createElement('option'); o.value = k; o.textContent = v; $('lay').appendChild(o); }
$('lay').onchange = vis;
$('showBoards').onchange = vis;
$('showScrews').onchange = vis;
$('hwBtn').onclick = () => {
  hw = !hw;
  $('hwBtn').textContent = hw ? 'Back to normal view' : 'Electronics & screws view';
  $('xray').checked = hw; setXray(hw);
  $('ruler').checked = $('limit').checked = !hw; ruler.visible = limitBox.visible = !hw;
  $('showBoards').checked = $('showScrews').checked = true;
  if (hw) { $('scn').value = 'none'; setScene('none'); expl.value = 0; apply(); setView('hw'); }
  vis();
};
$('showLines').onchange = e => lines.visible = e.target.checked && !arena.visible;
$('xray').onchange = e => setXray(e.target.checked);
$('spin').onchange = e => controls.autoRotate = e.target.checked;
$('ruler').onchange = e => ruler.visible = e.target.checked;
$('limit').onchange = e => limitBox.visible = e.target.checked && +expl.value === 0;
for (const [k, v] of Object.entries(SCENES)) { const o = document.createElement('option'); o.value = k; o.textContent = v.label; $('scn').appendChild(o); }
function setScene(k) {
  const on = k !== 'none';
  arena.visible = on; floor.visible = grid.visible = !on;
  lines.visible = !on && $('showLines').checked;
  if (on) {
    const sc = SCENES[k]; placeArena(...sc.pose);
    tilt.value = sc.tilt === 'line' ? G.tiltLine : G.tiltFar;
    lift.value = sc.lift === 'up' ? G.thetaU : G.thetaD;
    fing.value = sc.lift === 'up' ? G.fingerClosed : G.fingerOpen;
    expl.value = 0;
  }
  apply();
}
$('scn').onchange = e => setScene(e.target.value);
$('toggle').onclick = () => $('panel').classList.toggle('hidden');

const VIEWS = {
  iso: [[330, -330, 260], [40, 0, 60]], exploded: [[650, -700, 520], [30, 0, 170]], side: [[60, -520, 80], [60, 0, 70]], front: [[560, 0, 90], [20, 0, 70]],
  top: [[41, -1, 560], [40, 0, 0]], cam: [[110, 70, 120], [40, 0, 82]],
  eye: [[-260, -150, 70], [200, 40, 50]], hw: [[160, -260, 300], [-10, 0, 50]], arena: [[-300, -1800, 2600], [200, 0, 0]],
};
function setView(k) { const [p, t] = VIEWS[k]; camera.position.set(...p); controls.target.set(...t); controls.update(); }
document.querySelectorAll('[data-view]').forEach(b => b.onclick = () => setView(b.dataset.view));

// click a part to name it
const ray = new THREE.Raycaster(), mouse = new THREE.Vector2();
let down = null;
renderer.domElement.addEventListener('pointerdown', e => down = [e.clientX, e.clientY]);
renderer.domElement.addEventListener('pointerup', e => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
  const r = renderer.domElement.getBoundingClientRect();
  mouse.set((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1);
  ray.setFromCamera(mouse, camera);
  const hit = ray.intersectObjects(meshes.filter(m => m.visible && m.parent.visible), false)[0];
  if (hit) $('info').textContent = hit.object.userData.name;
});

function resize() { const w = innerWidth, h = innerHeight; renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix(); }
addEventListener('resize', resize); resize();
$('lineBtn').textContent = 'Line (' + G.tiltLine.toFixed(0) + '°)';
const startLayout = (location.hash.match(/layout=([ABC])/) || [])[1];
if (startLayout) $('lay').value = startLayout;
vis();
setView(startExploded ? 'exploded' : 'iso'); apply();
if (location.hash.includes('hw')) $('hwBtn').onclick();
if (startScene) { $('scn').value = startScene; setScene(startScene); }
const startCam = location.hash.match(/cam=(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)/);
if (startCam) { const v = startCam.slice(1).map(Number); camera.position.set(v[0], v[1], v[2]); controls.target.set(v[3], v[4], v[5]); controls.update(); }
(function loop() { requestAnimationFrame(loop); controls.update(); renderer.render(scene, camera); })();
</script>
</body>
</html>
'''

if __name__ == '__main__':
    # One robot build: the viewer is generated by chassis_optimized/make_viewer_tabs.py (Optimus Hand + dot board)
    import sys as _sys
    from pathlib import Path
    _sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'chassis_optimized'))
    import make_viewer_tabs
    make_viewer_tabs.main()
