#!/usr/bin/env python3
"""Builds driver_wiring.html: STM32 -> dot board (socket, bridge / jumper) -> JM -> cable -> TB6612FNG.

Everything is drawn from board_dot.json (the same data the dot-board page, the 3D model and check_board.py use), so the
close-up cannot disagree with the design. Re-run after any dot-board change:   python3 tools/circuit/make_driver_page.py
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
d = json.loads((HERE / 'board_dot.json').read_text())
COLS = 'ABCDEFGHIJKLMNOPQRSTUVWX'

MOT = ['MOT_AIN1', 'MOT_AIN2', 'MOT_PWMA', 'MOT_BIN1', 'MOT_BIN2', 'MOT_PWMB', 'MOT_STBY']
FN = {'MOT_AIN1': 'left motor direction 1', 'MOT_AIN2': 'left motor direction 2', 'MOT_PWMA': 'left motor speed (PWM, 20 kHz)',
      'MOT_BIN1': 'right motor direction 1', 'MOT_BIN2': 'right motor direction 2', 'MOT_PWMB': 'right motor speed (PWM, 20 kHz)',
      'MOT_STBY': 'driver enable (STBY)'}
jm = next(h for h in d['headers'] if h['ref'] == 'JM')
jm_by_net = {p['net']: p for p in jm['pins']}
sock_by_net = {s['net']: s for s in d['sockets'] if s['net'] in MOT}
link_by_net = {n: next(l for l in d['links'] if l['net'] == n) for n in MOT}

rows = sorted({int(p['hole'][1:]) for p in jm['pins']}, reverse=True)          # top row first (rows printed from the bottom)
cols = sorted({p['hole'][0] for p in jm['pins']} | {sock_by_net[n]['hole'][0] for n in MOT}, key=COLS.index)
cols = COLS[COLS.index(cols[0]):COLS.index(cols[-1]) + 1]                     # every column in between

# ---- close-up SVG (X-ray: top view, underside links drawn through)
P, X0, Y0 = 70, 260, 70
X = lambda c: X0 + cols.index(c) * P
Y = lambda r: Y0 + rows.index(r) * P
W = X0 + (len(cols) - 1) * P + 330
H = Y0 + (len(rows) - 1) * P + 90
COL = {'MOT_AIN1': '#ff5a4a', 'MOT_AIN2': '#ff5a4a', 'MOT_PWMA': '#ff8f3a', 'MOT_BIN1': '#4f8dff', 'MOT_BIN2': '#4f8dff',
       'MOT_PWMB': '#2fb6c9', 'MOT_STBY': '#b06be0', 'GND': '#8a8f96', '+3V3': '#f08a00'}
g = [f'<rect x="{X0 - P / 2 - 10}" y="{Y0 - P / 2 - 20}" width="{(len(cols)) * P + 20}" height="{len(rows) * P + 30}" rx="10" fill="#1f7a46"/>']
sock_cols = sorted({sock_by_net[n]['hole'][0] for n in MOT}, key=COLS.index)
g.append(f'<rect x="{X(sock_cols[0]) - 26}" y="{Y0 - P / 2 - 12}" width="{(len(sock_cols) - 1) * P + 52}" height="{len(rows) * P + 14}" rx="4" fill="#202226"/>')
g.append(f'<text x="{(X(sock_cols[0]) + X(sock_cols[-1])) / 2}" y="{Y0 - P / 2 - 26}" text-anchor="middle" class="lbl">STM32 socket J2</text>')
jm_cols = sorted({p['hole'][0] for p in jm['pins']}, key=COLS.index)
g.append(f'<text x="{(X(jm_cols[0]) + X(jm_cols[-1])) / 2}" y="{Y0 - P / 2 - 26}" text-anchor="middle" class="lbl">JM header</text>')
for c in cols:
    g.append(f'<text x="{X(c)}" y="{Y0 + (len(rows) - 1) * P + 62}" text-anchor="middle" class="axis">{c}</text>')
for r in rows:
    g.append(f'<text x="{X0 - P / 2 - 26}" y="{Y(r) + 5}" text-anchor="middle" class="axis">{r}</text>')
# links first (under the pads)
for n in MOT:
    l = link_by_net[n]; pts = [(X(h[0]), Y(int(h[1:]))) for h in l['holes']]
    if l['kind'] == 'bridge':
        (xa, ya), (xb, yb) = pts
        g.append(f'<line x1="{xa}" y1="{ya}" x2="{xb}" y2="{yb}" stroke="#d9dde2" stroke-width="16" stroke-linecap="round"/>')
    else:
        (xa, ya), (xb, yb) = pts[0], pts[-1]
        g.append(f'<path d="M{xa} {ya} C {xa} {ya - 38}, {xb} {yb - 38}, {xb} {yb}" fill="none" stroke="{COL[n]}" stroke-width="6" stroke-linecap="round"/>')
# power rails at JM's GND / 3V3 columns
for net, lab in (('GND', 'GND rail'), ('+3V3', '3V3 rail (UA)')):
    p = jm_by_net[net]; x = X(p['hole'][0])
    g.append(f'<line x1="{x}" y1="{Y0 - P / 2 - 8}" x2="{x}" y2="{Y0 + (len(rows) - 1) * P + 30}" stroke="#d9dde2" stroke-width="5" opacity=".85"/>')
# holes
used = {sock_by_net[n]['hole'] for n in MOT} | {p['hole'] for p in jm['pins']}
for c in cols:
    for r in rows:
        h = f'{c}{r}'
        if h in {p['hole'] for p in jm['pins']}:
            g.append(f'<rect x="{X(c) - 15}" y="{Y(r) - 15}" width="30" height="30" fill="#141518" stroke="#2c2f34"/><rect x="{X(c) - 4}" y="{Y(r) - 4}" width="8" height="8" fill="#e7c766"/>')
        elif c in sock_cols:
            g.append(f'<rect x="{X(c) - 7}" y="{Y(r) - 7}" width="14" height="14" fill="#08090a" stroke="{"#ff7a00" if h in used else "#3a3d42"}" stroke-width="{3 if h in used else 1.5}"/>')
        else:
            g.append(f'<circle cx="{X(c)}" cy="{Y(r)}" r="11" fill="#cfd4db"/><circle cx="{X(c)}" cy="{Y(r)}" r="5" fill="#101214"/>')
# STM32 pin names left of the socket, TB6612 pin names right of JM
for n in MOT:
    s = sock_by_net[n]; x, y = X(s['hole'][0]), Y(int(s['hole'][1:]))
    left = s['hole'][0] == sock_cols[0]
    tx = X0 - P / 2 - 60 if left else X0 - P / 2 - 60
    g.append(f'<text x="{tx}" y="{y + 5 + (0 if left else 16)}" text-anchor="end" class="pin" fill="{COL[n]}">{s["mcu"]} · J2-{s["pin"]} → {s["hole"]}</text>')
xr = X(cols[-1]) + 66
for p in jm['pins']:
    y = Y(int(p['hole'][1:]))
    same_row = [q for q in jm['pins'] if q['hole'][1:] == p['hole'][1:]]
    k = same_row.index(p)
    g.append(f'<text x="{xr}" y="{y - 8 + k * 15}" class="pin" fill="{COL.get(p["net"], "#888")}">{p["hole"]} {p["label"]} → TB6612 {"VCC" if p["label"] == "3V3" else p["label"]}</text>')
closeup = f'<svg viewBox="-40 0 {W} {H}" role="img" aria-label="Close-up of the dot board: STM32 socket holes, solder bridges and jumpers to the JM header">{"".join(g)}</svg>'

# ---- path table
rows_html = ''
for n in MOT:
    s, l, p = sock_by_net[n], link_by_net[n], jm_by_net[n]
    link = ('solder bridge ' + ' – '.join(l['holes'])) if l['kind'] == 'bridge' else ('jumper wire ' + ' → '.join(l['holes']))
    rows_html += (f'<tr><td class="mono"><b>{s["mcu"]}</b> (J2-{s["pin"]})</td><td class="mono">{s["hole"]}</td><td>{link}</td>'
                  f'<td class="mono"><b>{p["hole"]}</b></td><td>→ <b>{p["label"]}</b></td><td>{FN[n]}</td></tr>')
for net, to in (('GND', 'GND'), ('+3V3', 'VCC (3.3 V logic)')):
    p = jm_by_net[net]
    rows_html += f'<tr><td>–</td><td>–</td><td>{"right GND rail (X column)" if net == "GND" else "aux 3V3 rail from UA (W column)"}</td><td class="mono"><b>{p["hole"]}</b></td><td>→ <b>{to}</b></td><td>{"common ground" if net == "GND" else "driver logic supply"}</td></tr>'

page = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>KATI – STM32 to the TB6612 motor driver</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  :root {{ --bg:#fafaf7; --ink:#1d1d1b; --mute:#6b6b66; --line:#d9d8d2; --card:#f1f0eb; --box:#fff; }}
  @media (prefers-color-scheme: dark) {{ :root {{ --bg:#161615; --ink:#ecebe6; --mute:#9b9a94; --line:#3a3936; --card:#1f1f1d; --box:#22221f; }} }}
  * {{ box-sizing:border-box; }}
  body {{ margin:0; background:var(--bg); color:var(--ink); font:15px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif; }}
  main {{ max-width:1240px; margin:0 auto; padding:26px 20px 60px; }}
  h1 {{ font-size:24px; margin:0 0 4px; }} h2 {{ font-size:18px; margin:26px 0 8px; }} h3 {{ font-size:15px; margin:0 0 6px; }}
  .sub {{ color:var(--mute); margin:0 0 14px; max-width:920px; }}
  .card {{ border:1px solid var(--line); border-radius:10px; padding:14px; background:var(--card); }}
  svg {{ width:100%; height:auto; display:block; }}
  svg text {{ fill:var(--ink); font-family:system-ui,-apple-system,sans-serif; }}
  .lbl {{ font-size:15px; font-weight:700; }} .axis {{ font-size:14px; font-weight:600; fill:var(--mute) !important; }}
  .pin {{ font-family:ui-monospace,"IBM Plex Mono",monospace; font-size:13.5px; font-weight:600; }}
  .bx {{ fill:var(--box); stroke:var(--ink); stroke-width:1.6; }} .t {{ font-size:16px; font-weight:700; }} .s {{ font-size:12px; fill:var(--mute) !important; }}
  .m {{ font-family:ui-monospace,"IBM Plex Mono",monospace; font-size:12.5px; }} .w {{ fill:none; stroke-width:3; stroke-linecap:round; }}
  table {{ border-collapse:collapse; width:100%; font-size:14px; }}
  th, td {{ text-align:left; padding:6px 8px; border-bottom:1px solid var(--line); vertical-align:top; }}
  th {{ color:var(--mute); font-weight:600; font-size:12px; text-transform:uppercase; letter-spacing:.04em; }}
  td.mono {{ font-family:ui-monospace,"IBM Plex Mono",monospace; white-space:nowrap; }}
  .grid2 {{ display:grid; grid-template-columns:1fr 1fr; gap:18px; margin-top:18px; }} @media (max-width:880px) {{ .grid2 {{ grid-template-columns:1fr; }} }}
  .warn {{ border-left:4px solid #d0312d; padding-left:12px; }} ul, ol {{ margin:0; padding-left:20px; }} li {{ margin:4px 0; }}
  .key {{ display:flex; flex-wrap:wrap; gap:16px; font-size:13px; margin:0 0 10px; }} .key span {{ display:inline-flex; gap:7px; align-items:center; }}
  .key i {{ width:26px; height:6px; border-radius:3px; display:inline-block; }}
</style>
</head>
<body>
<main>
  <h1>STM32 → TB6612FNG motor driver</h1>
  <p class="sub">Every control wire from the STM32 to the motor driver: its STM32 pin, the hole of the STM32 socket, the link on the dot
    board, the JM header pin and where the cable goes on the TB6612. Drawn from <span class="m">board_dot.json</span> by
    <span class="m">make_driver_page.py</span>. Hole names are as printed on our dot board (rows count from the bottom, 30 at the top);
    the STM32 sits chip side down.</p>

  <h2>1 · On the dot board (X-ray: seen from the top, underside links drawn through)</h2>
  <div class="key"><span><i style="background:#d9dde2"></i>solder bridge (neighbouring pads)</span>
    <span><i style="background:#ff5a4a"></i>insulated jumper wire, coloured by signal</span>
    <span><i style="background:#d9dde2;height:3px"></i>bare-wire rail (GND / 3V3)</span></div>
  <div class="card">{closeup}</div>
  <p class="sub" style="margin-top:8px">Pattern: STM32 pins in the outer socket column reach JM with a short solder bridge to the next
    column; pins in the inner column need an insulated jumper that hops over to the JM column beyond.</p>

  <h2>2 · Cable: JM → TB6612FNG</h2>
  <div class="card">
  <svg viewBox="0 0 1200 400" role="img" aria-label="JM header pins wired one to one to the TB6612FNG control pins">
    <rect class="bx" x="20" y="34" width="300" height="330" rx="8"/><text class="t" x="34" y="26">Dot board · JM</text>
    <g class="m">{''.join(f'<text x="34" y="{74 + i * 34}">{p["hole"]}  {p["label"]}</text>' for i, p in enumerate(jm['pins']))}</g>
    {''.join(f'<path class="w" stroke="{COL.get(p["net"], "#888")}" d="M320 {70 + i * 34} H520"/>' for i, p in enumerate(jm['pins']))}
    <rect class="bx" x="520" y="34" width="260" height="330" rx="8"/><text class="t" x="650" y="26" text-anchor="middle">TB6612FNG module</text>
    <g style="font-size:13px;font-weight:600">{''.join(f'<text x="532" y="{74 + i * 34}">{"VCC" if p["label"] == "3V3" else p["label"]}</text>' for i, p in enumerate(jm['pins']))}
      <text x="768" y="74" text-anchor="end">VM</text><text x="768" y="108" text-anchor="end">GND</text>
      <text x="768" y="176" text-anchor="end">AO1</text><text x="768" y="210" text-anchor="end">AO2</text>
      <text x="768" y="278" text-anchor="end">BO1</text><text x="768" y="312" text-anchor="end">BO2</text></g>
    <path class="w" stroke="#d0312d" d="M780 70 H900"/><text class="s" x="908" y="74">battery + after the switch (6–8.4 V)</text>
    <path class="w" stroke="#8a8f96" d="M780 104 H900"/><text class="s" x="908" y="108">battery − / common GND</text>
    <path class="w" stroke="#ff5a4a" d="M780 172 H900"/><path class="w" stroke="#ff5a4a" d="M780 206 H900"/>
    <text class="s" x="908" y="176">LEFT motor wire 1</text><text class="s" x="908" y="210">LEFT motor wire 2</text>
    <path class="w" stroke="#4f8dff" d="M780 274 H900"/><path class="w" stroke="#4f8dff" d="M780 308 H900"/>
    <text class="s" x="908" y="278">RIGHT motor wire 1</text><text class="s" x="908" y="312">RIGHT motor wire 2</text>
    <text class="s" x="650" y="390" text-anchor="middle">+ 10 kΩ from STBY to GND at the module (motors off during reset / flashing)</text>
  </svg>
  </div>

  <h2>3 · Full path, wire by wire</h2>
  <div class="card"><table>
    <tr><th>STM32 pin</th><th>Socket hole</th><th>Link on the dot board</th><th>JM hole</th><th>Cable → TB6612</th><th>Function</th></tr>
    {rows_html}
  </table></div>

  <div class="grid2">
    <div class="card">
      <h3>How the firmware drives it (motor.cppm)</h3>
      <table>
        <tr><th>Wanted</th><th>IN1 (AIN1 / BIN1)</th><th>IN2 (AIN2 / BIN2)</th><th>PWM</th></tr>
        <tr><td>forward</td><td>LOW</td><td>HIGH</td><td>duty = speed</td></tr>
        <tr><td>reverse</td><td>HIGH</td><td>LOW</td><td>duty = speed</td></tr>
        <tr><td>coast (free-wheel)</td><td>LOW</td><td>LOW</td><td>0</td></tr>
      </table>
      <p class="sub" style="margin-top:8px">Motor A = LEFT wheel (PD8 / PD9 / PD14), motor B = RIGHT wheel (PD10 / PD11 / PD15).
        STBY (PD12) HIGH = driver on. No command for 1 s → the firmware stops both motors.</p>
    </div>
    <div class="card warn">
      <h3>Before powering</h3>
      <ul>
        <li>JM is 9 pins on four rows: {', '.join(p['hole'] for p in jm['pins'])}. Use a 9-wire female-female Dupont lead.</li>
        <li>Meter check, STM32 out: no beep between any two neighbouring JM pins, and none from W27 (3V3) to X27 (GND).</li>
        <li>VM is the battery, never the 5 V rail; TB6612 VCC is 3.3 V from JM, never the battery.</li>
        <li>Wheels off the table for the first drive test. A wheel turning backwards: swap its two motor wires at AO / BO.</li>
      </ul>
    </div>
  </div>
  <p class="sub" style="margin-top:14px">See also the Motors page (encoders, motor wiring, testing) and the Dot board page (every hole).</p>
</main>
</body>
</html>
"""
(HERE / 'driver_wiring.html').write_text(page)
print('driver_wiring.html written:', len(MOT), 'control lines,', len(jm['pins']), 'JM pins')
