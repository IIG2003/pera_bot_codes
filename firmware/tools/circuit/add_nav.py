"""Insert / refresh the shared page switcher in the circuit pages (idempotent). Run: python3 add_nav.py *.html"""
import re, sys
from pathlib import Path
PAGES = [('3d', '../../cad/chassis_optimized/robot_assembly.html', '3D assembly'),
         ('index.html', 'index.html', 'Wiring map'),
         ('schematic.html', 'schematic.html', 'Schematic'),
         ('perfboard.html', 'perfboard.html', 'Dot board'),
         ('motor_wiring.html', 'motor_wiring.html', 'Motors'),
         ('driver_wiring.html', 'driver_wiring.html', 'Driver'),
         ('battery_wiring.html', 'battery_wiring.html', 'Battery'),
         ('shopping.html', 'shopping.html', 'Shopping list')]
CSS = ('<style id="pbnav-css">.pbnav{display:flex;flex-wrap:wrap;gap:4px;align-items:center;padding:6px max(3vw,16px);'
       'background:#15181d;border-bottom:1px solid #2f353e;font:500 14px/1.2 "IBM Plex Sans",system-ui,sans-serif}'
       '.pbnav b{color:#9aa3af;font-weight:600;margin-right:8px;letter-spacing:.02em}'
       '.pbnav a{color:#e6e9ee;text-decoration:none;padding:8px 12px;border-radius:6px;min-height:36px;display:inline-flex;align-items:center}'
       '.pbnav a:hover{background:#2a2f37}.pbnav a[aria-current=page]{background:#ff7a00;color:#15181d}'
       '.pbnav a:focus-visible{outline:3px solid #2f6bff;outline-offset:1px}@media print{.pbnav{display:none}}</style>')
def nav(cur):
    links = ''.join(f'<a href="{h}"{" aria-current=page" if k == cur else ""}>{t}</a>' for k, h, t in PAGES)
    return f'<nav class="pbnav" aria-label="PeraBots pages"><b>PeraBots</b>{links}</nav>'
for f in sys.argv[1:]:
    p = Path(f); s = p.read_text()
    s = re.sub(r'<style id="pbnav-css">.*?</style>', '', s, flags=re.S)
    s = re.sub(r'<nav class="pbnav".*?</nav>\n?', '', s, flags=re.S)
    s = s.replace('</head>', CSS + '\n</head>', 1)
    s = s.replace('<body>\n', '<body>\n' + nav(p.name) + '\n', 1)
    assert s.count('class="pbnav"') == 1, f
    p.write_text(s); print('nav ->', f)
