#!/usr/bin/env python3
"""Heading / position truth per arm (simulator truth lines at every maze sense): median |heading error|, share > 10 deg,
runs that got lost (position error > 150 mm), snap refusals (guard rail H), correct answers, touches."""
import json, math, re, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
RX = re.compile(r'truth \((\d),(\d)\): heading before (-?[\d.]+) after (-?[\d.]+) true (-?[\d.]+) \(snap \w+\) pos \((-?\d+),(-?\d+)\) true \((-?\d+),(-?\d+)\)')
for f in [f for f in sorted((ROOT / 'sim' / 'out' / 'cloud' / sys.argv[1]).glob('*.json')) if f.name != 'call_ids.json']:
    R = [r for r in json.loads(f.read_text()) if 'error' not in r]
    he, lost, ref, lost_touch, ok = [], 0, 0, 0, 0
    for r in R:
        ev = r.get('events', ''); ref += ev.count('snap refused'); mx = 0
        for m in RX.finditer(ev):
            he.append(abs((float(m.group(4)) - float(m.group(5)) + 180) % 360 - 180))
            mx = max(mx, math.hypot(int(m.group(6)) - int(m.group(8)), int(m.group(7)) - int(m.group(9))))
        if mx > 150: lost += 1; lost_touch += r.get('contacts', 0)
        ok += bool(r.get('maze') and all(r['maze'].get(k) == v for k, v in (r.get('maze_truth') or {}).items()))
    he.sort()
    print(f'{f.stem:5s} runs {len(R)} correct {ok} touches {sum(r.get("contacts", 0) for r in R)} | heading err median '
          f'{he[len(he) // 2]:.1f} deg, > 10 deg {100 * sum(x > 10 for x in he) / max(1, len(he)):.1f} % of senses | lost runs {lost} '
          f'({lost_touch} touches) | snap refusals {ref}')
