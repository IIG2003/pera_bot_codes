#!/usr/bin/env python3
"""Guard rail 2d scorecard: every grid re-localization vs the simulator's truth (sim/out/cloud/NAME/*.json)."""
import json, math, re, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
RX = re.compile(r'grid re-localize at \((\d),(\d)\): now (\d+) mm best (\d+) second (\d+|inf) -> (MOVED to|kept, best) '
                r'\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\) from \((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\) \| true body \((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\)')
for f in [f for f in sorted((ROOT / 'sim' / 'out' / 'cloud' / sys.argv[1]).glob('*.json')) if f.name != 'call_ids.json']:
    R = [r for r in json.loads(f.read_text()) if 'error' not in r]
    moved = kept = better = worse = 0; e_before, e_after = [], []
    for r in R:
        for m in RX.finditer(r.get('events', '')):
            bx, by = float(m.group(7)), float(m.group(8)); fx, fy = float(m.group(10)), float(m.group(11))
            tx, ty = float(m.group(13)), float(m.group(14))
            eb, ea = math.hypot(fx - tx, fy - ty), math.hypot(bx - tx, by - ty)
            if m.group(6).startswith('MOVED'):
                moved += 1; e_before.append(eb); e_after.append(ea); better += ea < eb - 20; worse += ea > eb + 20
            else:
                kept += 1
    ok = sum(1 for r in R if r.get('maze') and all(r['maze'].get(k) == v for k, v in (r.get('maze_truth') or {}).items()))
    kr = sum(r.get('events', '').count('proven open (kept)') for r in R)
    md = lambda v: round(sorted(v)[len(v) // 2]) if v else None
    print(f'{f.stem:6s} runs {len(R)} maze right {ok} touches {sum(r.get("contacts", 0) for r in R)} proven-open restarts {kr} | '
          f're-localizations: moved {moved} (closer to truth {better}, further {worse}; error median {md(e_before)} -> {md(e_after)} mm), refused {kept}')
