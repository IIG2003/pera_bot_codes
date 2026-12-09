#!/usr/bin/env python3
"""Where does the robot get lost? From the simulator truth at every maze sense (believed vs true axle position), find each
moment the position error first goes from < 60 mm to > 150 mm, and rank the maze actions logged just before it."""
import json, math, re, sys, collections
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
RX = re.compile(r'\[maze\] t ([\d.]+) truth \((\d),(\d)\): heading before (-?[\d.]+) after (-?[\d.]+) true (-?[\d.]+) \(snap \w+\) '
                r'pos \((-?\d+),(-?\d+)\) true \((-?\d+),(-?\d+)\)')
for f in [f for f in sorted((ROOT / 'sim' / 'out' / 'cloud' / sys.argv[1]).glob('*.json')) if f.name != 'call_ids.json']:
    R = [r for r in json.loads(f.read_text()) if 'error' not in r]
    causes, events, runs_lost = collections.Counter(), [], 0
    for r in R:
        L = r.get('events', '').splitlines(); ok_i = None; lost = False
        for i, l in enumerate(L):
            m = RX.search(l)
            if not m: continue
            e = math.hypot(float(m.group(7)) - float(m.group(9)), float(m.group(8)) - float(m.group(10)))
            if e < 60: ok_i = i
            elif e > 150 and ok_i is not None and not lost:
                lost = True
                acts = [x for x in L[ok_i + 1:i] if x.startswith('[maze]') and ' truth ' not in x and ' sense ' not in x]
                key = re.sub(r'-?\d+(\.\d+)?', '#', acts[-1].split(': ', 1)[-1] if acts else 'none')[:70]
                for a in acts: 
                    k2 = re.sub(r'-?\d+(\.\d+)?', '#', a.split(') ', 1)[-1] if ') ' in a else a)[:60]
                causes[k2] += 1
                events.append((r['seed'], m.group(2), m.group(3), round(e), acts[-4:]))
        runs_lost += lost
    print(f'{f.stem}: {len(R)} runs, {runs_lost} got lost (> 150 mm after being < 60 mm)')
    print('  actions between the last good sense and the lost one:')
    for k, v in causes.most_common(12): print(f'   {v:3d}  {k}')
    for ev in events[:8]:
        print('  seed', ev[0], 'lost at', (ev[1], ev[2]), ev[3], 'mm; last actions:')
        for a in ev[4]: print('      ', a[:150])
