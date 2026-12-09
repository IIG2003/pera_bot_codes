#!/usr/bin/env python3
"""Per-situation counts for a cloud A/B (sim/out/cloud/NAME/*.json with 'events' logs): the guard rails' targets.

  python3 sim/cloud/ab_events.py NAME
Counts per arm:
  sq_loop_touches   touches while the same square-up (same cell, angle within 6 deg, >= 20 deg) is re-sent
  kept_restarts     legs stopped at once where the map says 'proven open' (the restart loop)
  kept_touches      touches between two such stops in the same cell
  flips / bans      how often guard rail 1 / 2 fired
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def counts(ev):
    c = dict(touches=0, sq_loop_touches=0, kept_restarts=0, kept_touches=0, flips=0, bans=0, recentres=0, sidesteps=0)
    sq_prev, chain, in_kept = None, 0, False
    for ln in ev.splitlines():
        if ln.startswith('[contact]'):
            c['touches'] += 1
            if chain >= 1: c['sq_loop_touches'] += 1
            elif in_kept: c['kept_touches'] += 1
            continue
        m = re.search(r'at \((\d),(\d)\) (-?\d+) deg off the grid: turn back square', ln)
        if m:
            cur = (m.group(1), m.group(2), int(m.group(3)))
            chain = chain + 1 if (sq_prev and sq_prev[:2] == cur[:2] and abs(sq_prev[2] - cur[2]) <= 6 and abs(cur[2]) >= 20) else 0
            sq_prev = cur
            continue
        if 'proven open (kept)' in ln:
            c['kept_restarts'] += 1; in_kept = True
        elif 'leg stopped' in ln or re.search(r'sense \(\d,\d\)', ln) is None and '-> dir' not in ln:
            pass
        ms = re.search(r'sense \((\d),(\d)\)', ln)
        if ms and sq_prev and (ms.group(1), ms.group(2)) != sq_prev[:2]:
            sq_prev, chain = None, 0
        if ms and in_kept and 'proven open' not in ln:
            pass
        if re.search(r'leg stopped after [1-9]', ln) or 'arrive' in ln:
            in_kept = False
        if 'square-up stalled' in ln: c['flips'] += 1
        if 'avoid that move (ban' in ln: c['bans'] += 1
        if 'side wall says' in ln: c['recentres'] += 1
        if 'side-step' in ln: c['sidesteps'] += 1
    return c


def main(name):
    for f in [f for f in sorted((ROOT / 'sim' / 'out' / 'cloud' / name).glob('*.json')) if f.name != 'call_ids.json']:
        runs = json.loads(f.read_text())
        tot = {}
        have = 0
        for r in runs:
            if 'events' not in r: continue
            have += 1
            for k, v in counts(r['events']).items(): tot[k] = tot.get(k, 0) + v
        print(f'{f.stem:14s} runs with logs {have:2d}  ' + '  '.join(f'{k} {v}' for k, v in tot.items()))


if __name__ == '__main__':
    main(sys.argv[1])
