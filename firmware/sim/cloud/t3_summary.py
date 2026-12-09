#!/usr/bin/env python3
"""Trial 3 / full-mission scorecard for a cloud A/B (sim/out/cloud/NAME/*.json, mission A):
maze right, reached Trial 3, right target, piece placed (< 40 mm), board untouched, END reached, whole run clean."""
import json, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
for f in [f for f in sorted((ROOT / 'sim' / 'out' / 'cloud' / sys.argv[1]).glob('*.json')) if f.name != 'call_ids.json']:
    R = [r for r in json.loads(f.read_text()) if 'error' not in r]
    mz = [r for r in R if r.get('maze') and r.get('maze_truth') and all(r['maze'].get(k) == v for k, v in r['maze_truth'].items())]
    t3 = [r for r in R if (r.get('t3') or {}).get('result')]
    tgt = [r for r in t3 if r['t3']['target_fw'] == r['t3']['target_truth']]
    placed = [r for r in tgt if r['t3']['piece_err_mm'] < 40 and r['t3']['board_pieces_moved_mm'] < 10]
    end = [r for r in placed if r['t3']['end_err_mm'] < 150]
    print(f"{f.stem:12s} runs {len(R):2d}  maze right {len(mz):2d}  reached T3 {len(t3):2d}  right target {len(tgt):2d}  "
          f"placed {len(placed):2d}  + END {len(end):2d}  board knocked {sum(1 for r in t3 if r['t3']['board_pieces_moved_mm'] >= 10)}  "
          f"touches {sum(r.get('contacts', 0) for r in R)}")
