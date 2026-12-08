#!/usr/bin/env python3
"""Every wall touch in a set of maze runs: WHICH part of the robot, DURING which motion, WHERE (maze cell).

  uv run --with mujoco --with numpy --with matplotlib python sim/physics/touch_analysis.py allmlpM16 sqM16 ...

For each [contact] in firmware.log it finds the robot pose in trace.txt, puts the robot outline (Design 4, axle frame)
there and takes the outline point nearest the touched geom as the touching part. The motion is the maze action the
firmware logged last; the cell is the cell it was at. Writes sim/out/touch_analysis/{touches.json, summary.txt, map.png}.
"""
import collections
import json
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import stall_report as sr   # noqa: E402

OUT = HERE.parent / 'out' / 'touch_analysis'
MAZE0 = (220.0, 1455.0)        # cell (0,0) centre in arena mm (Red B + 180)
PITCH = 250.0


def outline():
    pts, part = [], []
    def add(x, y, name): pts.append((x, y)); part.append(name)
    for x in np.linspace(-83.5, 19, 30):
        for y in (-45.0, 45.0):
            add(x, y, ('rear-left corner' if y > 0 else 'rear-right corner') if x < -55 else ('left side' if y > 0 else 'right side'))
    for y in np.linspace(-45, 45, 15):
        add(-83.5, y, 'rear-left corner' if y > 25 else ('rear-right corner' if y < -25 else 'back middle'))
    for x in np.linspace(-22, 22, 8):
        for y in (-54.0, 54.0):
            add(x, y, 'left wheel' if y > 0 else 'right wheel')
    for x in np.linspace(19, 84, 14):
        add(x, 47.0, 'left jaw / arm'); add(x, -37.0, 'right jaw / arm')
    for y in np.linspace(-37, 47, 10):
        add(84.0, y, 'jaw tips (front)')
    return np.array(pts), part


def motion_of(line):
    if 'recovery level' in line: return 'recovery ladder'
    if 'back out' in line and 'squaring' in line: return 'square-up back-out'
    if 'dog-leg' in line: return 'dog-leg ' + ('reverse' if 'rev' in line else 'forward')
    if 'turn back square' in line: return 'square-up turn'
    if 'turn short' in line: return 'turn retry'
    if 'pull' in line: return 'along pull'
    if 'aborted' in line: return 'leg abort / back'
    if 'exit' in line: return 'exit'
    if '-> dir' in line:
        rel = int(re.search(r'rel (\d)', line).group(1))
        return {0: 'forward leg', 1: '90 deg turn', 2: 'reverse leg', 3: '90 deg turn'}[rel]
    return None


def main(labels):
    m = mujoco.MjModel.from_xml_path(str(HERE / 'perabots_d4.xml'))
    rq = m.jnt_qposadr[m.joint('robot_free').id]
    P, part = outline()
    rows = []
    sweeps = []   # predictive guard decisions: (label, motion kind, action)
    for lab in labels:
        for d in sorted((HERE.parent / 'out' / 'regress' / lab).glob('seed*')):
            log = (d / 'firmware.log').read_text(errors='replace').splitlines()
            T, Q, *_ = sr.parse(d / 'trace.txt', d / 'firmware.log', m.nq)
            motion, cell, phase = None, None, 'trial 1'
            sq_prev, sq_chain = None, 0     # the same square-up re-sent in the same cell = a stalled square-up loop
            for ln in log:
                if ln.startswith('[full] corridor') or ln.startswith('[maze]'):
                    phase = 'maze'
                if ln.startswith('[t3]'):
                    phase = 'trial 3'
                if ln.startswith('[maze]'):
                    mm = re.search(r'(?:at|sense) \((\d),(\d)\)', ln)
                    if mm: cell = (int(mm.group(1)), int(mm.group(2)))
                    mo = motion_of(ln)
                    if mo: motion = mo
                    msq = re.search(r'at \((\d),(\d)\) (-?\d+) deg off the grid: turn back square', ln)
                    if msq:
                        cur = (msq.group(1), msq.group(2), int(msq.group(3)))
                        sq_chain = sq_chain + 1 if (sq_prev and sq_prev[:2] == cur[:2] and abs(sq_prev[2] - cur[2]) <= 6 and abs(cur[2]) >= 20) else 0
                        sq_prev = cur
                    elif ' -> dir ' in ln and ' rel 0 ' in ln and 'leg stopped' not in ln:
                        pass
                    if re.search(r'sense \((\d),(\d)\)', ln) and sq_prev and cell and (str(cell[0]), str(cell[1])) != sq_prev[:2]:
                        sq_prev, sq_chain = None, 0
                if ln.startswith('[sweep]'):
                    ms = re.search(r'\) (.+?): now .* -> (.+)$', ln)
                    if ms:
                        act = re.sub(r'[-\d.]+', '#', ms.group(2))
                        sweeps.append((lab, ms.group(1), act))
                        if phase == 'maze' and not act.startswith('skipped') and act != 'no safe plan':
                            motion = 'sweep-planned ' + act.split(' ')[0] + (' ' + act.split(' ')[1] if act.startswith('dog') else '')
                mc = re.match(r'\[contact\] t ([\d.]+) robot \S+ touches (\S+)', ln)
                if not mc:
                    continue
                t, g = float(mc.group(1)), mc.group(2)
                try:
                    gid = m.geom(g).id
                except Exception:
                    continue
                i = min(np.searchsorted(T, t), len(T) - 1)
                q = Q[i]
                x, y = q[rq] * 1000, q[rq + 1] * 1000
                hd = 2 * np.arctan2(q[rq + 6], q[rq + 3])
                ax, ay = x + 8 * np.cos(hd), y + 8 * np.sin(hd)
                c, s = np.cos(hd), np.sin(hd)
                W = np.stack([ax + P[:, 0] * c - P[:, 1] * s, ay + P[:, 0] * s + P[:, 1] * c], 1)
                gp, gs = m.geom_pos[gid][:2] * 1000, m.geom_size[gid][:2] * 1000
                dx = np.maximum(np.abs(W[:, 0] - gp[0]) - gs[0], 0); dy = np.maximum(np.abs(W[:, 1] - gp[1]) - gs[1], 0)
                k = int(np.argmin(dx * dx + dy * dy))
                rows.append({'run': f'{lab}/{d.name}', 'phase': phase, 'part': part[k], 'motion': motion if phase == 'maze' else phase,
                             'cell': list(cell) if (phase == 'maze' and cell) else None, 'wall': g,
                             'xy': [round(float(W[k, 0])), round(float(W[k, 1]))], 't': t,
                             'sq_loop': bool(phase == 'maze' and sq_chain >= 1)})
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'touches.json').write_text(json.dumps(rows))
    maze = [r for r in rows if r['phase'] == 'maze']
    lines = [f'{len(rows)} touch samples ({len(maze)} in the maze) from {", ".join(labels)}', '']
    def table(title, key):
        cnt = collections.Counter(key(r) for r in maze)
        lines.append(title)
        for k, v in cnt.most_common(12):
            lines.append(f'  {v:5d}  {100 * v / len(maze):4.0f}%  {k}')
        lines.append('')
    table('BY PART', lambda r: r['part'])
    table('BY MOTION', lambda r: r['motion'])
    table('BY CELL', lambda r: tuple(r['cell']) if r['cell'] else None)
    table('PART x MOTION (top 12)', lambda r: f"{r['part']:20s} during {r['motion']}")
    table('PART x CELL (top 12)', lambda r: f"{r['part']:20s} at {tuple(r['cell']) if r['cell'] else None}")
    if sweeps:
        lines.append(f'SWEEP GUARD decisions ({len(sweeps)})')
        for (k, a), v in collections.Counter((k, a) for _, k, a in sweeps).most_common(15):
            lines.append(f'  {v:5d}  {k:18s} -> {a}')
        lines.append('')
    runs = collections.Counter(r['run'] for r in maze)
    lines.append(f'runs with maze touches: {len(runs)}; worst: {runs.most_common(5)}')
    (OUT / 'summary.txt').write_text('\n'.join(lines))
    print('\n'.join(lines))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(13, 6.5))
    for gi in range(m.ngeom):
        n = m.geom(gi).name
        if n.startswith('maze_wall') or n.startswith('s2_wall') or n.startswith('exit_wall'):
            gp, gs = m.geom_pos[gi][:2] * 1000, m.geom_size[gi][:2] * 1000
            ax.add_patch(plt.Rectangle((gp[0] - gs[0], gp[1] - gs[1]), 2 * gs[0], 2 * gs[1], color='#555'))
    colors = {'rear-left corner': '#d62728', 'rear-right corner': '#ff7f0e', 'jaw tips (front)': '#1f77b4',
              'left jaw / arm': '#17becf', 'right jaw / arm': '#9467bd', 'left side': '#2ca02c', 'right side': '#bcbd22',
              'left wheel': '#8c564b', 'right wheel': '#e377c2', 'back middle': '#7f7f7f'}
    for p, col in colors.items():
        xy = np.array([r['xy'] for r in maze if r['part'] == p])
        if len(xy):
            ax.scatter(xy[:, 0], xy[:, 1], s=14, c=col, alpha=0.6, label=f'{p} ({len(xy)})')
    for r_ in range(4):
        for c_ in range(9):
            ax.text(MAZE0[0] + c_ * PITCH, MAZE0[1] + r_ * PITCH, f'{r_},{c_}', ha='center', va='center', fontsize=8, color='#aaa')
    ax.set_aspect('equal'); ax.set_xlim(0, 2440); ax.set_ylim(1300, 2470)
    ax.set_title('KATI maze wall touches: where, and which part of the robot (colour)')
    ax.legend(loc='upper left', bbox_to_anchor=(1.0, 1.0), fontsize=8)
    fig.tight_layout(); fig.savefig(OUT / 'map.png', dpi=110)
    print('wrote', OUT / 'map.png')


if __name__ == '__main__':
    main(sys.argv[1:] or ['allmlpM16'])
