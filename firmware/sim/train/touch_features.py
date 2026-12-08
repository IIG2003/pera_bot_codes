#!/usr/bin/env python3
"""Touch-risk features, done properly (v2), from the firmware's own log - only what the robot itself knows.

v1 (touch_rules.py) fed the raw [rv] samples: an invalid ToF reading became "600 mm" (no reading == far), no
filtering, no time context, no geometry. v2:
  - validity: per sensor a flag; distances clipped 0..600, invalid -> 600 + flag (the model can tell them apart)
  - noise: median of the last 3 samples (0.3 s) per sensor
  - time: approach rate per sensor (mm/s over 0.3 s, + = getting closer) and time-to-contact (distance / rate,
    capped 5 s); the minimum over the last 1 s per sensor group
  - geometry: the robot's outline (robot_geometry.hpp kOutline: body, wheels, arm) placed at the pose the robot
    believes, against the walls of its OWN cell map (from its [maze] sense lines; Unknown = no wall); clearance per
    part (rear-left, rear-right, body side, wheels, jaws) and overall
  - pose: along / across in the cell, heading error to the grid, speed, turn rate (from the believed pose)
  - what it is doing: leg / spin / square-up / dog-leg / pull / recovery
Label: a touch STARTS within the next 1.0 s (samples already touching are dropped).

  uv run --with numpy python sim/train/touch_features.py sim/out/train/touch_v2.npz v3M16 v4M16 ...
"""
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SENS = ['F', 'FL45', 'FR45', 'FL70', 'FR70', 'L', 'R', 'B']
GROUPS = {'front': [0, 1, 2], 'left': [3, 5], 'right': [4, 6], 'back': [7]}
MOTIONS = ['leg', 'spin', 'square-up', 'dog-leg', 'pull', 'recovery', 'other']
PARTS = ['rear_left', 'rear_right', 'body', 'wheel_l', 'wheel_r', 'jaw']
OUTLINE = [(-83.5, 19.0, -45.0, 45.0), (-22.0, 22.0, -54.0, 54.0), (19.0, 84.0, -37.0, 47.0)]   # axle frame (D4)
PITCH, HALF_WALL = 250.0, 6.0
DR, DC = (1, 0, -1, 0), (0, 1, 0, -1)


def outline_points():
    pts, part = [], []
    for k, (x0, x1, y0, y1) in enumerate(OUTLINE):
        cx, cy = [x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0]
        for e in range(4):
            L = math.hypot(cx[e + 1] - cx[e], cy[e + 1] - cy[e]); m = int(L / 8) + 1
            for i in range(m):
                u = i / m; px, py = cx[e] + u * (cx[e + 1] - cx[e]), cy[e] + u * (cy[e + 1] - cy[e])
                pts.append((px, py))
                if k == 2: part.append(5)
                elif k == 1: part.append(3 if py > 0 else 4)
                elif px < -55 and abs(py) > 20: part.append(0 if py > 0 else 1)
                else: part.append(2)
    return np.array(pts), np.array(part)


OPTS, OPART = outline_points()


def motion_of(line):
    if 'recovery level' in line: return 'recovery'
    if 'dog-leg' in line: return 'dog-leg'
    if 'turn back square' in line: return 'square-up'
    if 'pull' in line: return 'pull'
    if '-> dir' in line:
        return 'spin' if int(re.search(r'rel (\d)', line).group(1)) in (1, 3) else 'leg'
    return None


def wall_segments(edges, r, c):
    """Segments (x0, y0, x1, y1) of the known walls (edge == 2) of the 3 x 3 cells around (r, c), maze frame."""
    segs, h = [], PITCH / 2
    for rr in range(r - 1, r + 2):
        for cc in range(c - 1, c + 2):
            e = edges.get((rr, cc))
            if not e: continue
            cx, cy = cc * PITCH, rr * PITCH
            for d in range(4):
                if e[d] != 2: continue
                segs.append({0: (cx - h, cy + h, cx + h, cy + h), 1: (cx + h, cy - h, cx + h, cy + h),
                             2: (cx - h, cy - h, cx + h, cy - h), 3: (cx - h, cy - h, cx - h, cy + h)}[d])
    return np.array(sorted(set(segs))) if segs else np.zeros((0, 4))


def part_clearance(segs, x, y, th):
    out = np.full(len(PARTS), 300.0)
    if len(segs) == 0: return out
    c, s = math.cos(th), math.sin(th)
    wx = x + OPTS[:, 0] * c - OPTS[:, 1] * s; wy = y + OPTS[:, 0] * s + OPTS[:, 1] * c
    x0, y0, x1, y1 = (segs[:, k][None, :] for k in range(4))
    qx = np.clip(wx[:, None], np.minimum(x0, x1), np.maximum(x0, x1)); qy = np.clip(wy[:, None], np.minimum(y0, y1), np.maximum(y0, y1))
    d = np.hypot(wx[:, None] - qx, wy[:, None] - qy).min(1) - HALF_WALL
    for p in range(len(PARTS)):
        sel = OPART == p
        if sel.any(): out[p] = min(300.0, d[sel].min())
    return out


FEAT = (SENS + ['valid_' + s for s in SENS] + ['rate_' + s for s in SENS] + ['ttc_' + s for s in SENS]
        + ['min1s_' + g for g in GROUPS] + ['clear_' + p for p in PARTS] + ['clear_min', 'abs_across', 'along',
        'heading_err_deg', 'speed', 'turn_deg_s'] + ['is_' + m for m in MOTIONS])


def run_features(log_text):
    edges, motion = {}, 'other'
    hist = []          # (t, raw distances (nan = invalid))
    contacts = []
    samples = []       # (t, feature vector)
    prev = None
    for ln in log_text.splitlines():
        if ln.startswith('[contact]'):
            m = re.match(r'\[contact\] t ([\d.]+)', ln)
            if m: contacts.append(float(m.group(1)))
            continue
        if ln.startswith('[maze]'):
            ms = re.search(r'sense \((\d),(\d)\) h \d: .*?edges N(\d) E(\d) S(\d) W(\d)', ln)
            if ms:
                r, c = int(ms.group(1)), int(ms.group(2)); e = [int(ms.group(k)) for k in range(3, 7)]
                edges[(r, c)] = e
                for d in range(4):   # the neighbour shares the edge
                    nb = (r + DR[d], c + DC[d])
                    edges.setdefault(nb, [0, 0, 0, 0])[(d + 2) % 4] = e[d]
            mo = motion_of(ln)
            if mo: motion = mo
            continue
        if not ln.startswith('[rv] '):
            continue
        v = ln.split()
        t, x, y, th, r, c = int(v[1]) / 1000.0, float(v[2]), float(v[3]), float(v[4]), int(v[5]), int(v[6])
        raw = np.array([float(q) if float(q) >= 0 else np.nan for q in v[7:15]])
        hist.append((t, raw))
        while hist and t - hist[0][0] > 1.05: hist.pop(0)
        last3 = np.array([h[1] for h in hist[-3:]])
        med = np.nanmedian(np.where(np.isnan(last3), np.nan, last3), axis=0) if len(last3) else raw
        valid = ~np.isnan(med)
        dist = np.where(valid, np.clip(med, 0, 600), 600.0)
        old = [h for h in hist if t - h[0] >= 0.25]
        if old:
            t0, r0 = old[-1]
            dt = max(t - t0, 1e-3)
            prev_d = np.where(np.isnan(r0), np.nan, np.clip(r0, 0, 600))
            rate = np.where(valid & ~np.isnan(prev_d), (prev_d - dist) / dt, 0.0)   # + = closing in
        else:
            rate = np.zeros(8)
        ttc = np.where(rate > 20, np.clip(dist / np.maximum(rate, 1e-3), 0, 5), 5.0)
        allh = np.array([h[1] for h in hist])
        mins = []
        for g, idx in GROUPS.items():
            vals = allh[:, idx]
            mins.append(float(np.nanmin(vals)) if np.isfinite(vals).any() else 600.0)
        grid = round(th / (math.pi / 2)) * (math.pi / 2)
        ux, uy = math.cos(grid), math.sin(grid)
        dx, dy = x - c * PITCH, y - r * PITCH
        along, across = dx * ux + dy * uy, -dx * uy + dy * ux
        clr = part_clearance(wall_segments(edges, r, c), x, y, th)
        if prev:
            dtp = max(t - prev[0], 1e-3)
            speed, turn = math.hypot(x - prev[1], y - prev[2]) / dtp, abs(th - prev[3]) / dtp * 57.3
        else:
            speed = turn = 0.0
        prev = (t, x, y, th)
        f = (list(dist) + list(valid.astype(float)) + list(rate) + list(ttc) + mins + list(clr)
             + [float(clr.min()), abs(across), along, abs(th - grid) * 57.3, speed, turn]
             + [1.0 if motion == m else 0.0 for m in MOTIONS])
        samples.append((t, f))
    contacts = np.array(sorted(contacts))
    X, y = [], []
    for t, f in samples:
        k = np.searchsorted(contacts, t)
        if k > 0 and t - contacts[k - 1] < 0.55:
            continue
        X.append(f); y.append(1 if (k < len(contacts) and contacts[k] - t < 1.0) else 0)
    return X, y


def main(out, labels):
    X, y, g, runs = [], [], [], 0
    for lab in labels:
        for dr in sorted((ROOT / 'sim' / 'out' / 'regress' / lab).glob('seed*')):
            f = dr / 'firmware.log'
            if not f.exists(): continue
            Xi, yi = run_features(f.read_text(errors='replace'))
            if len(yi) < 50: continue
            X += Xi; y += yi; g += [runs] * len(yi); runs += 1
            print(f'  {lab}/{dr.name}: {len(yi)} samples', file=sys.stderr)
    np.savez_compressed(out, X=np.array(X, np.float32), y=np.array(y, np.int8), g=np.array(g, np.int16), feat=np.array(FEAT))
    print(f'{out}: {runs} runs, {len(y)} samples, {int(np.sum(y))} before a touch, {len(FEAT)} features')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
