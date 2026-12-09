#!/usr/bin/env python3
"""3D 'lidar' map of simulated runs: what KATI's 8 ToF distance sensors and its camera saw, replayed from the trace.

For each run the recorded robot pose (trace.txt, every ~17 ms) is put back into the MuJoCo model and the sensors are
re-cast exactly like the simulator does (sim/stm32shim/phys_mujoco.cpp): ToF = 9-ray 25 deg cone per sensor, nearest
hit, floor hits and far matte-black hits dropped; camera = a grid of rays across its field of view from the lens at
the logged pan / tilt, each hit coloured by the surface it lands on. Points are merged on a 5 mm grid and keep the
time they were first seen (playback). Also: the robot's path, the wall map the firmware believed (from its [maze]
sense lines) and the true arena walls.

  uv run --with mujoco --with numpy python sim/physics/scan_map.py OUTDIR label/seedN[=Name] ...
Writes OUTDIR/runs.json (index) and OUTDIR/run_<i>.json.
"""
import json
import math
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
MAZE0 = (220.0, 1455.0)
PITCH = 250.0
VOX = 5.0
# ToF poses (robot_geometry.hpp, PB_DESIGN 4): x, y in the base frame (axle at x = +8), yaw deg
TOF = [(29.1, 0, 0), (25.2, 29.8, 45), (25.2, -29.8, -45), (-20.5, 46.5, 70), (-20.5, -46.5, -70), (-46.0, 47.1, 90),
       (-46.0, -47.1, -90), (-77.6, 0, 180)]
GRID_W, GRID_H, GRID_RES, GRID_X0, GRID_Y0 = 228, 104, 10.0, -140.0, -140.0   # maze_grid.hpp


def robot_view(log, t0):
    """What the robot itself believed: its own pose (maze frame) and its 8 readings placed from THAT pose."""
    pts, path = {}, []
    for ms, mx, my, th, r, c, *mm in (ln.split()[1:] for ln in log.splitlines() if ln.startswith('[rv] ')):
        ms, mx, my, th = int(ms), float(mx), float(my), float(th)
        ts = max(0, int(round((ms / 1000.0 - t0) * 10)))
        wx, wy = MAZE0[0] + mx, MAZE0[1] + my
        path.append([round(wx), round(wy), round(math.degrees(th)), ts, int(r), int(c)])
        for i, v in enumerate(mm[:8]):
            v = float(v)
            if v < 0 or v > 1200:
                continue
            sx, sy, yaw = TOF[i]
            ax, ay = sx - 8.0, sy
            a = th + math.radians(yaw)
            px = wx + ax * math.cos(th) - ay * math.sin(th) + v * math.cos(a)
            py = wy + ax * math.sin(th) + ay * math.cos(th) + v * math.sin(a)
            key = (int(px // VOX), int(py // VOX), i)
            if key not in pts:
                pts[key] = ts
    rv = sorted([[k[0] * VOX + 2, k[1] * VOX + 2, 45, k[2], t] for k, t in pts.items()], key=lambda q: q[4])
    return [int(x) for q in rv for x in q], path


EVENT_KINDS = [('map vs sensors', 'conflict'), ('proven open (kept)', 'kept'), ('re-localized', 'reloc'),
               ('side wall says', 'reloc'), ('square-up stalled', 'stuck'), ('no progress for', 'stuck')]


def robot_events(log):
    """Moments the robot's map and its sensors disagreed (and what it did): kind, text, and the pose it BELIEVED then
    (from the next [rv] line). The true pose is added from the trace."""
    out, pending = [], []
    for ln in log.splitlines():
        if ln.startswith('[maze]'):
            for key, kind in EVENT_KINDS:
                if key in ln:
                    pending.append((kind, ln.split(': ', 1)[-1][:110] if ': ' in ln else ln[:110]))
                    break
        elif ln.startswith('[rv] ') and pending:
            v = ln.split()
            ms, mx, my = int(v[1]), float(v[2]), float(v[3])
            for kind, text in pending:
                out.append([ms, round(MAZE0[0] + mx), round(MAZE0[1] + my), kind, text])
            pending = []
    return out


def robot_grid(path):
    """The robot's own occupancy grid (maze_grid.bin, int8 log-odds): occupied and clearly free squares."""
    if not path.exists():
        return [], []
    g = np.frombuffer(path.read_bytes(), dtype=np.int8).reshape(GRID_H, GRID_W)
    occ, free = [], []
    for gy, gx in zip(*np.nonzero(g >= 35)):
        occ += [round(MAZE0[0] + GRID_X0 + (gx + 0.5) * GRID_RES), round(MAZE0[1] + GRID_Y0 + (gy + 0.5) * GRID_RES), int(g[gy, gx])]
    for gy, gx in zip(*np.nonzero(g <= -20)):
        free += [round(MAZE0[0] + GRID_X0 + (gx + 0.5) * GRID_RES), round(MAZE0[1] + GRID_Y0 + (gy + 0.5) * GRID_RES)]
    return occ, free


def tof_dirs():
    a6, a12 = math.tan(math.radians(6)), math.tan(math.radians(12))
    return [(0, 0), (a6, 0), (-a6, 0), (a12, 0), (-a12, 0), (0, a6), (0, -a6), (0, a12), (0, -a12)]


def main(out, specs):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    m = mujoco.MjModel.from_xml_path(str(HERE / 'perabots_d4.xml'))
    d = mujoco.MjData(m)
    robot = m.body('robot').id
    sites = [m.site(f'tof{i}').id for i in range(1, 9)]
    q_free = m.jnt_qposadr[m.joint('robot_free').id]
    q_pan = m.jnt_qposadr[m.joint('cam_pan').id]
    q_tilt = m.jnt_qposadr[m.joint('cam_tilt').id]
    grp_arena = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    gid = np.zeros(1, dtype=np.int32)

    # true arena walls (static boxes, group 0, above the floor)
    walls = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != 0 or m.geom_group[g] != 0 or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX:
            continue
        p, s = m.geom_pos[g] * 1000, m.geom_size[g] * 1000
        if p[2] + s[2] < 15:      # floor, tiles, tape
            continue
        walls.append([round(float(v)) for v in (p[0], p[1], p[2], s[0], s[1], s[2])])

    index = []
    for i, spec in enumerate(specs):
        path, _, name = spec.partition('=')
        run = HERE.parent / 'out' / 'regress' / path
        name = name or path
        log = (run / 'firmware.log').read_text(errors='replace')
        start_m = re.search(r'\[mission\] \S start at (\d+) ms', log)
        t0 = int(start_m.group(1)) / 1000.0 if start_m else 0.0
        tof, cam, track = {}, {}, []
        # wall touches: [contact] t <sim s> robot <geom> touches <geom>; located below from the pose at that time
        contacts = [(float(a), b, c) for a, b, c in re.findall(r'\[contact\] t ([\d.]+) robot (\S+) touches (\S+)', log)]
        ci, hits = 0, []
        wl, wr = m.body('wheel_left').id, m.body('wheel_right').id
        robot_geoms = [g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('col_') or
                       (m.geom_bodyid[g] in (wl, wr) and m.geom_contype[g] != 0)]
        gname = lambda g: m.geom(g).name or ('col_wheel_l' if m.geom_bodyid[g] == wl else 'col_wheel_r')
        fromto = np.zeros(6)
        n = 0
        with open(run / 'trace.txt') as f:
            for line in f:
                if line.startswith('#'):
                    continue
                v = line.split()
                if len(v) != m.nq + 1:
                    continue
                n += 1
                if n % 2:                        # every ~34 ms (the ToF rate)
                    continue
                t = float(v[0])
                d.qpos[:] = [float(x) for x in v[1:]]
                mujoco.mj_kinematics(m, d)
                ts = max(0, int(round((t - t0) * 10)))
                while ci < len(contacts) and contacts[ci][0] <= t:
                    _, rg, wg = contacts[ci]; ci += 1
                    try:
                        w = m.geom(wg).id
                    except Exception:
                        continue
                    cand = [m.geom(rg).id] if rg != '?' and rg in {gname(g) for g in robot_geoms} else robot_geoms
                    best, pt, who = 1e9, None, rg
                    for g in cand:
                        dist = mujoco.mj_geomDistance(m, d, g, w, 0.05, fromto)
                        if dist < best:
                            best, pt, who = dist, 0.5 * (fromto[:3] + fromto[3:]), gname(g)
                    if pt is not None:
                        # which part of the robot: the contact point in the robot's own frame (axle at x = +8 mm)
                        R0 = d.xmat[robot].reshape(3, 3)
                        lx, ly, _ = (R0.T @ (pt - d.xpos[robot])) * 1000
                        if who in ('col_jaw_l', 'col_jaw_r', 'col_boom_lo', 'col_boom_hi', 'col_pedestal'):
                            part = 5 if ly >= 5 else 6
                        elif who in ('col_wheel_l', 'col_wheel_r'):
                            part = 7 if who.endswith('l') else 8
                        elif who in ('col_mast', 'col_arch'):
                            part = 9
                        elif lx < -50 and abs(ly) > 20:
                            part = 0 if ly > 0 else 1
                        elif lx > 20:
                            part = 4 if abs(ly) < 30 else (5 if ly > 0 else 6)
                        else:
                            part = 2 if ly > 0 else 3
                        hits.append([round(pt[0] * 1000), round(pt[1] * 1000), round(pt[2] * 1000), ts, who, wg, part,
                                     round(float(lx)), round(float(ly))])
                if n % 12 == 0:
                    p = d.xpos[robot]
                    R = d.xmat[robot].reshape(3, 3)
                    track.append([round(p[0] * 1000), round(p[1] * 1000), round(math.degrees(math.atan2(R[1, 0], R[0, 0]))), ts])
                # ToF
                for k, sid in enumerate(sites):
                    p = d.site_xpos[sid].copy()
                    Rs = d.site_xmat[sid].reshape(3, 3)
                    best, bp = 1e9, None
                    for a, b in tof_dirs():
                        vec = Rs[:, 0] + a * Rs[:, 1] + b * Rs[:, 2]
                        vec /= np.linalg.norm(vec)
                        r = mujoco.mj_ray(m, d, p, vec, grp_arena, 1, robot, gid)
                        if r < 0 or gid[0] < 0 or r > 2.0:
                            continue
                        hp = p + r * vec
                        if hp[2] < 0.012:
                            continue
                        c = m.geom_rgba[gid[0]]
                        if 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2] < 0.15 and r > 0.42:
                            continue
                        if r < best:
                            best, bp = r, hp
                    if bp is not None:
                        key = (int(bp[0] * 1000 // VOX), int(bp[1] * 1000 // VOX), int(bp[2] * 1000 // VOX))
                        if key not in tof:
                            tof[key] = (k, ts)
                # camera: 9 x 6 rays over ~50 x 38 deg, every ~100 ms
                if n % 6 == 0:
                    R = d.xmat[robot].reshape(3, 3)
                    o = d.xpos[robot]
                    pr, tr = d.qpos[q_pan], d.qpos[q_tilt]
                    lens = o + R @ np.array([0.0155 + 0.0185 * math.cos(pr), 0.0185 * math.sin(pr), 0.1585])
                    for ia in np.linspace(-25, 25, 9):
                        for ib in np.linspace(-19, 19, 6):
                            pa, ta = pr + math.radians(ia), tr + math.radians(ib)
                            vec = R @ np.array([math.cos(ta) * math.cos(pa), math.cos(ta) * math.sin(pa), -math.sin(ta)])
                            r = mujoco.mj_ray(m, d, lens, vec, grp_arena, 1, robot, gid)
                            if r < 0 or gid[0] < 0 or r > 0.9:
                                continue
                            hp = lens + r * vec
                            key = (int(hp[0] * 1000 // VOX), int(hp[1] * 1000 // VOX), int(hp[2] * 1000 // VOX))
                            if key in cam:
                                continue
                            c = m.geom_rgba[gid[0]]
                            rgb = (int(c[0] * 255) << 16) | (int(c[1] * 255) << 8) | int(c[2] * 255)
                            cam[key] = (rgb, ts)
        # the robot's own wall map: last sensing of each cell (edges N E S W: 0 unknown, 1 open, 2 wall)
        belief = {}
        for mm in re.finditer(r'\[maze\] t [\d.]+ sense \((\d),(\d)\) .*?edges N(\d) E(\d) S(\d) W(\d)', log):
            belief[(int(mm.group(1)), int(mm.group(2)))] = [int(mm.group(k)) for k in range(3, 7)]
        res = re.search(r'\[maze-result\] (.*)', log)
        touches = log.count('[contact]')
        tsof = [[k[0] * VOX + 2, k[1] * VOX + 2, k[2] * VOX + 2, s, t] for k, (s, t) in tof.items()]
        csof = [[k[0] * VOX + 2, k[1] * VOX + 2, k[2] * VOX + 2, c, t] for k, (c, t) in cam.items()]
        tsof.sort(key=lambda r: r[4]); csof.sort(key=lambda r: r[4])
        # sections by where the robot is: Trial 1 south of the maze, the maze, Trial 3 north of it
        def first(cond):
            for r_ in track:
                if cond(r_):
                    return r_[3] / 10
            return None
        t_maze = first(lambda r_: r_[1] > MAZE0[1] - 130)
        t_t3 = first(lambda r_: r_[1] > MAZE0[1] + 3 * PITCH + 330)   # past the exit tile: on the way to the board
        dur = track[-1][3] / 10 if track else 0
        sections = []
        if t_maze is None or t_maze > 5:
            sections.append(['Trial 1: obstacle field', 0, t_maze if t_maze is not None else dur])
        if t_maze is not None:
            sections.append(['Trial 2: maze', t_maze if t_maze > 5 else 0, t_t3 if t_t3 is not None else dur])
        if t_t3 is not None:
            sections.append(['Trial 3: board', t_t3, dur])
        rv, rv_path = robot_view(log, t0)
        lag = 0
        if rv_path and track:   # the firmware's ms clock and the trace clock differ by a fraction of a second: align
            tr = np.array(track, dtype=float); rp = np.array([q[:4] for q in rv_path], dtype=float)
            def err(lag):
                idx = np.clip(np.searchsorted(tr[:, 3], rp[:, 3] + lag), 0, len(tr) - 1)
                return np.median(np.hypot(tr[idx, 0] - rp[:, 0], tr[idx, 1] - rp[:, 1]))
            lag = min(range(-30, 31), key=err)
            globals()['_lag'] = lag
            for q in rv_path:
                q[3] += lag
            for k in range(4, len(rv), 5):
                rv[k] = max(0, rv[k] + lag)
        # errors: believed pose vs the true one at the same moment
        errs = []
        if track:
            tr_ = np.array(track, dtype=float)
            lag_ = lag if (rv_path and track) else 0
            for ms, bx, by, kind, text in robot_events(log)[:600]:
                ts_ = max(0, int(round((ms / 1000.0 - t0) * 10))) + lag_
                k_ = int(np.clip(np.searchsorted(tr_[:, 3], ts_), 0, len(tr_) - 1))
                tx_, ty_, thd_ = track[k_][0], track[k_][1], track[k_][2]
                ax_, ay_ = tx_ + 8 * math.cos(math.radians(thd_)), ty_ + 8 * math.sin(math.radians(thd_))   # body -> axle
                errs.append([bx, by, round(ax_), round(ay_), ts_, kind, text])
        g_occ, g_free = robot_grid(run / 'maze_grid.bin')
        doc = {'name': name, 'sections': sections, 'hits': hits, 'rv': rv, 'rv_path': rv_path, 'grid_occ': g_occ, 'grid_free': g_free, 'errors': errs, 'run': path, 'result': res.group(1) if res else 'no maze result (did not finish)',
               'touches': touches, 'duration': track[-1][3] / 10 if track else 0,
               'tof': [int(x) for r in tsof for x in r], 'cam': [int(x) for r in csof for x in r], 'track': track,
               'belief': [[r, c, *e] for (r, c), e in sorted(belief.items())], 'maze0': MAZE0, 'pitch': PITCH}
        (out / f'run_{i}.json').write_text(json.dumps(doc, separators=(',', ':')))
        index.append({'file': f'run_{i}.json', 'name': name, 'run': path, 'sections': [x[0] for x in sections], 'tof_points': len(tsof), 'cam_points': len(csof),
                      'touches': touches, 'result': doc['result'],
                      'robot_view': bool(rv_path), 'grid': bool(g_occ), 'errors': len(errs)})
        print(f'{name}: {len(tsof)} ToF points, {len(csof)} camera points, {len(track)} path samples', flush=True)
    (out / 'runs.json').write_text(json.dumps({'runs': index, 'walls': walls}, separators=(',', ':')))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
