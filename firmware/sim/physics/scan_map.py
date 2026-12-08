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
        doc = {'name': name, 'run': path, 'result': res.group(1) if res else 'no maze result (did not finish)',
               'touches': touches, 'duration': track[-1][3] / 10 if track else 0,
               'tof': [int(x) for r in tsof for x in r], 'cam': [int(x) for r in csof for x in r], 'track': track,
               'belief': [[r, c, *e] for (r, c), e in sorted(belief.items())], 'maze0': MAZE0, 'pitch': PITCH}
        (out / f'run_{i}.json').write_text(json.dumps(doc, separators=(',', ':')))
        index.append({'file': f'run_{i}.json', 'name': name, 'run': path, 'tof_points': len(tsof), 'cam_points': len(csof),
                      'touches': touches, 'result': doc['result']})
        print(f'{name}: {len(tsof)} ToF points, {len(csof)} camera points, {len(track)} path samples', flush=True)
    (out / 'runs.json').write_text(json.dumps({'runs': index, 'walls': walls}, separators=(',', ':')))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
