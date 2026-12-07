#!/usr/bin/env python3
"""Regression / batch runner: OUR firmware (sim/bin/stm32_sim) on many seeded worlds, in parallel, no video.

Every run is a different but repeatable world (SIM_PHYS_SEED: Trial 1 cubes moved +-10 mm / +-3 deg, start pose
+-10 mm / +-3 deg, its own ToF noise). The simulator runs on its own MCU clock (SIM_FAST: as fast as the host can,
never catching up with wall time), so a busy computer can't change the result and runs can go in parallel.

  uv run --with mujoco python sim/physics/regress.py --mission O --runs 10 --label now
  uv run --with mujoco python sim/physics/regress.py --mission O --runs 10 --label now --baseline before

Writes sim/out/regress/<label>.json (per run + summary). With --baseline it compares the summary with that file's
and exits 1 if anything got worse (success rate down, contacts / stalls / resets up, mean time > 10 % slower).
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import stall_report as sr   # noqa: E402  (parse, find_stalls)

ROOT = HERE.parent.parent
OUT = ROOT / 'sim' / 'out' / 'regress'
GOALS = {'O': (220.0, 1275.0), 'o': (220.0, 1275.0)}   # axle target per mission (mm)
DONE_STATE = {'O': 4, 'o': 4, 'M': 7, 'P': 5, 'A': 5}    # the runner's Done state per mission (A ends with Trial 3)
LOSHU = [[6, 1, 8], [7, 5, 3], [2, 9, 4]]               # mission_brain.hpp kLoShuGrid (row 0 = entrance side)
ROW_X, COL_Y = (1500, 1100, 700), (2750, 3050, 3350)     # trial3.hpp: board positions (mm)


def one_run(mission, scene, seed, limit_s, sim_bin, workdir, port, model_path=None):
    workdir.mkdir(parents=True, exist_ok=True)
    trace, log = workdir / 'trace.txt', workdir / 'firmware.log'
    env = dict(os.environ, SIM_PHYS='1', SIM_PHYS_MODEL=str(model_path or sr.MODEL), SIM_PHYS_SCENE=scene, SIM_PHYS_TRACE=str(trace),
               SIM_PHYS_CONTACTS='1', SIM_PHYS_SEED=str(seed), SIM_FAST='1', SIM_AUTO_MOT=mission, SIM_AUTO_MOT_MS='3000',
               SIM_STOP_MS=str(int((3.0 + limit_s) * 1000)), SIM_CTRL_PORT=str(port), SIM_UART_PORT=str(port + 1),
               SIM_UART_PEER=str(port + 2))
    t0 = time.time()
    with open(log, 'w') as lf:
        proc = subprocess.Popen([str(sim_bin)], cwd=workdir, env=env, stdout=lf, stderr=lf)
    # stop as soon as the mission reports its end (the firmware prints "[mission] X end state N")
    while proc.poll() is None:
        time.sleep(0.2)
        try:
            if '[mission] ' in log.read_text(errors='replace') and re.search(r'\[mission\] \S end state', log.read_text(errors='replace')):
                time.sleep(0.3)
                break
        except OSError:
            pass
        if time.time() - t0 > 20 * (limit_s + 10):
            break
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
    return trace, log, time.time() - t0


def maze_truth(xml=None):
    """The arena's maze as the rulebook counts it: tiles (only in dead ends) and the turns along the shortest path from
    the entrance (cell (0,0) heading north) to the exit cell (3,8), fewest turns among equally short ones."""
    import heapq
    s = Path(xml or sr.MODEL).read_text()
    R, C = 4, 9
    wall = set()   # (r, c, d) d: 0 N 1 E 2 S 3 W, maze frame (row 0 = entrance side)
    for kind, r1, c1 in re.findall(r'name="maze_wall_([NE])_r(\d+)c(\d+)"', s):
        r, c = int(r1) - 1, int(c1) - 1
        if kind == 'N':
            wall.add((r, c, 0)); wall.add((r + 1, c, 2))
        else:
            wall.add((r, c, 1)); wall.add((r, c + 1, 3))
    blue = len(re.findall(r'name="maze_tile_blue_', s)); green = len(re.findall(r'name="maze_tile_green_', s))
    dr, dc = (1, 0, -1, 0), (0, 1, 0, -1)
    def open_(r, c, d):
        r2, c2 = r + dr[d], c + dc[d]
        return 0 <= r2 < R and 0 <= c2 < C and (r, c, d) not in wall
    start = (0, 0, 0, 0, 0)   # cost, r, c, h, (unused)
    best = {}
    pq = [(0, 0, 0, 0, 0, 0)]   # cost, turns_r, turns_l, r, c, h
    while pq:
        cost, tr, tl, r, c, h = heapq.heappop(pq)
        if (r, c, h) in best:
            continue
        best[(r, c, h)] = (tr, tl)
        if (r, c) == (R - 1, C - 1):
            return {'majority': 'BLUE' if blue > green else 'GREEN', 'blue': blue, 'green': green, 'right': tr, 'left': tl}
        for d in range(4):
            if (d - h) % 4 == 2 or not open_(r, c, d):
                continue
            rel = (d - h) % 4
            heapq.heappush(pq, (cost + 1000 + (rel != 0), tr + (rel == 1), tl + (rel == 3), r + dr[d], c + dc[d], d))
    return {'majority': 'BLUE' if blue > green else 'GREEN', 'blue': blue, 'green': green, 'right': -1, 'left': -1}


def true_walls(xml=None):
    s = Path(xml or sr.MODEL).read_text()
    wall = set()
    for kind, r1, c1 in re.findall(r'name="maze_wall_([NE])_r(\d+)c(\d+)"', s):
        r, c = int(r1) - 1, int(c1) - 1
        if kind == 'N':
            wall.add((r, c, 0)); wall.add((r + 1, c, 2))
        else:
            wall.add((r, c, 1)); wall.add((r, c + 1, 3))
    return wall


def maze_map_errors(text, xml=None):
    """Edges the robot filed wrongly: (r, c, side, believed, truth). 1 = open, 2 = wall, 0 = unknown."""
    wall, R, C = true_walls(xml), 4, 9
    errs = []
    for r, c, v, e in re.findall(r'\[maze-map\] (\d+) (\d+) v(\d) e(\d{4})', text):
        r, c = int(r), int(c)
        for d in range(4):
            b = int(e[d])
            if b == 0:
                continue
            r2, c2 = r + (1, 0, -1, 0)[d], c + (0, 1, 0, -1)[d]
            outer = not (0 <= r2 < R and 0 <= c2 < C)
            truth = 2 if (outer or (r, c, d) in wall) else 1
            if (r, c, d) in ((0, 0, 2), (R - 1, C - 1, 0)):
                truth = 1          # entrance / exit doors
            if b != truth:
                errs.append((r, c, 'NESW'[d], 'open' if b == 1 else 'wall', 'open' if truth == 1 else 'wall'))
    return errs


def trial3_truth():
    """The winning position for the arena's board and maze (independent of the firmware): our side from the tiles,
    win first, else block, else centre / corners (rulebook / mission_brain.hpp solve_loshu order)."""
    t = maze_truth()
    blue = os.environ.get('SIM_T3_SIDE', t['majority'])[0] == 'B'   # SIM_T3_SIDE: mission P with the other piece
    s = Path(sr.MODEL).read_text()
    board = [[None] * 3 for _ in range(3)]
    for px, py, kind in re.findall(r'<body name="board_\d+" pos="([\d.]+) ([\d.]+) [\d.]+"><freejoint/><geom class="arena" type="(\w+)"', s):
        r = min(range(3), key=lambda i: abs(ROW_X[i] - float(px) * 1000)); c = min(range(3), key=lambda i: abs(COL_Y[i] - float(py) * 1000))
        board[r][c] = 'B' if kind == 'cylinder' else 'G'
    me, them = ('B', 'G') if blue else ('G', 'B')
    lines = [[(r, 0), (r, 1), (r, 2)] for r in range(3)] + [[(0, c), (1, c), (2, c)] for c in range(3)] + \
            [[(0, 0), (1, 1), (2, 2)], [(0, 2), (1, 1), (2, 0)]]
    for who in (me, them):
        for ln in lines:
            v = [board[r][c] for r, c in ln]
            if v.count(who) == 2 and v.count(None) == 1:
                r, c = ln[v.index(None)]
                return {'side': 'BLUE' if blue else 'GREEN', 'pos': LOSHU[r][c], 'xy': (ROW_X[r], COL_Y[c])}
    return {'side': 'BLUE' if blue else 'GREEN', 'pos': 5, 'xy': (ROW_X[1], COL_Y[1])}


def body_xy(model, Q, name, i=-1):
    j = model.body(name).jntadr[0]
    a = int(model.jnt_qposadr[j])
    return np.array([Q[i, a], Q[i, a + 1]]) * 1000.0


def evaluate(mission, seed, trace, log, wall_s, model, rq):
    text = log.read_text(errors='replace')
    T, Q, start, events, plans = sr.parse(trace, log, model.nq)
    r = {'seed': seed, 'wall_s': round(wall_s, 1), 'contacts': text.count('[contact]'), 'resets': text.count('RESET:'),
         'slow_loops': text.count('SLOW LOOP'), 'plans': len(plans), 'guards': text.count('guard at')}
    m = re.search(r'\[mission\] \S end state (\d+) at (\d+) ms', text)
    r['end_state'] = int(m.group(1)) if m else None
    r['time_s'] = round(int(m.group(2)) / 1000.0 - start, 2) if m else None
    if len(T):
        P = Q[:, rq:rq + 2] * 1000.0
        qw, qz = Q[-1, rq + 3], Q[-1, rq + 6]
        hd = 2.0 * np.arctan2(qz, qw)
        ax, ay = P[-1, 0] + 8.0 * np.cos(hd), P[-1, 1] + 8.0 * np.sin(hd)
        r['final_axle'] = [round(float(ax), 1), round(float(ay), 1)]
        st = sr.find_stalls(T, P, start, T[-1])
        r['stalls'] = len(st)
        r['stall_s'] = round(sum(b - a for a, b, _ in st), 1)
        if mission in GOALS:
            gx, gy = GOALS[mission]
            r['goal_err_mm'] = round(float(np.hypot(ax - gx, ay - gy)), 1)
    else:
        r['stalls'], r['stall_s'] = 0, 0.0
    mr = re.search(r'\[maze-result\] cells (\d+) blue (\d+) green (\d+) right (\d+) left (\d+) path (-?\d+) majority (\w+)', text)
    if mr:
        r['maze'] = {'cells': int(mr.group(1)), 'blue': int(mr.group(2)), 'green': int(mr.group(3)), 'right': int(mr.group(4)),
                     'left': int(mr.group(5)), 'path': int(mr.group(6)), 'majority': mr.group(7)}
    m3 = re.search(r'\[t3-result\] (\w+) target (\d+)', text)
    if mission in ('P', 'A') and len(T):
        tt = trial3_truth()
        mine = 'piece_blue' if tt['side'] == 'BLUE' else 'piece_green'
        moved = max(float(np.hypot(*(body_xy(model, Q, f'board_{k}') - body_xy(model, Q, f'board_{k}', 0)))) for k in range(1, 5))
        piece = body_xy(model, Q, mine)
        r['t3'] = {'result': m3.group(1) if m3 else None, 'target_fw': int(m3.group(2)) if m3 else None, 'target_truth': tt['pos'],
                   'piece_err_mm': round(float(np.hypot(*(piece - np.array(tt['xy'])))), 1), 'board_pieces_moved_mm': round(moved, 1),
                   'end_err_mm': round(float(np.hypot(r['final_axle'][0] - 125.0, r['final_axle'][1] - 3050.0)), 1)}
    ok = r['end_state'] == DONE_STATE.get(mission) and r['resets'] == 0
    if mission in ('P', 'A'):
        t3 = r.get('t3', {})
        ok = ok and t3.get('result') == 'DONE' and t3.get('target_fw') == t3.get('target_truth') and t3.get('piece_err_mm', 1e9) < 40.0 \
            and t3.get('board_pieces_moved_mm', 1e9) < 10.0 and t3.get('end_err_mm', 1e9) < 150.0
    if mission in ('M', 'A'):
        r['map_errors'] = maze_map_errors(text)
        truth = maze_truth()
        r['maze_truth'] = truth
        ok = ok and mr is not None and r['maze']['majority'] == truth['majority'] and r['maze']['right'] == truth['right'] \
            and r['maze']['left'] == truth['left'] and r['contacts'] == 0
    if 'goal_err_mm' in r and mission in GOALS:
        ok = ok and r['goal_err_mm'] < 60.0
    r['success'] = bool(ok)
    return r


def summarize(runs):
    ok = [r for r in runs if r['success']]
    times = [r['time_s'] for r in ok if r['time_s'] is not None]
    return {'runs': len(runs), 'success_rate': round(len(ok) / max(1, len(runs)), 3),
            'mean_time_s': round(float(np.mean(times)), 2) if times else None,
            'max_time_s': round(float(np.max(times)), 2) if times else None,
            'contacts': sum(r['contacts'] for r in runs), 'stalls': sum(r['stalls'] for r in runs),
            'resets': sum(r['resets'] for r in runs), 'guards': sum(r['guards'] for r in runs),
            'mean_goal_err_mm': round(float(np.mean([r['goal_err_mm'] for r in ok if 'goal_err_mm' in r])), 1)
            if any('goal_err_mm' in r for r in ok) else None,
            'failed_seeds': [r['seed'] for r in runs if not r['success']]}


def compare(now, base):
    worse = []
    if now['success_rate'] < base['success_rate']: worse.append(f"success {now['success_rate']} < {base['success_rate']}")
    for k in ('contacts', 'stalls', 'resets'):
        if now[k] > base[k]: worse.append(f'{k} {now[k]} > {base[k]}')
    if now['mean_time_s'] and base['mean_time_s'] and now['mean_time_s'] > 1.10 * base['mean_time_s']:
        worse.append(f"mean time {now['mean_time_s']} s > 1.1 x {base['mean_time_s']} s")
    return worse


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mission', default='O')
    ap.add_argument('--scene', default=None, help='default: start (O), redb (M)')
    ap.add_argument('--runs', type=int, default=10)
    ap.add_argument('--seed0', type=int, default=1)
    # 2: this Mac has 4 fast + 4 slow cores; a run on a slow core makes the simulated STM32 look slower (its CPU time
    # is measured) and its plans stall the loop. Runs with host-caused slow loops are re-run alone anyway.
    ap.add_argument('--jobs', type=int, default=2)
    ap.add_argument('--limit', type=float, default=120.0, help='mission time limit (s, MCU time)')
    ap.add_argument('--label', default='latest')
    ap.add_argument('--baseline', default=None)
    ap.add_argument('--bin', default=None, help='default sim/bin/stm32_sim (KATI, Design 4)')
    ap.add_argument('--design', type=int, default=4, help='4 (KATI, default); 3 = retired Design 3 model, needs --bin of a PB_DESIGN=3 build')
    a = ap.parse_args()
    scene = a.scene or {'M': 'redb', 'P': 's3'}.get(a.mission, 'start')
    model_path = HERE / f'perabots_d{a.design}.xml'
    if a.bin is None:
        a.bin = str(ROOT / 'sim' / 'bin' / 'stm32_sim')
    model = mujoco.MjModel.from_xml_path(str(model_path))
    rq = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'robot_free')])
    base_dir = OUT / a.label
    seeds = list(range(a.seed0, a.seed0 + a.runs))
    print(f'{a.runs} runs of mission {a.mission} from "{scene}", {a.jobs} in parallel ...')

    def job(i_seed):
        i, seed = i_seed
        wd = base_dir / f'seed{seed}'
        trace, log, wall = one_run(a.mission, scene, seed, a.limit, Path(a.bin), wd, 48000 + 10 * i, model_path)
        r = evaluate(a.mission, seed, trace, log, wall, model, rq)
        print(f"  seed {seed:3d}: {'ok ' if r['success'] else 'FAIL'} t {r['time_s']} s  plans {r['plans']}  contacts {r['contacts']}"
              f"  stalls {r['stalls']}  resets {r['resets']}  err {r.get('goal_err_mm')} mm  ({r['wall_s']} s wall)")
        return r

    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        runs = list(ex.map(job, list(enumerate(seeds))))
    # a run whose firmware loop stalled > 3 times was most likely slowed by the host (slow core): run it again alone
    redo = [i for i, r in enumerate(runs) if r['slow_loops'] > 3]
    if redo and a.jobs > 1:
        print(f'  re-running {len(redo)} run(s) alone (host-slowed: seeds {[runs[i]["seed"] for i in redo]})')
        for i in redo:
            runs[i] = job((i, runs[i]['seed']))
            runs[i]['rerun_alone'] = True
    summ = summarize(runs)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f'{a.label}.json').write_text(json.dumps({'mission': a.mission, 'scene': scene, 'summary': summ, 'runs': runs}, indent=1))
    print('summary:', json.dumps(summ))
    if a.baseline:
        base = json.loads((OUT / f'{a.baseline}.json').read_text())['summary']
        worse = compare(summ, base)
        print('vs', a.baseline + ':', 'no regression' if not worse else 'WORSE: ' + '; '.join(worse))
        sys.exit(1 if worse else 0)


if __name__ == '__main__':
    main()
