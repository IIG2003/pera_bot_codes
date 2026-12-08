#!/usr/bin/env python3
"""Maze parameter search for KATI: random search over a grid + successive halving (Hyperband-style).

Each configuration is a SIM_MAZE_PARAMS string (stm32h7/app/control/maze.hpp struct Tune); every run is the real
firmware in the MuJoCo simulator. Score per run (lower is better):
    +100 if the maze answer is wrong or the run did not finish, + 0.5 per wall-touch sample (capped at 100),
    + maze time / 20.
Rounds: 1) N random configs (+ the current defaults) x 6 seeds; 2) the best K x 16 seeds; 3) the best 2 x 16
full missions (mission A). Same seeds for every config in a round (fair comparison).

  python sim/train/tune_maze.py --backend modal          # Modal: all runs of a round in parallel (minutes)
  python sim/train/tune_maze.py --backend local --jobs 3 # this Mac (hours)

Results: sim/out/tune/<name>/round*.json, best.json.
"""
import argparse
import itertools
import json
import os
import random
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'sim' / 'out' / 'tune'
TRUTH = {'majority': 'BLUE', 'blue': 3, 'green': 2, 'right': 5, 'left': 4}

GRID = {
    'leg_steer_max': [0.17, 0.25, 0.35],
    'spin_margin':   [4, 8, 12],
    'square_big':    [0.175, 0.3, 3.2],      # 3.2 = never stepped (old behaviour)
    'square_step':   [0.17, 0.26, 0.4],
    'watch_s':       [5, 6, 8],
    'centre_gain':   [0.003, 0.004, 0.006],
    'centre_cap':    [20, 30, 45],
    'guard_gain':    [0.0, 0.0045, 0.008],
    'mlp':           [0, 1],
}
DEFAULT = {'leg_steer_max': 0.25, 'spin_margin': 8, 'square_big': 3.2, 'square_step': 0.26, 'watch_s': 6,
           'centre_gain': 0.004, 'centre_cap': 30, 'guard_gain': 0.0045, 'mlp': 1}


def to_env(cfg):
    return ','.join(f'{k}={v}' for k, v in cfg.items())


def run_score(r, mission):
    if 'error' in r:
        return 300.0
    touches = r.get('contacts', 0)
    if mission == 'M':
        mz = r.get('maze') or {}
        ok = all(mz.get(k) == v for k, v in TRUTH.items())
        t = r.get('time_s') or 400.0
    else:
        ok = bool(r.get('success')) or ((r.get('t3') or {}).get('result') == 'DONE' and
                                        (r.get('t3') or {}).get('piece_err_mm', 1e9) < 40)
        t = r.get('time_s') or 600.0
    return (0.0 if ok else 100.0) + 0.5 * min(touches, 200) + t / 20.0


# ---------------------------------------------------------------------------------------------------- backends
def run_local(jobs, bin_path):
    def one(args):
        mission, seed, limit, cfg, label = args
        env = dict(os.environ, SIM_MAZE_PARAMS=to_env(cfg), SIM_ADAS_MLP='1')
        cmd = [sys.executable, str(ROOT / 'sim' / 'physics' / 'regress.py'), '--bin', bin_path, '--mission', mission,
               '--runs', '1', '--seed0', str(seed), '--jobs', '1', '--limit', str(limit), '--label', label]
        subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
        f = ROOT / 'sim' / 'out' / 'regress' / f'{label}.json'
        return json.loads(f.read_text())['runs'][0] if f.exists() else {'seed': seed, 'error': 'no result'}

    def runner(tasks):
        with ThreadPoolExecutor(max_workers=jobs) as ex:
            return list(ex.map(one, tasks))
    return runner


def run_modal():
    import modal
    run_one = modal.Function.from_name('kati-sim', 'run_one')
    bench = modal.Function.from_name('kati-sim', 'bench')
    t_cloud = bench.remote()
    t_mac = float(subprocess.run([str(ROOT / 'sim' / 'bin' / 'bench')], capture_output=True, text=True).stdout.split()[0])
    slow = 4.0 * t_mac / t_cloud
    print(f'cloud CPU factor: SIM_CPU_SLOWDOWN {slow:.2f} (bench mac {t_mac:.3f} s, cloud {t_cloud:.3f} s)', flush=True)

    def runner(tasks):
        args = [(m, s, lim, to_env(cfg), slow) for (m, s, lim, cfg, _label) in tasks]
        return list(run_one.starmap(args, order_outputs=True, return_exceptions=True))
    return runner


# ---------------------------------------------------------------------------------------------------- search
def evaluate(runner, configs, seeds, mission, limit, tag):
    tasks = []
    for ci, cfg in enumerate(configs):
        for s in seeds:
            tasks.append((mission, s, limit, cfg, f'tune_{tag}_c{ci}_s{s}'))
    t0 = time.time()
    res = runner(tasks)
    print(f'  {len(tasks)} runs in {time.time() - t0:.0f} s', flush=True)
    out = []
    k = 0
    for ci, cfg in enumerate(configs):
        runs = []
        for s in seeds:
            r = res[k]; k += 1
            if isinstance(r, Exception):
                r = {'seed': s, 'error': repr(r)}
            runs.append(r)
        scores = [run_score(r, mission) for r in runs]
        ok = sum(1 for sc in scores if sc < 100)
        touches = sum(r.get('contacts', 0) for r in runs if 'error' not in r)
        out.append({'cfg': cfg, 'score': sum(scores) / len(scores), 'ok': ok, 'n': len(runs), 'touches': touches,
                    'runs': [{k2: r.get(k2) for k2 in ('seed', 'contacts', 'time_s', 'maze', 'success', 't3', 'error',
                                                        'recoveries', 'slow_loops')} for r in runs]})
    out.sort(key=lambda x: x['score'])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--backend', choices=['local', 'modal'], default='modal')
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--bin', default=str(ROOT / 'sim' / 'bin' / 'stm32_sim_tune'))
    ap.add_argument('--configs', type=int, default=24)
    ap.add_argument('--keep', type=int, default=6)
    ap.add_argument('--name', default=time.strftime('tune_%m%d_%H%M'))
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    out_dir = OUT / a.name
    out_dir.mkdir(parents=True, exist_ok=True)
    runner = run_modal() if a.backend == 'modal' else run_local(a.jobs, a.bin)

    rng = random.Random(a.seed)
    keys = list(GRID)
    all_cfgs = [dict(zip(keys, vals)) for vals in itertools.product(*(GRID[k] for k in keys))]
    configs = [DEFAULT] + rng.sample(all_cfgs, a.configs)

    print(f'round 1: {len(configs)} configs x 6 seeds (maze)', flush=True)
    r1 = evaluate(runner, configs, list(range(1, 7)), 'M', 400, 'r1')
    (out_dir / 'round1.json').write_text(json.dumps(r1, indent=1))
    for x in r1[:8]:
        print(f'  score {x["score"]:6.1f}  ok {x["ok"]}/{x["n"]}  touches {x["touches"]:4d}  {to_env(x["cfg"])}', flush=True)

    top = [x['cfg'] for x in r1[:a.keep]]
    if DEFAULT not in top:
        top.append(DEFAULT)                     # always re-measure the current defaults as the reference
    print(f'round 2: {len(top)} configs x 16 seeds (maze)', flush=True)
    r2 = evaluate(runner, top, list(range(1, 17)), 'M', 400, 'r2')
    (out_dir / 'round2.json').write_text(json.dumps(r2, indent=1))
    for x in r2:
        print(f'  score {x["score"]:6.1f}  ok {x["ok"]}/{x["n"]}  touches {x["touches"]:4d}  {to_env(x["cfg"])}', flush=True)

    finalists = [x['cfg'] for x in r2[:2]]
    if DEFAULT not in finalists:
        finalists.append(DEFAULT)
    print(f'round 3: {len(finalists)} configs x 16 seeds (full mission)', flush=True)
    r3 = evaluate(runner, finalists, list(range(1, 17)), 'A', 600, 'r3')
    (out_dir / 'round3.json').write_text(json.dumps(r3, indent=1))
    for x in r3:
        print(f'  score {x["score"]:6.1f}  ok {x["ok"]}/{x["n"]}  touches {x["touches"]:4d}  {to_env(x["cfg"])}', flush=True)
    (out_dir / 'best.json').write_text(json.dumps(r3[0], indent=1))
    print('best:', to_env(r3[0]['cfg']), flush=True)


if __name__ == '__main__':
    main()
