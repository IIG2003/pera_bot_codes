#!/usr/bin/env python3
"""Tune the robot's motion controller with CMA-ES on randomised MuJoCo scenarios.

The controller is stm32h7/app/control/motion_ctrl.hpp (the firmware's own file). Each candidate set of
numbers is scored on a fresh batch of randomised scenarios (drive / curvy line / grid line) by
sim/bin/motion_bench; CMA-ES keeps the sets that do well on all of them. The winner is then checked on
1000 scenarios it has never seen, at the finer 0.5 ms physics step.

  uv run --with cma --with numpy python sim/train/tune.py pid       # PID + feedforward + gain scheduling
  uv run --with cma --with numpy python sim/train/tune.py lqr       # LQR wheels + LQG line (Kalman)
  uv run --with cma --with numpy python sim/train/tune.py compare   # validate hand / pid / lqr on 1000 each

The robot is Option 2 "Mars Rover" (sim/physics/perabots_visual.xml: every part a solid with its CAD mass).
Outputs in sim/train/out/:  <variant>_params.txt (numbers), <variant>_history.json (learning curve),
validate_<name>.json / .csv (per-scenario results), turns_*.csv (maze turns), and the firmware's numbers:
stm32h7/app/control/motion_tuned.hpp.
"""
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT_BASE = ROOT / 'sim' / 'train' / 'out'
OUT = OUT_BASE
BENCH = ROOT / 'sim' / 'bin' / 'motion_bench'

# name: (low, high, log scale?)  -- the search space, in the controller's own units
COMMON = {
    'v_max': (100, 260, False), 'a_acc': (150, 1500, True), 'a_dec': (150, 1500, True),
    'w_max': (1.0, 3.3, False), 'alpha_max': (4, 40, True), 'v_filter_hz': (5, 60, True),
    'h_kp': (1, 30, True), 'h_ki': (0, 20, False), 'p_kp': (0.5, 15, True),
    'slow_k': (0, 0.1, False), 'ff_accel': (0, 1.5, False), 'ff_static': (0, 0.1, False),
}
SPACES = {
    'pid': dict(COMMON, w_kp=(3e-4, 0.03, True), w_ki=(1e-3, 0.3, True),
                l_kp=(0.01, 0.5, True), l_kd=(0, 0.03, False), l_sched=(-1.5, 1.5, False)),
    'lqr': dict(COMMON, wq_i=(1, 1e5, True), wr=(100, 1e7, True), lq_psi=(1, 1e5, True),
                lq_r=(0.1, 1e5, True), kf_q=(1e-3, 1e2, True), kf_qd=(1e-5, 1.0, True), a_lat=(300, 4000, True)),
}
MODES = {'pid': {'wheel_mode': 0, 'line_mode': 0}, 'lqr': {'wheel_mode': 1, 'line_mode': 1}}


PHYS = ROOT / 'sim' / 'physics'
DESIGN = int(os.environ.get('PB_DESIGN', '4'))
OUT = OUT_BASE / f'd{DESIGN}' if DESIGN != 3 else OUT_BASE
ROBOT_MODEL = PHYS / f'perabots_d{DESIGN}_flat.xml'   # Design 4 (89 mm track) or Design 3 (105 mm track) on plain floor
DESIGN_GEOM = {
    3: {'track_mm': 105.0, 'wheel_mm': 43.8, 'sensor_ahead_mm': 25.3},
    4: {'track_mm': 89.0,  'wheel_mm': 43.8, 'sensor_ahead_mm': 29.3},
}


def bench_env(dt):
    return dict(os.environ, MB_DT=dt, MOTION_MODEL=str(ROBOT_MODEL.relative_to(ROOT)))


def make_robot_model():
    """Rebuild the flat floor XML from perabots_d{DESIGN}.xml every run."""
    sys.path.insert(0, str(PHYS))
    import flat_model
    flat_model.write_flat(PHYS / f'perabots_d{DESIGN}.xml', ROBOT_MODEL)


def defaults():
    out = subprocess.run([str(BENCH), 'names'], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    d = {k: float(v) for k, v in (line.split() for line in out.splitlines())}
    d.update(DESIGN_GEOM.get(DESIGN, {}))
    return d


def to_unit(name, val, space):
    lo, hi, lg = space[name]
    val = min(max(val, lo if not lg else max(lo, 1e-12)), hi)
    return (math.log(val / lo) / math.log(hi / lo)) if lg else (val - lo) / (hi - lo)


def from_unit(name, u, space):
    lo, hi, lg = space[name]
    u = min(max(u, 0.0), 1.0)
    return lo * (hi / lo) ** u if lg else lo + u * (hi - lo)


def write_params(path, p, note=''):
    lines = [f'# motion controller parameters {note}'.rstrip()] + [f'{k} = {v:.6g}' for k, v in p.items()]
    path.write_text('\n'.join(lines) + '\n')


def read_params(path):
    p = {}
    for line in path.read_text().splitlines():
        line = line.split('#')[0]
        if '=' in line:
            k, v = line.split('=')
            p[k.strip()] = float(v)
    return p


class Bench:
    """One long-running motion_bench (model loaded once); eval = one batch, answered as JSON."""

    def __init__(self, dt='0.001'):
        env = bench_env(dt)
        self.p = subprocess.Popen([str(BENCH), 'serve'], cwd=ROOT, env=env, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True, bufsize=1)

    def eval(self, params, seed, n):
        kv = ' '.join(f'{k}={v:.8g}' for k, v in params.items())
        self.p.stdin.write(f'eval {seed} {n} {kv}\n')
        self.p.stdin.flush()
        return json.loads(self.p.stdout.readline())

    def close(self):
        self.p.stdin.close()
        self.p.wait()


def tune(variant, gens=45, pop=14, n=96):
    import cma
    import numpy as np

    space = SPACES[variant]
    base = defaults()
    base.update(MODES[variant])
    # Warm-start Design 4 from the converged Design 3 solution (keeping Design 4's own geometry!) for fast convergence
    warm = OUT_BASE / f'{variant}_params.txt'
    sigma0 = 0.22
    if DESIGN != 3 and warm.exists():
        for k, v in read_params(warm).items():
            if k in space:
                base[k] = v
        sigma0 = 0.12
    names = list(space)
    x0 = [to_unit(k, base[k], space) for k in names]
    es = cma.CMAEvolutionStrategy(x0, sigma0, {'bounds': [0, 1], 'popsize': pop, 'maxiter': gens, 'seed': 7,
                                               'verbose': -9})
    bench = Bench('0.001')
    hist = []
    t0 = time.time()
    gen = 0
    while not es.stop():
        xs = es.ask()
        seed = 100_000 + gen * 1000          # same scenarios for every candidate of a generation (fair race)
        scores = []
        for x in xs:
            p = dict(base)
            p.update({k: from_unit(k, u, space) for k, u in zip(names, x)})
            scores.append(bench.eval(p, seed, n)['score'])
        es.tell(xs, scores)
        mean_p = dict(base)
        mean_p.update({k: from_unit(k, u, space) for k, u in zip(names, es.mean)})
        hist.append({'gen': gen, 'best': min(scores), 'median': float(np.median(scores)), 'sigma': es.sigma})
        print(f'[{variant}] gen {gen:3d}  best {min(scores):8.1f}  median {np.median(scores):8.1f}  '
              f'sigma {es.sigma:.3f}  {time.time() - t0:6.0f} s', flush=True)
        gen += 1
    bench.close()
    best = dict(base)
    best.update({k: from_unit(k, u, space) for k, u in zip(names, es.mean)})   # the distribution mean: robust pick
    OUT.mkdir(parents=True, exist_ok=True)
    write_params(OUT / f'{variant}_params.txt', best, f'({variant}, CMA-ES {gen} generations x {pop} x {n} scenarios)')
    (OUT / f'{variant}_history.json').write_text(json.dumps(hist, indent=1))
    print(f'[{variant}] wrote {OUT / f"{variant}_params.txt"}')
    return best


def validate(name, params, n=999):
    """1000 unseen scenarios (seeds 9,000,000+), fine 0.5 ms physics, per-scenario CSV."""
    path = OUT / f'{name}_params.txt'
    if not path.exists():
        write_params(path, params, f'({name})')
    rows = OUT / f'validate_{name}.csv'
    out = subprocess.run([str(BENCH), 'eval', str(path), '9000000', str(n), str(rows)], cwd=ROOT,
                         env=bench_env('0.0005'), capture_output=True, text=True, check=True).stdout
    res = json.loads(out)
    (OUT / f'validate_{name}.json').write_text(json.dumps(res, indent=1))
    return res


def firmware_header(variants):
    """stm32h7/app/control/motion_tuned.hpp: the tuned sets as functions returning motion::Params."""
    L = ['// Generated by sim/train/tune.py from the MuJoCo tuning runs - do not edit by hand.',
         '// Re-run the tuning (or calibrate on the robot) and regenerate instead.',
         '#pragma once', '#include "motion_ctrl.hpp"', '', 'namespace motion {', '']
    for v in variants:
        p = read_params(OUT / f'{v}_params.txt')
        L.append(f'inline Params tuned_{v}() {{')
        L.append('    Params p;')
        def lit(v):   # C++ float literal: 1400 -> 1400.0f, 1e+05 -> 1e+05f
            t = f'{v:.6g}'
            return (t if ('.' in t or 'e' in t) else t + '.0') + 'f'
        L += [f'    p.{k} = {lit(val)};' for k, val in p.items()]
        L += ['    return p;', '}', '']
    L.append('}  // namespace motion')
    (ROOT / 'stm32h7' / 'app' / 'control' / 'motion_tuned.hpp').write_text('\n'.join(L) + '\n')


def table(results, title=''):
    print(f'\n== {title}')
    kinds = ('drive', 'curve', 'grid')
    print(f'\n{"":8s} {"score":>7s} | ' + ' | '.join(f'{k:^38s}' for k in kinds))
    print(f'{"":8s} {"":>7s} | ' + ' | '.join(['done  tip  err(mean/p95)  pitch  time'] * 3))
    for name, r in results.items():
        cells = []
        for k in kinds:
            x = r[k]
            if k == 'drive':
                err = f'{x["pos_err_mm"]:5.1f}/{x["pos_err_p95"]:5.1f}mm'
            else:
                err = f'{x["rms_mm"]:5.2f}/{x["rms_p95"]:5.2f}mm'
            cells.append(f'{100 * x["finished"] / x["n"]:4.0f}% {x["tipped"]:4d}  {err:14s} {x["max_pitch"]:4.1f}° {x["time_s"]:5.1f}s')
        print(f'{name:8s} {r["score"]:7.1f} | ' + ' | '.join(cells))
    for name, r in results.items():
        if 'turn_safe' in r:
            a, b = r['turn_plain'], r['turn_safe']
            print(f'{name:8s} maze turns (400): plain spin touched a wall {a["wall_hits"]}x | safe turn {b["wall_hits"]}x, '
                  f'{b["reversed_out"]} reversed out of dead ends, {b["finished"]} finished, heading err {b["head_err_deg"]:.1f} deg')
    print('err: drive = final position error vs the commanded moves; curve/grid = RMS distance from the line')


def main():
    if not BENCH.exists():
        sys.exit('build it first: xmake build -P sim motion_bench')
    make_robot_model()
    OUT.mkdir(parents=True, exist_ok=True)
    what = sys.argv[1] if len(sys.argv) > 1 else 'compare'
    if what in SPACES:
        tune(what, *(int(a) for a in sys.argv[2:5]))
        return
    if what == 'compare':
        base = defaults()
        sets = {'hand_pid': dict(base, **MODES['pid']), 'hand_lqr': dict(base, **MODES['lqr'])}
        for v in SPACES:
            if (OUT / f'{v}_params.txt').exists():
                sets[v] = read_params(OUT / f'{v}_params.txt')
        results = {name: validate(name, p) for name, p in sets.items()}
        for name, p in sets.items():   # maze turns (plain spin vs safe turn)
            path = OUT / f'{name}_params.txt'
            for naive in (1, 0):
                out = subprocess.run([str(BENCH), 'turns', str(path), '400', str(naive), str(OUT / f'turns_{name}_{naive}.csv')],
                                     cwd=ROOT, env=bench_env('0.0005'), capture_output=True, text=True, check=True).stdout
                results[name]['turn_' + ('plain' if naive else 'safe')] = json.loads(out)['turn']
        (OUT / 'compare.json').write_text(json.dumps(results, indent=1))
        table(results, 'Option 2')
        firmware_header([v for v in SPACES if v in sets])
        return
    sys.exit(__doc__)


if __name__ == '__main__':
    main()
