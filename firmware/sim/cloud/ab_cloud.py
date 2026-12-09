#!/usr/bin/env python3
"""A/B tests on Modal: every run of every arm in parallel (one container each), same seeds per arm.

  python sim/cloud/ab_cloud.py NAME  'label|mission|runs|limit|SIM_MAZE_PARAMS|ENV'  [...]
  e.g. python sim/cloud/ab_cloud.py t1 'base|O|32|120|...|SIM_T1_BACKOUT=0' 'fix|O|32|120|...|'

Results: sim/out/cloud/<NAME>/<label>.json; a summary per arm is printed (maze: correct answers, touches, time;
Trial 1 / full: success, touches, time).
"""
import json
import subprocess
import sys
import time
from pathlib import Path

import modal

ROOT = Path(__file__).resolve().parents[2]
TRUTH = {'majority': 'BLUE', 'blue': 3, 'green': 2, 'right': 5, 'left': 4}


def summarise(label, mission, runs):
    errs = [r for r in runs if 'error' in r]
    good = [r for r in runs if 'error' not in r]
    touches = sum(r.get('contacts', 0) for r in good)
    if mission == 'M':
        ok = [r for r in good if all((r.get('maze') or {}).get(k) == v for k, v in TRUTH.items())]
    else:
        ok = [r for r in good if r.get('success')]
    ts = [r['time_s'] for r in ok if r.get('time_s')]
    mt = sum(ts) / len(ts) if ts else float('nan')
    return (f'{label:14s} {mission}  ok {len(ok):2d}/{len(runs):2d}  touches {touches:5d} '
            f'(per run {touches / max(1, len(good)):5.1f})  mean time {mt:6.1f} s  errors {len(errs)}')


def main(name, specs):
    out = ROOT / 'sim' / 'out' / 'cloud' / name
    out.mkdir(parents=True, exist_ok=True)
    run_one = modal.Function.from_name('kati-sim', 'run_one')
    t_mac = float(subprocess.run([str(ROOT / 'sim' / 'bin' / 'bench')], capture_output=True, text=True).stdout.split()[0])
    arms, args = [], []
    for spec in specs:
        label, mission, n, limit, params, env, seed0 = (spec.split('|') + [''] * 7)[:7]
        arms.append((label, mission, int(n)))
        s0 = int(seed0) if seed0 else 1          # optional 7th field: first seed (fresh seeds for a confirmation run)
        for s in range(s0, s0 + int(n)):
            args.append((mission, s, float(limit), params, 4.0, '1', t_mac, env))
    t0 = time.time()
    print(f'{len(args)} runs on Modal ...', flush=True)
    # each run is its own cloud job, its id saved at once: a dropped connection here (it happened 3 times on 9 Dec) only
    # pauses the collecting - the jobs keep running in the cloud, and the results are fetched again with retries
    ids_file = out / 'call_ids.json'
    if ids_file.exists() and json.loads(ids_file.read_text()).get('args') == [list(a) for a in args]:
        ids = json.loads(ids_file.read_text())['ids']
        print(f'resuming {len(ids)} jobs already started', flush=True)
    else:
        ids = []
        for a in args:
            for attempt in range(10):
                try:
                    ids.append(run_one.spawn(*a).object_id); break
                except Exception as e:   # network blip: wait, retry
                    print(f'  spawn retry ({e.__class__.__name__})', flush=True); time.sleep(5 + 5 * attempt)
        ids_file.write_text(json.dumps({'args': [list(a) for a in args], 'ids': ids}))
    res = [None] * len(ids)
    while any(r is None for r in res):
        for i, cid in enumerate(ids):
            if res[i] is not None:
                continue
            try:
                res[i] = modal.FunctionCall.from_id(cid).get(timeout=0)
            except TimeoutError:
                continue
            except modal.exception.OutputExpiredError as e:
                res[i] = e
            except Exception as e:
                if 'Timeout' in e.__class__.__name__:
                    continue
                if e.__class__.__name__ in ('ConnectionError', 'StreamTerminatedError', 'GRPCError', 'OSError'):
                    print(f'  connection problem ({e.__class__.__name__}): retrying', flush=True); time.sleep(10); continue
                res[i] = e                      # the run itself failed
        left = sum(r is None for r in res)
        if left:
            print(f'  {len(ids) - left}/{len(ids)} done', flush=True); time.sleep(20)
    print(f'done in {time.time() - t0:.0f} s\n', flush=True)
    k = 0
    for label, mission, n in arms:
        runs = []
        for _ in range(n):
            r = res[k]; k += 1
            runs.append({'error': repr(r)} if isinstance(r, Exception) else r)
        (out / f'{label}.json').write_text(json.dumps(runs, indent=1))
        print(summarise(label, mission, runs), flush=True)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
