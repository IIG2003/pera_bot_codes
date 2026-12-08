"""KATI simulator runs on Modal (modal.com): the same firmware + MuJoCo simulator as sim/physics/regress.py, built
for Linux in a container, one simulated run per container, hundreds in parallel.

  modal run sim/cloud/modal_regress.py::smoke                 # build the image, one short maze run, CPU benchmark
  python sim/train/tune_maze.py --backend modal ...           # the parameter search (calls run_one / bench below)

What is uploaded: stm32h7/app (the firmware sources), sim/ without its local output (sim/out, sim/bin, build dirs),
esp32cam/src (needed by the build file). Nothing else.

Timing: the simulator scales the firmware's host CPU time by SIM_CPU_SLOWDOWN to model the STM32 (4 on an Apple M1).
A cloud core has a different speed, so run_one takes the factor from bench(): slowdown = 4 * t_m1 / t_cloud.
"""
import json
import os
import subprocess
import time
from pathlib import Path

import modal

_here = Path(__file__).resolve()
ROOT = _here.parents[2] if len(_here.parents) > 2 and (_here.parents[2] / 'sim').exists() else Path('/proj')   # container: /proj
IGNORE = ['out', 'bin', 'build', '.xmake', 'train/out', '**/__pycache__', '**/*.pyc', 'cloud']

app = modal.App('kati-sim')

image = (
    modal.Image.debian_slim(python_version='3.12')
    .apt_install('curl', 'wget', 'gnupg', 'lsb-release', 'software-properties-common', 'git', 'build-essential',
                 'unzip', 'ca-certificates')
    .run_commands('wget -qO /tmp/llvm.sh https://apt.llvm.org/llvm.sh && bash /tmp/llvm.sh 19 && rm /tmp/llvm.sh')
    .env({'XMAKE_ROOT': 'y'})
    .run_commands('curl -fsSL https://xmake.io/shget.text | bash')
    .pip_install('mujoco==4.1.0', 'numpy')
    .env({'PATH': '/root/.local/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin',
          'LLVM_DIR': '/usr/lib/llvm-19'})
    .add_local_dir(ROOT / 'stm32h7' / 'app', '/proj/stm32h7/app', copy=True)
    .add_local_dir(ROOT / 'sim', '/proj/sim', copy=True, ignore=IGNORE)
    .add_local_dir(ROOT / 'esp32cam' / 'src', '/proj/esp32cam/src', copy=True)
    .add_local_file(ROOT / 'sim' / 'cloud' / 'bench.cpp', '/proj/sim/cloud/bench.cpp', copy=True)
    .run_commands(
        'cd /proj && export MUJOCO_DIR=$(python -c "import mujoco,os;print(os.path.dirname(mujoco.__file__))") '
        '&& xmake f -P sim -y -c -m release && xmake build -P sim -y stm32_sim_d4 && ls -la sim/bin',
        'cd /proj && /usr/lib/llvm-19/bin/clang++ -std=c++23 -O2 -DPB_DESIGN=4 -DPB_T1_TRACE -Istm32h7/app/control '
        '-Istm32h7/app sim/cloud/bench.cpp -o sim/bin/bench')
)


@app.function(image=image, cpu=1.0, timeout=600)
def bench() -> float:
    """Seconds for the planner benchmark (the same program as on the Mac: sim/cloud/bench.cpp)."""
    out = subprocess.run(['/proj/sim/bin/bench'], capture_output=True, text=True, check=True).stdout
    return float(out.split()[0])


@app.function(image=image, cpu=2.0, timeout=1800, max_containers=120)
def run_one(mission: str, seed: int, limit: float, params: str, slowdown: float, mlp: str = '1', t_mac: float = 0.0,
            env_extra: str = '') -> dict:
    """One seeded run of `mission` with SIM_MAZE_PARAMS = params; returns regress.py's result for it.
    t_mac > 0: measure THIS container's CPU with the benchmark first and use 4 * t_mac / t_here (containers land on
    different hardware: one shared factor left some runs too slow - SLOW LOOPs in Trial 1)."""
    label = f'cloud_{mission}_{seed}'
    if t_mac > 0:
        t_here = min(float(subprocess.run(['/proj/sim/bin/bench'], capture_output=True, text=True).stdout.split()[0])
                     for _ in range(2))
        slowdown = 4.0 * t_mac / t_here
    env = dict(os.environ, SIM_MAZE_PARAMS=params, SIM_CPU_SLOWDOWN=f'{slowdown:.3f}', SIM_ADAS_MLP=mlp, SIM_CPU_CLOCK='wall')
    for kv in filter(None, env_extra.split(';')):   # e.g. "SIM_T1_BACKOUT=0;SIM_MAZE_SLIP=80"
        k, _, v = kv.partition('=')
        env[k.strip()] = v.strip()
    cmd = ['python', 'sim/physics/regress.py', '--bin', '/proj/sim/bin/stm32_sim_d4', '--mission', mission,
           '--runs', '1', '--seed0', str(seed), '--jobs', '1', '--limit', str(limit), '--label', label]
    t0 = time.time()
    p = subprocess.run(cmd, cwd='/proj', env=env, capture_output=True, text=True)
    out = Path(f'/proj/sim/out/regress/{label}.json')
    if not out.exists():
        return {'seed': seed, 'error': (p.stdout[-1500:] + p.stderr[-1500:])}
    r = json.loads(out.read_text())['runs'][0]
    r['cloud_wall_s'] = round(time.time() - t0, 1)
    log = Path(f'/proj/sim/out/regress/{label}/seed{seed}/firmware.log')
    if log.exists():
        txt = log.read_text(errors='replace')
        r['slow_loops'] = txt.count('SLOW LOOP')
        r['recoveries'] = txt.count('recovery level')
        r['slowdown'] = round(slowdown, 2)
        # the maze decisions + touches (no 10 Hz [rv] lines), for per-situation counts (sim/cloud/ab_events.py)
        r['events'] = '\n'.join(ln for ln in txt.splitlines() if ln.startswith(('[maze]', '[contact]', '[t1]', '[full]', '[t3]')))
        if mission == 'A':
            keep = ('[full]', '[maze-result]', '[t3]', '[t3-result]', '[mission]', 'RESET')
            r['story'] = [ln for ln in txt.splitlines() if ln.startswith(keep) or 'RESET' in ln][:80]
        if r.get('resets') or r.get('end_state') is None:
            r['log_head'] = txt[:1500]
            r['log_tail'] = txt[-1500:]
    return r


@app.local_entrypoint()
def smoke():
    t = bench.remote()
    local = float(subprocess.run([str(ROOT / 'sim' / 'bin' / 'bench')], capture_output=True, text=True).stdout.split()[0]) \
        if (ROOT / 'sim' / 'bin' / 'bench').exists() else None
    slow = 4.0 * local / t if local else 4.0
    print(f'bench: cloud {t:.3f} s, mac {local} s -> SIM_CPU_SLOWDOWN on cloud = {slow:.2f}')
    r = run_one.remote('M', 1, 60.0, '', slow)
    print(json.dumps(r, indent=1)[:1500])


@app.function(image=image, cpu=2.0, timeout=120)
def clocktest() -> str:
    """Is the per-thread CPU clock sane here (the simulator's firmware-time source)?"""
    import time as t
    out = []
    c0, w0 = t.thread_time(), t.perf_counter()
    t.sleep(0.5)
    c1, w1 = t.thread_time(), t.perf_counter()
    x = 0
    while t.perf_counter() - w1 < 0.3:
        x += 1
    c2, w2 = t.thread_time(), t.perf_counter()
    out.append(f'sleep 0.5 s wall {w1 - w0:.3f}: thread cpu {c1 - c0:.4f} (should be ~0)')
    out.append(f'busy 0.3 s wall {w2 - w1:.3f}: thread cpu {c2 - c1:.4f} (should be ~0.3)')
    res = [t.clock_getres(t.CLOCK_THREAD_CPUTIME_ID)]
    small = []
    for _ in range(5):
        a = t.thread_time_ns(); b = a
        while b == a:
            b = t.thread_time_ns()
        small.append(b - a)
    out.append(f'clock_getres {res[0]}, observed tick ns {small}')
    return '\n'.join(out)


@app.local_entrypoint()
def clock():
    print(clocktest.remote())


@app.function(image=image, cpu=2.0, timeout=300)
def syscalltest() -> str:
    src = r'''
#include <cstdio>
#include <ctime>
#include <chrono>
#include <unistd.h>
#include <sys/syscall.h>
int main() {
    auto bench = [](const char *name, auto f) {
        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 1000000; ++i) f();
        double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / 1e6;
        std::printf("%-28s %8.1f ns/call\n", name, ns);
    };
    timespec ts{};
    bench("clock_gettime MONOTONIC", [&] { clock_gettime(CLOCK_MONOTONIC, &ts); });
    bench("clock_gettime THREAD_CPUTIME", [&] { clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts); });
    bench("steady_clock::now", [&] { (void)std::chrono::steady_clock::now(); });
    bench("syscall getpid", [&] { syscall(SYS_getpid); });
}'''
    import subprocess as sp
    open('/tmp/sc.cpp', 'w').write(src)
    sp.run(['/usr/lib/llvm-19/bin/clang++', '-O2', '-std=c++20', '/tmp/sc.cpp', '-o', '/tmp/sc'], check=True)
    return sp.run(['/tmp/sc'], capture_output=True, text=True).stdout


@app.local_entrypoint()
def syscalls():
    print(syscalltest.remote())
