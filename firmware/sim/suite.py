#!/usr/bin/env python3
"""
PeraBots SIL full test suite: runs every simrun scenario back-to-back against a frozen snapshot of
the simulator binaries (rebuilding while the suite runs can't change what is being tested).

  python3 sim/suite.py            # standard suite (~21 min)
  python3 sim/suite.py --quick    # short versions (~4 min)
  python3 sim/suite.py --long     # adds a 60-minute soak
"""
import argparse, os, shutil, subprocess, sys, time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "sim", "bin")

CASES = [
    # name, simrun args, quick-duration
    ("soak_antenna",  ["--duration", "300", "--rssi", "-60"], "120"),
    ("soak_no_antenna", ["--duration", "300", "--rssi", "-83"], "120"),
    ("clean_baseline", ["--scenario", "clean", "--duration", "120"], "45"),
    ("millis_wrap",   ["--scenario", "clean", "--duration", "120", "--millis-offset", "4294900000"], "90"),
    ("slow_cpu_30x",  ["--duration", "180", "--slowdown", "30"], "90"),
    ("ota_and_power", ["--scenario", "ota", "--duration", "260"], "260"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--long", action="store_true")
    args = ap.parse_args()
    snap = os.path.join(ROOT, "sim", "out", "suite_bin_" + time.strftime("%Y%m%d_%H%M%S"))
    shutil.copytree(BIN, snap)
    env = dict(os.environ, SIM_BIN_DIR=snap)
    cases = list(CASES)
    if args.long:
        cases.append(("soak_60min", ["--duration", "3600", "--rssi", "-60"], "600"))
    results = []
    for name, a, quick_dur in cases:
        a = list(a)
        if args.quick and "--duration" in a:
            a[a.index("--duration") + 1] = quick_dur
        print(f"\n######## {name}: simrun {' '.join(a)}", flush=True)
        t0 = time.time()
        p = subprocess.run([sys.executable, "-I", os.path.join(ROOT, "sim", "simrun.py"), "--run-name", name] + a,
                           env=env, capture_output=True, text=True)
        rep = p.stdout[p.stdout.find("====="):] if "=====" in p.stdout else p.stdout[-3000:]
        print(rep, flush=True)
        results.append((name, p.returncode == 0, time.time() - t0))
    print("\n" + "=" * 60 + "\nSUITE SUMMARY\n" + "=" * 60)
    for name, ok, dt in results:
        print(f"  [{'PASS' if ok else 'FAIL'}] {name:<18} ({dt / 60:.1f} min)")
    sys.exit(0 if all(ok for _, ok, _ in results) else 1)


if __name__ == "__main__":
    main()
