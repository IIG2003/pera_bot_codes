#!/usr/bin/env python3
"""Watch every place the robot gets stuck: run OUR firmware (sim/bin/stm32_sim) on a mission in the MuJoCo arena,
find the stalls, render a clip of each, and write one page.

  uv run --python 3.12 --with mujoco python sim/physics/stall_report.py                 # Trial 1 from Red A
  uv run --python 3.12 --with mujoco python sim/physics/stall_report.py --mission M --scene maze --seconds 240

Output: sim/out/stalls/index.html (+ overview.png, stall_N.mp4). A stall = the robot stays within 60 mm for 4 s
or more while the mission runs. Each clip starts 5 s before the stall, seen from above: the robot's real path in
orange, the route the firmware last planned before the stall in cyan, and the firmware's own events listed next to
it (plans, failed plans, brakes, contacts with the arena).
"""
import argparse
import html
import json
import math
import os
import re
import socket
import subprocess
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
MODEL = HERE / 'perabots_d4.xml'
OUT_BASE = ROOT / 'sim' / 'out' / 'stalls'
OUT = OUT_BASE / 'latest'           # set per run (--label)
STALL_RADIUS_MM, STALL_MIN_S = 60.0, 4.0


def run_firmware(mission, scene, seconds, workdir, sim_bin):
    trace, log = workdir / 'trace.txt', workdir / 'firmware.log'
    port = 47700
    env = dict(os.environ, SIM_NO_CATCHUP='1', SIM_PHYS='1', SIM_PHYS_MODEL=str(MODEL), SIM_PHYS_SCENE=scene, SIM_PHYS_TRACE=str(trace),
               SIM_PHYS_CONTACTS='1', SIM_CTRL_PORT=str(port), SIM_UART_PORT=str(port + 1), SIM_UART_PEER=str(port + 2))
    with open(log, 'w') as lf:
        proc = subprocess.Popen([str(sim_bin)], cwd=workdir, env=env, stdout=lf, stderr=lf)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.2)
    status = []
    t0 = time.time()
    sent = False
    print(f'running mission {mission} from "{scene}" for up to {seconds:.0f} s (real time)...')
    try:
        while time.time() - t0 < seconds + 4:
            if not sent and time.time() - t0 > 3:
                sock.sendto(f'mot {mission}'.encode(), ('127.0.0.1', port)); sent = True
            try:
                sock.sendto(b'hello', ('127.0.0.1', port))
                pkt, _ = sock.recvfrom(4000)
                if pkt.startswith(b'{'):
                    st = json.loads(pkt)
                    status.append(st)
                    if sent and len(status) > 20 and st.get('mis', [0])[0] in (4, 5) and mission in 'Oo':
                        break
                    if int(time.time() - t0) % 15 == 0:
                        print(f'  {time.time() - t0:5.0f} s  mission state {st.get("mis", ["?"])[0]}', end='\r')
            except (socket.timeout, ValueError, OSError):
                pass
            time.sleep(0.25)
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
    print()
    return trace, log, status


def parse(trace, log, nq):
    T, Q = [], []
    for line in open(trace):
        if line.startswith('#'):
            continue
        v = line.split()
        if len(v) == nq + 1:
            T.append(float(v[0])); Q.append([float(x) for x in v[1:]])
    text = open(log, errors='replace').read()
    m = re.search(r'\[mission\] \S start at (\d+) ms', text)
    m2 = re.search(r'\[\s*([\d.]+) stm32\] CTRL: mot', text)        # older firmware: when the command arrived
    start = int(m.group(1)) / 1000.0 if m else (float(m2.group(1)) if m2 else 0.0)
    events, plans = [], []
    for line in text.splitlines():
        mt = re.match(r'\[t1\] t ([\d.]+) (.*)', line) or re.match(r'\[maze\] t ([\d.]+) (.*)', line)
        if mt:
            t = start + float(mt.group(1)); what = mt.group(2)
            events.append((t, what))
            if 'plan #' in what and '->' in what:
                pts = [tuple(map(float, p)) for p in re.findall(r'\((-?[\d.]+),(-?[\d.]+)\)', what.split('->')[1])]
                ax = re.search(r'from axle \((-?\d+),(-?\d+)\)', what)
                if pts and ax:
                    plans.append((t, [(float(ax.group(1)), float(ax.group(2)))] + pts))
            continue
        mc = re.match(r'\[contact\] t ([\d.]+) robot (\S+) touches (\S+)', line)
        if mc:
            events.append((float(mc.group(1)), f'CONTACT: {mc.group(2)} touches {mc.group(3)}'))
    return np.array(T), np.array(Q), start, sorted(events), plans


def find_stalls(T, P, start, end):
    """P: robot positions (mm). A stall: stays within STALL_RADIUS_MM for at least STALL_MIN_S."""
    stalls, i = [], 0
    while i < len(T):
        if T[i] < start + 1.0 or T[i] > end:
            i += 1; continue
        j = i
        while j + 1 < len(T) and np.hypot(*(P[j + 1] - P[i])) < STALL_RADIUS_MM:
            j += 1
        if T[j] - T[i] >= STALL_MIN_S:
            stalls.append((T[i], T[j], P[i:j + 1].mean(axis=0)))
            i = j + 1
        else:
            i += 1
    return stalls


def add_line(scn, pts, rgba, width=0.004, z=0.004):
    for a, b in zip(pts, pts[1:]):
        if scn.ngeom >= scn.maxgeom:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, dtype=np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, np.array([a[0] / 1000, a[1] / 1000, z]), np.array([b[0] / 1000, b[1] / 1000, z]))
        scn.ngeom += 1


def add_ring(scn, x, y, r, rgba):
    pts = [(x + r * math.cos(k * math.pi / 12), y + r * math.sin(k * math.pi / 12)) for k in range(25)]
    add_line(scn, pts, rgba, 0.006, 0.006)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--mission', default='O', help='O = Trial 1 (default), M = maze, ...')
    ap.add_argument('--scene', default='start')
    ap.add_argument('--seconds', type=float, default=180.0)
    ap.add_argument('--reuse', action='store_true', help='re-render the last run without running the firmware again')
    ap.add_argument('--label', default='latest', help='name of this run (its own folder under sim/out/stalls/)')
    ap.add_argument('--bin', default=str(ROOT / 'sim' / 'bin' / 'stm32_sim'), help='firmware simulator to run (e.g. an older build)')
    ap.add_argument('--note', default='', help='one line describing this firmware, shown on the index page')
    args = ap.parse_args()
    global OUT
    OUT = OUT_BASE / re.sub(r'[^A-Za-z0-9_.-]+', '_', args.label)
    OUT.mkdir(parents=True, exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    data = mujoco.MjData(model)
    rq = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'robot_free')])
    if args.reuse:
        trace, log, status = OUT / 'trace.txt', OUT / 'firmware.log', json.loads((OUT / 'status.json').read_text())
    else:
        if not Path(args.bin).exists():
            raise SystemExit('build it first: xmake build -P sim stm32_sim')
        trace, log, status = run_firmware(args.mission, args.scene, args.seconds, OUT, args.bin)
        (OUT / 'status.json').write_text(json.dumps(status))
    T, Q, start, events, plans = parse(trace, log, model.nq)
    if len(T) == 0:
        raise SystemExit('no trace recorded')
    P = Q[:, rq:rq + 2] * 1000.0
    end_state = status[-1]['mis'][0] if status and 'mis' in status[-1] else None
    stalls = find_stalls(T, P, start, T[-1])
    print(f'{len(T) / 60:.0f} s recorded, mission started at {start:.1f} s, final state {end_state}, {len(stalls)} stall(s)')

    # believed pose (firmware) vs true, from the status samples (up_ms = firmware time ~ physics time)
    bel = [(s['up_ms'] / 1000.0, s['mis'][7], s['mis'][8]) for s in status if 'mis' in s and s['mis'][0] not in (0,)]
    def believed_at(t):
        best = min(bel, key=lambda b: abs(b[0] - t)) if bel else None
        return best[1:] if best and abs(best[0] - t) < 1.5 else None

    renderer = mujoco.Renderer(model, 480, 640)
    # overview: the whole run from above, stalls ringed
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cx, cy = (P[:, 0].min() + P[:, 0].max()) / 2000, (P[:, 1].min() + P[:, 1].max()) / 2000
    cam.lookat[:] = [cx, cy, 0]
    cam.distance = max(1.2, 1.5 * max(np.ptp(P[:, 0]), np.ptp(P[:, 1])) / 1000)
    cam.elevation, cam.azimuth = -89.0, 90.0
    data.qpos[:] = Q[-1]; mujoco.mj_forward(model, data)
    renderer.update_scene(data, camera=cam)
    add_line(renderer.scene, P[::6].tolist(), [1.0, 0.45, 0.0, 1.0], 0.006)
    for k, (a, b, c) in enumerate(stalls):
        add_ring(renderer.scene, c[0], c[1], 80, [1.0, 0.1, 0.1, 1.0])
    import imageio_ffmpeg  # noqa: F401  (ensures the ffmpeg binary for mp4 encoding, see below)
    img = renderer.render()
    import PIL.Image
    PIL.Image.fromarray(img).save(OUT / 'overview.png')

    # the whole run, following the robot, at 2x speed (its path in orange, the routes it planned in cyan)
    run_mp4 = OUT / 'run.mp4'
    ff = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                           '-s', '640x480', '-r', '30', '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', str(run_mp4)],
                          stdin=subprocess.PIPE)
    fcam = mujoco.MjvCamera()
    fcam.type = mujoco.mjtCamera.mjCAMERA_FREE
    fcam.distance, fcam.elevation, fcam.azimuth = 1.3, -62.0, 90.0
    for i in range(0, len(T), 4):                                  # 60 Hz trace -> 15 frames per sim second -> 2x at 30 fps
        data.qpos[:] = Q[i]; mujoco.mj_forward(model, data)
        fcam.lookat[:] = [P[i, 0] / 1000, P[i, 1] / 1000, 0.0]
        renderer.update_scene(data, camera=fcam)
        add_line(renderer.scene, P[:i + 1:8].tolist(), [1.0, 0.45, 0.0, 1.0])
        cur = max([p for p in plans if p[0] <= T[i]], key=lambda p: p[0], default=None)
        if cur:
            add_line(renderer.scene, cur[1], [0.0, 0.85, 1.0, 0.9], 0.003, 0.008)
        ff.stdin.write(renderer.render().tobytes())
    ff.stdin.close(); ff.wait()
    reached = None
    rows = []
    for k, (a, b, c) in enumerate(stalls, 1):
        t_from, t_to = max(T[0], a - 5.0), min(b, a + 25.0)
        sel = np.where((T >= t_from) & (T <= t_to))[0][::2]     # 30 fps
        last_plan = max([p for p in plans if p[0] <= a + 0.5], key=lambda p: p[0], default=None)
        mp4 = OUT / f'stall_{k}.mp4'
        ff = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                               '-s', '640x480', '-r', '30', '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', str(mp4)],
                              stdin=subprocess.PIPE)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [c[0] / 1000, c[1] / 1000, 0.0]
        cam.distance, cam.elevation, cam.azimuth = 0.9, -70.0, 90.0
        for i in sel:
            data.qpos[:] = Q[i]; mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=cam)
            past = np.where((T >= T[i] - 15) & (T <= T[i]))[0][::6]
            add_line(renderer.scene, P[past].tolist(), [1.0, 0.45, 0.0, 1.0])
            if last_plan:
                add_line(renderer.scene, last_plan[1], [0.0, 0.85, 1.0, 0.9], 0.003, 0.008)
            ff.stdin.write(renderer.render().tobytes())
        ff.stdin.close(); ff.wait()
        evs = [(t, w) for t, w in events if a - 5 <= t <= b + 0.5]
        fails = sum('-> 0 points' in w for _, w in evs)
        guards = sum('guard' in w or 'new obstacle' in w for _, w in evs)
        contacts = sum(w.startswith('CONTACT') for _, w in evs)
        b_pose = believed_at(a + 1.0)
        err = f'{math.hypot(b_pose[0] - c[0], b_pose[1] - c[1]):.0f} mm' if b_pose else 'n/a'
        rows.append(dict(k=k, a=a - start, b=b - start, dur=b - a, x=c[0], y=c[1], fails=fails, guards=guards,
                         contacts=contacts, err=err, mp4=mp4.name,
                         evs=[(t - start, w) for t, w in evs if 'localize' not in w and 'panscan' not in w][:40]))
        print(f'  stall {k}: {a - start:6.1f}-{b - start:6.1f} s at ({c[0]:.0f}, {c[1]:.0f}) mm: {fails} failed plans, '
              f'{guards} brakes, {contacts} contacts, believed-vs-true {err} -> {mp4.name}')

    page = [f'''<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Stalls: mission {html.escape(args.mission)}</title>
<style>body{{font:15px/1.5 system-ui,sans-serif;max-width:1100px;margin:24px auto;padding:0 16px;color:#1d2330}}
h1{{font-size:22px}} .stall{{display:grid;grid-template-columns:640px 1fr;gap:16px;margin:22px 0;padding-top:16px;border-top:1px solid #d5d9e0}}
video,img{{width:100%;border-radius:6px;background:#111}} table{{border-collapse:collapse}} td,th{{padding:3px 10px;text-align:left;border-bottom:1px solid #e3e6eb}}
.ev{{font:12px/1.4 ui-monospace,monospace;max-height:300px;overflow:auto;background:#f5f6f8;padding:8px;border-radius:6px}}
.key span{{display:inline-block;width:22px;height:4px;vertical-align:middle;margin:0 6px 0 14px}}</style></head><body>
<h1>Where the robot stalls: mission {html.escape(args.mission)} from "{html.escape(args.scene)}" (our firmware, KATI Design 4, MuJoCo)</h1>
<p>{len(T) / 60:.0f} s recorded; final mission state {end_state}; <b>{len(stalls)} stall(s)</b> (stayed within {STALL_RADIUS_MM:.0f} mm for
{STALL_MIN_S:.0f} s or more). Times are from the mission start.</p>
<p class="key">Path<span style="background:#ff7300"></span> real path &nbsp; <span style="background:#00d9ff"></span> last planned route &nbsp;
<span style="background:#ff1a1a"></span> stall (overview)</p>
<img src="overview.png" alt="whole run from above, stalls ringed in red">
<h2>The whole run (2x speed)</h2><video src="run.mp4" controls muted loop playsinline></video>
<table><tr><th>#</th><th>from</th><th>to</th><th>where (mm)</th><th>failed plans</th><th>brakes</th><th>contacts</th><th>pose error</th></tr>''']
    for r in rows:
        page.append(f'<tr><td><a href="#s{r["k"]}">{r["k"]}</a></td><td>{r["a"]:.1f} s</td><td>{r["b"]:.1f} s</td>'
                    f'<td>({r["x"]:.0f}, {r["y"]:.0f})</td><td>{r["fails"]}</td><td>{r["guards"]}</td><td>{r["contacts"]}</td><td>{r["err"]}</td></tr>')
    page.append('</table>')
    for r in rows:
        ev = '\n'.join(f'{t:7.2f}  {html.escape(w)}' for t, w in r['evs']) or '(no firmware events)'
        page.append(f'''<div class="stall" id="s{r["k"]}"><video src="{r["mp4"]}" controls muted loop playsinline></video>
<div><h2>Stall {r["k"]}: {r["a"]:.1f}-{r["b"]:.1f} s ({r["dur"]:.0f} s) at ({r["x"]:.0f}, {r["y"]:.0f}) mm</h2>
<p>{r["fails"]} failed plans, {r["guards"]} brakes / new-obstacle stops, {r["contacts"]} contact reports, believed position
{r["err"]} from the true one.</p><div class="ev">{ev}</div></div></div>''')
    page.append('</body></html>')
    (OUT / 'index.html').write_text('\n'.join(page), encoding='utf-8')
    # this run's summary + the index of every run kept under sim/out/stalls/
    rp = P[-1]
    summary = dict(label=args.label, note=args.note, mission=args.mission, scene=args.scene, stalls=len(stalls),
                   end_state=end_state, seconds=float(T[-1] - start), final=[float(rp[0]), float(rp[1])],
                   stall_seconds=float(sum(b - a for a, b, _ in stalls)), when=time.strftime('%Y-%m-%d %H:%M'))
    (OUT / 'summary.json').write_text(json.dumps(summary))
    runs = []
    for d in sorted(OUT_BASE.iterdir()):
        if (d / 'summary.json').exists():
            runs.append((d.name, json.loads((d / 'summary.json').read_text())))
    state_name = {4: 'DONE (reached the goal)', 5: 'FAILED', 1: 'still planning', 7: 'scanning', 3: 'driving', 6: 'backing off'}
    idx = ['''<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Stall reports</title>
<style>body{font:15px/1.5 system-ui,sans-serif;max-width:1100px;margin:24px auto;padding:0 16px;color:#1d2330}
td,th{padding:6px 12px;text-align:left;border-bottom:1px solid #e3e6eb} table{border-collapse:collapse}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:16px} img,video{width:100%;border-radius:6px;background:#111}</style></head><body>
<h1>Stall reports: our firmware in the MuJoCo arena (KATI, Design 4)</h1>
<p>Each run is a real firmware build on the physics simulator. A stall = the robot stayed within 60 mm for 4 s or more.
Open a run for its clips (every stall, 5 s before it starts) and the firmware's own event log.</p>
<table><tr><th>run</th><th>firmware</th><th>mission</th><th>stalls</th><th>time stalled</th><th>ended</th><th>run time</th><th>final position (mm)</th><th>when</th></tr>''']
    for name, r in runs:
        idx.append(f'<tr><td><a href="{name}/index.html">{html.escape(name)}</a></td><td>{html.escape(r.get("note", ""))}</td>'
                   f'<td>{r["mission"]} / {r["scene"]}</td><td><b>{r["stalls"]}</b></td><td>{r["stall_seconds"]:.0f} s</td>'
                   f'<td>{state_name.get(r["end_state"], r["end_state"])}</td><td>{r["seconds"]:.0f} s</td>'
                   f'<td>({r["final"][0]:.0f}, {r["final"][1]:.0f})</td><td>{r["when"]}</td></tr>')
    idx.append('</table><div class="grid">')
    for name, r in runs:
        idx.append(f'<div><h2><a href="{name}/index.html">{html.escape(name)}</a>: {r["stalls"]} stall(s)</h2>'
                   f'<img src="{name}/overview.png" alt="{html.escape(name)} overview"><video src="{name}/run.mp4" controls muted loop playsinline></video></div>')
    idx.append('</div></body></html>')
    (OUT_BASE / 'index.html').write_text('\n'.join(idx), encoding='utf-8')
    print(f'wrote {OUT / "index.html"} and {OUT_BASE / "index.html"}')


if __name__ == '__main__':
    main()
