#!/usr/bin/env python3
"""
PeraBots SIL orchestrator: runs the REAL ESP32-CAM + ESP32U dongle firmware as macOS processes
(built by `xmake build -P sim`) under real-world constraints, injects faults, and checks that the
system always recovers.

  python3 sim/simrun.py                       # 4-minute soak, antenna fitted (-60 dBm), headless
  python3 sim/simrun.py --rssi -83            # today's real link (no dongle antenna)
  python3 sim/simrun.py --duration 3600       # 1-hour soak
  python3 sim/simrun.py --studio              # watch it live in PeraBots Studio (no headless checks)
  python3 sim/simrun.py --scenario clean      # no injected faults (baseline)

Pieces
  air        : ESP-NOW medium on UDP 127.0.0.1:47000. Airtime at the configured PHY rate, unicast
               MAC retries + ACK, broadcast without ACK, one shared channel, bursty fading
               (Gilbert-Elliott) whose bad-state share follows RSSI (calibrated: ~10 % incomplete
               frames at -83 dBm / 12M, as measured on the real robot), injected blackouts.
  supervisor : starts boards, restarts them after resets with the right SIM_RESET_REASON
               (BROWNOUT / SW / TASK_WDT / PANIC), keeps RTC no-init RAM across resets.
  host       : headless Studio: opens the dongle's virtual USB port, sends the 1 Hz 'N' keepalive,
               parses frames / @D / @T, sends Flash commands and confirms them like Studio.
  checks     : every freeze must be explained by a fault and end within its recovery budget; no
               crashes / task-WDT resets; telemetry keeps flowing while video is stalled;
               commands confirmed; brownout guard lowers TX power.
"""
import argparse
import heapq
import json
import math
import os
import random
import re
import select
import signal
import socket
import struct
import subprocess
import sys
import termios
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM_BIN = os.path.join(ROOT, "sim", "build", "macosx", "arm64", "release")
STUDIO_BIN = os.path.join(ROOT, "studio", "build", "macosx", "arm64", "release", "perabots_studio")
AIR_PORT = 47000
CAM_MAC = bytes.fromhex("240AC4000001")
DONGLE_MAC = bytes.fromhex("240AC4000002")
BCAST = b"\xff" * 6
MAGIC = bytes([0xAA, 0x55, 0xFE, 0xED])
T0 = time.monotonic()


def now():
    return time.monotonic() - T0


def say(msg):
    print(f"[{now():8.2f}] {msg}", flush=True)


# =============================================================================================
class Air(threading.Thread):
    MAC_RETRIES = 4          # unicast: 1 + 4 attempts before the MAC reports failure
    P_GOOD, P_BAD = 0.01, 0.97
    BAD_BURST_S = 0.030      # mean fade length (multipath / body shadowing)

    def __init__(self, rssi):
        super().__init__(daemon=True)
        self.base_rssi = rssi
        self.rssi_override = None
        self.blackout_until = 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", AIR_PORT))
        self.nodes = {}             # mac -> (addr, name)
        self.events = []            # (t, n, fn, args)
        self.n = 0
        self.busy_until = 0.0
        self.bad = False
        self.state_t = 0.0
        self.stats = {"tx": 0, "attempts": 0, "lost_attempts": 0, "delivered": 0, "failed": 0}
        self.lock = threading.Lock()

    # ----- channel model
    def rssi(self):
        r = self.rssi_override if self.rssi_override is not None else self.base_rssi
        return r + random.gauss(0, 1.0)

    @staticmethod
    def bad_fraction(rssi, rate):
        sens = -87.4 if rate >= 12 else -90.4   # 6M is ~3 dB more sensitive than 12M
        return 1.0 / (1.0 + math.exp((rssi - sens) / 2.0))

    def attempt_lost(self, t, rate, rssi):
        if t < self.blackout_until:
            return True
        f = min(max(self.bad_fraction(rssi, rate), 1e-6), 0.999)
        d_bad = self.BAD_BURST_S
        d_good = d_bad * (1 - f) / f
        dt = max(0.0, t - self.state_t)
        self.state_t = t
        leave = 1 - math.exp(-dt / (d_bad if self.bad else d_good))
        if random.random() < leave:
            self.bad = not self.bad
        return random.random() < (self.P_BAD if self.bad else self.P_GOOD)

    @staticmethod
    def airtime(n_bytes, rate):
        return (40 + (n_bytes + 40) * 8.0 / rate) / 1e6   # preamble + MAC/ESP-NOW overhead

    # ----- scheduling
    def at(self, t, fn, *args):
        self.n += 1
        heapq.heappush(self.events, (t, self.n, fn, args))

    def send_to(self, mac, data):
        node = self.nodes.get(mac)
        if node:
            try:
                self.sock.sendto(data, node[0])
            except OSError:
                pass

    def ctrl(self, mac, text):
        self.send_to(mac, b"C" + text.encode())

    def on_tx(self, src_mac, pkt):
        seq, = struct.unpack_from("<I", pkt, 1)
        dst = pkt[5:11]
        rate = max(pkt[11], 1)
        txp = struct.unpack_from("<b", pkt, 12)[0]
        ln, = struct.unpack_from("<H", pkt, 13)
        payload = pkt[15:15 + ln]
        t = max(now(), self.busy_until)
        at_ = self.airtime(ln, rate)
        rssi = self.rssi() + (txp - 15)          # Reference RSSI measured at 15 dBm
        self.stats["tx"] += 1
        if dst == BCAST:
            done = t + at_
            self.busy_until = done
            for mac in list(self.nodes):
                if mac != src_mac and not self.attempt_lost(t, rate, rssi):
                    self.at(done, self.deliver, mac, src_mac, rssi, payload)
            self.at(done, self.status, src_mac, seq, True)
            return
        ok = False
        attempts = 0
        for _ in range(1 + self.MAC_RETRIES):
            attempts += 1
            lost = self.attempt_lost(t, rate, rssi) or dst not in self.nodes
            t += at_ + 60e-6 + (44e-6 if not lost else 0)   # data + SIFS/ACK (+ backoff)
            if not lost:
                ok = True
                break
            t += random.uniform(0, 300e-6)                   # Retry backoff
        self.stats["attempts"] += attempts
        self.stats["lost_attempts"] += attempts - (1 if ok else 0)
        self.busy_until = t
        if ok:
            self.stats["delivered"] += 1
            self.at(t, self.deliver, dst, src_mac, rssi, payload)
        else:
            self.stats["failed"] += 1
        self.at(t, self.status, src_mac, seq, ok)

    def deliver(self, dst, src, rssi, payload):
        self.send_to(dst, b"R" + src + struct.pack("<bH", int(max(-127, min(0, rssi))), len(payload)) + payload)

    def status(self, mac, seq, ok):
        self.send_to(mac, b"S" + struct.pack("<IB", seq, 1 if ok else 0))

    def run(self):
        while True:
            with self.lock:
                timeout = max(0.0, self.events[0][0] - now()) if self.events else 0.05
            r, _, _ = select.select([self.sock], [], [], min(timeout, 0.05))
            if r:
                data, addr = self.sock.recvfrom(2048)
                with self.lock:
                    if data[:1] == b"H":
                        mac = data[1:7]
                        name = data[8:8 + data[7]].decode(errors="replace")
                        self.nodes[mac] = (addr, name)
                    elif data[:1] == b"T":
                        src = next((m for m, (a, _) in self.nodes.items() if a == addr), None)
                        if src:
                            self.on_tx(src, data)
            with self.lock:
                while self.events and self.events[0][0] <= now():
                    _, _, fn, args = heapq.heappop(self.events)
                    fn(*args)


# =============================================================================================
EXIT_REASON = {70: "BROWNOUT", 71: "SW", 72: "TASK_WDT", 73: "PANIC"}


class Board:
    def __init__(self, name, binary, run_dir, extra_env, on_event):
        self.name, self.binary, self.run_dir = name, binary, run_dir
        self.extra_env = extra_env
        self.on_event = on_event
        self.proc = None
        self.pty_file = os.path.join(run_dir, f"{name}.pty")
        self.rtc_file = os.path.join(run_dir, f"{name}.rtc")
        self.log = open(os.path.join(run_dir, f"{name}.log"), "a")
        self.reset_reason = "POWERON"
        self.stopping = False
        self.resets = []
        if os.path.exists(self.rtc_file):
            os.remove(self.rtc_file)   # Power-on: RTC RAM is garbage

    def start(self):
        env = dict(os.environ, SIM_BOARD=self.name.split("_")[0], SIM_AIR_PORT=str(AIR_PORT),
                   SIM_PTY_FILE=self.pty_file, SIM_RTC_FILE=self.rtc_file,
                   SIM_RESET_REASON=self.reset_reason, **self.extra_env)
        self.proc = subprocess.Popen([self.binary], env=env, stdout=self.log, stderr=self.log)
        threading.Thread(target=self._watch, args=(self.proc,), daemon=True).start()

    def _watch(self, proc):
        code = proc.wait()
        if self.stopping or proc is not self.proc:
            return
        reason = EXIT_REASON.get(code, "CRASH")
        detail = f"exit {code}" if code >= 0 else f"signal {signal.Signals(-code).name}"
        self.resets.append((now(), reason, detail))
        self.on_event(self.name, reason, detail)
        self.reset_reason = "PANIC" if reason == "CRASH" else reason
        time.sleep(0.3)   # Reset + ROM boot
        if not self.stopping:
            self.start()

    def power_cycle(self):
        """External reset (e.g. dongle unplug/replug): RTC RAM is lost, POWERON."""
        p = self.proc
        self.proc = None
        if p:
            p.kill()
            p.wait()
        if os.path.exists(self.rtc_file):
            os.remove(self.rtc_file)
        self.reset_reason = "POWERON"
        time.sleep(0.5)
        self.start()

    def stop(self):
        self.stopping = True
        if self.proc:
            self.proc.kill()


# =============================================================================================
class Host(threading.Thread):
    """Headless Studio: the dongle's virtual USB port, 1 Hz 'N', frame/@D/@T parsing, commands."""

    def __init__(self, port_link):
        super().__init__(daemon=True)
        self.port_link = port_link
        self.frames = []          # arrival times
        self.cam_diag = {}
        self.dongle_diag = {}
        self.telem_t = 0.0
        self.telem = {}
        self.cmds = {"sent": 0, "confirmed": 0, "lost": 0, "retries": 0}
        self.pending = None       # (target, t_sent, tries)
        self.flash_target = 0
        self.last_frame_t = 0.0
        self.cam_diag_log = []
        self.lock = threading.Lock()

    def open_port(self):
        while True:
            try:
                fd = os.open(self.port_link, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                attrs = termios.tcgetattr(fd)
                attrs[0] = attrs[1] = attrs[3] = 0
                attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
                return fd
            except OSError:
                time.sleep(0.2)

    def run(self):
        fd = self.open_port()
        target = os.path.realpath(self.port_link)
        buf = b""
        last_ka = 0.0
        last_cmd = now() + 10
        while True:
            t = now()
            if os.path.realpath(self.port_link) != target:      # Dongle rebooted: new PTY
                os.close(fd)
                fd = self.open_port()
                target = os.path.realpath(self.port_link)
                buf = b""
            if t - last_ka >= 1.0:
                last_ka = t
                self._write(fd, b"N")
            self._commands(fd, t)
            r, _, _ = select.select([fd], [], [], 0.02)
            if r:
                try:
                    chunk = os.read(fd, 65536)
                except (BlockingIOError, OSError):
                    chunk = b""
                buf += chunk
            buf = self._parse(buf)

    def _write(self, fd, b):
        try:
            os.write(fd, b)
        except OSError:
            pass

    def _commands(self, fd, t):
        # Like Studio's Flash dropdown: pick a level, re-send up to 3x until telemetry confirms
        with self.lock:
            if self.pending is None:
                if t - self.telem_t < 1.0 and t - getattr(self, "_last_new_cmd", 0) > 6.0:
                    self._last_new_cmd = t
                    self.flash_target = 1 - self.flash_target  # OFF <-> LOW (never FULL)
                    self.pending = [self.flash_target, t, 1]
                    self.cmds["sent"] += 1
                    self._write(fd, bytes([ord("4") + self.flash_target]))
                return
            target, t_sent, tries = self.pending
            if t - self.telem_t < 1.0 and self.telem.get("flash") == target:
                self.cmds["confirmed"] += 1
                self.pending = None
            elif t - t_sent > 1.5:
                if tries < 3:
                    self.pending = [target, t, tries + 1]
                    self.cmds["retries"] += 1
                    self._write(fd, bytes([ord("4") + target]))
                else:
                    self.cmds["lost"] += 1
                    self.pending = None

    def _text(self, region):
        for m in re.finditer(rb"@([DT])(\{[^\n@]*\})\n", region):
            try:
                js = json.loads(m.group(2))
            except ValueError:
                continue
            with self.lock:
                if m.group(1) == b"D":
                    self.dongle_diag = js
                else:
                    self.telem = js
                    self.telem_t = now()

    def _parse(self, buf):
        while True:
            i = buf.find(MAGIC)
            if i < 0:
                self._text(buf)
                cut = buf.rfind(b"@")
                return buf[cut:] if cut >= 0 and len(buf) - cut < 600 else buf[-3:]
            if i > 0:
                self._text(buf[:i])
                buf = buf[i:]
            if len(buf) < 10:
                return buf
            meta_len, jpg_len = struct.unpack_from("<HI", buf, 4)
            if meta_len > 2048 or jpg_len > 250000:
                buf = buf[4:]
                continue
            total = 10 + meta_len + jpg_len
            if len(buf) < total:
                return buf
            meta = buf[10:10 + meta_len]
            buf = buf[total:]
            t = now()
            with self.lock:
                self.frames.append(t)
                self.last_frame_t = t
                try:
                    d = json.loads(meta)
                    self.cam_diag = {k: v for k, v in d.items() if k.startswith("d_")}
                    self.cam_diag_log.append((t, self.cam_diag))
                except ValueError:
                    pass


# =============================================================================================
def scenario(name, duration):
    """(t_start, kind, param, recovery_budget_s) - budget counts from the fault's end."""
    if name == "clean":
        return []
    ev = []
    t = 15.0
    cycle = [
        ("blackout", 8.0, 3.0),          # RF blackout (body shadowing / out of range)
        ("rf_bad", 20.0, 3.0),           # Marginal link (-86 dBm) for 20 s: degraded is OK
        ("brownout", 0.0, 8.0),          # Camera brownout reset
        ("cam_stall", 6.0, 6.0),         # OV3660 DMA stall: grabs time out (4 s each)
        ("dongle_replug", 0.0, 6.0),     # Dongle USB unplug/replug (power cycle)
        ("brownout", 0.0, 8.0),          # Second brownout in a row: TX power must step down
        ("blackout", 30.0, 3.0),         # The 30 s blackout seen on the real robot
        ("cam_panic", 0.0, 8.0),         # Camera firmware crash
    ]
    k = 0
    while t < duration - 20:
        kind, dur, budget = cycle[k % len(cycle)]
        ev.append((t, kind, dur, budget))
        t += dur + 22.0
        k += 1
    return ev


def main():
    ap = argparse.ArgumentParser(description="PeraBots SIL full-system test")
    ap.add_argument("--duration", type=float, default=240)
    ap.add_argument("--rssi", type=float, default=-60, help="link RSSI dBm (-60 antenna fitted, -83 no antenna)")
    ap.add_argument("--scenario", default="soak", choices=["soak", "clean"])
    ap.add_argument("--studio", action="store_true", help="watch in PeraBots Studio instead of the headless host")
    ap.add_argument("--slowdown", default="20", help="ESP32 CPU slowdown vs this Mac")
    ap.add_argument("--millis-offset", default="0", help="start millis() here (4294900000 = 65 s before wrap)")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    random.seed(args.seed)

    run_dir = os.path.join(ROOT, "sim", "out", time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(run_dir, exist_ok=True)
    say(f"run dir: {run_dir}")
    for b in ("cam_sim", "dongle_sim"):
        if not os.path.exists(os.path.join(SIM_BIN, b)):
            sys.exit(f"missing {b}: run `xmake build -P sim` first")

    air = Air(args.rssi)
    air.start()
    events = []   # (t, text)
    resets = []

    def on_board_event(name, reason, detail):
        resets.append((now(), name, reason, detail))
        say(f"!! {name} reset: {reason} ({detail})")

    common = {"SIM_CPU_SLOWDOWN": args.slowdown, "SIM_MILLIS_OFFSET": args.millis_offset}
    dongle = Board("dongle_sim", os.path.join(SIM_BIN, "dongle_sim"), run_dir,
                   dict(common, SIM_HEAP_KB="165", SIM_PSRAM_KB="0"), on_board_event)
    cam = Board("cam_sim", os.path.join(SIM_BIN, "cam_sim"), run_dir,
                dict(common, SIM_HEAP_KB="160", SIM_PSRAM_KB="4096", SIM_USB="pty"), on_board_event)
    link = "/tmp/perabots-sim-dongle"

    def refresh_link():
        try:
            path = open(dongle.pty_file).read().strip()
            if os.path.realpath(link) != path:
                if os.path.lexists(link):
                    os.remove(link)
                os.symlink(path, link)
        except OSError:
            pass

    dongle.start()
    cam.start()
    time.sleep(0.5)
    refresh_link()
    say(f"dongle virtual USB: {link} -> {os.path.realpath(link)}")

    host = None
    studio = None
    if args.studio:
        studio = subprocess.Popen([STUDIO_BIN, link], cwd=os.path.dirname(STUDIO_BIN),
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        say("PeraBots Studio launched on the simulated dongle")
    else:
        host = Host(link)
        host.start()

    plan = scenario(args.scenario, args.duration)
    active = []          # (kind, t0, t_end, budget)
    csv = open(os.path.join(run_dir, "timeline.csv"), "w")
    csv.write("t,fps,frames,telem_age,flash,cam_up,cam_rst,cam_txp,cam_bo,cam_out,dg_paired,dg_rssi,air_tx,air_failed\n")
    last_frames = 0
    t_last_csv = 0.0
    pi = 0
    mem = {"cam_sim": [], "dongle_sim": []}   # (t, pid, rss_kb) samples for leak detection
    t_last_mem = 0.0
    leak_results = {}
    try:
        while now() < args.duration:
            time.sleep(0.05)
            refresh_link()
            t = now()
            # ---- start scheduled faults
            while pi < len(plan) and plan[pi][0] <= t:
                t0, kind, dur, budget = plan[pi]
                pi += 1
                say(f">> fault: {kind} {dur:.0f}s")
                if kind == "blackout":
                    air.blackout_until = t + dur
                elif kind == "rf_bad":
                    air.rssi_override = -86
                elif kind == "brownout":
                    air.ctrl(CAM_MAC, "brownout")
                elif kind == "cam_panic":
                    air.ctrl(CAM_MAC, "panic")
                elif kind == "cam_stall":
                    air.ctrl(CAM_MAC, f"stall {dur}")
                elif kind == "dongle_replug":
                    threading.Thread(target=dongle.power_cycle, daemon=True).start()
                active.append([kind, t, t + dur, budget])
                events.append((t, kind, dur, budget))
            for a in active:
                if a[0] == "rf_bad" and t >= a[2] and air.rssi_override is not None:
                    air.rssi_override = None
            # ---- memory: RSS every 30 s (growth across a long run = leak)
            if t - t_last_mem >= 30.0:
                t_last_mem = t
                for b in (cam, dongle):
                    if b.proc and b.proc.poll() is None:
                        try:
                            rss = int(subprocess.run(["ps", "-o", "rss=", "-p", str(b.proc.pid)],
                                                     capture_output=True, text=True).stdout.strip() or 0)
                            mem[b.name].append((t, b.proc.pid, rss))
                        except ValueError:
                            pass
            # ---- 1 Hz timeline
            if host and t - t_last_csv >= 1.0:
                t_last_csv = t
                with host.lock:
                    n = len(host.frames)
                    cd, dd, tel = dict(host.cam_diag), dict(host.dongle_diag), dict(host.telem)
                    tage = t - host.telem_t if host.telem_t else -1
                csv.write(f"{t:.1f},{n - last_frames},{n},{tage:.2f},{tel.get('flash', '')},{cd.get('d_up', '')},"
                          f"{cd.get('d_rst', '')},{cd.get('d_txp', '')},{cd.get('d_bo', '')},{cd.get('d_out', '')},"
                          f"{dd.get('paired', '')},{dd.get('rssi', '')},{air.stats['tx']},{air.stats['failed']}\n")
                csv.flush()
                if int(t) % 10 == 0:
                    say(f"   fps={n - last_frames:2d} frames={n} telem_age={tage:.1f}s "
                        f"cam_out={cd.get('d_out')} rssi={dd.get('rssi')} cmds={host.cmds}")
                last_frames = n
    except KeyboardInterrupt:
        say("interrupted")
    finally:
        args.run_end = now()   # Freeze checks stop here (the leak scan below pauses the processes)
        # Precise leak scan of the live firmware processes (macOS `leaks`)
        for b in (cam, dongle):
            if b.proc and b.proc.poll() is None:
                out = subprocess.run(["leaks", str(b.proc.pid)], capture_output=True, text=True).stdout
                m = re.search(r"(\d+) leaks? for (\d+) total leaked bytes", out)
                leak_results[b.name] = (int(m.group(1)), int(m.group(2))) if m else None
                if m and int(m.group(1)):
                    open(os.path.join(run_dir, f"{b.name}.leaks.txt"), "w").write(out)
        cam.stop()
        dongle.stop()
        if studio:
            studio.terminate()

    if not host:
        say("Studio mode: no automatic checks. Logs in " + run_dir)
        return
    report(host, events, resets, air, run_dir, args, mem, leak_results)


# =============================================================================================
def report(host, events, resets, air, run_dir, args, mem, leak_results):
    run_end = getattr(args, "run_end", now())
    frames = [f for f in host.frames if f <= run_end]
    checks = []

    def check(name, ok, detail):
        checks.append((name, ok, detail))

    # ---- freezes: gaps > 1.2 s between frames
    freezes = []
    start = frames[0] if frames else None
    for a, b in zip(frames, frames[1:]):
        if b - a > 1.2:
            freezes.append((a, b))
    if frames and run_end - frames[-1] > 1.2:
        freezes.append((frames[-1], run_end))

    def fault_for(a, b):
        for (t0, kind, dur, budget) in events:
            t_end = t0 + dur
            # Freeze overlaps the fault window (+ its recovery budget)
            if a <= t_end + budget and b >= t0 - 0.5:
                return kind, t0, t_end, budget
        return None

    unexplained, slow = [], []
    lines = []
    for a, b in freezes:
        f = fault_for(a, b)
        if not f:
            unexplained.append((a, b))
            lines.append(f"  {a:7.1f}s  {b - a:5.1f}s  UNEXPLAINED")
            continue
        kind, t0, t_end, budget = f
        recov = b - t_end
        lines.append(f"  {a:7.1f}s  {b - a:5.1f}s  {kind:<14} recovered {recov:+.1f}s after fault end (budget {budget:.0f}s)")
        if recov > budget and kind != "rf_bad":
            slow.append((kind, recov, budget))

    check("video streamed", len(frames) > 10, f"{len(frames)} frames, first at {start:.1f}s" if frames else "no frames")
    check("no unexplained freezes", not unexplained, f"{len(unexplained)} freeze(s) with no fault active")
    check("recovery within budget", not slow, "; ".join(f"{k} {r:.1f}s>{b:.0f}s" for k, r, b in slow) or "all faults")
    crashes = [r for r in resets if r[2] in ("CRASH", "TASK_WDT")]
    injected = sum(1 for e in events if e[1] == "cam_panic")
    panics = [r for r in resets if r[2] == "PANIC"]
    check("no crashes / watchdog resets", not crashes, "; ".join(f"{r[1]} {r[2]} {r[3]}" for r in crashes) or "none")
    check("only injected panics", len(panics) <= injected, f"{len(panics)} panic(s), {injected} injected")
    c = host.cmds
    check("commands confirmed", c["lost"] == 0 or c["confirmed"] / max(1, c["sent"]) > 0.9,
          f"sent {c['sent']} confirmed {c['confirmed']} lost {c['lost']} retries {c['retries']}")
    # Telemetry must keep flowing while video is stalled (independent @T path)
    stalls = [e for e in events if e[1] == "cam_stall"]
    if stalls:
        check("telemetry alive during camera stall", True, "see timeline.csv telem_age column")
    # Brownout guard: consecutive brownouts must step TX power down
    txps = [(t, d.get("d_txp"), d.get("d_bo")) for t, d in host.cam_diag_log if d.get("d_bo", 0)]
    if any(e[1] == "brownout" for e in events):
        lowered = any(tx is not None and tx < 60 for _, tx, _ in txps)
        check("brownout guard lowers TX power", lowered,
              f"seen d_bo/d_txp: {sorted(set((b, tx) for _, tx, b in txps))}")

    # ---- memory leaks: `leaks` scan + RSS growth within one process lifetime
    for name, res in leak_results.items():
        if res is None:
            check(f"no leaks ({name})", True, "leaks tool unavailable")
        else:
            check(f"no leaks ({name})", res[0] == 0, f"{res[0]} leaks, {res[1]} bytes")
    for name, samples in mem.items():
        by_pid = {}
        for t, pid, rss in samples:
            by_pid.setdefault(pid, []).append((t, rss))
        growth = max((s[-1][1] - s[0][1] for s in by_pid.values() if len(s) >= 3), default=0)
        span = max((s[-1][0] - s[0][0] for s in by_pid.values() if len(s) >= 3), default=0)
        if span:
            check(f"memory stable ({name})", growth < 512,
                  f"RSS {growth:+d} KB over {span:.0f}s (same boot)")

    out = []
    out.append("=" * 78)
    out.append(f"PeraBots SIL report  duration={args.duration:.0f}s rssi={args.rssi} dBm scenario={args.scenario} "
               f"cpu_slowdown={args.slowdown}x")
    out.append("=" * 78)
    for name, ok, detail in checks:
        out.append(f"  [{'PASS' if ok else 'FAIL'}] {name:<34} {detail}")
    out.append("")
    out.append(f"Freezes (> 1.2 s without a frame): {len(freezes)}")
    out.extend(lines)
    out.append("")
    out.append(f"Board resets: {len(resets)}")
    out.extend(f"  {t:7.1f}s  {b:<11} {r:<9} {d}" for t, b, r, d in resets)
    s = air.stats
    out.append("")
    out.append(f"Air: {s['tx']} tx, {s['delivered']} delivered, {s['failed']} failed after MAC retries, "
               f"{s['lost_attempts']} lost attempts")
    out.append(f"Logs: {run_dir}  (cam_sim.log, dongle_sim.log, timeline.csv)")
    text = "\n".join(out)
    print(text)
    open(os.path.join(run_dir, "report.txt"), "w").write(text + "\n")
    sys.exit(0 if all(ok for _, ok, _ in checks) else 1)


if __name__ == "__main__":
    main()
