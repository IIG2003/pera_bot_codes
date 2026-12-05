#!/usr/bin/env python3
"""
PeraBots ESP32-CAM USB Live Viewer & Maturity Color Debugger
- Connects directly over USB Serial at 460800 baud (zero Wi-Fi disconnect!)
- Pure Python stdlib (no pyserial or Flask needed)
- Serves a live browser dashboard at http://127.0.0.1:8895/
"""

import argparse
import fcntl
import glob
import http.server
import json
import os
import select
import socketserver
import struct
import termios
import threading
import time
import webbrowser

MAGIC = b"\xAA\x55\xFE\xED"
IOSSIOSPEED = 0x80045402  # macOS ioctl to set arbitrary baud rate (460800)

state_lock = threading.Lock()
latest_jpg = b""
latest_meta = {"stage": "WAITING", "msg": "Connecting to ESP32-CAM over USB..."}
frame_count = 0
fps_val = 0.0
cmd_queue = []

HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>PeraBots ESP32-CAM USB Live Debugger</title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0; background: #0b1120; color: #e2e8f0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif; }
  .wrap { max-width: 1080px; margin: 0 auto; padding: 18px; display: grid; grid-template-columns: 1.35fr 1fr; gap: 18px; }
  @media (max-width: 820px) { .wrap { grid-template-columns: 1fr; } }
  .card { background: #111827; border: 1px solid #1e293b; border-radius: 12px; padding: 16px; }
  h2 { margin: 0 0 6px; font-size: 18px; color: #f8fafc; }
  .sub { font-size: 12px; color: #94a3b8; margin-bottom: 12px; }
  .stage-wrap { position: relative; width: 100%; aspect-ratio: 4/3; background: #020617; border-radius: 8px; overflow: hidden; border: 1px solid #334155; }
  #cam { width: 100%; height: 100%; object-fit: contain; display: block; }
  .roi { position: absolute; left: 25%; top: 25%; width: 50%; height: 50%; border: 2px dashed #38bdf8; box-shadow: 0 0 0 9999px rgba(0,0,0,0.22); pointer-events: none; }
  .roi span { position: absolute; top: -20px; left: 0; font-size: 11px; background: #0284c7; color: #fff; padding: 1px 6px; border-radius: 4px; }
  .badge { display: inline-block; padding: 8px 14px; border-radius: 8px; font-weight: 700; font-size: 15px; letter-spacing: 0.4px; margin-bottom: 12px; width: 100%; text-align: center; }
  .st-red    { background: #991b1b; color: #fecaca; border: 1px solid #ef4444; }
  .st-yellow { background: #854d0e; color: #fef08a; border: 1px solid #eab308; }
  .st-green  { background: #166534; color: #bbf7d0; border: 1px solid #22c55e; }
  .st-dark   { background: #312e81; color: #c7d2fe; border: 1px solid #6366f1; }
  .st-none   { background: #1e293b; color: #cbd5e1; border: 1px solid #475569; }
  .bar-row { margin: 8px 0; font-size: 12px; }
  .bar-hdr { display: flex; justify-content: space-between; margin-bottom: 3px; }
  .bar-bg { height: 10px; background: #1e293b; border-radius: 5px; overflow: hidden; }
  .bar-fill { height: 100%; transition: width 0.12s; }
  .btns { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 14px; }
  button { padding: 10px; border: 1px solid #334155; border-radius: 8px; background: #1e293b; color: #f8fafc; font-weight: 600; cursor: pointer; font-size: 13px; }
  button:hover { background: #334155; }
  button.primary { background: #0284c7; border-color: #38bdf8; }
  button.primary:hover { background: #0369a1; }
  button.rec { background: #b91c1c; border-color: #ef4444; }
  button.rec:hover { background: #991b1b; }
  .swatch { width: 22px; height: 22px; border-radius: 5px; border: 1px solid #64748b; display: inline-block; vertical-align: middle; margin-right: 6px; }
  .kv { font-size: 12px; color: #cbd5e1; margin: 6px 0; display: flex; justify-content: space-between; border-bottom: 1px solid #1e293b; padding-bottom: 4px; }
  #log { margin-top: 12px; height: 115px; overflow-y: auto; background: #020617; border: 1px solid #1e293b; border-radius: 8px; padding: 8px; font-family: ui-monospace, Menlo, monospace; font-size: 11px; color: #94a3b8; }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h2>ESP32-CAM Live USB Feed (OV3660)</h2>
    <div class="sub">Single USB Cable (460800 baud) · Mac stays on Wi-Fi · <b id="fps">0.0 FPS</b></div>
    <div class="stage-wrap">
      <img id="cam" src="/stream" alt="Live camera stream"/>
      <div class="roi"><span>Maturity ROI (50%)</span></div>
    </div>
    <div class="btns">
      <button class="primary" onclick="sendCmd('P')">Save Photo to SD (P)</button>
      <button class="rec" onclick="sendCmd('V')">Record Video Clip to SD (V)</button>
      <button onclick="sendCmd('F')">Toggle Flash LED (F)</button>
      <button onclick="location.reload()">Reconnect Stream</button>
    </div>
  </div>

  <div class="card">
    <h2>Maturity Color Analysis</h2>
    <div class="sub" id="statusMsg">Waiting for frames...</div>
    <div id="badge" class="badge st-none">WAITING...</div>

    <div class="kv"><span>ROI Avg Color</span><span><span id="swatch" class="swatch"></span><b id="rgbTxt">-</b></span></div>
    <div class="kv"><span>ROI Avg HSV</span><b id="hsvTxt">-</b></div>
    <div class="kv"><span>SD Card Session</span><b id="sdTxt">-</b></div>

    <div class="bar-row"><div class="bar-hdr"><span>Immature (Green)</span><b id="pgTxt">0%</b></div><div class="bar-bg"><div id="pgBar" class="bar-fill" style="width:0%;background:#22c55e"></div></div></div>
    <div class="bar-row"><div class="bar-hdr"><span>Semi-Mature (Yellow/Orange)</span><b id="pyTxt">0%</b></div><div class="bar-bg"><div id="pyBar" class="bar-fill" style="width:0%;background:#eab308"></div></div></div>
    <div class="bar-row"><div class="bar-hdr"><span>Mature (Ripe Red)</span><b id="prTxt">0%</b></div><div class="bar-bg"><div id="prBar" class="bar-fill" style="width:0%;background:#ef4444"></div></div></div>
    <div class="bar-row"><div class="bar-hdr"><span>Overripe / Dark</span><b id="pdTxt">0%</b></div><div class="bar-bg"><div id="pdBar" class="bar-fill" style="width:0%;background:#6366f1"></div></div></div>

    <div id="log"></div>
  </div>
</div>

<script>
let lastMsg = '';
function sendCmd(c) {
  fetch('/cmd?c=' + encodeURIComponent(c));
}
async function poll() {
  try {
    const r = await fetch('/status');
    const d = await r.json();
    document.getElementById('fps').textContent = (d.fps || 0).toFixed(1) + ' FPS';
    document.getElementById('statusMsg').textContent = d.msg || '';
    const b = document.getElementById('badge');
    const st = d.stage || 'NEUTRAL';
    b.textContent = st.replaceAll('_', ' ');
    b.className = 'badge ' + (
      st.includes('RED') ? 'st-red' :
      st.includes('YELLOW') ? 'st-yellow' :
      st.includes('GREEN') ? 'st-green' :
      st.includes('DARK') ? 'st-dark' : 'st-none'
    );
    if (d.r !== undefined) {
      document.getElementById('swatch').style.background = `rgb(${d.r},${d.g},${d.b})`;
      document.getElementById('rgbTxt').textContent = `RGB(${d.r}, ${d.g}, ${d.b})`;
      document.getElementById('hsvTxt').textContent = `H:${d.hue}°  S:${d.sat}%  V:${d.val}%`;
      document.getElementById('sdTxt').textContent = d.sd ? (d.dir || 'Mounted') : 'Not mounted';
      for (const [k, id] of [['pg','pg'], ['py','py'], ['pr','pr'], ['pd','pd']]) {
        const v = Number(d[k] || 0);
        document.getElementById(id + 'Txt').textContent = v.toFixed(1) + '%';
        document.getElementById(id + 'Bar').style.width = Math.min(100, v) + '%';
      }
      if (d.msg && d.msg !== lastMsg) {
        lastMsg = d.msg;
        const log = document.getElementById('log');
        const line = document.createElement('div');
        line.textContent = `[${(d.ms/1000).toFixed(1)}s] ${d.msg} (${st})`;
        log.prepend(line);
      }
    }
  } catch (e) {}
  setTimeout(poll, 160);
}
poll();
</script>
</body>
</html>
"""


def open_serial(port, baud):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    # Raw 8N1 mode
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    # Set exact 460800 baud on macOS via IOSSIOSPEED
    fcntl.ioctl(fd, IOSSIOSPEED, struct.pack("I", baud))
    # Pulse RTS cleanly with DTR low so ESP32 boots normally
    TIOCMBIS = 0x8004746C
    TIOCMBIC = 0x8004746B
    TIOCM_DTR = 0x002
    TIOCM_RTS = 0x004
    fcntl.ioctl(fd, TIOCMBIC, struct.pack("I", TIOCM_DTR))
    fcntl.ioctl(fd, TIOCMBIS, struct.pack("I", TIOCM_RTS))
    time.sleep(0.08)
    fcntl.ioctl(fd, TIOCMBIC, struct.pack("I", TIOCM_RTS))
    return fd


def serial_reader_loop(port, baud):
    global latest_jpg, latest_meta, frame_count, fps_val
    buf = bytearray()
    t_fps = time.time()
    n_fps = 0

    while True:
        try:
            fd = open_serial(port, baud)
            print(f"[USB] Connected to {port} @ {baud} baud", flush=True)
            buf.clear()
            while True:
                # Flush pending commands from browser UI
                with state_lock:
                    cmds = list(cmd_queue)
                    cmd_queue.clear()
                for c in cmds:
                    os.write(fd, c.encode("ascii"))

                r, _, _ = select.select([fd], [], [], 0.05)
                if r:
                    chunk = os.read(fd, 16384)
                    if not chunk:
                        raise OSError("Serial EOF")
                    buf.extend(chunk)

                # Parse all complete framed packets in buffer
                while True:
                    idx = buf.find(MAGIC)
                    if idx < 0:
                        if len(buf) > 4:
                            del buf[:-4]
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < 10:
                        break
                    meta_len, jpg_len = struct.unpack("<HI", buf[4:10])
                    if meta_len > 2048 or jpg_len > 200000:
                        del buf[:4]
                        continue
                    total = 10 + meta_len + jpg_len
                    if len(buf) < total:
                        break
                    meta_raw = bytes(buf[10 : 10 + meta_len])
                    jpg_raw = bytes(buf[10 + meta_len : total])
                    del buf[:total]

                    try:
                        meta = json.loads(meta_raw.decode("utf-8", errors="replace"))
                    except Exception:
                        meta = {"stage": "PARSE_ERR"}

                    n_fps += 1
                    now = time.time()
                    if now - t_fps >= 1.0:
                        fps_val = n_fps / (now - t_fps)
                        n_fps = 0
                        t_fps = now

                    with state_lock:
                        latest_jpg = jpg_raw
                        latest_meta = meta
                        frame_count += 1
        except Exception as e:
            with state_lock:
                latest_meta = {"stage": "DISCONNECTED", "msg": f"Waiting for {port}: {e}"}
            time.sleep(1.0)


class ThreadedServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/" or self.path.startswith("/?"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(HTML.encode("utf-8"))
        elif self.path.startswith("/status"):
            with state_lock:
                out = dict(latest_meta)
                out["fps"] = round(fps_val, 1)
                out["frames"] = frame_count
            body = json.dumps(out).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/cmd?c="):
            c = self.path.split("c=", 1)[1][:1]
            with state_lock:
                cmd_queue.append(c)
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"OK")
        elif self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last_n = -1
            try:
                while True:
                    with state_lock:
                        n = frame_count
                        jpg = latest_jpg
                    if n != last_n and jpg:
                        last_n = n
                        hdr = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(hdr + jpg + b"\r\n")
                        self.wfile.flush()
                    else:
                        time.sleep(0.02)
            except Exception:
                pass
        else:
            self.send_error(404)

    def log_message(self, fmt, *args):
        pass


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/cu.usbserial-110")
    p.add_argument("--baud", type=int, default=460800)
    p.add_argument("--http-port", type=int, default=8895)
    p.add_argument("--no-open", action="store_true")
    args = p.parse_args()

    port = args.port
    if not os.path.exists(port):
        found = glob.glob("/dev/cu.usbserial-*")
        if found:
            port = found[0]

    th = threading.Thread(target=serial_reader_loop, args=(port, args.baud), daemon=True)
    th.start()

    srv = ThreadedServer(("127.0.0.1", args.http_port), Handler)
    url = f"http://127.0.0.1:{args.http_port}/"
    print(f"ESP32-CAM USB Live Debugger running at {url}", flush=True)
    if not args.no_open:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
