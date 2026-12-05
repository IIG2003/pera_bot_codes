"""PeraBots 2026 - Interactive Three.js 3D CAD Viewer (RackLift5 Style).

Ultra-compact 3-Layer Pressed PCB (76 x 78 mm, 3 x 0.6 mm = 1.8 mm total):
  - TOP SIDE:    DevEBox STM32H743VIT6 + MPU-6050 IMU + Sensor headers
  - LAYER 1:     Top Signal Copper (F.Cu) - outer pins (cyan)
  - LAYER 2:     Inner Power/GND Plane (5V / 3.3V / GND zones)
  - LAYER 3:     Bottom Signal Copper (B.Cu) - inner pins (amber)
  - BOTTOM SIDE: TB6612FNG Motor Driver + 2x MP1584 5V Bucks + ESP32-CAM

Usage:
  python3 view_pcb_3d.py [--port 8890] [--no-open]
"""

import argparse
import http.server
import socketserver
import threading
import webbrowser

HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>PeraBots 2026 — Compact 3-Layer Double-Sided PCB</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:#0b1120;color:#e2e8f0;font:13px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;overflow:hidden}
  #wrap{position:fixed;inset:0}
  #hud{position:fixed;top:14px;left:14px;width:302px;background:rgba(15,23,42,.9);backdrop-filter:blur(12px);
       border:1px solid #334155;border-radius:10px;padding:12px 14px;z-index:10;box-shadow:0 12px 32px rgba(0,0,0,.45)}
  h2{font-size:13.5px;font-weight:700;color:#f8fafc;margin-bottom:3px}
  .sub{font-size:11px;color:#94a3b8;margin-bottom:10px}
  .row{display:flex;align-items:center;justify-content:space-between;padding:4.5px 0;border-top:1px solid #1e293b}
  .row label{display:flex;align-items:center;gap:7px;font-size:12px;color:#cbd5e1}
  .dot{width:9px;height:9px;border-radius:2px;display:inline-block;flex-shrink:0}
  .row button{font-size:11px;padding:2px 8px;border-radius:5px;border:1px solid #334155;background:#1e293b;color:#94a3b8;cursor:pointer}
  .row button.on{background:#0284c7;border-color:#38bdf8;color:#fff}
  .slider-row{padding:8px 0 6px;border-top:1px solid #1e293b}
  .slider-row span{display:flex;justify-content:space-between;font-size:11.5px;color:#cbd5e1;margin-bottom:4px}
  .slider-row input{width:100%;accent-color:#38bdf8;cursor:pointer}
  .presets{display:grid;grid-template-columns:1fr 1fr;gap:6px;padding-top:8px;border-top:1px solid #1e293b}
  .presets button{font-size:11.5px;padding:5px 8px;border-radius:6px;border:1px solid #334155;background:#1e293b;color:#e2e8f0;cursor:pointer}
  .presets button:hover{border-color:#38bdf8;background:#0f172a}
  .presets button.accent{background:#0369a1;border-color:#38bdf8;color:#fff;grid-column:span 2;font-weight:600}
  #tip{position:fixed;bottom:14px;left:14px;background:rgba(15,23,42,.82);border:1px solid #334155;border-radius:8px;
       padding:7px 11px;font-size:11px;color:#94a3b8;z-index:10}
</style>
<script type="importmap">
{
  "imports": {
    "three": "https://unpkg.com/three@0.160.0/build/three.module.js",
    "three/addons/": "https://unpkg.com/three@0.160.0/examples/jsm/"
  }
}
</script>
</head>
<body>
<div id="wrap"></div>
<div id="hud">
  <h2>Compact 3-Layer Double-Sided PCB</h2>
  <div class="sub">76 × 78 mm · 3 × 0.6 mm pressed (1.8 mm) · Back-mounted modules</div>

  <div class="row"><label><span class="dot" style="background:#334155"></span>Top: STM32H743 + MPU-6050</label><button class="on" data-k="topBoards">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#38bdf8"></span>Layer 1: Top Signals (F.Cu)</label><button class="on" data-k="layer1">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#ef4444"></span>Layer 2: Power &amp; GND Plane</label><button class="on" data-k="layer2">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#f59e0b"></span>Layer 3: Bot Signals (B.Cu)</label><button class="on" data-k="layer3">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#dc2626"></span>Back: TB6612 + 2× 5V Bucks</label><button class="on" data-k="botPower">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#10b981"></span>Back: ESP32-CAM Module</label><button class="on" data-k="botCam">Shown</button></div>

  <div class="slider-row">
    <span>Exploded Spread <b id="expVal">45%</b></span>
    <input id="expSlider" type="range" min="0" max="100" value="45"/>
  </div>

  <div class="presets">
    <button id="btnTogglePress" class="accent">Press Flush Together (1.8mm)</button>
    <button id="vIso">3D Top Iso</button>
    <button id="vBotIso">3D Bottom Iso</button>
    <button id="vCross">Edge Cross-Section</button>
    <button id="vBot">Bottom Straight</button>
  </div>
</div>
<div id="tip">Left-drag: Orbit · Scroll: Zoom · Right-drag: Pan · Flip underneath to see Back-mounted TB6612, Bucks &amp; ESP32-CAM</div>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b1120);

const camera = new THREE.PerspectiveCamera(40, window.innerWidth / window.innerHeight, 0.5, 2000);
camera.position.set(82, 58, 96);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
document.getElementById('wrap').appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.target.set(0, 0, 0);

// Studio Lighting (top + bottom so underside modules look crisp)
scene.add(new THREE.AmbientLight(0xdbeafe, 0.72));
const key = new THREE.DirectionalLight(0xffffff, 1.3);
key.position.set(80, 130, 90);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
scene.add(key);

const fill = new THREE.DirectionalLight(0x93c5fd, 0.55);
fill.position.set(-90, 50, -80);
scene.add(fill);

const under = new THREE.DirectionalLight(0xfef3c7, 0.95);
under.position.set(-40, -120, 60);
scene.add(under);

const grid = new THREE.GridHelper(200, 20, 0x334155, 0x1e293b);
grid.position.y = -46;
scene.add(grid);

// Materials
const matBlackPCB = new THREE.MeshStandardMaterial({ color: 0x14161a, roughness: 0.45, metalness: 0.15 });
const matL1       = new THREE.MeshStandardMaterial({ color: 0x0c4a6e, roughness: 0.42, metalness: 0.08 });
const matL2       = new THREE.MeshStandardMaterial({ color: 0x7f1d1d, roughness: 0.35, metalness: 0.35 });
const matL3       = new THREE.MeshStandardMaterial({ color: 0x14532d, roughness: 0.42, metalness: 0.08 });
const matPlastic  = new THREE.MeshStandardMaterial({ color: 0x1e2026, roughness: 0.65, metalness: 0.05 });
const matGold     = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.22, metalness: 0.92 });
const matSolder   = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.18, metalness: 0.92 });
const matIC       = new THREE.MeshStandardMaterial({ color: 0x27272a, roughness: 0.5,  metalness: 0.2 });
const matShield   = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.28, metalness: 0.85 });
const matCyanCu   = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.22, metalness: 0.72 });
const matAmberCu  = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.22, metalness: 0.72 });
const matPowerCu  = new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.28, metalness: 0.75 });
const matGndCu    = new THREE.MeshStandardMaterial({ color: 0x22c55e, roughness: 0.28, metalness: 0.75 });
const matBlueMod  = new THREE.MeshStandardMaterial({ color: 0x2563eb, roughness: 0.4,  metalness: 0.12 });
const matRedMod   = new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.4,  metalness: 0.12 });
const matGreenMod = new THREE.MeshStandardMaterial({ color: 0x16a34a, roughness: 0.4,  metalness: 0.12 });
const matHole     = new THREE.MeshStandardMaterial({ color: 0x090d16, roughness: 0.9 });
const matFlash    = new THREE.MeshStandardMaterial({ color: 0xfef08a, emissive: 0xca8a04, emissiveIntensity: 0.45 });

const groups = {
  topBoards: new THREE.Group(),
  layer1:    new THREE.Group(),
  layer2:    new THREE.Group(),
  layer3:    new THREE.Group(),
  botPower:  new THREE.Group(),
  botCam:    new THREE.Group(),
};
Object.values(groups).forEach(g => scene.add(g));

function box(w, h, d, mat, x, y, z, parent) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat);
  m.position.set(x, y, z);
  m.castShadow = true;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}
function cyl(rt, rb, h, seg, mat, x, y, z, parent) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(rt, rb, h, seg), mat);
  m.position.set(x, y, z);
  m.castShadow = true;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}

// Compact Carrier PCB: 76 x 78 mm, 3 x 0.6 mm layers = 1.8 mm pressed!
const BW = 76, BD = 78, T = 0.6;
const STM_X = -10.0;
const J2_X  = STM_X - 17.65;
const J3_X  = STM_X + 17.65;
const PITCH = 2.54;

// ========== TOP SIDE: DevEBox STM32H743 + MPU-6050 IMU ==========
box(40.89, 1.6, 68.59, matBlackPCB, STM_X, 9.5, 0, groups.topBoards);
const ic = box(14, 1.6, 14, matIC, STM_X, 11.1, 0, groups.topBoards);
ic.rotation.y = Math.PI / 4;
box(7.5, 2.8, 5.5, matShield, STM_X, 11.7, -31.8, groups.topBoards);
box(14.5, 1.8, 15.0, matShield, STM_X, 11.2, 23.0, groups.topBoards);
box(2.0, 0.8, 1.2, new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0284c7, emissiveIntensity: 0.9 }), STM_X + 9, 10.7, 26, groups.topBoards);
// Female 2x22 headers under STM32
box(5.08, 8.2, 22 * PITCH + 0.6, matPlastic, J2_X, 4.6, 0, groups.topBoards);
box(5.08, 8.2, 22 * PITCH + 0.6, matPlastic, J3_X, 4.6, 0, groups.topBoards);
// MPU-6050 IMU on top-right next to STM32
box(15.5, 1.6, 20.5, matBlueMod, 23.5, 3.2, -16, groups.topBoards);
box(4.0, 0.9, 4.0, matIC, 23.5, 4.4, -16, groups.topBoards);
// Sensor headers on top-right edge (VL53L0X + IR array)
box(2.54, 6.0, 34, matPlastic, 33.5, 3.0, 14, groups.topBoards);

// ========== LAYER 1: TOP SIGNALS (0.6 mm, F.Cu) ==========
box(BW, T, BD, matL1, 0, 0, 0, groups.layer1);
const padGeo = new THREE.CylinderGeometry(0.95, 0.95, 0.14, 14);
const l1Pads = new THREE.InstancedMesh(padGeo, matCyanCu, 44);
const dummy = new THREE.Object3D();
let idx = 0;
for (let r = 0; r < 22; r++) {
  const z = (r - 10.5) * PITCH;
  const xL = J2_X - 1.27, xR = J3_X + 1.27;
  dummy.position.set(xL, T * 0.5 + 0.06, z); dummy.updateMatrix(); l1Pads.setMatrixAt(idx++, dummy.matrix);
  dummy.position.set(xR, T * 0.5 + 0.06, z); dummy.updateMatrix(); l1Pads.setMatrixAt(idx++, dummy.matrix);
  if (r % 2 === 0) {
    box(8.5, 0.1, 0.6, matCyanCu, xL - 4.25, T * 0.5 + 0.06, z, groups.layer1);
    box(16.0, 0.1, 0.6, matCyanCu, xR + 8.0, T * 0.5 + 0.06, z, groups.layer1);
  }
}
groups.layer1.add(l1Pads);

// ========== LAYER 2: MIDDLE POWER & GND PLANE (0.6 mm) ==========
box(BW, T, BD, matL2, 0, 0, 0, groups.layer2);
// Split copper planes on top of Layer 2: 5V Power Plane (red) + Solid GND Plane (green)
box(32, 0.08, 68, matPowerCu, -18, T * 0.5 + 0.05, 0, groups.layer2);
box(32, 0.08, 68, matGndCu,    18, T * 0.5 + 0.05, 0, groups.layer2);

// ========== LAYER 3: BOTTOM SIGNALS (0.6 mm, B.Cu) ==========
box(BW, T, BD, matL3, 0, 0, 0, groups.layer3);
const l3Pads = new THREE.InstancedMesh(padGeo, matAmberCu, 44);
idx = 0;
for (let r = 0; r < 22; r++) {
  const z = (r - 10.5) * PITCH;
  const xL = J2_X + 1.27, xR = J3_X - 1.27;
  dummy.position.set(xL, -T * 0.5 - 0.06, z); dummy.updateMatrix(); l3Pads.setMatrixAt(idx++, dummy.matrix);
  dummy.position.set(xR, -T * 0.5 - 0.06, z); dummy.updateMatrix(); l3Pads.setMatrixAt(idx++, dummy.matrix);
  if (r % 2 === 0) {
    box(11.0, 0.1, 0.6, matAmberCu, xL + 5.5, -T * 0.5 - 0.06, z, groups.layer3);
    box(11.0, 0.1, 0.6, matAmberCu, xR - 5.5, -T * 0.5 - 0.06, z, groups.layer3);
  }
}
groups.layer3.add(l3Pads);

// ========== BACK SIDE: TB6612FNG + 2x MP1584 5V BUCKS ==========
// TB6612FNG Motor Driver (underside left-front)
box(20.5, 1.6, 20.5, matRedMod, -20, -4.5, -18, groups.botPower);
box(7.0, 1.2, 7.0, matIC, -20, -5.8, -18, groups.botPower);
// 2x MP1584 5V Buck Converters (underside left-rear)
box(22.0, 1.6, 17.0, matGreenMod, -20, -4.5, 6, groups.botPower);
box(6.5, 3.2, 6.5, matIC, -24, -6.9, 6, groups.botPower); // inductor
box(22.0, 1.6, 17.0, matGreenMod, -20, -4.5, 26, groups.botPower);
box(6.5, 3.2, 6.5, matIC, -24, -6.9, 26, groups.botPower); // inductor
// Motor / Servo headers along rear underside edge
box(3.0, 6.0, 26, matPlastic, -34, -3.0, 12, groups.botPower);

// ========== BACK SIDE: AI-Thinker ESP32-CAM (underside right!) ==========
const ESP_X = 16.5;
box(27.0, 1.6, 40.5, matBlackPCB, ESP_X, -7.8, 4, groups.botCam);
// 1x8 Female headers connecting ESP32-CAM down from Layer 3
box(2.54, 7.0, 8 * PITCH, matPlastic, ESP_X - 12.7, -3.5, 4, groups.botCam);
box(2.54, 7.0, 8 * PITCH, matPlastic, ESP_X + 12.7, -3.5, 4, groups.botCam);
// Camera lens facing downward/outward + silver shield + Flash LED
box(8.5, 5.2, 8.5, matIC, ESP_X, -11.2, -5.5, groups.botCam);
cyl(3.2, 3.2, 2.2, 20, matPlastic, ESP_X, -14.6, -5.5, groups.botCam);
box(14.0, 1.6, 14.5, matShield, ESP_X, -9.4, 12.0, groups.botCam);
box(4.2, 1.0, 4.2, matFlash, ESP_X + 7.5, -9.1, 19.5, groups.botCam);

// Explode animation (0% = pressed 1.8 mm 3-layer composite!)
let expFrac = 0.45;
let targetExp = 0.45;

function applyExplode(e) {
  groups.layer1.position.y    =  T + e * 10;
  groups.layer2.position.y    =  0;
  groups.layer3.position.y    = -T - e * 10;
  groups.topBoards.position.y =  T + T * 0.5 + e * 22;
  groups.botPower.position.y  = -T - T * 0.5 - e * 22;
  groups.botCam.position.y    = -T - T * 0.5 - e * 22;
}
applyExplode(expFrac);

// HUD Controls
document.querySelectorAll('#hud .row button').forEach(btn => {
  btn.onclick = () => {
    const k = btn.dataset.k;
    const on = !btn.classList.contains('on');
    btn.classList.toggle('on', on);
    btn.textContent = on ? 'Shown' : 'Hidden';
    groups[k].visible = on;
  };
});

const slider = document.getElementById('expSlider');
const expVal = document.getElementById('expVal');
const btnTogglePress = document.getElementById('btnTogglePress');

function syncLabels(v) {
  expVal.textContent = v === 0 ? '0% (Pressed 1.8mm)' : v + '%';
  btnTogglePress.textContent = v === 0 ? 'Explode 3-Layer Stack (50%)' : 'Press Flush Together (1.8mm)';
}

slider.oninput = () => {
  const v = Number(slider.value);
  targetExp = v / 100;
  syncLabels(v);
};

btnTogglePress.onclick = () => {
  const next = targetExp < 0.05 ? 50 : 0;
  slider.value = String(next);
  targetExp = next / 100;
  syncLabels(next);
};

function setView(px, py, pz, tx = 0, ty = 0, tz = 0) {
  camera.position.set(px, py, pz);
  controls.target.set(tx, ty, tz);
  controls.update();
}
document.getElementById('vIso').onclick    = () => setView(82, 58, 96);
document.getElementById('vBotIso').onclick = () => setView(78, -68, 94);
document.getElementById('vCross').onclick  = () => setView(0, 0, 118);
document.getElementById('vBot').onclick    = () => setView(0, -145, 2);

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

(function animate() {
  requestAnimationFrame(animate);
  expFrac += (targetExp - expFrac) * 0.14;
  applyExplode(expFrac);
  controls.update();
  renderer.render(scene, camera);
})();
</script>
</body>
</html>
"""

class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.end_headers()
        self.wfile.write(HTML.encode("utf-8"))
    def log_message(self, fmt, *args):
        pass

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8890)
    p.add_argument("--no-open", action="store_true")
    args = p.parse_args()

    socketserver.TCPServer.allow_reuse_address = True
    httpd = socketserver.TCPServer(("127.0.0.1", args.port), Handler)
    url = f"http://127.0.0.1:{args.port}/"
    print(f"PeraBots 3D PCB Viewer running at {url}", flush=True)
    if not args.no_open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
