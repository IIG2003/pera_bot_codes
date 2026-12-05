"""PeraBots 2026 - DIY UV PCB Exposure Box 3D CAD Viewer (RackLift5 Style).

Exact millimeter-scale 3D design for a reusable 15 x 18 cm UV exposure machine:
  - 150 x 180 mm Dotboard (perfboard) with 48x 3mm 390-395nm UV LEDs (6x8 @ 20.32 mm)
  - 16x 150 Ohm resistors (16 parallel strings of 3 LEDs on 12V = ~320 mA)
  - 100 mm optical chamber height + aluminum-foil reflective inner walls
  - Slide-out PCB drawer: foam compression pad + 100x150 mm PCB + OHP film + 3 mm clear glass
  - 12V DC barrel jack + rocker power switch on front lid

Usage:
  python3 view_uv_box_3d.py [--port 8891] [--no-open]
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
<title>PeraBots — 15×18 cm DIY UV PCB Exposure Machine (3D CAD)</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:#0b1120;color:#e2e8f0;font:13px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;overflow:hidden}
  #wrap{position:fixed;inset:0}
  #hud{position:fixed;top:14px;left:14px;width:308px;background:rgba(15,23,42,.9);backdrop-filter:blur(12px);
       border:1px solid #334155;border-radius:10px;padding:12px 14px;z-index:10;box-shadow:0 12px 32px rgba(0,0,0,.45)}
  h2{font-size:13.5px;font-weight:700;color:#f8fafc;margin-bottom:3px}
  .sub{font-size:11px;color:#94a3b8;margin-bottom:10px}
  .row{display:flex;align-items:center;justify-content:space-between;padding:4.5px 0;border-top:1px solid #1e293b}
  .row label{display:flex;align-items:center;gap:7px;font-size:12px;color:#cbd5e1}
  .dot{width:9px;height:9px;border-radius:2px;display:inline-block;flex-shrink:0}
  .row button{font-size:11px;padding:2px 8px;border-radius:5px;border:1px solid #334155;background:#1e293b;color:#94a3b8;cursor:pointer}
  .row button.on{background:#7c3aed;border-color:#a78bfa;color:#fff}
  .slider-row{padding:7px 0 4px;border-top:1px solid #1e293b}
  .slider-row span{display:flex;justify-content:space-between;font-size:11.5px;color:#cbd5e1;margin-bottom:4px}
  .slider-row input{width:100%;accent-color:#a78bfa;cursor:pointer}
  .presets{display:grid;grid-template-columns:1fr 1fr;gap:6px;padding-top:8px;border-top:1px solid #1e293b}
  .presets button{font-size:11.5px;padding:5px 8px;border-radius:6px;border:1px solid #334155;background:#1e293b;color:#e2e8f0;cursor:pointer}
  .presets button:hover{border-color:#a78bfa;background:#0f172a}
  .presets button.uvon{background:#6d28d9;border-color:#c4b5fd;color:#fff;grid-column:span 2;font-weight:600}
  .specs{margin-top:8px;padding-top:7px;border-top:1px solid #1e293b;font-size:10.5px;color:#94a3b8;line-height:1.5}
  .specs b{color:#e2e8f0}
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
  <h2>DIY UV PCB Exposure Machine (15×18 cm)</h2>
  <div class="sub">48× 390–395 nm LEDs (6×8 @ 20.3 mm) · 100 mm chamber · 12V</div>

  <div class="row"><label><span class="dot" style="background:#475569"></span>Enclosure + Foil Walls</label><button class="on" data-k="box">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#ca8a04"></span>15×18 cm Dotboard + 48 LEDs</label><button class="on" data-k="lamp">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#a855f7"></span>25° UV Overlap Beams</label><button class="on" data-k="beams">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#38bdf8"></span>Glass + OHP + Dry-Film PCB</label><button class="on" data-k="pcbStack">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#64748b"></span>Slide-Out Drawer + Foam</label><button class="on" data-k="drawer">Shown</button></div>

  <div class="slider-row">
    <span>Slide Drawer Out <b id="drwVal">35%</b></span>
    <input id="drwSlider" type="range" min="0" max="100" value="35"/>
  </div>
  <div class="slider-row">
    <span>Exploded Spread <b id="expVal">0%</b></span>
    <input id="expSlider" type="range" min="0" max="100" value="0"/>
  </div>

  <div class="presets">
    <button id="btnUV" class="uvon">UV Lamp: ON (395 nm)</button>
    <button id="vIso">3D Iso</button>
    <button id="vCut">Cutaway Front</button>
    <button id="vTop">Top Wiring</button>
    <button id="vTray">Inspect Tray</button>
  </div>

  <div class="specs">
    <b>Outer box:</b> 170 × 200 × 125 mm · <b>LED height:</b> 95 mm<br/>
    <b>Power:</b> 12V DC, 16 strings × (3 LEDs + 150 Ω) ≈ 320 mA<br/>
    <b>Max PCB:</b> 100 × 150 mm (fits 2× PeraBots boards!)
  </div>
</div>
<div id="tip">Left-drag: Orbit · Scroll: Zoom · Right-drag: Pan · Use Slide Drawer &amp; Exploded sliders to inspect inside</div>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b1120);

const camera = new THREE.PerspectiveCamera(40, window.innerWidth / window.innerHeight, 1, 2500);
camera.position.set(220, 175, 250);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
document.getElementById('wrap').appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.target.set(0, 58, 10);

// Lighting
scene.add(new THREE.AmbientLight(0xdbeafe, 0.55));
const key = new THREE.DirectionalLight(0xffffff, 1.25);
key.position.set(160, 260, 180);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
scene.add(key);

const fill = new THREE.DirectionalLight(0x93c5fd, 0.5);
fill.position.set(-180, 120, -140);
scene.add(fill);

const uvLight = new THREE.PointLight(0xa855f7, 2.8, 260);
uvLight.position.set(0, 88, 0);
scene.add(uvLight);

const grid = new THREE.GridHelper(400, 20, 0x334155, 0x1e293b);
grid.position.y = 0;
scene.add(grid);

// Materials
const matShell    = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.65, metalness: 0.1, transparent: true, opacity: 0.42 });
const matShellSol = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.65, metalness: 0.12 });
const matFoil     = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.18, metalness: 0.92, side: THREE.DoubleSide });
const matDotboard = new THREE.MeshStandardMaterial({ color: 0xa16207, roughness: 0.55, metalness: 0.08 });
const matResistor = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.4,  metalness: 0.15 });
const matUVLed    = new THREE.MeshStandardMaterial({ color: 0xc084fc, emissive: 0x9333ea, emissiveIntensity: 1.8, roughness: 0.2 });
const matBeam     = new THREE.MeshBasicMaterial({ color: 0xa855f7, transparent: true, opacity: 0.055, depthWrite: false, side: THREE.DoubleSide });
const matFoam     = new THREE.MeshStandardMaterial({ color: 0x3f3f46, roughness: 0.95 });
const matCopper   = new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.25, metalness: 0.85 });
const matDryFilm  = new THREE.MeshStandardMaterial({ color: 0x1d4ed8, roughness: 0.3,  metalness: 0.15 });
const matOHP      = new THREE.MeshStandardMaterial({ color: 0x0f172a, transparent: true, opacity: 0.55, roughness: 0.2 });
const matGlass    = new THREE.MeshPhysicalMaterial({ color: 0xe0f2fe, transparent: true, opacity: 0.32, roughness: 0.05, metalness: 0.05 });
const matDrawer   = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.55, metalness: 0.15 });
const matSwitch   = new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.4 });
const matBlack    = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.5 });

const groups = {
  box:      new THREE.Group(),
  lamp:     new THREE.Group(),
  beams:    new THREE.Group(),
  drawer:   new THREE.Group(),
  pcbStack: new THREE.Group(),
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
  parent.add(m);
  return m;
}

// Outer Box Dimensions: 170 W (X) x 125 H (Y) x 200 D (Z) mm
const W = 170, H = 125, D = 200, WT = 4;

// 1. ENCLOSURE + FOIL INNER WALLS (translucent front/right cutaway feel so you see inside!)
box(W, WT, D, matShellSol, 0, WT * 0.5, 0, groups.box); // base plate
// Left wall + foil liner
box(WT, H, D, matShellSol, -W/2 + WT/2, H/2, 0, groups.box);
box(0.5, H - 24, D - 10, matFoil, -W/2 + WT + 0.5, H/2 + 8, 0, groups.box);
// Back wall + foil liner
box(W - WT*2, H, WT, matShellSol, 0, H/2, -D/2 + WT/2, groups.box);
box(W - WT*2 - 2, H - 24, 0.5, matFoil, 0, H/2 + 8, -D/2 + WT + 0.5, groups.box);
// Right wall (semi-transparent cutaway so you can inspect inside!)
box(WT, H, D, matShell, W/2 - WT/2, H/2, 0, groups.box);
// Front upper apron above drawer slot (slot height = 28 mm at bottom)
box(W - WT*2, H - 30, WT, matShell, 0, 30 + (H - 30)/2, D/2 - WT/2, groups.box);

// 2. TOP LID + 150x180 mm DOTBOARD + 48x UV LEDs (6x8 @ 20.32 mm) + 16x 150 Ohm Resistors
const LID_Y = 112;
// Outer lid frame
box(W + 4, 6, D + 4, matShellSol, 0, LID_Y + 9, 0, groups.lamp);
// 150 x 180 mm Dotboard mounted face-down inside lid
box(150, 1.6, 180, matDotboard, 0, LID_Y, 0, groups.lamp);
// 12V DC Jack & Red Rocker Power Switch on top of lid
box(14, 10, 18, matBlack, 60, LID_Y + 15, 76, groups.lamp);
box(12, 6, 16, matSwitch, 40, LID_Y + 14, 76, groups.lamp);

// 48x 3mm UV LEDs (6 cols x 8 rows, spacing = 20.32 mm = 8 holes on 2.54 mm perfboard!)
const PITCH = 20.32;
const ledGeo = new THREE.CylinderGeometry(1.5, 1.5, 4.5, 12);
const ledMesh = new THREE.InstancedMesh(ledGeo, matUVLed, 48);
const beamGeo = new THREE.ConeGeometry(24, 94, 16, 1, true);
const beamMesh = new THREE.InstancedMesh(beamGeo, matBeam, 48);

const dummy = new THREE.Object3D();
let li = 0;
for (let c = 0; c < 6; c++) {
  const x = (c - 2.5) * PITCH; // spans 101.6 mm
  for (let r = 0; r < 8; r++) {
    const z = (r - 3.5) * PITCH; // spans 142.24 mm
    // LED facing straight down
    dummy.position.set(x, LID_Y - 3.0, z);
    dummy.rotation.set(0, 0, 0);
    dummy.updateMatrix();
    ledMesh.setMatrixAt(li, dummy.matrix);

    // 25-deg UV cone projecting 94 mm down onto PCB bed
    dummy.position.set(x, LID_Y - 52, z);
    dummy.rotation.set(0, 0, 0);
    dummy.updateMatrix();
    beamMesh.setMatrixAt(li, dummy.matrix);
    li++;
  }
}
groups.lamp.add(ledMesh);
groups.beams.add(beamMesh);

// 16x 150 Ohm Resistors neatly lined along top back of dotboard (1 per 3-LED string)
for (let s = 0; s < 16; s++) {
  const rx = -65 + (s % 8) * 18.5;
  const rz = s < 8 ? -80 : 80;
  box(7.5, 2.5, 2.5, matResistor, rx, LID_Y + 2.2, rz, groups.lamp);
}

// 3. SLIDE-OUT DRAWER + FOAM COMPRESSION BED (bottom Y = 4..26 mm)
const DRAWER_Y = 6;
box(156, 3, 188, matDrawer, 0, DRAWER_Y, 0, groups.drawer);
// Drawer front lip & handle
box(164, 24, 5, matShellSol, 0, DRAWER_Y + 11, 95, groups.drawer);
box(56, 8, 8, matFoil, 0, DRAWER_Y + 12, 101, groups.drawer);
// Side guide rails
box(3, 14, 184, matDrawer, -76.5, DRAWER_Y + 7, 0, groups.drawer);
box(3, 14, 184, matDrawer,  76.5, DRAWER_Y + 7, 0, groups.drawer);
// 8 mm soft foam sponge pad (pushes PCB evenly up against glass!)
box(116, 8, 162, matFoam, 0, DRAWER_Y + 5.5, -2, groups.drawer);

// 4. PCB EXPOSURE SANDWICH (sits on top of foam pad inside drawer)
const PCB_Y = DRAWER_Y + 10.5;
// 100 x 150 mm Copper-clad PCB (1.6 mm) + Blue Dry Film Photoresist
box(100, 1.6, 150, matCopper,  0, PCB_Y,       -2, groups.pcbStack);
box(99,  0.2, 149, matDryFilm, 0, PCB_Y + 0.9, -2, groups.pcbStack);
// OHP Transparency Photomask (slightly larger)
box(108, 0.15, 156, matOHP,    0, PCB_Y + 1.3, -2, groups.pcbStack);
// 3 mm Clear Picture-Frame Pressure Glass pressing OHP dead-flat!
box(130, 3.0, 170, matGlass,   0, PCB_Y + 3.2, -2, groups.pcbStack);

// Interactive state
let drwFrac = 0.35, targetDrw = 0.35;
let expFrac = 0.0,  targetExp = 0.0;
let uvOn = true;

function applyTransforms() {
  const pullZ = drwFrac * 145;
  groups.drawer.position.z   = pullZ;
  groups.pcbStack.position.z = pullZ;

  groups.lamp.position.y     = expFrac * 65;
  groups.beams.position.y    = expFrac * 65;
  groups.pcbStack.position.y = expFrac * 24;
}
applyTransforms();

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

const drwSlider = document.getElementById('drwSlider');
const drwVal = document.getElementById('drwVal');
drwSlider.oninput = () => {
  targetDrw = Number(drwSlider.value) / 100;
  drwVal.textContent = drwSlider.value + '%';
};

const expSlider = document.getElementById('expSlider');
const expVal = document.getElementById('expVal');
expSlider.oninput = () => {
  targetExp = Number(expSlider.value) / 100;
  expVal.textContent = expSlider.value + '%';
};

const btnUV = document.getElementById('btnUV');
btnUV.onclick = () => {
  uvOn = !uvOn;
  uvLight.intensity = uvOn ? 2.8 : 0.0;
  matUVLed.emissiveIntensity = uvOn ? 1.8 : 0.05;
  groups.beams.visible = uvOn && document.querySelector('[data-k="beams"]').classList.contains('on');
  btnUV.textContent = uvOn ? 'UV Lamp: ON (395 nm)' : 'UV Lamp: OFF';
  btnUV.style.background = uvOn ? '#6d28d9' : '#1e293b';
};

function setView(px, py, pz, tx = 0, ty = 58, tz = 10) {
  camera.position.set(px, py, pz);
  controls.target.set(tx, ty, tz);
  controls.update();
}
document.getElementById('vIso').onclick  = () => setView(220, 175, 250, 0, 58, 10);
document.getElementById('vCut').onclick  = () => setView(265, 78, 35, 0, 58, 0);
document.getElementById('vTop').onclick  = () => setView(0, 320, 20, 0, 110, 0);
document.getElementById('vTray').onclick = () => {
  drwSlider.value = '85'; targetDrw = 0.85; drwVal.textContent = '85%';
  setView(140, 115, 240, 0, 24, 120);
};

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

(function animate() {
  requestAnimationFrame(animate);
  drwFrac += (targetDrw - drwFrac) * 0.12;
  expFrac += (targetExp - expFrac) * 0.12;
  applyTransforms();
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
    p.add_argument("--port", type=int, default=8891)
    p.add_argument("--no-open", action="store_true")
    args = p.parse_args()

    socketserver.TCPServer.allow_reuse_address = True
    httpd = socketserver.TCPServer(("127.0.0.1", args.port), Handler)
    url = f"http://127.0.0.1:{args.port}/"
    print(f"UV PCB Exposure Machine 3D Viewer running at {url}", flush=True)
    if not args.no_open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
