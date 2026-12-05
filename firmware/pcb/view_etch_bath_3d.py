"""PeraBots Lab Tool - 3D Viewer of 3 Ferric Chloride (FeCl3) PCB Etching Bath Options.

Interactive Three.js CAD comparison of the 3 best DIY PCB etching setups:
  1. Vertical Bubble Tank + 45 C Heater + Optical End-of-Etch Sensor (Best & cleanest)
  2. MG90S Servo Seesaw Rocking Tray (Zero metal in acid, smooth wave agitation)
  3. Warm Sponge-Wipe Tray (Fastest 3-5 min, minimal chemical)

Usage:
  python3 view_etch_bath_3d.py [--port 8893] [--no-open]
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
<title>PeraBots Lab — Ferric Chloride (FeCl3) Etching Bath 3D Options</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:#0b1120;color:#e2e8f0;font:13px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;overflow:hidden}
  #wrap{position:fixed;inset:0}
  #hud{position:fixed;top:14px;left:14px;width:322px;background:rgba(15,23,42,.92);backdrop-filter:blur(12px);
       border:1px solid #334155;border-radius:10px;padding:12px 14px;z-index:10;box-shadow:0 12px 32px rgba(0,0,0,.45)}
  h2{font-size:13.5px;font-weight:700;color:#f8fafc;margin-bottom:3px}
  .sub{font-size:11px;color:#94a3b8;margin-bottom:9px}
  .mods{display:grid;grid-template-columns:1fr;gap:5px;margin-bottom:9px}
  .mods button{text-align:left;font-size:11.5px;font-weight:600;padding:7px 10px;border-radius:6px;border:1px solid #334155;background:#1e293b;color:#cbd5e1;cursor:pointer;display:flex;justify-content:space-between;align-items:center}
  .mods button span{font-size:10.5px;font-weight:400;opacity:.8}
  .mods button.active{background:#0284c7;border-color:#38bdf8;color:#fff}
  .mods button.active.rock{background:#d97706;border-color:#fcd34d;color:#fff}
  .mods button.active.sponge{background:#16a34a;border-color:#86efac;color:#fff}
  .info{padding:8px 0;border-top:1px solid #1e293b;font-size:11px;color:#cbd5e1;line-height:1.5}
  .info b{color:#f8fafc}
  .presets{display:grid;grid-template-columns:1fr 1fr;gap:6px;padding-top:8px;border-top:1px solid #1e293b}
  .presets button{font-size:11.5px;padding:5px 8px;border-radius:6px;border:1px solid #334155;background:#1e293b;color:#e2e8f0;cursor:pointer}
  .presets button:hover{border-color:#38bdf8;background:#0f172a}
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
  <h2>Ferric Chloride (FeCl₃) Etching Bath Options</h2>
  <div class="sub">Zero metal in acid · Fast 4–10 min crisp etching</div>

  <div class="mods">
    <button id="bBubble" class="active">1. Vertical Bubble Tank + Heater <span>~7–10 min · BEST</span></button>
    <button id="bRock">2. MG90S Servo Seesaw Rocker <span>~8–12 min</span></button>
    <button id="bSponge">3. Warm Sponge-Wipe Tray <span>~3–5 min · Rs. 0</span></button>
  </div>

  <div id="desc" class="info"></div>

  <div class="presets">
    <button id="vIso">3D Iso</button>
    <button id="vFront">Front View</button>
    <button id="vSide">Side View</button>
    <button id="vAll">Compare All 3</button>
  </div>
</div>
<div id="tip">Left-drag: Orbit · Scroll: Zoom · Right-drag: Pan · Click Compare All 3 to see all designs side-by-side</div>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b1120);

const camera = new THREE.PerspectiveCamera(40, window.innerWidth / window.innerHeight, 1, 3000);
camera.position.set(220, 175, 260);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
document.getElementById('wrap').appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.target.set(0, 75, 0);

scene.add(new THREE.AmbientLight(0xdbeafe, 0.72));
const key = new THREE.DirectionalLight(0xffffff, 1.3);
key.position.set(180, 280, 200);
key.castShadow = true;
scene.add(key);
const fill = new THREE.DirectionalLight(0x93c5fd, 0.55);
fill.position.set(-180, 120, -160);
scene.add(fill);

const grid = new THREE.GridHelper(700, 35, 0x334155, 0x1e293b);
scene.add(grid);

// Materials
const matGlass   = new THREE.MeshPhysicalMaterial({ color: 0xe0f2fe, transparent: true, opacity: 0.25, roughness: 0.06, side: THREE.DoubleSide });
const matFeCl3   = new THREE.MeshPhysicalMaterial({ color: 0xb45309, transparent: true, opacity: 0.45, roughness: 0.15 });
const matWarmH2O = new THREE.MeshPhysicalMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.22, roughness: 0.1 });
const matPlastic = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.55 });
const matPump    = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.45 });
const matStone   = new THREE.MeshStandardMaterial({ color: 0x60a5fa, roughness: 0.85 });
const matBubble  = new THREE.MeshStandardMaterial({ color: 0xfef3c7, transparent: true, opacity: 0.75, roughness: 0.1 });
const matPCB     = new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.28, metalness: 0.78 });
const matMask    = new THREE.MeshStandardMaterial({ color: 0x1d4ed8, roughness: 0.35 });
const matServo   = new THREE.MeshStandardMaterial({ color: 0x2563eb, roughness: 0.4 });
const matHorn    = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.4 });
const matWood    = new THREE.MeshStandardMaterial({ color: 0x78350f, roughness: 0.75 });
const matSponge  = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.92 });
const matHeater  = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.35 });
const matGlowRed = new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xdc2626, emissiveIntensity: 1.5 });
const matLedBeam = new THREE.MeshBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.45 });

function box(w, h, d, mat, x, y, z, parent) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat);
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
  return m;
}
function cyl(rt, rb, h, seg, mat, x, y, z, parent, rx = 0, rz = 0) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(rt, rb, h, seg), mat);
  m.position.set(x, y, z);
  m.rotation.set(rx, 0, rz);
  parent.add(m);
  return m;
}

const gBubble = new THREE.Group();
const gRock   = new THREE.Group();
const gSponge = new THREE.Group();
scene.add(gBubble, gRock, gSponge);

// =========================================================================
// OPTION 1: VERTICAL BUBBLE TANK + 45 C HEATER + OPTICAL END-OF-ETCH SENSOR
// =========================================================================
// Outer warm-water jacket tub (220 x 95 x 120)
box(220, 4, 120, matPlastic, 0, 2, 0, gBubble);
box(216, 70, 116, matWarmH2O, 0, 39, 0, gBubble);
box(220, 90, 4, matGlass, 0, 47,  58, gBubble);
box(220, 90, 4, matGlass, 0, 47, -58, gBubble);
box(4, 90, 120, matGlass, -108, 47, 0, gBubble);
box(4, 90, 120, matGlass,  108, 47, 0, gBubble);

// Inner clear acrylic FeCl3 etching tank (180 x 185 x 64)
box(180, 4, 64, matPlastic, 0, 8, 0, gBubble);
box(174, 155, 58, matFeCl3, 0, 88, 0, gBubble);
box(180, 185, 3, matGlass, 0, 100,  31, gBubble);
box(180, 185, 3, matGlass, 0, 100, -31, gBubble);
box(3, 185, 64, matGlass, -89, 100, 0, gBubble);
box(3, 185, 64, matGlass,  89, 100, 0, gBubble);

// Vertically suspended 100x150 mm PCB on plastic hook
box(140, 100, 2.0, matPCB,  0, 95, 0, gBubble);
box(134,  94, 2.4, matMask, 0, 95, 0, gBubble);
box(16, 55, 6, matPlastic, 0, 165, 0, gBubble); // plastic dip handle
box(188, 6, 12, matPlastic, 0, 192, 0, gBubble); // top hanger bar

// Air Stone at bottom + Aquarium Air Pump on left
box(130, 10, 12, matStone, 0, 16, 0, gBubble);
box(56, 36, 42, matPump, -155, 18, 0, gBubble);
cyl(2.5, 2.5, 85, 10, matGlass, -110, 40, 0, gBubble, 0, Math.PI / 2);

// Glass Aquarium Heater (45 C) on right end of tank
cyl(9, 9, 145, 16, matGlass, 72, 92, 0, gBubble);
cyl(10, 10, 24, 16, matHeater, 72, 168, 0, gBubble);
cyl(4, 4, 55, 12, matGlowRed, 72, 65, 0, gBubble); // warm red heater coil

// Optical End-of-Etch Sensor (Green LED + LDR clipped across tank aiming at test pad!)
box(12, 16, 10, matPlastic, -55, 125,  38, gBubble); // LED emitter
box(12, 16, 10, matPlastic, -55, 125, -38, gBubble); // LDR photodiode
cyl(2.2, 2.2, 72, 10, matLedBeam, -55, 125, 0, gBubble, Math.PI / 2, 0);

// Animated rising bubbles!
const bubbles = [];
for (let i = 0; i < 42; i++) {
  const b = new THREE.Mesh(new THREE.SphereGeometry(2.2 + (i % 3) * 0.7, 8, 8), matBubble);
  b.userData = {
    x: -60 + (i * 37 % 120),
    z: (i % 2 === 0 ? 1 : -1) * (8 + (i % 3) * 4),
    y: 22 + (i * 19 % 140),
    sp: 0.7 + (i % 4) * 0.25
  };
  b.position.set(b.userData.x, b.userData.y, b.userData.z);
  gBubble.add(b);
  bubbles.push(b);
}

// =========================================================================
// OPTION 2: MG90S SERVO SEESAW ROCKING TRAY (Zero metal in acid!)
// =========================================================================
// Base stand + center dowel pivot
box(220, 8, 170, matWood, 0, 4, 0, gRock);
cyl(8, 8, 150, 16, matPlastic, 0, 22, 0, gRock, Math.PI / 2, 0); // center fulcrum axle
box(16, 20, 16, matPlastic, 0, 14,  76, gRock);
box(16, 20, 16, matPlastic, 0, 14, -76, gRock);

// MG90S Servo mounted underneath right side of tray
box(23, 28, 13, matServo, 68, 22, 0, gRock);
const servoArm = new THREE.Group();
servoArm.position.set(68, 32, 8);
box(28, 5, 3, matHorn, 10, 0, 0, servoArm);
gRock.add(servoArm);

// Rocking Tray assembly pivoting at Y = 30
const rockTray = new THREE.Group();
rockTray.position.set(0, 32, 0);
box(205, 4, 160, matPlastic, 0, 2, 0, rockTray);
box(205, 42, 4, matGlass, 0, 23,  78, rockTray);
box(205, 42, 4, matGlass, 0, 23, -78, rockTray);
box(4, 42, 160, matGlass, -100, 23, 0, rockTray);
box(4, 42, 160, matGlass,  100, 23, 0, rockTray);
// PCB flat at bottom of tray + FeCl3 liquid
box(150, 2.0, 100, matPCB,  0, 6.0, 0, rockTray);
box(144, 2.3,  94, matMask, 0, 6.1, 0, rockTray);
const rockLiquid = box(196, 18, 150, matFeCl3, 0, 14, 0, rockTray);
gRock.add(rockTray);

// =========================================================================
// OPTION 3: WARM SPONGE-WIPE TRAY (Fastest 3-5 min, Rs. 0 hardware!)
// =========================================================================
box(210, 4, 160, matPlastic, 0, 2, 0, gSponge);
box(210, 32, 4, matGlass, 0, 18,  78, gSponge);
box(210, 32, 4, matGlass, 0, 18, -78, gSponge);
box(4, 32, 160, matGlass, -103, 18, 0, gSponge);
box(4, 32, 160, matGlass,  103, 18, 0, gSponge);
box(150, 2.0, 100, matPCB,  0, 6.0, 0, gSponge);
box(144, 2.3,  94, matMask, 0, 6.1, 0, gSponge);
box(198, 5, 150, matFeCl3,  0, 7.5, 0, gSponge); // thin warm FeCl3 puddle!
const spongeMesh = box(58, 28, 74, matSponge, 0, 22, 0, gSponge);

const DESCS = {
  bubble: '<b>#1 Recommended (7–10 min):</b> Aquarium air pump (~Rs. 600) bubbles air past a vertically suspended PCB inside a 45 °C warm bath. Includes a <b>green LED + LDR optical sensor</b> that detects the exact second copper clears!',
  rock:   '<b>#2 DIY Automated (8–12 min):</b> Plastic tray pivoted on a center dowel, rocked ±8° by a single <b>MG90S servo</b> underneath. Zero metal touches the Ferric Chloride!',
  sponge: '<b>#3 Fastest Zero-Cost (3–5 min):</b> Wear rubber/nitrile gloves, pour 2–3 tbsp warm FeCl₃ in a plastic tray, and wipe gently with a soft kitchen sponge. Uses 10× less chemical!',
  all:    '<b>Side-by-Side Comparison:</b> Left = Bubble Tank + Heater · Center = Servo Seesaw Rocker · Right = Warm Sponge-Wipe Tray.',
};

let mode = 'bubble';
function setMode(m) {
  mode = m;
  document.getElementById('desc').innerHTML = DESCS[m];
  document.getElementById('bBubble').className = m === 'bubble' ? 'active' : '';
  document.getElementById('bRock').className   = m === 'rock'   ? 'active rock' : '';
  document.getElementById('bSponge').className = m === 'sponge' ? 'active sponge' : '';

  if (m === 'all') {
    gBubble.visible = gRock.visible = gSponge.visible = true;
    gBubble.position.x = -260;
    gRock.position.x   =    0;
    gSponge.position.x =  260;
    camera.position.set(0, 260, 560);
    controls.target.set(0, 70, 0);
  } else {
    gBubble.position.x = gRock.position.x = gSponge.position.x = 0;
    gBubble.visible = (m === 'bubble');
    gRock.visible   = (m === 'rock');
    gSponge.visible = (m === 'sponge');
    camera.position.set(220, 175, 260);
    controls.target.set(0, m === 'bubble' ? 85 : 35, 0);
  }
  controls.update();
}

document.getElementById('bBubble').onclick = () => setMode('bubble');
document.getElementById('bRock').onclick   = () => setMode('rock');
document.getElementById('bSponge').onclick = () => setMode('sponge');
document.getElementById('vAll').onclick    = () => setMode('all');
document.getElementById('vIso').onclick    = () => { camera.position.set(220, 175, 260); controls.update(); };
document.getElementById('vFront').onclick  = () => { camera.position.set(0, 110, 320); controls.update(); };
document.getElementById('vSide').onclick   = () => { camera.position.set(320, 110, 0); controls.update(); };

setMode('bubble');

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

let t = 0;
(function animate() {
  requestAnimationFrame(animate);
  t += 0.035;
  // 1. Animate rising air bubbles
  for (const b of bubbles) {
    b.position.y += b.userData.sp;
    if (b.position.y > 162) b.position.y = 22;
  }
  // 2. Animate seesaw rocking tray & liquid slosh
  const tilt = Math.sin(t) * 0.14; // ~ +-8 deg
  rockTray.rotation.z = tilt;
  servoArm.rotation.z = tilt * 2.2;
  rockLiquid.position.x = -Math.sin(t) * 6;
  // 3. Animate sponge-wipe sweeping across PCB
  spongeMesh.position.x = Math.sin(t * 1.4) * 52;
  spongeMesh.position.z = Math.cos(t * 0.7) * 20;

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
    p.add_argument("--port", type=int, default=8893)
    p.add_argument("--no-open", action="store_true")
    args = p.parse_args()

    socketserver.TCPServer.allow_reuse_address = True
    httpd = socketserver.TCPServer(("127.0.0.1", args.port), Handler)
    url = f"http://127.0.0.1:{args.port}/"
    print(f"FeCl3 Etching Bath 3D Options Viewer running at {url}", flush=True)
    if not args.no_open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
