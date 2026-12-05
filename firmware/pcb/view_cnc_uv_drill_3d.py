"""PeraBots Lab Tool - Lean Modular Single-2020 OpenBuilds V-Slot Desktop PCB Machine.

Zero wasted metal! Compact 340 x 280 x 235 mm single-2020 frame (~2.2 m total extrusion)
with a 4-thumbscrew Quick-Swap Modular Toolhead on the Z-carriage:
  - Module 1: PCB Auto-Driller (775 DC spindle + 42 mm clamp + ER11 collet + 0.8 mm carbide bit)
  - Module 2: UV Cure Head (15x18 cm Dotboard, 48x 395 nm LEDs, Z-adjustable height!)
  - Module 3: Solder / Paste Head (T12 soldering iron + brass tip + solder wire guide)

Uses REAL OpenBuilds CAD STL meshes from /Users/kenura/projects/racklift5.

Usage:
  python3 view_cnc_uv_drill_3d.py [--port 8892] [--no-open]
"""

import argparse
import http.server
import os
import socketserver
import threading
import webbrowser

STL_DIR = "/Users/kenura/projects/racklift5/models/components/openbuilds_t_slot"

HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>PeraBots Lab — Modular Quick-Swap 2020 PCB Machine (Drill / UV / Solder)</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:#0b1120;color:#e2e8f0;font:13px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;overflow:hidden}
  #wrap{position:fixed;inset:0}
  #hud{position:fixed;top:14px;left:14px;width:320px;background:rgba(15,23,42,.92);backdrop-filter:blur(12px);
       border:1px solid #334155;border-radius:10px;padding:12px 14px;z-index:10;box-shadow:0 12px 32px rgba(0,0,0,.45)}
  h2{font-size:13.5px;font-weight:700;color:#f8fafc;margin-bottom:3px}
  .sub{font-size:11px;color:#94a3b8;margin-bottom:9px}
  .mods{display:grid;grid-template-columns:1fr 1fr 1fr;gap:5px;margin-bottom:8px}
  .mods button{font-size:11px;font-weight:600;padding:6px 4px;border-radius:6px;border:1px solid #334155;background:#1e293b;color:#cbd5e1;cursor:pointer}
  .mods button.active{background:#0284c7;border-color:#38bdf8;color:#fff}
  .mods button.active.uv{background:#7c3aed;border-color:#c4b5fd}
  .mods button.active.lam{background:#ea580c;border-color:#fdba74}
  .row{display:flex;align-items:center;justify-content:space-between;padding:4px 0;border-top:1px solid #1e293b}
  .row label{display:flex;align-items:center;gap:7px;font-size:11.8px;color:#cbd5e1}
  .dot{width:9px;height:9px;border-radius:2px;display:inline-block;flex-shrink:0}
  .row button{font-size:11px;padding:2px 8px;border-radius:5px;border:1px solid #334155;background:#1e293b;color:#94a3b8;cursor:pointer}
  .row button.on{background:#0284c7;border-color:#38bdf8;color:#fff}
  .slider-row{padding:6px 0 3px;border-top:1px solid #1e293b}
  .slider-row span{display:flex;justify-content:space-between;font-size:11px;color:#cbd5e1;margin-bottom:2px}
  .slider-row input{width:100%;accent-color:#38bdf8;cursor:pointer}
  .presets{display:grid;grid-template-columns:1fr 1fr;gap:6px;padding-top:8px;border-top:1px solid #1e293b}
  .presets button{font-size:11.5px;padding:5px 8px;border-radius:6px;border:1px solid #334155;background:#1e293b;color:#e2e8f0;cursor:pointer}
  .presets button:hover{border-color:#38bdf8;background:#0f172a}
  .presets button.demo{background:#0369a1;border-color:#38bdf8;color:#fff;grid-column:span 2;font-weight:600}
  .specs{margin-top:8px;padding-top:7px;border-top:1px solid #1e293b;font-size:10.5px;color:#94a3b8;line-height:1.45}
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
  <h2>Modular 2020 V-Slot PCB Machine</h2>
  <div class="sub">Zero wasted frame (~2.2 m total 2020) · 4-thumbscrew Quick-Swap Head</div>

  <div class="mods">
    <button id="mDrill" class="active">1. Drill</button>
    <button id="mUV">2. UV Cure</button>
    <button id="mLam">3. Laminate</button>
  </div>

  <div class="row"><label><span class="dot" style="background:#cbd5e1"></span>Single-2020 Frame + Brackets</label><button class="on" data-k="frame">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#f59e0b"></span>3× NEMA 17 + T8 + KFL08</label><button class="on" data-k="drive">Shown</button></div>
  <div class="row"><label><span class="dot" style="background:#d97706"></span>Y-Bed + 100×150 mm PCB</label><button class="on" data-k="bed">Shown</button></div>

  <div class="slider-row">
    <span>X-Axis Gantry <b id="xVal">0 mm</b></span>
    <input id="xSlider" type="range" min="-80" max="80" value="0"/>
  </div>
  <div class="slider-row">
    <span>Y-Axis Bed <b id="yVal">0 mm</b></span>
    <input id="ySlider" type="range" min="-75" max="75" value="0"/>
  </div>
  <div class="slider-row">
    <span>Z-Axis Height <b id="zVal">25 mm</b></span>
    <input id="zSlider" type="range" min="0" max="55" value="25"/>
  </div>
  <div class="slider-row">
    <span>Exploded View <b id="expVal">0%</b></span>
    <input id="expSlider" type="range" min="0" max="100" value="0"/>
  </div>

  <div class="presets">
    <button id="btnDemo" class="demo">Auto-Demo: ON</button>
    <button id="vIso">3D Iso</button>
    <button id="vFront">Front</button>
    <button id="vSide">Side</button>
    <button id="vHead">Zoom Head</button>
  </div>

  <div class="specs">
    <b>Footprint:</b> 340 × 280 × 235 mm · <b>Extrusion:</b> ~2.2 m of 2020<br/>
    <b>Quick-Swap:</b> 4× M5 knurled thumbscrews on Z-plate (swap in 15s)
  </div>
</div>
<div id="tip">100% Dry Modular PCB Machine: 1. Drill · 2. UV Cure · 3. Hot Laminate (105 °C silicone roller)</div>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b1120);

const camera = new THREE.PerspectiveCamera(40, window.innerWidth / window.innerHeight, 1, 3000);
camera.position.set(300, 235, 340);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
document.getElementById('wrap').appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.target.set(0, 95, 0);

scene.add(new THREE.AmbientLight(0xdbeafe, 0.65));
const key = new THREE.DirectionalLight(0xffffff, 1.35);
key.position.set(220, 340, 240);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
scene.add(key);

const fill = new THREE.DirectionalLight(0x93c5fd, 0.6);
fill.position.set(-200, 150, -180);
scene.add(fill);

const toolGlow = new THREE.PointLight(0xa855f7, 0, 220);
scene.add(toolGlow);

const grid = new THREE.GridHelper(520, 26, 0x334155, 0x1e293b);
scene.add(grid);

const matAlu      = new THREE.MeshStandardMaterial({ color: 0xd1d5db, roughness: 0.28, metalness: 0.85 });
const matBracket  = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.36, metalness: 0.78 });
const matAluDark  = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.4,  metalness: 0.72 });
const matBolt     = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.3,  metalness: 0.85 });
const matThumb    = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.3,  metalness: 0.8 });
const matDelrin   = new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.48, metalness: 0.12 });
const matNema     = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.45, metalness: 0.5 });
const matSteel    = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.2,  metalness: 0.92 });
// Procedural high-contrast T8 trapezoidal screw thread texture (2 mm pitch!)
const thCan = document.createElement('canvas');
thCan.width = 64; thCan.height = 512;
const thCtx = thCan.getContext('2d');
for (let y = 0; y < 512; y += 8) {
  thCtx.fillStyle = '#e2e8f0'; thCtx.fillRect(0, y, 64, 4);
  thCtx.fillStyle = '#475569'; thCtx.fillRect(0, y + 4, 64, 2);
  thCtx.fillStyle = '#94a3b8'; thCtx.fillRect(0, y + 6, 64, 2);
}
const threadTex = new THREE.CanvasTexture(thCan);
threadTex.wrapS = threadTex.wrapT = THREE.RepeatWrapping;
const matThread   = new THREE.MeshStandardMaterial({ map: threadTex, roughness: 0.28, metalness: 0.88 });
const matBrass    = new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.24, metalness: 0.88 });
const matCoupler  = new THREE.MeshStandardMaterial({ color: 0xdbeafe, roughness: 0.22, metalness: 0.9 });
const matPlate    = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.35, metalness: 0.75 });
const matSpindle  = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.25, metalness: 0.88 });
const matClamp    = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.35, metalness: 0.82 });
const matCollet   = new THREE.MeshStandardMaterial({ color: 0x18181b, roughness: 0.35, metalness: 0.85 });
const matDotboard = new THREE.MeshStandardMaterial({ color: 0xa16207, roughness: 0.55, metalness: 0.08 });
const matUVLed    = new THREE.MeshStandardMaterial({ color: 0xc084fc, emissive: 0x9333ea, emissiveIntensity: 1.7 });
const matBeam     = new THREE.MeshBasicMaterial({ color: 0xa855f7, transparent: true, opacity: 0.05, depthWrite: false, side: THREE.DoubleSide });
const matResistor = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.4 });
const matBed      = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.65 });
const matCopper   = new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.25, metalness: 0.82 });
const matDryFilm  = new THREE.MeshStandardMaterial({ color: 0x1d4ed8, roughness: 0.3 });
const matHandle   = new THREE.MeshStandardMaterial({ color: 0xea580c, roughness: 0.45, metalness: 0.15 });
const matHotTip   = new THREE.MeshStandardMaterial({ color: 0xfb923c, emissive: 0xea580c, emissiveIntensity: 1.2, roughness: 0.25, metalness: 0.85 });

const frameGrp  = new THREE.Group();
const baseGrp   = new THREE.Group();
const gantryGrp = new THREE.Group();
frameGrp.add(baseGrp, gantryGrp);

const driveGrp  = new THREE.Group();
const yDriveGrp = new THREE.Group();
const xDriveGrp = new THREE.Group();
driveGrp.add(yDriveGrp, xDriveGrp);

const bedGrp    = new THREE.Group();
const xCarrGrp  = new THREE.Group();
const zCarrGrp  = new THREE.Group();

// 3 Dry Quick-Swap Modular Toolheads (mounted onto zCarrGrp!)
const modDrill = new THREE.Group();
const modUV    = new THREE.Group();
const modLam   = new THREE.Group();

scene.add(frameGrp, driveGrp, bedGrp, xCarrGrp);
xCarrGrp.add(zCarrGrp);
zCarrGrp.add(modDrill, modUV, modLam);

const toggles = { frame: [frameGrp], drive: [driveGrp], bed: [bedGrp] };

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
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
  return m;
}
function addNema17(x, y, z, axis, parent) {
  const g = new THREE.Group();
  g.position.set(x, y, z);
  box(42, 42, 40, matNema, 0, 0, 0, g);
  box(42.4, 8, 40.4, matAlu, 0, 0, 0, g);
  cyl(11, 11, 4, 20, matAlu, 0, 0, 21, g, Math.PI / 2, 0);
  box(46, 46, 4, matAluDark, 0, 0, 22, g);
  if (axis === 'X') g.rotation.y = Math.PI / 2;
  if (axis === 'Z') g.rotation.x = Math.PI / 2;
  parent.add(g);
}
// Exact Duino.lk CNC4759 KP08 Standing Pillow Bearing Block + CNC Aluminum Shelf Bracket + M5 Nyloc Lock Nuts!
const matNyloc = new THREE.MeshStandardMaterial({ color: 0x2563eb, roughness: 0.4, metalness: 0.1 });
function addKP08(x, y, z, axis, parent, wallSide = 0) {
  const g = new THREE.Group();
  g.position.set(x, y, z);
  // Base flange with 2 mounting feet (55 x 5 x 13 mm)
  box(55, 5, 13, matBracket, 0, -13, 0, g);
  // Arch bearing housing (28 mm OD x 13 mm deep)
  cyl(14, 14, 13, 20, matBracket, 0, 0, 0, g, Math.PI / 2, 0);
  box(28, 13, 13, matBracket, 0, -6.5, 0, g);
  // Black sealed 608 bearing inner ring + steel inner race
  cyl(9.5, 9.5, 13.6, 18, matBolt, 0, 0, 0, g, Math.PI / 2, 0);
  cyl(5.5, 5.5, 14.2, 16, matSteel, 0, 0, 0, g, Math.PI / 2, 0);

  // CNC-Machined 5 mm Aluminum Shelf Bracket supporting BOTH feet of KP08 (zero floating!)
  const shelfW = 60, shelfD = wallSide !== 0 ? 22 : 20;
  const shelfZ = wallSide !== 0 ? wallSide * 4 : 0;
  box(shelfW, 5, shelfD, matAluDark, 0, -18, shelfZ, g); // horizontal CNC shelf under KP08 feet
  if (wallSide !== 0) {
    // Vertical CNC mounting ear bolted flush against the 2020 column with 2x M5 T-nut bolts!
    box(shelfW, 28, 5, matAluDark, 0, -6.5, wallSide * 12.5, g);
    // Triangular side stiffening gussets on the CNC L-shelf
    box(4, 16, 14, matAluDark, -27, -10, wallSide * 4, g);
    box(4, 16, 14, matAluDark,  27, -10, wallSide * 4, g);
    // 2x M5 bolts fastening the CNC shelf to the 2020 upright
    cyl(2.6, 2.6, 7, 10, matBolt, -18, 2, wallSide * 13.5, g, Math.PI / 2, 0);
    cyl(2.6, 2.6, 7, 10, matBolt,  18, 2, wallSide * 13.5, g, Math.PI / 2, 0);
  }

  // 2x M5 Socket Bolts passing through KP08 feet + CNC shelf + Hex Nyloc Lock Nuts underneath!
  for (const bx of [-21, 21]) {
    cyl(2.5, 2.5, 15, 10, matBolt,  bx, -16.5, 0, g); // M5 bolt shank & head on top
    cyl(4.4, 4.4, 4.2, 6, matSteel, bx, -22.5, 0, g); // stainless hex lock nut under shelf
    cyl(3.2, 3.2, 1.5, 12, matNyloc, bx, -25.0, 0, g); // blue nylon lock ring!
  }

  if (axis === 'X') g.rotation.y = Math.PI / 2;
  if (axis === 'Z') g.rotation.x = Math.PI / 2;
  parent.add(g);
}
// Exact CNC4759 5->8 mm Silver Aluminum Helical Flexible Coupler (19 mm OD x 25 mm, spiral cuts + grub screws)
function addHelicalCoupler(x, y, z, axis, parent) {
  const g = new THREE.Group();
  g.position.set(x, y, z);
  cyl(9.5, 9.5, 25, 22, matCoupler, 0, 0, 0, g, Math.PI / 2, 0);
  // 4 dark helical spring cut grooves around middle
  for (const dz of [-4.5, -1.5, 1.5, 4.5]) {
    cyl(9.65, 9.65, 1.0, 22, matBolt, 0, 0, dz, g, Math.PI / 2, 0);
  }
  // 2x black M4 grub screws
  cyl(1.8, 1.8, 3.0, 10, matBolt, 0, 9.2, -8.5, g);
  cyl(1.8, 1.8, 3.0, 10, matBolt, 0, 9.2,  8.5, g);
  if (axis === 'X') g.rotation.y = Math.PI / 2;
  if (axis === 'Z') g.rotation.x = Math.PI / 2;
  parent.add(g);
}
// Exact CNC4759 Flanged Brass/Copper T8 Nut (22 mm flange + 4 bolt holes + 10.2 mm boss)
function addFlangedBrassNut(x, y, z, axis, parent) {
  const g = new THREE.Group();
  g.position.set(x, y, z);
  cyl(11.0, 11.0, 3.5, 22, matBrass, 0, 0, -5, g, Math.PI / 2, 0); // 22 mm brass flange
  cyl(5.4,  5.4, 14.0, 18, matBrass, 0, 0,  0, g, Math.PI / 2, 0); // threaded barrel
  for (let a = 0; a < 4; a++) {
    const ang = (a * Math.PI) / 2 + Math.PI / 4;
    cyl(1.6, 1.6, 4.2, 8, matBolt, Math.cos(ang) * 8.0, Math.sin(ang) * 8.0, -5, g, Math.PI / 2, 0);
  }
  if (axis === 'X') g.rotation.y = Math.PI / 2;
  if (axis === 'Z') g.rotation.x = Math.PI / 2;
  parent.add(g);
}
// REAL 3D Trapezoidal T8 Lead Screw Geometry (6.0 mm root core + 8.0 mm 3D trapezoidal ridges every 2.0 mm!)
const matScrewRoot = new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: 0.4, metalness: 0.85 });
const ridgePts = [
  new THREE.Vector2(3.0, -0.82),
  new THREE.Vector2(4.0, -0.42),
  new THREE.Vector2(4.0,  0.42),
  new THREE.Vector2(3.0,  0.82),
];
const ridgeGeo = new THREE.LatheGeometry(ridgePts, 20);

function addThreadedT8(len, axis, x, y, z, parent) {
  const g = new THREE.Group();
  g.position.set(x, y, z);
  // Inner root cylinder (6.0 mm dia)
  const core = new THREE.Mesh(new THREE.CylinderGeometry(3.05, 3.05, len, 18), matScrewRoot);
  core.castShadow = true; core.receiveShadow = true;
  g.add(core);
  // Real 3D trapezoidal thread ridges every 2.0 mm (T8 pitch = 2 mm!) with slight helical slant
  const pitch = 2.0;
  const count = Math.floor((len - 4) / pitch);
  const inst = new THREE.InstancedMesh(ridgeGeo, matSteel, count);
  const d = new THREE.Object3D();
  for (let i = 0; i < count; i++) {
    const pos = -len * 0.5 + 2.5 + i * pitch;
    d.position.set(0, pos, 0);
    d.rotation.set(0.08, 0, 0); // subtle helical lead angle!
    d.updateMatrix();
    inst.setMatrixAt(i, d.matrix);
  }
  inst.castShadow = true;
  g.add(inst);
  if (axis === 'Y') g.rotation.x = Math.PI / 2;
  if (axis === 'X') g.rotation.z = Math.PI / 2;
  parent.add(g);
}

// Triangular 20-Series Cast L-Bracket (for high-load base & gantry joints)
const triShape = new THREE.Shape();
triShape.moveTo(0, 0); triShape.lineTo(20, 0); triShape.lineTo(20, 4.5); triShape.lineTo(4.5, 20); triShape.lineTo(0, 20); triShape.closePath();
const bracketGeo = new THREE.ExtrudeGeometry(triShape, { depth: 17, bevelEnabled: false });
bracketGeo.translate(0, 0, -8.5);
function addCornerBracket(x, y, z, rx = 0, ry = 0, rz = 0, parent = frameGrp) {
  const g = new THREE.Group();
  g.position.set(x, y, z);
  g.rotation.set(rx, ry, rz);
  const body = new THREE.Mesh(bracketGeo, matBracket);
  body.castShadow = true; body.receiveShadow = true;
  g.add(body);
  cyl(2.8, 2.8, 3.2, 10, matBolt, 11.5, 2.5, 0, g, 0, 0);
  cyl(2.8, 2.8, 3.2, 10, matBolt, 2.5, 11.5, 0, g, 0, Math.PI / 2);
  parent.add(g);
}
// Inside Hidden L-Connector (for flush tight-clearance joints)
function addHiddenL(x, y, z, rx = 0, ry = 0, rz = 0, parent = frameGrp) {
  const g = new THREE.Group();
  g.position.set(x, y, z);
  g.rotation.set(rx, ry, rz);
  box(25, 4.7, 9.5, matSteel, 12.5, 2.35, 0, g);
  box(4.7, 26, 9.5, matSteel, 2.35, 13.0, 0, g);
  cyl(2.2, 2.2, 3.0, 10, matBolt, 17, 5.2, 0, g, 0, 0);
  cyl(2.2, 2.2, 3.0, 10, matBolt, 5.2, 18, 0, g, 0, Math.PI / 2);
  parent.add(g);
}

const loader = new STLLoader();
const loadSTL = (name) => new Promise((res, rej) => loader.load('/stl/' + name, res, undefined, rej));

Promise.all([
  loadSTL('T_slot_2020_rail_200mm.stl'),
  loadSTL('Delrin_V_wheel.stl'),
  loadSTL('MT0134_gantry_plate.stl'),
]).then(([railGeo, wheelGeo, plateGeo]) => {
  railGeo.computeVertexNormals();
  wheelGeo.computeVertexNormals();
  plateGeo.computeVertexNormals();
  wheelGeo.translate(0, 0, -5.45);
  plateGeo.translate(0, 0, -1.5);

  function addRail2020(len, axis, x, y, z, parent) {
    const m = new THREE.Mesh(railGeo, matAlu);
    m.scale.set(len / 200.0, 1, 1);
    if (axis === 'Z') m.rotation.y = Math.PI / 2;
    if (axis === 'Y') m.rotation.z = Math.PI / 2;
    m.position.set(x, y, z);
    m.castShadow = true; m.receiveShadow = true;
    parent.add(m);
  }
  function addWheel(x, y, z, axis, spacerDir, spacerLen, parent) {
    const m = new THREE.Mesh(wheelGeo, matDelrin);
    if (axis === 'X') m.rotation.y = Math.PI / 2;
    if (axis === 'Y') m.rotation.x = Math.PI / 2;
    m.position.set(x, y, z);
    m.castShadow = true;
    parent.add(m);
    const rx = axis === 'Z' ? Math.PI / 2 : 0;
    const rz = axis === 'X' ? Math.PI / 2 : 0;
    cyl(3.0, 3.0, 12.5 + spacerLen, 12, matSteel,
        x + (axis === 'X' ? spacerDir * spacerLen * 0.5 : 0),
        y + (axis === 'Y' ? spacerDir * spacerLen * 0.5 : 0),
        z + (axis === 'Z' ? spacerDir * spacerLen * 0.5 : 0), parent, rx, rz);
    if (spacerLen > 0.5) {
      cyl(4.5, 4.5, spacerLen, 6, matBracket,
          x + (axis === 'X' ? spacerDir * (5.5 + spacerLen * 0.5) : 0),
          y + (axis === 'Y' ? spacerDir * (5.5 + spacerLen * 0.5) : 0),
          z + (axis === 'Z' ? spacerDir * (5.5 + spacerLen * 0.5) : 0), parent, rx, rz);
    }
  }
  function addPlate(x, y, z, parent, sx = 1.0, sy = 1.0) {
    const m = new THREE.Mesh(plateGeo, matPlate);
    m.scale.set(sx, sy, 1.4);
    m.position.set(x, y, z);
    m.castShadow = true; m.receiveShadow = true;
    parent.add(m);
  }

  // ========== 1. LEAN SINGLE-2020 FRAME (split cleanly into baseGrp + gantryGrp for true CAD Exploded View!) ==========
  addRail2020(280, 'Z', -160, 10, 0, baseGrp);
  addRail2020(280, 'Z',  160, 10, 0, baseGrp);
  addRail2020(300, 'X', 0, 10,  130, baseGrp);
  addRail2020(300, 'X', 0, 10, -130, baseGrp);
  addRail2020(240, 'Z', -75, 10, 0, baseGrp);
  addRail2020(240, 'Z',  75, 10, 0, baseGrp);

  addCornerBracket(-150, 10,  120, -Math.PI / 2, 0, 0, baseGrp);
  addCornerBracket( 150, 10,  120, -Math.PI / 2, 0, Math.PI / 2, baseGrp);
  addCornerBracket(-150, 10, -120,  Math.PI / 2, 0, 0, baseGrp);
  addCornerBracket( 150, 10, -120,  Math.PI / 2, 0, -Math.PI / 2, baseGrp);
  addHiddenL(-65, 10,  120, -Math.PI / 2, 0, 0, baseGrp);
  addHiddenL( 65, 10,  120, -Math.PI / 2, 0, Math.PI / 2, baseGrp);
  addHiddenL(-65, 10, -120,  Math.PI / 2, 0, 0, baseGrp);
  addHiddenL( 65, 10, -120,  Math.PI / 2, 0, -Math.PI / 2, baseGrp);

  const GZ = -78;
  addRail2020(215, 'Y', -160, 127.5, GZ, gantryGrp);
  addRail2020(215, 'Y',  160, 127.5, GZ, gantryGrp);
  addCornerBracket(-160, 20, GZ + 10, 0, -Math.PI / 2, 0, gantryGrp);
  addCornerBracket(-160, 20, GZ - 10, 0,  Math.PI / 2, 0, gantryGrp);
  addCornerBracket( 160, 20, GZ + 10, 0, -Math.PI / 2, 0, gantryGrp);
  addCornerBracket( 160, 20, GZ - 10, 0,  Math.PI / 2, 0, gantryGrp);

  addRail2020(300, 'X', 0, 195, GZ, gantryGrp);
  addHiddenL(-150, 185, GZ, 0, 0, -Math.PI / 2, gantryGrp);
  addHiddenL( 150, 185, GZ, 0, Math.PI, -Math.PI / 2, gantryGrp);
  addHiddenL(-150, 205, GZ, 0, 0, 0, gantryGrp);
  addHiddenL( 150, 205, GZ, 0, Math.PI, 0, gantryGrp);

  // ========== 2. Y-BED DUAL OPENBUILDS GANTRY PLATES (4 V-WHEELS PER 2020 Y-RAIL!) ==========
  for (const rx of [-75, 75]) {
    const bp = new THREE.Mesh(plateGeo, matPlate);
    bp.rotation.x = Math.PI / 2;
    bp.scale.set(1.0, 1.0, 1.4);
    bp.position.set(rx, 24, 0);
    bp.castShadow = true; bp.receiveShadow = true;
    bedGrp.add(bp);
    // 4x Delrin V-Wheels pinching BOTH sides (+-20 mm) of each 2020 Y-rail!
    addWheel(rx - 20, 10, -22, 'Y', +1, 8, bedGrp);
    addWheel(rx + 20, 10, -22, 'Y', +1, 8, bedGrp);
    addWheel(rx - 20, 10,  22, 'Y', +1, 8, bedGrp);
    addWheel(rx + 20, 10,  22, 'Y', +1, 8, bedGrp);
  }

  addPlate(0, 195, -4, xCarrGrp, 1.0, 1.0);
  addWheel(-22, 215, -20, 'Z', +1, 9, xCarrGrp);
  addWheel( 22, 215, -20, 'Z', +1, 9, xCarrGrp);
  addWheel(-22, 175, -20, 'Z', +1, 9, xCarrGrp);
  addWheel( 22, 175, -20, 'Z', +1, 9, xCarrGrp);
  addRail2020(150, 'Y', 0, 182, 8, xCarrGrp);

  // Z-Carriage Quick-Swap Base Plate (front face at Z = +34, cleanly in front of Z T8 nut!)
  addPlate(0, 160, 32, zCarrGrp, 0.92, 0.85);
  addWheel(-20, 178, 8, 'Z', +1, 17, zCarrGrp);
  addWheel( 20, 178, 8, 'Z', +1, 17, zCarrGrp);
  addWheel(-20, 142, 8, 'Z', +1, 17, zCarrGrp);
  addWheel( 20, 142, 8, 'Z', +1, 17, zCarrGrp);
  // 4x Quick-Swap Knurled M5 Thumbscrews on front of Z-plate!
  for (const tx of [-22, 22]) for (const ty of [144, 176]) {
    cyl(4.2, 4.2, 7, 14, matThumb, tx, ty, 38, zCarrGrp, Math.PI / 2, 0);
  }
});

// ========== DRIVES: 3x NEMA 17 + Exact Duino.lk CNC4759 T8 Lead Screw Sets (KP08 + Helical Coupler + Flanged Brass Nut) ==========
// Y-Axis (300 mm T8 screw, KP08 pillow bearings at BOTH ends, helical coupler at NEMA 17!)
addNema17(0, 10, -162, 'Y', yDriveGrp);
addHelicalCoupler(0, 10, -126, 'Y', yDriveGrp);
addKP08(0, 10, -104, 'Y', yDriveGrp);
addThreadedT8(255, 'Y', 0, 10, 0, yDriveGrp);
addKP08(0, 10,  118, 'Y', yDriveGrp);

// X-Axis (300 mm T8 screw, KP08 pillow bearings on CNC aluminum L-shelves bolted to BOTH 2020 uprights!)
addNema17(-188, 195, -60, 'X', xDriveGrp);
addHelicalCoupler(-152, 195, -60, 'X', xDriveGrp);
addKP08(-136, 195, -60, 'X', xDriveGrp, -1);
addThreadedT8(300, 'X', 0, 195, -60, xDriveGrp);
addKP08( 136, 195, -60, 'X', xDriveGrp, +1);

// Y-Bed Plate + Exact Flanged Brass T8 Nut + 100x150 mm PCB
addFlangedBrassNut(0, 10, 0, 'Y', bedGrp);
box(20, 16, 16, matAluDark, 0, 19, -5, bedGrp);
box(200, 6, 180, matBed, 0, 28, 0, bedGrp);
box(100, 2.0, 150, matCopper,  0, 32.0, 0, bedGrp);
box(99,  0.3, 149, matDryFilm, 0, 33.2, 0, bedGrp);
for (const cx of [-52, 52]) for (const cz of [-72, 72]) box(12, 4, 12, matAluDark, cx, 33, cz, bedGrp);
// 2x 3.0 mm Stainless Registration Dowel Pins on Y-Bed (X = 0, Z = +-68 mm) for <0.05 mm Copper/Drill/Mask alignment!
cyl(1.5, 1.5, 12, 14, matSteel, 0, 35, -68, bedGrp);
cyl(1.5, 1.5, 12, 14, matSteel, 0, 35,  68, bedGrp);

// X-Carriage Flanged Brass Nut + Z-Axis NEMA 17 + Threaded T8 Screw + KP08 Bearing
// Bottom Z-plate (Y=101..107) & KP08 (Y=82..102) sit cleanly BELOW the lowest Z-carriage V-wheel edge (Y=114 at zPos=0)!
addFlangedBrassNut(0, 195, -2, 'X', xCarrGrp);
box(48, 6, 38, matAluDark, 0, 259, 16, xCarrGrp);
box(56, 6, 38, matAluDark, 0, 104, 16, xCarrGrp);
addNema17(0, 282, 24, 'Z', xCarrGrp);
addHelicalCoupler(0, 246, 24, 'Z', xCarrGrp);
addThreadedT8(160, 'Z', 0, 168, 24, xCarrGrp);
addKP08(0, 92, 24, 'Z', xCarrGrp);
addFlangedBrassNut(0, 160, 24, 'Z', zCarrGrp);

// ========== MODULE 1: PCB DRILL HEAD (775 + 42mm Clamp + ER11 + 0.8mm Bit) ==========
box(60, 44, 5, matAluDark, 0, 160, 36.5, modDrill);
box(54, 24, 34, matClamp, 0, 146, 50, modDrill);
cyl(21, 21, 66, 24, matSpindle, 0, 132, 58, modDrill);
cyl(8, 8, 20, 18, matCollet, 0, 89, 58, modDrill);
cyl(10, 10, 12, 6, matCollet, 0, 76, 58, modDrill);
cyl(0.8, 0.4, 22, 10, matSteel, 0, 60, 58, modDrill);

// ========== MODULE 2: UV CURE HEAD (U-Shaped Drop-Down Cradle centered at EXACT Z = 0.0 mm over PCB bed!) ==========
const UV_CX = 0, UV_CY = 64, UV_CZ = 58; // Local +58 + xCarrGrp(-58) = EXACT 0.0 mm world Z!
// Quick-swap flange bolted to Z-plate (Z = +36, Y = 160)
box(60, 44, 5, matAluDark, 0, 160, 36.5, modUV);
// U-shaped drop-down arms: step out to +46, drop cleanly below Z-block, reach UV_CZ = +58 (exact 0.0 world Z!)
for (const sx of [-26, 26]) {
  box(6, 10, 14, matAlu, sx, 152, 42, modUV);   // upper step-out
  box(6, 80, 10, matAlu, sx, 117, 46, modUV);   // vertical drop leg
  box(6, 8,  26, matAlu, sx, 77.5, 54, modUV);  // lower horizontal U-foot sitting flush on top of cover!
}
// Cross-bar tying both U-legs together on top of the protective back cover!
box(58, 5, 16, matAluDark, UV_CX, UV_CY + 13.5, UV_CZ, modUV);
for (const bx of [-22, 22]) {
  cyl(2.4, 2.4, 7, 10, matThumb, UV_CX + bx, UV_CY + 15.5, UV_CZ, modUV);
}

// Protective 3D-Printed Back Cover + Side UV Eye-Shield Skirt (158 x 188 x 16 mm)
const matCover = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.55, metalness: 0.18 });
const matVent  = new THREE.MeshStandardMaterial({ color: 0x090d16, roughness: 0.9 });
const matRedSw = new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.4 });
// Solid top shell covering all 16 resistors & solder joints (sits at UV_CY + 10)
box(158, 3.0, 188, matCover, UV_CX, UV_CY + 10, UV_CZ, modUV);
// 4 perimeter skirt walls (enclose resistors + extend 5 mm below dotboard as UV eye shield!)
box(158, 16, 4, matCover, UV_CX, UV_CY + 3.5, UV_CZ - 92, modUV);
box(158, 16, 4, matCover, UV_CX, UV_CY + 3.5, UV_CZ + 92, modUV);
box(4, 16, 180, matCover, UV_CX - 77, UV_CY + 3.5, UV_CZ, modUV);
box(4, 16, 180, matCover, UV_CX + 77, UV_CY + 3.5, UV_CZ, modUV);
// Cooling vent slots along left & right top edges of the cover
for (let v = -3; v <= 3; v++) {
  box(26, 0.8, 3.5, matVent, UV_CX - 50, UV_CY + 11.4, UV_CZ + v * 18, modUV);
  box(26, 0.8, 3.5, matVent, UV_CX + 50, UV_CY + 11.4, UV_CZ + v * 18, modUV);
}
// 12V DC Barrel Jack + Red Rocker Switch on front-right corner of cover
box(11, 7, 14, matBolt,  UV_CX + 62, UV_CY + 14.5, UV_CZ + 74, modUV);
box(10, 5, 14, matRedSw, UV_CX + 44, UV_CY + 13.5, UV_CZ + 74, modUV);
// 4x Corner M3 Cover Screws
for (const cx of [-72, 72]) for (const cz of [-86, 86]) {
  cyl(2.2, 2.2, 2.5, 10, matSteel, UV_CX + cx, UV_CY + 11.8, UV_CZ + cz, modUV);
}

// 150 x 180 mm Dotboard tucked safely inside the protective back cover!
box(150, 2.0, 180, matDotboard, UV_CX, UV_CY, UV_CZ, modUV);
const ledInst  = new THREE.InstancedMesh(new THREE.CylinderGeometry(1.5, 1.5, 4.5, 10), matUVLed, 48);
const beamInst = new THREE.InstancedMesh(new THREE.ConeGeometry(22, 72, 14, 1, true), matBeam, 48);
const dummy = new THREE.Object3D();
let li = 0;
for (let c = 0; c < 6; c++) {
  const x = UV_CX + (c - 2.5) * 20.32;
  for (let r = 0; r < 8; r++) {
    const z = UV_CZ + (r - 3.5) * 20.32;
    dummy.position.set(x, UV_CY - 3, z);  dummy.updateMatrix(); ledInst.setMatrixAt(li, dummy.matrix);
    dummy.position.set(x, UV_CY - 40, z); dummy.updateMatrix(); beamInst.setMatrixAt(li, dummy.matrix);
    li++;
  }
}
modUV.add(ledInst, beamInst);
for (let s = 0; s < 16; s++) {
  box(7.5, 2.4, 2.4, matResistor, -65 + (s % 8) * 18.5, UV_CY + 2.2, UV_CZ + (s < 8 ? -80 : 80), modUV);
}

// ========== MODULE 3: HOT LAMINATION ROLLER (105 C Silicone Fuser Roller + Spring Fork, exact Z = 0.0 mm!) ==========
const LAM_CZ = 58; // Local +58 + xCarrGrp(-58) = EXACT 0.0 mm world Z!
const LAM_CY = 61; // Roller bottom at Y = 61 - 12 = 49 -> touches PCB (Y=33) cleanly at zPos = 0 (yOff = -16)!
const matSilicone = new THREE.MeshStandardMaterial({ color: 0xea580c, roughness: 0.42, metalness: 0.08 });
const matSpring   = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.3,  metalness: 0.85 });
const matHeater   = new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xdc2626, emissiveIntensity: 1.1 });

// Quick-swap vertical flange on Z-plate (Z = +36.5, Y = 160, front face at Z = +39)
box(60, 44, 5, matAluDark, 0, 160, 36.5, modLam);
// Solid CNC horizontal yoke spanning cleanly from flange (Z=39) over fork tops (Z=66) — ZERO overlap!
box(138, 8, 27, matAlu, 0, 152, 52.5, modLam);
// 2x CNC vertical gusset ribs bracing the yoke to the quick-swap flange (bolted flush!)
for (const gx of [-24, 24]) {
  box(5, 22, 22, matAluDark, gx, 167, 50, modLam);
  cyl(2.2, 2.2, 6, 10, matBolt, gx, 174, 38, modLam, Math.PI / 2, 0);
}
// 2x Vertical spring-loaded side fork legs seated cleanly UNDER the yoke (Y = 61..148) + M5 top bolts!
for (const sx of [-64, 64]) {
  box(10, 87, 16, matAluDark, sx, 104.5, LAM_CZ, modLam);
  cyl(2.8, 2.8, 4.5, 10, matBolt, sx, 157.5, LAM_CZ, modLam); // M5 socket bolt fastening fork to yoke!
  // Visible coil compression spring on guide rod above each roller bearing block
  cyl(4.2, 4.2, 24, 12, matSpring, sx, 116, LAM_CZ, modLam);
  // Bearing pillow block at roller axle
  box(11, 16, 18, matBracket, sx, LAM_CY, LAM_CZ, modLam);
}
// Radiant ceramic 105 C heater bar hooded right above the silicone roller
box(122, 8, 16, matAluDark, 0, LAM_CY + 18, LAM_CZ, modLam);
box(114, 3, 6,  matHeater,  0, LAM_CY + 13.5, LAM_CZ, modLam);
// 120 mm wide x 24 mm OD Orange Silicone Pressure Roller (rotates live with Y-bed!)
const lamRoller = new THREE.Group();
lamRoller.position.set(0, LAM_CY, LAM_CZ);
cyl(12, 12, 118, 28, matSilicone, 0, 0, 0, lamRoller, 0, Math.PI / 2);
cyl(4,  4,  138, 16, matSteel,    0, 0, 0, lamRoller, 0, Math.PI / 2);
// Subtle longitudinal stripe so you can see the roller physically spinning!
box(118, 1.5, 2.2, matHandle, 0, 11.8, 0, lamRoller);
modLam.add(lamRoller);

// Active Toolhead Switching (Drill / UV Cure / Hot Laminate)
let activeMod = 'drill';
function setModule(m) {
  activeMod = m;
  modDrill.visible = (m === 'drill');
  modUV.visible    = (m === 'uv');
  modLam.visible   = (m === 'lam');
  document.getElementById('mDrill').className = m === 'drill' ? 'active' : '';
  document.getElementById('mUV').className    = m === 'uv'    ? 'active uv' : '';
  document.getElementById('mLam').className   = m === 'lam'   ? 'active lam' : '';
  if (m === 'uv') {
    toolGlow.color.setHex(0xa855f7); toolGlow.intensity = 2.6;
    zPos = 35; zSlider.value = '35'; zVal.textContent = '35 mm';
  } else if (m === 'lam') {
    toolGlow.color.setHex(0xf97316); toolGlow.intensity = 1.6;
    xPos = 0; xSlider.value = '0'; xVal.textContent = '0 mm';
    zPos = 0; zSlider.value = '0'; zVal.textContent = '0 mm';
  } else {
    toolGlow.intensity = 0;
  }
  updateAxes();
}

let xPos = 0, yPos = 0, zPos = 25, expFrac = 0, autoDemo = true, t = 0;
function updateAxes() {
  const e = expFrac;
  // Full CAD Exploded View: every subassembly separates cleanly along its real assembly axis (ZERO clipping!)
  baseGrp.position.set(0, 0, 0);
  yDriveGrp.position.set(0, 0, -e * 85);                 // Y-drive slides cleanly backward
  bedGrp.position.set(0, e * 48, yPos + e * 65);         // Y-bed lifts UP & forward off the Y-rails!
  gantryGrp.position.set(0, e * 65, -e * 35);            // Gantry uprights + X-bridge lift UP off base!
  xDriveGrp.position.set(-e * 75, e * 65, -e * 35);      // X-drive slides cleanly left out of gantry!
  xCarrGrp.position.set(xPos, e * 95, -58 + e * 25);     // X-carriage + Z-rail lift UP & forward!
  zCarrGrp.position.set(0, (zPos - 16), e * 45);         // Z-carriage slides forward off Z-rail (always >7 mm above bottom Z-plate!)
  modDrill.position.z = e * 60;                          // Active quick-swap toolhead detaches off thumbscrews!
  modUV.position.z    = e * 60;
  modLam.position.z   = e * 60;
  toolGlow.position.set(xPos, 62 + (zPos - 16) + e * 95, e * 130);
  lamRoller.rotation.x = -yPos / 12.0;
}

const xSlider = document.getElementById('xSlider'), xVal = document.getElementById('xVal');
const ySlider = document.getElementById('ySlider'), yVal = document.getElementById('yVal');
const zSlider = document.getElementById('zSlider'), zVal = document.getElementById('zVal');
const expSlider = document.getElementById('expSlider'), expVal = document.getElementById('expVal');
const btnDemo = document.getElementById('btnDemo');

expSlider.oninput = () => { expFrac = Number(expSlider.value) / 100; expVal.textContent = expSlider.value + '%'; updateAxes(); };

document.getElementById('mDrill').onclick = () => setModule('drill');
document.getElementById('mUV').onclick    = () => setModule('uv');
document.getElementById('mLam').onclick   = () => setModule('lam');

document.querySelectorAll('#hud .row button').forEach(btn => {
  btn.onclick = () => {
    const k = btn.dataset.k;
    const on = !btn.classList.contains('on');
    btn.classList.toggle('on', on);
    btn.textContent = on ? 'Shown' : 'Hidden';
    toggles[k].forEach(g => g.visible = on);
  };
});

function stopDemo() {
  if (autoDemo) { autoDemo = false; btnDemo.textContent = 'Auto-Demo: OFF (Manual Jog)'; }
}
xSlider.oninput = () => { stopDemo(); xPos = Number(xSlider.value); xVal.textContent = xPos + ' mm'; updateAxes(); };
ySlider.oninput = () => { stopDemo(); yPos = Number(ySlider.value); yVal.textContent = yPos + ' mm'; updateAxes(); };
zSlider.oninput = () => { stopDemo(); zPos = Number(zSlider.value); zVal.textContent = zPos + ' mm'; updateAxes(); };
btnDemo.onclick = () => { autoDemo = !autoDemo; btnDemo.textContent = autoDemo ? 'Auto-Demo: ON' : 'Auto-Demo: OFF (Manual Jog)'; };

function setView(px, py, pz, tx = 0, ty = 95, tz = 0) {
  camera.position.set(px, py, pz);
  controls.target.set(tx, ty, tz);
  controls.update();
}
document.getElementById('vIso').onclick   = () => setView(300, 235, 340, 0, 95, 0);
document.getElementById('vFront').onclick = () => setView(0, 130, 390, 0, 100, 0);
document.getElementById('vSide').onclick  = () => setView(390, 125, 0, 0, 100, 0);
document.getElementById('vHead').onclick  = () => setView(130, 185, 175, xPos, 150, 35);

setModule('drill');

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

(function animate() {
  requestAnimationFrame(animate);
  if (autoDemo) {
    t += 0.018;
    if (activeMod === 'uv') {
      // Smooth slow UV scanning sweep across the PCB at fixed exposure height!
      xPos = Math.round(Math.sin(t * 0.4) * 20);
      yPos = Math.round(Math.sin(t * 0.6) * 45);
      zPos = 35;
    } else if (activeMod === 'lam') {
      // Steady full-length hot lamination roll across the entire 150 mm PCB!
      xPos = 0;
      yPos = Math.round(Math.sin(t * 0.65) * 72);
      zPos = 0;
    } else {
      // Grid move + plunge for Drill or Solder!
      xPos = Math.round(Math.sin(t) * 48);
      yPos = Math.round(Math.sin(t * 0.5) * 52);
      const plunge = Math.max(0, Math.sin(t * 2.2) - 0.55) / 0.45;
      zPos = Math.round(28 - plunge * 25);
    }
    xSlider.value = String(xPos); xVal.textContent = xPos + ' mm';
    ySlider.value = String(yPos); yVal.textContent = yPos + ' mm';
    zSlider.value = String(zPos); zVal.textContent = zPos + ' mm';
    updateAxes();
  }
  controls.update();
  renderer.render(scene, camera);
})();
</script>
</body>
</html>
"""

class Handler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith("/stl/"):
            fname = os.path.basename(self.path[5:])
            fpath = os.path.join(STL_DIR, fname)
            if os.path.isfile(fpath):
                with open(fpath, "rb") as f:
                    data = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.end_headers()
        self.wfile.write(HTML.encode("utf-8"))
    def log_message(self, fmt, *args):
        pass

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8892)
    p.add_argument("--no-open", action="store_true")
    args = p.parse_args()

    socketserver.TCPServer.allow_reuse_address = True
    httpd = socketserver.TCPServer(("127.0.0.1", args.port), Handler)
    url = f"http://127.0.0.1:{args.port}/"
    print(f"Modular 2020 V-Slot PCB Machine Viewer running at {url}", flush=True)
    if not args.no_open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
