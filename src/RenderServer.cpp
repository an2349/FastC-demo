#include "RenderServer.h"
#include <sstream>
#include <cstdio>
#include <cstring>
#include <algorithm>

// ============================================================
// HTML page với Three.js 3D viewer + Debug panel
// ============================================================
static const char* HTML_3D_VIEWER = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>FastC - WiFi Sensing 3D Viewer</title>
<style>
  body { margin: 0; overflow: hidden; font-family: Arial, sans-serif; background: #1a1a2e; }
  #info {
    position: absolute; top: 10px; left: 10px; color: white;
    background: rgba(0,0,0,0.7); padding: 10px 16px; border-radius: 8px;
    font-size: 14px; z-index: 100; pointer-events: none;
  }
  #stats {
    position: absolute; bottom: 10px; left: 10px; color: #aaa;
    background: rgba(0,0,0,0.5); padding: 6px 12px; border-radius: 6px;
    font-size: 12px; z-index: 100; pointer-events: none;
  }
  #legend {
    position: absolute; bottom: 10px; right: 10px; color: white;
    background: rgba(0,0,0,0.6); padding: 8px 14px; border-radius: 6px;
    font-size: 12px; z-index: 100;
  }
  #debug-panel {
    position: absolute; top: 10px; right: 10px; color: #0f0;
    background: rgba(0,0,0,0.85); padding: 10px 14px; border-radius: 8px;
    font-size: 11px; z-index: 200; font-family: monospace;
    max-width: 380px; max-height: 60vh; overflow-y: auto; pointer-events: auto;
  }
  #debug-panel h3 {
    margin: 0 0 6px 0; color: #fff; font-size: 13px;
    border-bottom: 1px solid #333; padding-bottom: 4px;
  }
  #debug-panel .log-entry {
    color: #8f8; margin: 2px 0; padding: 2px 4px;
    border-left: 2px solid #484; word-break: break-all;
  }
  #debug-panel .log-entry.warn { color: #ff8; border-left-color: #aa8; }
  #debug-panel .log-entry.error { color: #f88; border-left-color: #a44; }
  .dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 4px; }
  #toggle-debug {
    position: absolute; top: 10px; right: 10px; z-index: 300;
    background: rgba(0,0,0,0.6); color: #aaa; border: 1px solid #555;
    padding: 4px 10px; border-radius: 4px; cursor: pointer; font-size: 11px;
    pointer-events: auto;
  }
  #toggle-debug:hover { background: rgba(255,255,255,0.1); color: #fff; }
  #clear-debug {
    background: none; border: 1px solid #444; color: #888; cursor: pointer;
    float: right; font-size: 10px; border-radius: 3px; padding: 1px 6px;
  }
  #clear-debug:hover { background: rgba(255,255,255,0.1); color: #fff; }
</style>
</head>
<body>
<div id="info">🧠 FastC — WiFi Sensing  <span id="person-info">Chờ dữ liệu...</span></div>
<div id="stats">FPS: <span id="fps">0</span> | Persons: <span id="pcount">0</span> | Nodes: <span id="ncount">0</span>/3</div>
<div id="legend">
  <div><span class="dot" style="background:#ff4444;"></span> Person</div>
  <div><span class="dot" style="background:#44ff88;"></span> Node ESP32</div>
  <div><span class="dot" style="background:#ffaa00;"></span> Signal peak</div>
</div>

<button id="toggle-debug">📊 Debug</button>
<div id="debug-panel" style="display:none;">
  <div style="display:flex;justify-content:space-between;align-items:center;">
    <h3 style="margin:0;">📡 Debug Log</h3>
    <button id="clear-debug">Clear</button>
  </div>
  <div id="debug-log"></div>
</div>

<script type="importmap">
{
  "imports": {
    "three": "https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
    "three/addons/": "https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"
  }
}
</script>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { CSS2DRenderer, CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';

// === Debug logger ===
function debugLog(msg, type = 'info') {
  const panel = document.getElementById('debug-log');
  if (!panel) return;
  const div = document.createElement('div');
  div.className = 'log-entry' + (type === 'warn' ? ' warn' : type === 'error' ? ' error' : '');
  const t = new Date().toLocaleTimeString();
  div.textContent = `[${t}] ${msg}`;
  panel.appendChild(div);
  panel.scrollTop = panel.scrollHeight;
  while (panel.children.length > 200) panel.removeChild(panel.firstChild);
}

// === Toggle debug panel ===
document.getElementById('toggle-debug').addEventListener('click', () => {
  const panel = document.getElementById('debug-panel');
  panel.style.display = panel.style.display === 'none' ? 'block' : 'none';
});
document.getElementById('clear-debug').addEventListener('click', () => {
  document.getElementById('debug-log').innerHTML = '';
});

// === Scene setup ===
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1a1a2e);

const camera = new THREE.PerspectiveCamera(60, window.innerWidth/window.innerHeight, 0.1, 100);
camera.position.set(8, 6, 8);
camera.lookAt(0, 0, 0);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
document.body.appendChild(renderer.domElement);

const labelRenderer = new CSS2DRenderer();
labelRenderer.setSize(window.innerWidth, window.innerHeight);
labelRenderer.domElement.style.position = 'absolute';
labelRenderer.domElement.style.top = '0';
labelRenderer.domElement.style.left = '0';
labelRenderer.domElement.style.pointerEvents = 'none';
document.body.appendChild(labelRenderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.05;
controls.target.set(0, 0, 0);
controls.maxPolarAngle = Math.PI / 2.1;

// === Lighting ===
const ambientLight = new THREE.AmbientLight(0x404060, 0.5);
scene.add(ambientLight);

const dirLight = new THREE.DirectionalLight(0xffffff, 1.2);
dirLight.position.set(5, 12, 8);
dirLight.castShadow = true;
scene.add(dirLight);

const fillLight = new THREE.DirectionalLight(0x4488ff, 0.3);
fillLight.position.set(-5, 3, -5);
scene.add(fillLight);

// === Floor grid ===
const gridHelper = new THREE.GridHelper(12, 20, 0x4488ff, 0x3355aa);
gridHelper.position.y = -0.01;
scene.add(gridHelper);

const floorGeo = new THREE.PlaneGeometry(12, 12);
const floorMat = new THREE.MeshStandardMaterial({
  color: 0x1a1a3e, transparent: true, opacity: 0.3, side: THREE.DoubleSide
});
const floor = new THREE.Mesh(floorGeo, floorMat);
floor.rotation.x = -Math.PI / 2;
floor.position.y = 0;
floor.receiveShadow = true;
scene.add(floor);

// Room border
const wallMat = new THREE.LineBasicMaterial({ color: 0x3355aa, transparent: true, opacity: 0.2 });
const roomSize = 6;
const roomPoints = [
  [-roomSize, 0, -roomSize], [ roomSize, 0, -roomSize],
  [ roomSize, 0,  roomSize], [-roomSize, 0,  roomSize],
  [-roomSize, 0, -roomSize]
];
const roomGeo = new THREE.BufferGeometry().setFromPoints(
  roomPoints.map(p => new THREE.Vector3(p[0], 0, p[2]))
);
const roomLine = new THREE.Line(roomGeo, wallMat);
scene.add(roomLine);

// === ESP32 Node markers (lấy vị trí từ server API, label là số 1/2/3) ===
const nodePositions = [];
const nodeMeshes = [];
const nodeLabels = [];
const nodeGroups = [];

async function initNodes() {
  try {
    const res = await fetch('/api/v1/nodes');
    const data = await res.json();
    if (data && data.nodes) {
      data.nodes.forEach((n, idx) => {
        nodePositions.push({ x: n.x, z: n.z });
        createNodeMarker(idx, n.x, n.z);
      });
      debugLog(`Loaded ${data.nodes.length} node positions from server`);
    }
  } catch(e) {
    // Fallback positions
    [[0,0],[3,0],[1.5,2.6]].forEach((p, idx) => {
      nodePositions.push({ x: p[0], z: p[1] });
      createNodeMarker(idx, p[0], p[1]);
    });
  }
}

function createNodeMarker(idx, x, z) {
  const group = new THREE.Group();
  group.position.set(x, 0.15, z);

  const geo = new THREE.SphereGeometry(0.18, 12, 12);
  const mat = new THREE.MeshStandardMaterial({
    color: 0x44ff88, emissive: 0x44ff88, emissiveIntensity: 0.3
  });
  const mesh = new THREE.Mesh(geo, mat);
  group.add(mesh);
  scene.add(group);
  nodeMeshes.push(mesh);

  const div = document.createElement('div');
  div.textContent = `${idx + 1}`;
  div.style.color = '#88ffaa';
  div.style.fontSize = '12px';
  div.style.fontWeight = 'bold';
  div.style.textShadow = '0 0 4px rgba(0,0,0,0.8)';
  div.style.background = 'rgba(0,0,0,0.4)';
  div.style.padding = '2px 6px';
  div.style.borderRadius = '4px';
  div.style.border = '1px solid rgba(68,255,136,0.3)';
  div.style.pointerEvents = 'none';
  const label = new CSS2DObject(div);
  label.position.set(x, 0.6, z);
  scene.add(label);
  nodeLabels.push(label);

  nodeGroups.push(group);
}

initNodes();

// === Wifi signal rings ===
const ringMeshes = [];
[0,1,2].forEach(() => {
  const geo = new THREE.RingGeometry(0.2, 0.35, 24);
  const mat = new THREE.MeshBasicMaterial({
    color: 0x44ff88, transparent: true, opacity: 0.2, side: THREE.DoubleSide
  });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.rotation.x = -Math.PI / 2;
  mesh.position.y = 0.02;
  mesh.visible = false;
  scene.add(mesh);
  ringMeshes.push(mesh);
});

// === COCO-17 skeleton definition ===
const BONES = [
  [5,7], [7,9], [6,8], [8,10],   // arms
  [5,11], [6,12],                 // shoulders→hips
  [11,13], [13,15], [12,14], [14,16], // legs
  [5,6], [11,12]                  // shoulders, hips
];

const KP_COLORS = [
  0xffffff,  // 0 nose
  0xff8888, 0xff8888,  // 1-2 eyes
  0xffaa88, 0xffaa88,  // 3-4 ears
  0x88ff88, 0x88ff88,  // 5-6 shoulders
  0x88ffaa, 0x88ffaa,  // 7-8 elbows
  0x88ffff, 0x88ffff,  // 9-10 wrists
  0xff88ff, 0xff88ff,  // 11-12 hips
  0xff88aa, 0xff88aa,  // 13-14 knees
  0xff8888, 0xff8888,  // 15-16 ankles
];

// === Person meshes ===
const personMeshes = [];
const personLabels = [];
const personTargets = [{x:0,z:0},{x:0,z:0},{x:0,z:0}];

// Skeleton meshes: mỗi person có 1 group containing 17 spheres (keypoints) + 12 lines (bones)
const personSkeletons = [];

for (let i = 0; i < 3; i++) {
  const bodyGeo = new THREE.CylinderGeometry(0.2, 0.25, 0.8, 8);
  const bodyMat = new THREE.MeshStandardMaterial({
    color: 0xff4444, emissive: 0xff4444, emissiveIntensity: 0.15
  });
  const body = new THREE.Mesh(bodyGeo, bodyMat);
  body.position.y = 0.4;
  body.castShadow = true;

  const headGeo = new THREE.SphereGeometry(0.12, 8, 8);
  const headMat = new THREE.MeshStandardMaterial({ color: 0xff6666 });
  const head = new THREE.Mesh(headGeo, headMat);
  head.position.y = 0.88;

  const group = new THREE.Group();
  group.add(body);
  group.add(head);
  group.visible = false;
  scene.add(group);
  personMeshes.push(group);

  const div = document.createElement('div');
  div.textContent = `Person ${i+1}`;
  div.style.color = '#ff6666';
  div.style.fontSize = '13px';
  div.style.fontWeight = 'bold';
  div.style.textShadow = '0 0 6px rgba(0,0,0,0.9), 0 0 3px rgba(0,0,0,0.5)';
  div.style.background = 'rgba(0,0,0,0.4)';
  div.style.padding = '2px 6px';
  div.style.borderRadius = '4px';
  div.style.border = '1px solid rgba(255,68,68,0.3)';
  const label = new CSS2DObject(div);
  label.position.y = 1.3;
  scene.add(label);
  personLabels.push(label);

  // === Tạo skeleton group ===
  const skelGroup = new THREE.Group();
  const kpMeshes = [];
  const boneMeshes = [];

  // 17 keypoint spheres
  for (let k = 0; k < 17; k++) {
    const sphere = new THREE.Mesh(
      new THREE.SphereGeometry(0.05, 6, 6),
      new THREE.MeshBasicMaterial({
        color: KP_COLORS[k],
        transparent: true,
        opacity: 0.85
      })
    );
    sphere.visible = false;
    skelGroup.add(sphere);
    kpMeshes.push(sphere);
  }

  // 12 bone lines
  const boneMat = new THREE.LineBasicMaterial({
    color: 0x88ff88,
    transparent: true,
    opacity: 0.5
  });
  for (let b = 0; b < BONES.length; b++) {
    const positions = new Float32Array(6);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    const line = new THREE.Line(geo, boneMat);
    line.visible = false;
    skelGroup.add(line);
    boneMeshes.push(line);
  }

  skelGroup.visible = false;
  scene.add(skelGroup);
  personSkeletons.push({ group: skelGroup, kpMeshes, boneMeshes });
}

// Debug circles cho degraded mode (1 node)
const debugCircles = [];
for (let i = 0; i < 3; i++) {
    const geo = new THREE.RingGeometry(0.05, 0.08, 48);
    const mat = new THREE.MeshBasicMaterial({
        color: 0xffaa00, transparent: true, opacity: 0.4, side: THREE.DoubleSide
    });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.rotation.x = -Math.PI / 2;
    mesh.visible = false;
    scene.add(mesh);
    debugCircles.push(mesh);
}

// === Signal peaks ===
const peakMeshes = [];
for (let i = 0; i < 10; i++) {
  const geo = new THREE.SphereGeometry(0.06, 8, 8);
  const mat = new THREE.MeshBasicMaterial({ color: 0xffaa00, transparent: true, opacity: 0.6 });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.visible = false;
  scene.add(mesh);
  peakMeshes.push(mesh);
}

// === Animation state ===
let frameCount = 0;
let lastFpsTime = 0;
let debugFetchCount = 0;
let lastRawData = '';

// === Fetch data from server ===
async function fetchPersons() {
  try {
    const res = await fetch('/api/v1/persons');
    if (!res.ok) return null;
    return await res.json();
  } catch(e) { return null; }
}

async function fetchPeaks() {
  try {
    const res = await fetch('/api/v1/peaks');
    if (!res.ok) return null;
    return await res.json();
  } catch(e) { return null; }
}

async function fetchDebug() {
  try {
    const res = await fetch('/api/v1/debug');
    if (!res.ok) return null;
    return await res.json();
  } catch(e) { return null; }
}

// === Update scene ===
async function updateScene() {
  const showDebug = document.getElementById('debug-panel').style.display !== 'none';
  const [data, peaksData, debugData] = await Promise.all([
    fetchPersons(),
    fetchPeaks(),
    showDebug ? fetchDebug() : Promise.resolve(null)
  ]);

  debugFetchCount++;
  if (debugData && (debugFetchCount % 3 === 0)) {
    lastRawData = JSON.stringify(debugData, null, 1).substring(0, 500);
  }

  const pCount = data ? Math.min(data.persons.length, 3) : 0;
  document.getElementById('pcount').textContent = pCount;

  if (pCount > 0) {
    let info = '';
    for (let i = 0; i < pCount; i++) {
      const p = data.persons[i];
      const px = Array.isArray(p.position) ? p.position[0] : p.position_x;
      const pz = Array.isArray(p.position) ? p.position[2] : p.position_z;

      personTargets[i].x += (px - personTargets[i].x) * 0.15;
      personTargets[i].z += (pz - personTargets[i].z) * 0.15;
      personMeshes[i].position.set(personTargets[i].x, 0, personTargets[i].z);
      personMeshes[i].visible = true;

      const score = Math.min(Math.max(p.motion_score / 100, 0), 1.0);
      const color = new THREE.Color(1.0, Math.max(1.0 - score, 0.2), Math.max(1.0 - score * 0.7, 0.2));
      personMeshes[i].children[0].material.color.copy(color);

      personLabels[i].position.set(personTargets[i].x, 1.3, personTargets[i].z);
      personLabels[i].element.textContent = `#${p.id} (${p.motion_score.toFixed(1)})`;
      personLabels[i].visible = true;

      const breathe = Math.sin(Date.now() * 0.003 + i * 1.5) * 0.03;
      personMeshes[i].position.y = breathe;
      info += `#${p.id} [${px.toFixed(2)}, ${pz.toFixed(2)}] score=${p.motion_score.toFixed(1)} `;

      // === Update skeleton from keypoints ===
      const kps = p.keypoints;
      if (kps && kps.length === 17) {
        const skel = personSkeletons[i];
        skel.group.position.set(personTargets[i].x, 0, personTargets[i].z);
        // Scale từ pixel → world: 200px ≈ 0.8m (chiều cao person)
        const scale = 0.8 / 200;

        // Compute centroid của keypoints để center the skeleton
        let cx = 0, cy = 0;
        for (let k = 0; k < 17; k++) {
          cx += kps[k].x;
          cy += kps[k].y;
        }
        cx /= 17;
        cy /= 17;

        // Render keypoints relative to centroid
        for (let k = 0; k < 17; k++) {
          if (kps[k].confidence > 0.25) {
            const wx = (kps[k].x - cx) * scale;
            const wy = 0.5 - (kps[k].y - cy) * scale; // center vertically at ~0.5m
            const wz = 0;
            skel.kpMeshes[k].position.set(wx, wy, wz);
            skel.kpMeshes[k].visible = true;
          } else {
            skel.kpMeshes[k].visible = false;
          }
        }

        // Render bones
        for (let b = 0; b < BONES.length; b++) {
          const [i1, i2] = BONES[b];
          if (kps[i1].confidence > 0.25 && kps[i2].confidence > 0.25) {
            const pos = skel.boneMeshes[b].geometry.attributes.position.array;
            pos[0] = (kps[i1].x - cx) * scale;
            pos[1] = 0.5 - (kps[i1].y - cy) * scale;
            pos[2] = 0;
            pos[3] = (kps[i2].x - cx) * scale;
            pos[4] = 0.5 - (kps[i2].y - cy) * scale;
            pos[5] = 0;
            skel.boneMeshes[b].geometry.attributes.position.needsUpdate = true;
            skel.boneMeshes[b].visible = true;
          } else {
            skel.boneMeshes[b].visible = false;
          }
        }
        skel.group.visible = true;
      } else {
        personSkeletons[i].group.visible = false;
      }
    }
    document.getElementById('person-info').textContent = info;
    for (let i = pCount; i < 3; i++) {
      personMeshes[i].visible = false;
      personLabels[i].visible = false;
      personSkeletons[i].group.visible = false;
    }
  } else {
    document.getElementById('person-info').textContent = 'Không có người';
    for (let i = 0; i < 3; i++) {
      personMeshes[i].visible = false;
      personLabels[i].visible = false;
      personSkeletons[i].group.visible = false;
    }
  }

  if (peaksData && peaksData.peaks) {
    const peaks = peaksData.peaks;
    for (let i = 0; i < Math.min(peaks.length, 10); i++) {
      peakMeshes[i].position.set(peaks[i].x, 0.05, peaks[i].z);
      peakMeshes[i].visible = true;
      peakMeshes[i].scale.set(0.5 + peaks[i].intensity * 0.5, 0.5 + peaks[i].intensity * 0.5, 0.5 + peaks[i].intensity * 0.5);
    }
    for (let i = peaks.length; i < 10; i++) peakMeshes[i].visible = false;
  } else {
    for (let i = 0; i < 10; i++) peakMeshes[i].visible = false;
  }

  if (data && data.debug_circles) {
    data.debug_circles.forEach((c, i) => {
      if (i >= debugCircles.length) return;
      debugCircles[i].position.set(c.node_x, 0.02, c.node_z);
      debugCircles[i].scale.set(c.radius, c.radius, 1);
      debugCircles[i].visible = true;
    });
    for (let i = data.debug_circles.length; i < 3; i++) debugCircles[i].visible = false;
  } else {
    debugCircles.forEach(c => c.visible = false);
  }

  // Cập nhật node visibility và đếm
  if (debugData) {
    const activeNodes = debugData.node_active ? debugData.node_active.filter(v => v === 1).length : 0;
    document.getElementById('ncount').textContent = activeNodes;
    if (debugData.node_active) {
      debugData.node_active.forEach((active, i) => {
        if (i < nodeGroups.length) {
          nodeGroups[i].visible = active === 1;
          nodeLabels[i].visible = active === 1;
        }
      });
    }
  }

  // Node ring animation
  const t = Date.now() * 0.001;
  nodePositions.forEach((np, i) => {
    if (nodeMeshes[i] && nodeGroups[i] && nodeGroups[i].visible) {
      nodeMeshes[i].material.emissiveIntensity = 0.3 + Math.sin(t * 2 + i) * 0.15;
    }
  });

  if (debugData && debugFetchCount % 5 === 0) {
    const nodes = debugData.nodes || [];
    const personsDebug = debugData.persons || [];
    let logLine = `📦 ${personsDebug.length} persons, ${nodes.length} nodes active`;
    if (personsDebug.length > 0) {
      personsDebug.forEach((p, i) => {
        logLine += ` | P${i}: id=${p.id} pos=(${p.position_x.toFixed(2)},${p.position_z.toFixed(2)}) score=${p.motion_score.toFixed(1)}`;
      });
    }
    if (nodes.length > 0) {
      nodes.forEach((n, i) => {
        logLine += ` | ${n.label}: (${n.x.toFixed(2)},${n.z.toFixed(2)})`;
      });
    }
    debugLog(logLine, 'info');
  }
}

// === Main loop ===
let lastUpdate = 0;
let updating = false;
function animate(time) {
  requestAnimationFrame(animate);
  frameCount++;
  if (time - lastFpsTime > 1000) {
    document.getElementById('fps').textContent = frameCount;
    frameCount = 0;
    lastFpsTime = time;
  }
  if (time - lastUpdate > 100 && !updating) {
    lastUpdate = time;
    updating = true;
    updateScene().finally(() => { updating = false; });
  }
  controls.update();
  renderer.render(scene, camera);
  labelRenderer.render(scene, camera);
}

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
  labelRenderer.setSize(window.innerWidth, window.innerHeight);
});

debugLog('FastC 3D Viewer initialized');
animate(0);
</script>
</body>
</html>
)rawliteral";

// ============================================================
// Helper: đọc chính xác N byte từ fd
// ============================================================
static bool read_exact(int fd, void* buf, size_t len) {
    size_t total = 0;
    while (total < len) {
        ssize_t n = read(fd, (uint8_t*)buf + total, len - total);
        if (n <= 0) return false;
        total += n;
    }
    return true;
}

// Kiểm tra điểm có trong phòng không
static bool in_room(double x, double z) {
    return x >= ROOM_MIN_X && x <= ROOM_MAX_X &&
           z >= ROOM_MIN_Z && z <= ROOM_MAX_Z;
}

// ============================================================
// Constructor / Destructor
// ============================================================
RenderServer::RenderServer(int pipe0, int pipe1, int pipe2)
    : server_fd(-1), running(false), person_count(0) {
    pipe_fds[0] = pipe0;
    pipe_fds[1] = pipe1;
    pipe_fds[2] = pipe2;

    node_x[0] = NODE_1_X; node_z[0] = NODE_1_Z;
    node_x[1] = NODE_2_X; node_z[1] = NODE_2_Z;
    node_x[2] = NODE_3_X; node_z[2] = NODE_3_Z;

    memset(node_active, 0, sizeof(node_active));
    memset(node_last_seen, 0, sizeof(node_last_seen));
    memset(person_count_per_node, 0, sizeof(person_count_per_node));
    memset(persons, 0, sizeof(persons));
    person_count = 0;

    nodes[0] = { node_x[0], node_z[0], "ESP32-1" };
    nodes[1] = { node_x[1], node_z[1], "ESP32-2" };
    nodes[2] = { node_x[2], node_z[2], "ESP32-3" };

    html_len = snprintf(html_page, sizeof(html_page), "%s", HTML_3D_VIEWER);
    if (html_len >= sizeof(html_page))
        html_len = sizeof(html_page) - 1;
}

RenderServer::~RenderServer() {
    stop();
}

// ============================================================
// Pipe reader thread: đọc dữ liệu từ 3 pipe
// ============================================================
void RenderServer::pipe_reader_thread(RenderServer* self, int pipe_idx) {
    while (self->running) {
        uint32_t msg_len = 0;
        if (!read_exact(self->pipe_fds[pipe_idx], &msg_len, 4)) break;
        if (msg_len == 0 || msg_len > 2048) continue;

        uint8_t buffer[2048];
        if (!read_exact(self->pipe_fds[pipe_idx], buffer, msg_len)) break;

        int num_persons = buffer[0];
        int offset = 1;

        std::lock_guard<std::mutex> lock(self->data_mutex);
        self->node_active[pipe_idx] = 1;
        self->node_last_seen[pipe_idx] = time(nullptr);
        self->person_count_per_node[pipe_idx] = 0;

        bool has_keypoints = false; // kiểm tra nếu pipe có keypoints

        for (int p = 0; p < num_persons && p < 3; p++) {
            // Minimum size: distance(8) + motion_score(8) + confidence(8) = 24
            if (offset + 24 > (int)msg_len) break;

            NodePerson np;
            memcpy(&np.distance,     buffer + offset, 8); offset += 8;
            memcpy(&np.motion_score, buffer + offset, 8); offset += 8;
            memcpy(&np.confidence,   buffer + offset, 8); offset += 8;

            self->node_persons[pipe_idx][p] = np;
            self->person_count_per_node[pipe_idx]++;

            // Kiểm tra xem pipe có gửi keypoints không (format mới: 24 + 408 + 32 = 464 bytes/person)
            if (offset + 440 > (int)msg_len) {
                // Format cũ: không có keypoints → set mặc định
                for (int k = 0; k < 17; k++) {
                    self->node_keypoints[pipe_idx][p][k].x = 0;
                    self->node_keypoints[pipe_idx][p][k].y = 0;
                    self->node_keypoints[pipe_idx][p][k].z = 0;
                    self->node_keypoints[pipe_idx][p][k].confidence = 0;
                }
                self->node_bboxes[pipe_idx][p][0] = 0;
                self->node_bboxes[pipe_idx][p][1] = 0;
                self->node_bboxes[pipe_idx][p][2] = 80;
                self->node_bboxes[pipe_idx][p][3] = 160;
                continue; // skip đọc keypoints, qua person tiếp theo
            }

            has_keypoints = true;

            // Đọc keypoints: 17 kp × (x, y, confidence) = 408 bytes
            for (int k = 0; k < 17; k++) {
                memcpy(&self->node_keypoints[pipe_idx][p][k].x, buffer + offset, 8); offset += 8;
                memcpy(&self->node_keypoints[pipe_idx][p][k].y, buffer + offset, 8); offset += 8;
                double kc = 0;
                memcpy(&kc, buffer + offset, 8); offset += 8; // confidence
                self->node_keypoints[pipe_idx][p][k].z = 0;
                self->node_keypoints[pipe_idx][p][k].confidence = kc;
            }

            // Đọc bbox: 4*8 = 32 bytes
            if (offset + 32 > (int)msg_len) break;
            memcpy(&self->node_bboxes[pipe_idx][p][0], buffer + offset, 8); offset += 8;
            memcpy(&self->node_bboxes[pipe_idx][p][1], buffer + offset, 8); offset += 8;
            memcpy(&self->node_bboxes[pipe_idx][p][2], buffer + offset, 8); offset += 8;
            memcpy(&self->node_bboxes[pipe_idx][p][3], buffer + offset, 8); offset += 8;
        }

        self->compute_positions();
    }

    std::lock_guard<std::mutex> lock(self->data_mutex);
    self->node_active[pipe_idx] = 0;
    self->person_count_per_node[pipe_idx] = 0;
}

// ============================================================
// HTTP Server
// ============================================================
void RenderServer::serve_http(int client_fd) {
    char buf[8192];
    ssize_t n = read(client_fd, buf, sizeof(buf) - 1);
    if (n <= 0) { close(client_fd); return; }
    buf[n] = 0;

    std::string request(buf);
    std::string method, path, body;

    size_t sp1 = request.find(' ');
    if (sp1 != std::string::npos) {
        method = request.substr(0, sp1);
        size_t sp2 = request.find(' ', sp1 + 1);
        if (sp2 != std::string::npos)
            path = request.substr(sp1 + 1, sp2 - sp1 - 1);
    }

    if (method == "POST") {
        size_t body_start = request.find("\r\n\r\n");
        if (body_start != std::string::npos)
            body = request.substr(body_start + 4);
    }

    if (path == "/api/v1/persons")           handle_api_persons(client_fd);
    else if (path == "/api/v1/peaks")        handle_api_peaks(client_fd);
    else if (path == "/api/v1/nodes" && method == "GET")  handle_api_nodes_get(client_fd);
    else if (path == "/api/v1/nodes" && method == "POST") handle_api_nodes_post(client_fd, body);
    else if (path == "/api/v1/debug")        handle_api_debug(client_fd);
    else if (path == "/" || path.empty()) {
        std::string header =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html; charset=utf-8\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Connection: close\r\n"
            "\r\n";
        std::string response = header + html_page;
        write(client_fd, response.c_str(), response.size());
    } else {
        const char* not_found = "HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nNot Found";
        write(client_fd, not_found, strlen(not_found));
    }

    close(client_fd);
}

void RenderServer::handle_api_persons(int client_fd) {
    std::lock_guard<std::mutex> lock(data_mutex);
    std::ostringstream json;
    json << "{\"type\":\"sensing_update\",\"timestamp\":" << time(nullptr);
    json << ",\"source\":\"esp32\",\"persons\":[";
    for (int i = 0; i < person_count; i++) {
        if (i > 0) json << ",";
        json << "{";
        json << "\"id\":" << persons[i].id << ",";
        json << "\"position\":[" << persons[i].position_x << ",0," << persons[i].position_z << "],";
        json << "\"position_x\":" << persons[i].position_x << ",";
        json << "\"position_z\":" << persons[i].position_z << ",";
        json << "\"motion_score\":" << persons[i].motion_score << ",";
        json << "\"confidence\":" << persons[i].confidence << ",";
        json << "\"keypoints\":[";
        for (int k = 0; k < 17; k++) {
            if (k > 0) json << ",";
            json << "{";
            json << "\"x\":" << persons[i].keypoints[k].x << ",";
            json << "\"y\":" << persons[i].keypoints[k].y << ",";
            json << "\"z\":" << persons[i].keypoints[k].z << ",";
            json << "\"confidence\":" << persons[i].keypoints[k].confidence;
            json << "}";
        }
        json << "],";
        json << "\"bbox\":[" << persons[i].bbox_x << "," << persons[i].bbox_y << ","
             << persons[i].bbox_w << "," << persons[i].bbox_h << "]";
        json << "}";
    }
    json << "]}";

    std::string body = json.str();
    std::string header = "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n";
    write(client_fd, header.c_str(), header.size());
    write(client_fd, body.c_str(), body.size());
}

void RenderServer::handle_api_peaks(int client_fd) {
    std::lock_guard<std::mutex> lock(data_mutex);
    std::ostringstream json;
    json << "{\"peaks\":[";
    for (int i = 0; i < person_count; i++) {
        if (i > 0) json << ",";
        json << "{\"x\":" << persons[i].position_x << ",\"z\":" << persons[i].position_z << ",\"intensity\":" << persons[i].confidence << "}";
    }
    json << "],\"grid_size\":[20,20]}";

    std::string body = json.str();
    std::string header = "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n";
    write(client_fd, header.c_str(), header.size());
    write(client_fd, body.c_str(), body.size());
}

void RenderServer::handle_api_nodes_get(int client_fd) {
    std::lock_guard<std::mutex> lock(node_mutex);
    std::ostringstream json;
    json << "{\"nodes\":[";
    for (int i = 0; i < 3; i++) {
        if (i > 0) json << ",";
        json << "{\"index\":" << i << ",\"x\":" << nodes[i].x << ",\"z\":" << nodes[i].z << ",\"label\":\"" << nodes[i].label << "\"}";
    }
    json << "]}";

    std::string body = json.str();
    std::string header = "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n";
    write(client_fd, header.c_str(), header.size());
    write(client_fd, body.c_str(), body.size());
}

void RenderServer::handle_api_nodes_post(int client_fd, const std::string& body) {
    std::lock_guard<std::mutex> lock(node_mutex);

    int idx = -1;
    double x = 0, z = 0;

    auto find_number = [&](const std::string& key) -> double {
        auto pos = body.find(key);
        if (pos == std::string::npos) return 0;
        pos = body.find(':', pos);
        if (pos == std::string::npos) return 0;
        pos++;
        while (pos < body.size() && (body[pos] == ' ' || body[pos] == '\t')) pos++;
        char* end = nullptr;
        return strtod(body.c_str() + pos, &end);
    };

    idx = (int)find_number("index");
    x = find_number("x");
    z = find_number("z");

    if (idx >= 0 && idx < 3) {
        nodes[idx].x = x;
        nodes[idx].z = z;
    }

    std::string resp = "{\"status\":\"ok\"}";
    std::string header = "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: " + std::to_string(resp.size()) + "\r\nConnection: close\r\n\r\n";
    write(client_fd, header.c_str(), header.size());
    write(client_fd, resp.c_str(), resp.size());
}

void RenderServer::handle_api_debug(int client_fd) {
    std::lock_guard<std::mutex> lock(data_mutex);
    std::lock_guard<std::mutex> lock_nodes(node_mutex);

    std::ostringstream json;
    json << "{";
    json << "\"timestamp\":" << time(nullptr) << ",";
    json << "\"person_count\":" << person_count << ",";

    time_t now = time(nullptr);
    int alive_report[3];
    for (int i = 0; i < 3; i++)
        alive_report[i] = (node_active[i] && (now - node_last_seen[i]) < NODE_STALE_TIMEOUT) ? 1 : 0;

    json << "\"node_active\":[" << alive_report[0] << "," << alive_report[1] << "," << alive_report[2] << "],";
    json << "\"persons\":[";
    for (int i = 0; i < person_count; i++) {
        if (i > 0) json << ",";
        json << "{\"id\":" << persons[i].id << ",\"position_x\":" << persons[i].position_x << ",\"position_z\":" << persons[i].position_z << ",\"motion_score\":" << persons[i].motion_score << ",\"confidence\":" << persons[i].confidence << ",\"keypoints\":[";
        for (int k = 0; k < 17; k++) {
            if (k > 0) json << ",";
            json << "{\"x\":" << persons[i].keypoints[k].x << ",\"y\":" << persons[i].keypoints[k].y << ",\"z\":" << persons[i].keypoints[k].z << ",\"confidence\":" << persons[i].keypoints[k].confidence << "}";
        }
        json << "],";
        json << "\"bbox\":[" << persons[i].bbox_x << "," << persons[i].bbox_y << ","
             << persons[i].bbox_w << "," << persons[i].bbox_h << "]";
        json << "}";
    }
    json << "],";
    json << "\"nodes\":[";
    for (int i = 0; i < 3; i++) {
        if (i > 0) json << ",";
        json << "{\"index\":" << i << ",\"x\":" << nodes[i].x << ",\"z\":" << nodes[i].z << ",\"label\":\"" << nodes[i].label << "\"}";
    }
    json << "]}";

    std::string body = json.str();
    std::string header = "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: " + std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n";
    write(client_fd, header.c_str(), header.size());
    write(client_fd, body.c_str(), body.size());
}

// ============================================================
// Trilateration
// ============================================================
bool RenderServer::trilaterate(
    double x1, double z1, double d1,
    double x2, double z2, double d2,
    double x3, double z3, double d3,
    double& out_x, double& out_z)
{
    double A = 2*(x2-x1), B = 2*(z2-z1);
    double C = d1*d1 - d2*d2 - x1*x1 + x2*x2 - z1*z1 + z2*z2;
    double D = 2*(x3-x1), E = 2*(z3-z1);
    double F = d1*d1 - d3*d3 - x1*x1 + x3*x3 - z1*z1 + z3*z3;

    double det = A*E - B*D;
    if (std::abs(det) < 1e-6) return false;

    out_x = (C*E - B*F) / det;
    out_z = (A*F - C*D) / det;
    return true;
}

// ============================================================
// Bilateration
// ============================================================
bool RenderServer::bilaterate(
    double x1, double z1, double d1,
    double x2, double z2, double d2,
    double& out_x1, double& out_z1,
    double& out_x2, double& out_z2)
{
    double dx = x2 - x1, dz = z2 - z1;
    double dist = std::sqrt(dx*dx + dz*dz);

    if (dist < 1e-6) return false;
    if (dist > d1 + d2 + 1e-6) return false;
    if (dist < std::abs(d1 - d2) - 1e-6) return false;

    double a = (d1*d1 - d2*d2 + dist*dist) / (2*dist);
    double h_sq = d1*d1 - a*a;
    if (h_sq < 0) h_sq = 0;
    double h = std::sqrt(h_sq);

    double mx = x1 + a*dx/dist;
    double mz = z1 + a*dz/dist;

    out_x1 = mx + h*dz/dist;
    out_z1 = mz - h*dx/dist;
    out_x2 = mx - h*dz/dist;
    out_z2 = mz + h*dx/dist;
    return true;
}

// ============================================================
// Compute positions — dùng distance từ mỗi node → trilateration
// Hỗ trợ tối đa 3 persons, match theo index
// ============================================================
void RenderServer::compute_positions() {
    time_t now = time(nullptr);

    bool alive[3];
    int alive_indices[3];
    int n_alive = 0;

    for (int i = 0; i < 3; i++) {
        alive[i] = node_active[i]
                && (now - node_last_seen[i]) < NODE_STALE_TIMEOUT
                && person_count_per_node[i] > 0
                && node_persons[i][0].confidence > CONFIDENCE_THRESHOLD;
        if (alive[i]) alive_indices[n_alive++] = i;
    }

    person_count = 0;
    if (n_alive == 0) return;

    // Xác định số persons tối đa từ tất cả node (dùng min của các node)
    int max_p = 3;
    for (int ni = 0; ni < n_alive; ni++) {
        int np = person_count_per_node[alive_indices[ni]];
        if (np < max_p) max_p = np;
    }

    // Với mỗi person index, tính position từ các node
    for (int pi = 0; pi < max_p && pi < 3; pi++) {
        double rx = 0, rz = 0;
        bool ok = false;
        double conf_scale = 1.0;

        if (n_alive >= 3) {
            ok = trilaterate(
                node_x[alive_indices[0]], node_z[alive_indices[0]], node_persons[alive_indices[0]][pi].distance,
                node_x[alive_indices[1]], node_z[alive_indices[1]], node_persons[alive_indices[1]][pi].distance,
                node_x[alive_indices[2]], node_z[alive_indices[2]], node_persons[alive_indices[2]][pi].distance,
                rx, rz);
        }

        if (!ok && n_alive >= 2) {
            double px1, pz1, px2, pz2;
            ok = bilaterate(
                node_x[alive_indices[0]], node_z[alive_indices[0]], node_persons[alive_indices[0]][pi].distance,
                node_x[alive_indices[1]], node_z[alive_indices[1]], node_persons[alive_indices[1]][pi].distance,
                px1, pz1, px2, pz2);

            if (ok) {
                bool in1 = in_room(px1, pz1);
                bool in2 = in_room(px2, pz2);
                if (in1 && !in2)      { rx = px1; rz = pz1; }
                else if (in2 && !in1) { rx = px2; rz = pz2; }
                else {
                    double d1 = px1*px1 + pz1*pz1;
                    double d2 = px2*px2 + pz2*pz2;
                    if (d1 < d2) { rx = px1; rz = pz1; }
                    else         { rx = px2; rz = pz2; }
                }
                conf_scale = 0.6;
            }
        }

        // Single node: ước lượng từ 1 distance duy nhất
        if (!ok && n_alive == 1) {
            int idx = alive_indices[0];
            double d = node_persons[idx][pi].distance;
            double nx = node_x[idx], nz = node_z[idx];

            double cx = 0, cz = 0;
            double dx = cx - nx, dz = cz - nz;
            double norm = std::sqrt(dx*dx + dz*dz);
            if (norm < 1e-6) { dx = 1; dz = 0; norm = 1; }

            rx = nx + dx/norm * std::min(d, 4.0);
            rz = nz + dz/norm * std::min(d, 4.0);

            rx = std::max(ROOM_MIN_X, std::min(ROOM_MAX_X, rx));
            rz = std::max(ROOM_MIN_Z, std::min(ROOM_MAX_Z, rz));

            // Phân tán persons khác nhau bằng offset nhỏ
            if (pi > 0) {
                double angle_offset = pi * 2.399;
                rx += std::cos(angle_offset) * 0.5;
                rz += std::sin(angle_offset) * 0.5;
            }

            ok = true;
            conf_scale = 0.3;
        }

        if (!ok) continue;

        // Average motion_score và confidence từ tất cả node
        double total_ms = 0, total_conf = 0;
        for (int ni = 0; ni < n_alive; ni++) {
            total_ms   += node_persons[alive_indices[ni]][pi].motion_score;
            total_conf += node_persons[alive_indices[ni]][pi].confidence;
        }

        persons[person_count].id           = person_count + 1;
        persons[person_count].position_x   = rx;
        persons[person_count].position_z   = rz;
        persons[person_count].motion_score = total_ms / n_alive;
        persons[person_count].confidence   = std::min((total_conf / n_alive) * conf_scale, 1.0);
        persons[person_count].active_nodes = n_alive;

        // Copy keypoints và bbox từ node đầu tiên còn alive
        int src_node = alive_indices[0];
        for (int k = 0; k < 17; k++) {
            persons[person_count].keypoints[k] = node_keypoints[src_node][pi][k];
        }
        persons[person_count].bbox_x = node_bboxes[src_node][pi][0];
        persons[person_count].bbox_y = node_bboxes[src_node][pi][1];
        persons[person_count].bbox_w = node_bboxes[src_node][pi][2];
        persons[person_count].bbox_h = node_bboxes[src_node][pi][3];

        person_count++;
    }
}

// ============================================================
// Start / Stop
// ============================================================
void RenderServer::start() {
    running = true;

    std::thread t0(&RenderServer::pipe_reader_thread, this, 0);
    std::thread t1(&RenderServer::pipe_reader_thread, this, 1);
    std::thread t2(&RenderServer::pipe_reader_thread, this, 2);
    t0.detach();
    t1.detach();
    t2.detach();

    server_fd = socket(AF_INET6, SOCK_STREAM, 0);
    if (server_fd < 0) { std::cerr << "[Render] Failed to create socket" << std::endl; return; }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    int off = 0;
    setsockopt(server_fd, IPPROTO_IPV6, IPV6_V6ONLY, &off, sizeof(off));

    struct sockaddr_in6 addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin6_family = AF_INET6;
    addr.sin6_addr = in6addr_any;
    addr.sin6_port = htons(RENDER_PORT);

    if (bind(server_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        std::cerr << "[Render] Failed to bind port " << RENDER_PORT << std::endl;
        close(server_fd); server_fd = -1; return;
    }

    if (listen(server_fd, RENDER_BACKLOG) < 0) {
        std::cerr << "[Render] Failed to listen" << std::endl;
        close(server_fd); server_fd = -1; return;
    }

    std::cout << "[Render] HTTP server started on http://0.0.0.0:" << RENDER_PORT << "/" << std::endl;

    while (running) {
        struct sockaddr_in6 client_addr;
        socklen_t addrlen = sizeof(client_addr);
        int client_fd = accept(server_fd, (struct sockaddr*)&client_addr, &addrlen);
        if (client_fd < 0) { if (!running) break; continue; }
        std::thread st(&RenderServer::serve_http, this, client_fd);
        st.detach();
    }

    if (server_fd >= 0) { close(server_fd); server_fd = -1; }
}

void RenderServer::stop() {
    running = false;
    if (server_fd >= 0) { close(server_fd); server_fd = -1; }
}