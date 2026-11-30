import * as THREE from 'three';
import { OrbitControls } from '/vendor/OrbitControls.js';
import {
  KIN,
  rawToAngles,
  anglesToRaw,
  forwardKinematics,
  solveIKAdaptive,
  generatePickAndPlacePath,
  classifyWorkspacePoint,
  computeAutoDurationSec,
} from '/kinematics.js';

// Coordinate mapping:
// Robot (+X forward, +Y left, +Z up) <-> Three.js (+X forward, +Y up, -Z left)
function robotToThree(x, y, z) {
  return new THREE.Vector3(x, z, -y);
}
function threeToRobot(v) {
  return { x: v.x, y: -v.z, z: v.y };
}

// ============================================================================
// Application State
// ============================================================================
const appState = {
  demoMode: true,
  connected: false,
  telemSupported: true,
  bus: false,
  armed: false,
  torque: true,
  fault: false,
  source: 0,
  validMask: 0,
  measured: [503, 1006, 599, 755, 800],
  target: [503, 1006, 599, 755, 800],
  effMin: [...KIN.DEFAULT_MIN],
  effMax: [...KIN.DEFAULT_MAX],
  displayRaw: [503, 1006, 599, 755, 800],
  clickMode: 'move', // 'move' | 'pick' | 'place'
  zSlice: 20,
  pitch: -40,
  hoverSol: null,
  hoverPoint: null,
  // Local simulator animation state (Demo mode)
  simAnim: null,
  simPPQueue: [],
};

// ============================================================================
// DOM Elements
// ============================================================================
const el = {
  stateBadge: document.getElementById('state-badge'),
  busBadge: document.getElementById('bus-badge'),
  telemMode: document.getElementById('telem-mode'),
  portSelect: document.getElementById('port-select'),
  btnRefreshPorts: document.getElementById('btn-refresh-ports'),
  btnConnect: document.getElementById('btn-connect'),
  chkDemo: document.getElementById('chk-demo'),
  chkPoll: document.getElementById('chk-poll'),
  btnScan: document.getElementById('btn-scan'),
  btnArm: document.getElementById('btn-arm'),
  btnStop: document.getElementById('btn-stop'),
  btnDisarm: document.getElementById('btn-disarm'),
  btnTorqueOff: document.getElementById('btn-torque-off'),
  btnTorqueOn: document.getElementById('btn-torque-on'),
  btnGripOpen: document.getElementById('btn-grip-open'),
  btnGripClose: document.getElementById('btn-grip-close'),
  rngGrip: document.getElementById('rng-grip'),
  lblGrip: document.getElementById('lbl-grip'),
  btnGripSet: document.getElementById('btn-grip-set'),
  modeMove: document.getElementById('mode-move'),
  modePick: document.getElementById('mode-pick'),
  modePlace: document.getElementById('mode-place'),
  chkAutoClick: document.getElementById('chk-auto-click'),
  rngZSlice: document.getElementById('rng-z-slice'),
  lblZSlice: document.getElementById('lbl-z-slice'),
  rngPitch: document.getElementById('rng-pitch'),
  lblPitch: document.getElementById('lbl-pitch'),
  inX: document.getElementById('in-x'),
  inY: document.getElementById('in-y'),
  inZ: document.getElementById('in-z'),
  inP: document.getElementById('in-p'),
  btnGoIK: document.getElementById('btn-go-ik'),
  btnGoHome: document.getElementById('btn-go-home'),
  btnGoStand: document.getElementById('btn-go-stand'),
  ppX1: document.getElementById('pp-x1'),
  ppY1: document.getElementById('pp-y1'),
  ppZ1: document.getElementById('pp-z1'),
  ppP1: document.getElementById('pp-p1'),
  ppX2: document.getElementById('pp-x2'),
  ppY2: document.getElementById('pp-y2'),
  ppZ2: document.getElementById('pp-z2'),
  ppP2: document.getElementById('pp-p2'),
  lblZClear: document.getElementById('lbl-zclear'),
  ppStatus: document.getElementById('pp-status'),
  btnRunPP: document.getElementById('btn-run-pp'),
  visHSlice: document.getElementById('vis-hslice'),
  visVSlice: document.getElementById('vis-vslice'),
  visCloud: document.getElementById('vis-cloud'),
  visGhost: document.getElementById('vis-ghost'),
  rawVals: [0, 1, 2, 3, 4].map((i) => document.getElementById(`raw-${i}`)),
  fkStats: document.getElementById('fk-stats'),
  logBox: document.getElementById('log-box'),
  btnClearLog: document.getElementById('btn-clear-log'),
  inCmd: document.getElementById('in-cmd'),
  btnSendCmd: document.getElementById('btn-send-cmd'),
  hoverStatus: document.getElementById('hover-status'),
  canvasHost: document.getElementById('canvas-host'),
};

function appendLog(text, kind = 'rx') {
  const div = document.createElement('div');
  div.className = `log-${kind}`;
  div.textContent = kind === 'tx' ? `> ${text}` : text;
  el.logBox.appendChild(div);
  while (el.logBox.childElementCount > 250) {
    el.logBox.removeChild(el.logBox.firstChild);
  }
  el.logBox.scrollTop = el.logBox.scrollHeight;
}

// ============================================================================
// Three.js Scene Setup
// ============================================================================
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(45, 1, 1, 3000);
camera.position.set(340, 290, 340);

const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
el.canvasHost.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.target.set(60, 80, 0);
controls.maxDistance = 1200;
controls.minDistance = 90;

scene.add(new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 1.05));
const dirLight = new THREE.DirectionalLight(0xffffff, 1.25);
dirLight.position.set(220, 420, 260);
scene.add(dirLight);
const backLight = new THREE.DirectionalLight(0x38bdf8, 0.45);
backLight.position.set(-250, 150, -250);
scene.add(backLight);

// Floor grid (at robot Z = 0)
const floorGrid = new THREE.GridHelper(700, 35, 0x334155, 0x1e293b);
scene.add(floorGrid);

// Robot Coordinate Axes at Origin: +X forward (Red), +Y left (Green -> -Z three), +Z up (Blue -> +Y three)
const axesGroup = new THREE.Group();
const addAxisArrow = (dir, len, color) => {
  axesGroup.add(new THREE.ArrowHelper(dir.normalize(), new THREE.Vector3(0, 0.5, 0), len, color, 12, 6));
};
addAxisArrow(new THREE.Vector3(1, 0, 0), 80, 0xef4444);  // +X
addAxisArrow(new THREE.Vector3(0, 0, -1), 80, 0x22c55e); // +Y
addAxisArrow(new THREE.Vector3(0, 1, 0), 95, 0x3b82f6);  // +Z
scene.add(axesGroup);

// ============================================================================
// Articulated 3D Robot Arm Builder (Live + Ghost)
// ============================================================================
function createRobotRig(isGhost = false) {
  const matBase = new THREE.MeshStandardMaterial({
    color: isGhost ? 0x38bdf8 : 0x1e293b,
    roughness: 0.55,
    metalness: 0.3,
    transparent: isGhost,
    opacity: isGhost ? 0.35 : 1.0,
  });
  const matLink1 = new THREE.MeshStandardMaterial({
    color: isGhost ? 0x38bdf8 : 0x0284c7,
    roughness: 0.4,
    metalness: 0.35,
    transparent: isGhost,
    opacity: isGhost ? 0.38 : 1.0,
  });
  const matLink2 = new THREE.MeshStandardMaterial({
    color: isGhost ? 0x38bdf8 : 0x38bdf8,
    roughness: 0.35,
    metalness: 0.3,
    transparent: isGhost,
    opacity: isGhost ? 0.38 : 1.0,
  });
  const matJoint = new THREE.MeshStandardMaterial({
    color: isGhost ? 0x7dd3fc : 0xf59e0b,
    roughness: 0.35,
    metalness: 0.5,
    transparent: isGhost,
    opacity: isGhost ? 0.45 : 1.0,
  });
  const matGrip = new THREE.MeshStandardMaterial({
    color: isGhost ? 0x38bdf8 : 0xe2e8f0,
    roughness: 0.4,
    metalness: 0.4,
    transparent: isGhost,
    opacity: isGhost ? 0.38 : 1.0,
  });

  const root = new THREE.Group();

  // Fixed pedestal ring on floor
  const pedestal = new THREE.Mesh(new THREE.CylinderGeometry(42, 46, 12, 32), matBase);
  pedestal.position.y = 6;
  root.add(pedestal);

  // J1 rotating turntable (around +Y_three = +Z_robot)
  const j1Pivot = new THREE.Group();
  root.add(j1Pivot);

  const column = new THREE.Mesh(new THREE.CylinderGeometry(24, 30, KIN.H_BASE - 12, 24), matBase);
  column.position.y = 12 + (KIN.H_BASE - 12) / 2;
  j1Pivot.add(column);

  // J2 Shoulder pivot at (0, H_BASE, 0), rotates around +Z_three
  const j2Pivot = new THREE.Group();
  j2Pivot.position.set(0, KIN.H_BASE, 0);
  j1Pivot.add(j2Pivot);

  const j2Drum = new THREE.Mesh(new THREE.CylinderGeometry(16, 16, 36, 20), matJoint);
  j2Drum.rotation.x = Math.PI / 2;
  j2Pivot.add(j2Drum);

  // Upper arm L1 = 120 mm along +X
  const link1 = new THREE.Mesh(new THREE.BoxGeometry(KIN.L1, 18, 22), matLink1);
  link1.position.set(KIN.L1 / 2, 0, 0);
  j2Pivot.add(link1);

  // J3 Elbow pivot at (L1, 0, 0)
  const j3Pivot = new THREE.Group();
  j3Pivot.position.set(KIN.L1, 0, 0);
  j2Pivot.add(j3Pivot);

  const j3Drum = new THREE.Mesh(new THREE.CylinderGeometry(14, 14, 32, 20), matJoint);
  j3Drum.rotation.x = Math.PI / 2;
  j3Pivot.add(j3Drum);

  // Forearm L2 = 120 mm along +X
  const link2 = new THREE.Mesh(new THREE.BoxGeometry(KIN.L2, 15, 18), matLink2);
  link2.position.set(KIN.L2 / 2, 0, 0);
  j3Pivot.add(link2);

  // J4 Wrist pivot at (L2, 0, 0)
  const j4Pivot = new THREE.Group();
  j4Pivot.position.set(KIN.L2, 0, 0);
  j3Pivot.add(j4Pivot);

  const j4Drum = new THREE.Mesh(new THREE.CylinderGeometry(12, 12, 26, 18), matJoint);
  j4Drum.rotation.x = Math.PI / 2;
  j4Pivot.add(j4Drum);

  // Wrist-to-TCP bracket (L3 = 95 mm)
  const wristStem = new THREE.Mesh(new THREE.BoxGeometry(KIN.L3 - 34, 12, 16), matGrip);
  wristStem.position.set((KIN.L3 - 34) / 2, 0, 0);
  j4Pivot.add(wristStem);

  const palm = new THREE.Mesh(new THREE.BoxGeometry(10, 14, 48), matGrip);
  palm.position.set(KIN.L3 - 34, 0, 0);
  j4Pivot.add(palm);

  const fingerLeft = new THREE.Mesh(new THREE.BoxGeometry(34, 8, 5), matGrip);
  fingerLeft.position.set(KIN.L3 - 12, 0, -18);
  j4Pivot.add(fingerLeft);

  const fingerRight = new THREE.Mesh(new THREE.BoxGeometry(34, 8, 5), matGrip);
  fingerRight.position.set(KIN.L3 - 12, 0, 18);
  j4Pivot.add(fingerRight);

  // TCP marker sphere at exact (L3, 0, 0)
  const tcpDot = new THREE.Mesh(
    new THREE.SphereGeometry(isGhost ? 4.5 : 5, 14, 14),
    new THREE.MeshBasicMaterial({ color: isGhost ? 0x38bdf8 : 0xfacc15 })
  );
  tcpDot.position.set(KIN.L3, 0, 0);
  j4Pivot.add(tcpDot);

  function setRaw5(raw5) {
    const { theta1, alpha2, theta3, theta4 } = rawToAngles(raw5);
    j1Pivot.rotation.y = theta1 * KIN.DEG_TO_RAD;
    j2Pivot.rotation.z = alpha2 * KIN.DEG_TO_RAD;
    j3Pivot.rotation.z = theta3 * KIN.DEG_TO_RAD;
    j4Pivot.rotation.z = theta4 * KIN.DEG_TO_RAD;

    const gRaw = Math.max(350, Math.min(1023, raw5[4] ?? 800));
    const halfGap = 3 + ((gRaw - 350) / 450) * 21; // ~6mm closed .. ~48mm open
    fingerLeft.position.z = -halfGap - 2.5;
    fingerRight.position.z = halfGap + 2.5;
  }

  function setGhostStyle(mode) {
    if (!isGhost) return;
    const color = mode === 'adaptive' ? 0xf59e0b : mode === 'invalid' ? 0xef4444 : 0x38bdf8;
    matLink1.color.setHex(color);
    matLink2.color.setHex(color);
    matGrip.color.setHex(color);
    tcpDot.material.color.setHex(color);
  }

  return { root, setRaw5, setGhostStyle };
}

const liveArm = createRobotRig(false);
scene.add(liveArm.root);

const ghostArm = createRobotRig(true);
scene.add(ghostArm.root);

// ============================================================================
// Workspace & Dead Zone Visualizations
// ============================================================================

// 1. Horizontal Z-Slice (Interactive Heatmap Plane + Hit Mesh)
const SLICE_RANGE = 350; // -350..+350 mm
const SLICE_RES = 175;   // 4 mm per texel
const hSliceCanvas = document.createElement('canvas');
hSliceCanvas.width = SLICE_RES;
hSliceCanvas.height = SLICE_RES;
const hSliceCtx = hSliceCanvas.getContext('2d');
const hSliceTex = new THREE.CanvasTexture(hSliceCanvas);
hSliceTex.magFilter = THREE.LinearFilter;
hSliceTex.minFilter = THREE.LinearFilter;

const hSliceMesh = new THREE.Mesh(
  new THREE.PlaneGeometry(SLICE_RANGE * 2, SLICE_RANGE * 2),
  new THREE.MeshBasicMaterial({ map: hSliceTex, transparent: true, opacity: 0.72, side: THREE.DoubleSide, depthWrite: false })
);
hSliceMesh.rotation.x = -Math.PI / 2;
hSliceMesh.position.y = appState.zSlice;
scene.add(hSliceMesh);

function updateHorizontalSliceTexture() {
  const img = hSliceCtx.createImageData(SLICE_RES, SLICE_RES);
  const data = img.data;
  const z = appState.zSlice;
  const pitch = appState.pitch;
  const minL = appState.effMin;
  const maxL = appState.effMax;
  const step = (SLICE_RANGE * 2) / (SLICE_RES - 1);

  for (let py = 0; py < SLICE_RES; py++) {
    // Canvas top (py=0) maps to Three -Z (+Y_robot) or +Z (-Y_robot):
    // PlaneGeometry rotated -PI/2 around X puts local +Y along Three -Z (= +Y_robot).
    // Canvas py=0 is UV.y=1 (top of texture = local +Y = +Y_robot).
    const robotY = SLICE_RANGE - py * step;
    for (let px = 0; px < SLICE_RES; px++) {
      const robotX = -SLICE_RANGE + px * step;
      const cls = classifyWorkspacePoint(robotX, robotY, z, pitch, minL, maxL);
      const idx = (py * SLICE_RES + px) * 4;
      if (cls === 1) {
        data[idx] = 34; data[idx + 1] = 197; data[idx + 2] = 94; data[idx + 3] = 145; // Green
      } else if (cls === 2) {
        data[idx] = 245; data[idx + 1] = 158; data[idx + 2] = 11; data[idx + 3] = 135; // Amber
      } else if (cls === 3) {
        data[idx] = 239; data[idx + 1] = 68; data[idx + 2] = 68; data[idx + 3] = 195; // Dead core red
      } else if (cls === 4) {
        data[idx] = 220; data[idx + 1] = 50; data[idx + 2] = 47; data[idx + 3] = 115; // Joint limit dead zone
      } else {
        data[idx] = 15; data[idx + 1] = 23; data[idx + 2] = 42; data[idx + 3] = 18; // Out of reach
      }
    }
  }
  hSliceCtx.putImageData(img, 0, 0);
  hSliceTex.needsUpdate = true;
  hSliceMesh.position.y = z;
}

// 2. Vertical (R, Z) Cross-Section Plane along current theta1
const V_R_MIN = 0;
const V_R_MAX = 350;
const V_Z_MIN = -40;
const V_Z_MAX = 340;
const V_W = 110;
const V_H = 120;
const vSliceCanvas = document.createElement('canvas');
vSliceCanvas.width = V_W;
vSliceCanvas.height = V_H;
const vSliceCtx = vSliceCanvas.getContext('2d');
const vSliceTex = new THREE.CanvasTexture(vSliceCanvas);
vSliceTex.magFilter = THREE.LinearFilter;

const vSliceGroup = new THREE.Group();
const vSliceMesh = new THREE.Mesh(
  new THREE.PlaneGeometry(V_R_MAX - V_R_MIN, V_Z_MAX - V_Z_MIN),
  new THREE.MeshBasicMaterial({ map: vSliceTex, transparent: true, opacity: 0.72, side: THREE.DoubleSide, depthWrite: false })
);
vSliceMesh.position.set((V_R_MIN + V_R_MAX) / 2, (V_Z_MIN + V_Z_MAX) / 2, 0);
vSliceGroup.add(vSliceMesh);
vSliceGroup.visible = false;
scene.add(vSliceGroup);

function updateVerticalSliceTexture(theta1Deg) {
  const img = vSliceCtx.createImageData(V_W, V_H);
  const data = img.data;
  const rad = theta1Deg * KIN.DEG_TO_RAD;
  const c1 = Math.cos(rad);
  const s1 = Math.sin(rad);

  for (let py = 0; py < V_H; py++) {
    const z = V_Z_MAX - (py / (V_H - 1)) * (V_Z_MAX - V_Z_MIN);
    for (let px = 0; px < V_W; px++) {
      const r = V_R_MIN + (px / (V_W - 1)) * (V_R_MAX - V_R_MIN);
      const cls = classifyWorkspacePoint(r * c1, r * s1, z, appState.pitch, appState.effMin, appState.effMax);
      const idx = (py * V_W + px) * 4;
      if (cls === 1) {
        data[idx] = 34; data[idx + 1] = 197; data[idx + 2] = 94; data[idx + 3] = 155;
      } else if (cls === 2) {
        data[idx] = 245; data[idx + 1] = 158; data[idx + 2] = 11; data[idx + 3] = 140;
      } else if (cls === 3 || cls === 4) {
        data[idx] = 239; data[idx + 1] = 68; data[idx + 2] = 68; data[idx + 3] = 150;
      } else {
        data[idx] = 15; data[idx + 1] = 23; data[idx + 2] = 42; data[idx + 3] = 14;
      }
    }
  }
  vSliceCtx.putImageData(img, 0, 0);
  vSliceTex.needsUpdate = true;
  vSliceGroup.rotation.y = rad;
}

// 3. Volumetric 3D Workspace Point Cloud + Dead Core Geometry
const workspace3DGroup = new THREE.Group();
scene.add(workspace3DGroup);

// Dead zone core: r_w < 5mm cylinder + d < 30mm inner sphere at shoulder (0, H_BASE, 0)
const deadCoreMat = new THREE.MeshBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.25, depthWrite: false });
const deadCylinder = new THREE.Mesh(new THREE.CylinderGeometry(KIN.RW_MIN, KIN.RW_MIN, 320, 16), deadCoreMat);
deadCylinder.position.y = 140;
workspace3DGroup.add(deadCylinder);

const deadInnerSphere = new THREE.Mesh(new THREE.SphereGeometry(KIN.D_MIN, 20, 16), deadCoreMat);
deadInnerSphere.position.set(0, KIN.H_BASE, 0);
workspace3DGroup.add(deadInnerSphere);

// Outer wrist sphere wireframe (d = 238.5 mm singularity boundary)
const outerWristWire = new THREE.Mesh(
  new THREE.SphereGeometry(KIN.D_MAX, 24, 16),
  new THREE.MeshBasicMaterial({ color: 0x38bdf8, wireframe: true, transparent: true, opacity: 0.08 })
);
outerWristWire.position.set(0, KIN.H_BASE, 0);
workspace3DGroup.add(outerWristWire);

let cloudPoints = null;
function rebuildWorkspace3DCloud() {
  if (cloudPoints) {
    workspace3DGroup.remove(cloudPoints);
    cloudPoints.geometry.dispose();
  }
  const positions = [];
  const colors = [];
  const minL = appState.effMin;
  const maxL = appState.effMax;

  // Sample (r, z) in vertical half-plane and sweep valid J1 angles
  const t1Min = Math.max(-180, (KIN.ZERO_RAW[0] - maxL[0]) / KIN.SCALE[0]);
  const t1Max = Math.min(180, (KIN.ZERO_RAW[0] - minL[0]) / KIN.SCALE[0]);

  for (let r = 35; r <= 335; r += 22) {
    for (let z = -10; z <= 325; z += 22) {
      const testSol = solveIKAdaptive(r, 0, z, appState.pitch, minL, maxL);
      if (!testSol.ok) continue;
      // Keep mostly outer envelope or sparse interior to avoid visual clutter
      const nearBoundary = testSol.d > 205 || testSol.d < 55 || z < 15 || z > 275;
      if (!nearBoundary && ((r + z) % 44 !== 0)) continue;

      const col = testSol.adapted ? new THREE.Color(0xf59e0b) : new THREE.Color(0x38bdf8);
      for (let t1 = t1Min; t1 <= t1Max; t1 += 18) {
        const rad = t1 * KIN.DEG_TO_RAD;
        const v = robotToThree(r * Math.cos(rad), r * Math.sin(rad), z);
        positions.push(v.x, v.y, v.z);
        colors.push(col.r, col.g, col.b);
      }
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  const mat = new THREE.PointsMaterial({ size: 4.0, vertexColors: true, transparent: true, opacity: 0.42, depthWrite: false });
  cloudPoints = new THREE.Points(geo, mat);
  workspace3DGroup.add(cloudPoints);
}

// Hover crosshair + Pick/Place markers + U-shaped 3D trajectory line
const hoverMarker = new THREE.Mesh(
  new THREE.RingGeometry(4, 7.5, 24),
  new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide })
);
hoverMarker.rotation.x = -Math.PI / 2;
hoverMarker.visible = false;
scene.add(hoverMarker);

const pickMarker = new THREE.Mesh(
  new THREE.SphereGeometry(5.5, 16, 16),
  new THREE.MeshBasicMaterial({ color: 0x22c55e })
);
scene.add(pickMarker);

const placeMarker = new THREE.Mesh(
  new THREE.SphereGeometry(5.5, 16, 16),
  new THREE.MeshBasicMaterial({ color: 0xf43f5e })
);
scene.add(placeMarker);

let ppPathLine = null;
function updatePickPlacePreview() {
  const x1 = parseFloat(el.ppX1.value) || 0;
  const y1 = parseFloat(el.ppY1.value) || 0;
  const z1 = parseFloat(el.ppZ1.value) || 0;
  const p1 = parseFloat(el.ppP1.value);
  const x2 = parseFloat(el.ppX2.value) || 0;
  const y2 = parseFloat(el.ppY2.value) || 0;
  const z2 = parseFloat(el.ppZ2.value) || 0;
  const p2 = parseFloat(el.ppP2.value);

  pickMarker.position.copy(robotToThree(x1, y1, z1));
  placeMarker.position.copy(robotToThree(x2, y2, z2));

  const pitch1 = Number.isFinite(p1) ? p1 : appState.pitch;
  const pitch2 = Number.isFinite(p2) ? p2 : appState.pitch;
  const res = generatePickAndPlacePath(x1, y1, z1, pitch1, x2, y2, z2, pitch2, appState.effMin, appState.effMax);
  el.lblZClear.textContent = res.ok
    ? `HoverZ: ${res.waypoints[0].z.toFixed(0)}/${res.waypoints[2].z.toFixed(0)}/${res.waypoints[3].z.toFixed(0)}`
    : 'HoverZ: --';

  if (ppPathLine) {
    scene.remove(ppPathLine);
    ppPathLine.geometry.dispose();
    ppPathLine = null;
  }

  if (res.ok) {
    el.ppStatus.style.color = '#4ade80';
    el.ppStatus.textContent = `6 bước hợp lệ (P1=${res.waypoints[1].pitch.toFixed(0)}°, P2=${res.waypoints[4].pitch.toFixed(0)}°)`;
    const pts = res.waypoints.map((w) => robotToThree(w.x, w.y, w.z));
    const geo = new THREE.BufferGeometry().setFromPoints(pts);
    ppPathLine = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 }));
    scene.add(ppPathLine);
  } else {
    el.ppStatus.style.color = '#f87171';
    el.ppStatus.textContent = `Lỗi tại ${res.failedStep}: ${res.detail}`;
  }
  return res;
}

// ============================================================================
// Raycasting & Click-to-Move Interaction
// ============================================================================
const raycaster = new THREE.Raycaster();
const pointerNDC = new THREE.Vector2();
let downPos = null;

function pickRayTarget(clientX, clientY) {
  const rect = renderer.domElement.getBoundingClientRect();
  pointerNDC.x = ((clientX - rect.left) / rect.width) * 2 - 1;
  pointerNDC.y = -((clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointerNDC, camera);

  const targets = [];
  if (el.visVSlice.checked && vSliceGroup.visible) targets.push(vSliceMesh);
  if (el.visHSlice.checked && hSliceMesh.visible) targets.push(hSliceMesh);
  if (targets.length === 0) targets.push(hSliceMesh);

  const hits = raycaster.intersectObjects(targets, false);
  if (hits.length === 0) return null;
  const hit = hits[0];
  const rPt = threeToRobot(hit.point);
  const isVertical = hit.object === vSliceMesh;
  return {
    x: Number(rPt.x.toFixed(1)),
    y: Number(rPt.y.toFixed(1)),
    z: Number((isVertical ? rPt.z : appState.zSlice).toFixed(1)),
    isVertical,
  };
}

function updateHoverAt(clientX, clientY) {
  const pt = pickRayTarget(clientX, clientY);
  if (!pt) {
    hoverMarker.visible = false;
    return;
  }
  appState.hoverPoint = pt;
  const sol = solveIKAdaptive(pt.x, pt.y, pt.z, appState.pitch, appState.effMin, appState.effMax);
  appState.hoverSol = sol;

  hoverMarker.visible = true;
  hoverMarker.position.copy(robotToThree(pt.x, pt.y, pt.z));
  hoverMarker.position.y += 0.6;
  hoverMarker.rotation.x = pt.isVertical ? 0 : -Math.PI / 2;
  hoverMarker.rotation.y = pt.isVertical ? vSliceGroup.rotation.y : 0;

  if (sol.ok) {
    hoverMarker.material.color.setHex(sol.adapted ? 0xf59e0b : 0x22c55e);
    ghostArm.root.visible = el.visGhost.checked;
    ghostArm.setGhostStyle(sol.adapted ? 'adaptive' : 'ok');
    ghostArm.setRaw5([...sol.raw4, appState.displayRaw[4]]);
    const r = Math.hypot(pt.x, pt.y).toFixed(1);
    const pitchNote = sol.adapted ? `Adaptive ${sol.pitch.toFixed(1)}° (gốc ${appState.pitch}°)` : `${sol.pitch.toFixed(1)}°`;
    el.hoverStatus.innerHTML =
      `<span style="color:${sol.adapted ? '#fbbf24' : '#4ade80'}">● HỢP LỆ</span> ` +
      `(${pt.x}, ${pt.y}, ${pt.z}) mm | R=${r} | Pitch=${pitchNote}<br/>` +
      `Raw IK: [${sol.raw4.map((v) => Math.round(v)).join(', ')}]`;
  } else {
    hoverMarker.material.color.setHex(0xef4444);
    ghostArm.root.visible = false;
    el.hoverStatus.innerHTML =
      `<span style="color:#f87171">✖ ĐIỂM CHẾT / BỊ CHẶN</span> ` +
      `(${pt.x}, ${pt.y}, ${pt.z}) mm<br/>Lý do: ${sol.detail}`;
  }
}

renderer.domElement.addEventListener('pointerdown', (e) => {
  downPos = { x: e.clientX, y: e.clientY };
});

renderer.domElement.addEventListener('pointermove', (e) => {
  updateHoverAt(e.clientX, e.clientY);
});

renderer.domElement.addEventListener('pointerup', (e) => {
  if (!downPos || e.button !== 0) return;
  const dist = Math.hypot(e.clientX - downPos.x, e.clientY - downPos.y);
  downPos = null;
  if (dist > 5) return; // Ignore orbit camera drags

  updateHoverAt(e.clientX, e.clientY);
  const pt = appState.hoverPoint;
  const sol = appState.hoverSol;
  if (!pt || !sol) return;

  if (!sol.ok) {
    appendLog(`Bị chặn tại (${pt.x}, ${pt.y}, ${pt.z}): ${sol.detail}`, 'err');
    return;
  }

  if (appState.clickMode === 'pick') {
    el.ppX1.value = pt.x;
    el.ppY1.value = pt.y;
    el.ppZ1.value = pt.z;
    el.ppP1.value = Number(sol.pitch.toFixed(1));
    updatePickPlacePreview();
    setClickMode('place');
    appendLog(`Đã chọn Pick A = (${pt.x}, ${pt.y}, ${pt.z} | P1=${sol.pitch.toFixed(1)}°) — click tiếp để chọn Place B`, 'sys');
    return;
  }

  if (appState.clickMode === 'place') {
    el.ppX2.value = pt.x;
    el.ppY2.value = pt.y;
    el.ppZ2.value = pt.z;
    el.ppP2.value = Number(sol.pitch.toFixed(1));
    updatePickPlacePreview();
    setClickMode('move');
    appendLog(`Đã chọn Place B = (${pt.x}, ${pt.y}, ${pt.z} | P2=${sol.pitch.toFixed(1)}°)`, 'sys');
    return;
  }

  // Move mode
  el.inX.value = pt.x;
  el.inY.value = pt.y;
  el.inZ.value = pt.z;
  el.inP.value = appState.pitch;

  if (el.chkAutoClick.checked) {
    executeMoveIK(pt.x, pt.y, pt.z, appState.pitch);
  }
});

// ============================================================================
// Motion & Hardware Command Execution
// ============================================================================
function startSimSegment(endRaw5, onDone = null) {
  const startRaw5 = [...appState.displayRaw];
  const dur = computeAutoDurationSec(startRaw5, endRaw5);
  appState.simAnim = {
    startRaw5,
    endRaw5,
    startTime: performance.now(),
    durationMs: dur * 1000,
    onDone,
  };
}

async function sendSerialCmd(cmd) {
  const res = await fetch('/api/cmd', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ cmd }),
  });
  const data = await res.json();
  if (!data.ok) {
    appendLog(`Lỗi gửi '${cmd}': ${data.message || data.error}`, 'err');
  }
  return data.ok;
}

async function executeMoveIK(x, y, z, pitch) {
  const sol = solveIKAdaptive(x, y, z, pitch, appState.effMin, appState.effMax);
  if (!sol.ok) {
    appendLog(`Không thể đi tới (${x}, ${y}, ${z}): ${sol.detail}`, 'err');
    return;
  }

  if (appState.connected && !appState.demoMode) {
    if (!appState.armed) {
      appendLog(`Chưa Arm tay máy! Hãy bấm 'Scan' rồi 'Arm' trước khi cho tay thật chạy.`, 'err');
      return;
    }
    const cmd = `ik ${x.toFixed(1)} ${y.toFixed(1)} ${z.toFixed(1)} ${pitch.toFixed(1)}`;
    await sendSerialCmd(cmd);
  } else {
    appState.simPPQueue = [];
    startSimSegment([...sol.raw4, appState.displayRaw[4]]);
    appendLog(`[DEMO] ik ${x.toFixed(1)} ${y.toFixed(1)} ${z.toFixed(1)} ${pitch.toFixed(1)} (Pitch thực ${sol.pitch.toFixed(1)}°)`, 'tx');
  }
}

async function executePickAndPlace() {
  const x1 = parseFloat(el.ppX1.value);
  const y1 = parseFloat(el.ppY1.value);
  const z1 = parseFloat(el.ppZ1.value);
  const p1 = parseFloat(el.ppP1.value);
  const x2 = parseFloat(el.ppX2.value);
  const y2 = parseFloat(el.ppY2.value);
  const z2 = parseFloat(el.ppZ2.value);
  const p2 = parseFloat(el.ppP2.value);
  const res = updatePickPlacePreview();
  if (!res.ok) {
    appendLog(`Pick & Place không hợp lệ: ${res.detail}`, 'err');
    return;
  }

  if (appState.connected && !appState.demoMode) {
    if (!appState.armed) {
      appendLog(`Chưa Arm tay máy! Bấm 'Scan' rồi 'Arm' trước khi chạy Pick & Place.`, 'err');
      return;
    }
    const pitch1 = Number.isFinite(p1) ? p1 : appState.pitch;
    const pitch2 = Number.isFinite(p2) ? p2 : appState.pitch;
    const cmd = `pick ${x1.toFixed(1)} ${y1.toFixed(1)} ${z1.toFixed(1)} ${x2.toFixed(1)} ${y2.toFixed(1)} ${z2.toFixed(1)} ${pitch1.toFixed(1)} ${pitch2.toFixed(1)}`;
    await sendSerialCmd(cmd);
  } else {
    appState.simPPQueue = res.waypoints.map((w) => w);
    const runNextStep = () => {
      const next = appState.simPPQueue.shift();
      if (!next) {
        appendLog('[DEMO] Pick & Place complete!', 'sys');
        return;
      }
      appendLog(`[DEMO] ${next.name} -> (${next.x}, ${next.y}, ${next.z})`, 'sys');
      startSimSegment(next.raw5, () => {
        if (next.stopAndAct) {
          const gPose = [...next.raw5];
          gPose[4] = next.actionClose ? KIN.GRIP_CLOSED : KIN.GRIP_OPEN;
          setTimeout(() => startSimSegment(gPose, () => setTimeout(runNextStep, 200)), 250);
        } else {
          setTimeout(runNextStep, 120);
        }
      });
    };
    runNextStep();
  }
}

// ============================================================================
// UI State Sync & Server Events
// ============================================================================
function setClickMode(mode) {
  appState.clickMode = mode;
  el.modeMove.classList.toggle('active', mode === 'move');
  el.modePick.classList.toggle('active', mode === 'pick');
  el.modePlace.classList.toggle('active', mode === 'place');
}

function updateReadoutsAndBadges() {
  // Badges
  if (!appState.connected || appState.demoMode) {
    el.stateBadge.className = 'badge sim';
    el.stateBadge.textContent = appState.connected ? 'DEMO (COM IDLE)' : 'DEMO 3D';
  } else if (appState.fault) {
    el.stateBadge.className = 'badge err';
    el.stateBadge.textContent = 'FAULT';
  } else if (!appState.torque) {
    el.stateBadge.className = 'badge warn';
    el.stateBadge.textContent = 'TORQUE OFF';
  } else if (appState.armed) {
    const srcNames = ['HOLD', 'MANUAL', 'AUTO'];
    el.stateBadge.className = 'badge ok';
    el.stateBadge.textContent = `ARMED · ${srcNames[appState.source] || 'RUN'}`;
  } else {
    el.stateBadge.className = 'badge';
    el.stateBadge.textContent = 'DISARMED';
  }

  el.busBadge.className = appState.connected ? (appState.bus ? 'badge ok' : 'badge err') : 'badge';
  el.busBadge.textContent = appState.connected ? (appState.bus ? 'BUS OK 5/5' : 'BUS CHƯA ĐỦ') : 'OFFLINE';
  el.telemMode.textContent = appState.connected ? (appState.telemSupported ? 'TELEM 10Hz' : 'STATUS FALLBACK') : 'SIMULATOR';

  el.btnConnect.textContent = appState.connected ? 'Ngắt' : 'Kết nối';
  el.btnConnect.className = appState.connected ? 'danger' : 'primary';

  // Raw pills & FK stats
  const r = appState.displayRaw;
  for (let i = 0; i < 5; i++) {
    el.rawVals[i].textContent = Math.round(r[i]);
  }
  const fk = forwardKinematics(r);
  el.fkStats.innerHTML =
    `<span>X: <b>${fk.x.toFixed(1)}</b> mm</span>` +
    `<span>Y: <b>${fk.y.toFixed(1)}</b> mm</span>` +
    `<span>Z: <b>${fk.z.toFixed(1)}</b> mm</span>` +
    `<span>R: <b>${fk.r.toFixed(1)}</b> mm</span>` +
    `<span>θ1: <b>${fk.theta1.toFixed(1)}°</b></span>` +
    `<span>Pitch: <b>${fk.pitch.toFixed(1)}°</b></span>`;
}

function applyServerState(s) {
  const prevLimits = JSON.stringify([appState.effMin, appState.effMax]);
  appState.connected = !!s.connected;
  appState.telemSupported = !!s.telemSupported;
  appState.bus = !!s.bus;
  appState.armed = !!s.armed;
  appState.torque = !!s.torque;
  appState.fault = !!s.fault;
  appState.source = s.source ?? 0;
  appState.validMask = s.validMask ?? 0;
  if (Array.isArray(s.measured)) appState.measured = s.measured;
  if (Array.isArray(s.target)) appState.target = s.target;

  // Use effective EEPROM-intersected limits if valid
  if (Array.isArray(s.effMin) && Array.isArray(s.effMax)) {
    const validRanges = s.effMin.every((v, i) => s.effMax[i] > v);
    if (validRanges) {
      appState.effMin = s.effMin;
      appState.effMax = s.effMax;
    }
  }

  if (appState.connected) {
    if (el.chkDemo.checked) {
      el.chkDemo.checked = false;
      appState.demoMode = false;
    }
    const nextRaw = [0, 1, 2, 3, 4].map((i) =>
      appState.measured[i] >= 0 ? appState.measured[i] : appState.target[i]
    );
    appState.displayRaw = nextRaw;
    liveArm.setRaw5(appState.displayRaw);
  }

  if (prevLimits !== JSON.stringify([appState.effMin, appState.effMax])) {
    updateHorizontalSliceTexture();
    if (el.visVSlice.checked) updateVerticalSliceTexture(forwardKinematics(appState.displayRaw).theta1);
    rebuildWorkspace3DCloud();
    updatePickPlacePreview();
  }
  updateReadoutsAndBadges();
}

async function refreshPorts() {
  const res = await fetch('/api/ports');
  const data = await res.json();
  const prev = el.portSelect.value;
  el.portSelect.innerHTML = '';
  if (!data.ports || data.ports.length === 0) {
    const opt = document.createElement('option');
    opt.value = '';
    opt.textContent = 'Không thấy cổng COM nào';
    el.portSelect.appendChild(opt);
    return;
  }
  for (const p of data.ports) {
    const opt = document.createElement('option');
    opt.value = p.device;
    opt.textContent = `${p.device} — ${p.description}`;
    el.portSelect.appendChild(opt);
  }
  if (prev && [...el.portSelect.options].some((o) => o.value === prev)) {
    el.portSelect.value = prev;
  }
}

function startEventStream() {
  const es = new EventSource('/api/events');
  es.addEventListener('snapshot', (ev) => {
    const snap = JSON.parse(ev.data);
    applyServerState(snap.state);
    el.logBox.innerHTML = '';
    for (const item of snap.logs || []) appendLog(item.text, item.kind);
  });
  es.addEventListener('state', (ev) => {
    applyServerState(JSON.parse(ev.data));
  });
  es.addEventListener('log', (ev) => {
    const item = JSON.parse(ev.data);
    appendLog(item.text, item.kind);
  });
  es.onerror = () => {
    es.close();
    setTimeout(startEventStream, 1500);
  };
}

// ============================================================================
// Wire Controls
// ============================================================================
el.btnRefreshPorts.onclick = refreshPorts;
el.btnConnect.onclick = async () => {
  if (appState.connected) {
    await fetch('/api/disconnect', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
    return;
  }
  const port = el.portSelect.value;
  if (!port) return appendLog('Hãy chọn cổng COM trước.', 'err');
  const res = await fetch('/api/connect', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ port, baud: 115200 }),
  });
  const data = await res.json();
  if (!data.ok) appendLog(data.message || 'Kết nối thất bại', 'err');
};

el.chkDemo.onchange = () => { appState.demoMode = el.chkDemo.checked; updateReadoutsAndBadges(); };
el.chkPoll.onchange = () => fetch('/api/poll', {
  method: 'POST',
  headers: { 'Content-Type': 'application/json' },
  body: JSON.stringify({ enabled: el.chkPoll.checked, hz: 10 }),
});

el.btnScan.onclick = () => sendSerialCmd('scan');
el.btnArm.onclick = () => sendSerialCmd('arm');
el.btnStop.onclick = () => {
  appState.simAnim = null;
  appState.simPPQueue = [];
  if (appState.connected) sendSerialCmd('stop');
};
el.btnDisarm.onclick = () => sendSerialCmd('disarm');
el.btnTorqueOff.onclick = () => sendSerialCmd('torque off');
el.btnTorqueOn.onclick = () => sendSerialCmd('torque on');
el.btnGripOpen.onclick = () => {
  if (appState.connected && !appState.demoMode) sendSerialCmd('grip open');
  else startSimSegment([...appState.displayRaw.slice(0, 4), KIN.GRIP_OPEN]);
};
el.btnGripClose.onclick = () => {
  if (appState.connected && !appState.demoMode) sendSerialCmd('grip close');
  else startSimSegment([...appState.displayRaw.slice(0, 4), KIN.GRIP_CLOSED]);
};
el.rngGrip.oninput = () => { el.lblGrip.textContent = el.rngGrip.value; };
el.btnGripSet.onclick = () => {
  const val = Number(el.rngGrip.value);
  if (appState.connected && !appState.demoMode) sendSerialCmd(`grip ${val}`);
  else startSimSegment([...appState.displayRaw.slice(0, 4), val]);
};

el.modeMove.onclick = () => setClickMode('move');
el.modePick.onclick = () => setClickMode('pick');
el.modePlace.onclick = () => setClickMode('place');

el.rngZSlice.oninput = () => {
  appState.zSlice = Number(el.rngZSlice.value);
  el.lblZSlice.textContent = appState.zSlice;
  el.inZ.value = appState.zSlice;
  updateHorizontalSliceTexture();
};

el.rngPitch.oninput = () => {
  appState.pitch = Number(el.rngPitch.value);
  el.lblPitch.textContent = appState.pitch;
  el.inP.value = appState.pitch;
  updateHorizontalSliceTexture();
  if (el.visVSlice.checked) updateVerticalSliceTexture(forwardKinematics(appState.displayRaw).theta1);
  updatePickPlacePreview();
};
el.rngPitch.onchange = () => {
  if (el.visCloud.checked) rebuildWorkspace3DCloud();
};

el.btnGoIK.onclick = () => {
  const x = parseFloat(el.inX.value);
  const y = parseFloat(el.inY.value);
  const z = parseFloat(el.inZ.value);
  const p = parseFloat(el.inP.value);
  executeMoveIK(x, y, z, p);
};

el.btnGoHome.onclick = () => {
  if (appState.connected && !appState.demoMode) {
    sendSerialCmd('home');
  } else {
    executeMoveIK(KIN.HOME_POSE.x, KIN.HOME_POSE.y, KIN.HOME_POSE.z, KIN.HOME_POSE.pitch);
  }
};

el.btnGoStand.onclick = () => {
  const standRaw = [...anglesToRaw(0, 90, 0, 0), appState.displayRaw[4]];
  if (appState.connected && !appState.demoMode) {
    sendSerialCmd('stand');
  } else {
    startSimSegment(standRaw);
    appendLog('[DEMO] stand -> (0, 0, 408.5, Pitch=90°)', 'tx');
  }
};

[el.ppX1, el.ppY1, el.ppZ1, el.ppP1, el.ppX2, el.ppY2, el.ppZ2, el.ppP2].forEach((inp) => {
  inp.oninput = updatePickPlacePreview;
});
el.btnRunPP.onclick = executePickAndPlace;

el.visHSlice.onchange = () => { hSliceMesh.visible = el.visHSlice.checked; };
el.visVSlice.onchange = () => {
  vSliceGroup.visible = el.visVSlice.checked;
  if (vSliceGroup.visible) updateVerticalSliceTexture(forwardKinematics(appState.displayRaw).theta1);
};
el.visCloud.onchange = () => { workspace3DGroup.visible = el.visCloud.checked; };
el.visGhost.onchange = () => { ghostArm.root.visible = el.visGhost.checked && !!appState.hoverSol?.ok; };

el.btnClearLog.onclick = () => { el.logBox.innerHTML = ''; };
el.btnSendCmd.onclick = () => {
  const txt = el.inCmd.value.trim();
  if (!txt) return;
  el.inCmd.value = '';
  sendSerialCmd(txt);
};
el.inCmd.addEventListener('keydown', (e) => {
  if (e.key === 'Enter') el.btnSendCmd.click();
});

// ============================================================================
// Render & Animation Loop
// ============================================================================
function handleResize() {
  const w = el.canvasHost.clientWidth || 1;
  const h = el.canvasHost.clientHeight || 1;
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
}
window.addEventListener('resize', handleResize);
handleResize();

function animate(now) {
  requestAnimationFrame(animate);
  controls.update();

  if (appState.simAnim && (appState.demoMode || !appState.connected)) {
    const a = appState.simAnim;
    const u = Math.min(1, (now - a.startTime) / a.durationMs);
    const blend = u * u * u * (10 + u * (-15 + 6 * u));
    for (let i = 0; i < 5; i++) {
      appState.displayRaw[i] = a.startRaw5[i] + (a.endRaw5[i] - a.startRaw5[i]) * blend;
    }
    liveArm.setRaw5(appState.displayRaw);
    updateReadoutsAndBadges();
    if (el.visVSlice.checked) {
      vSliceGroup.rotation.y = forwardKinematics(appState.displayRaw).theta1 * KIN.DEG_TO_RAD;
    }
    if (u >= 1) {
      const cb = a.onDone;
      appState.simAnim = null;
      if (cb) cb();
    }
  }

  renderer.render(scene, camera);
}

// Init
liveArm.setRaw5(appState.displayRaw);
ghostArm.root.visible = false;
updateHorizontalSliceTexture();
rebuildWorkspace3DCloud();
updatePickPlacePreview();
updateReadoutsAndBadges();
refreshPorts();
startEventStream();
requestAnimationFrame(animate);
