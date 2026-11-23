import * as THREE from './three.module.min.js';

const $ = (id) => document.getElementById(id);
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));

/* ------------------------------- renderer ------------------------------- */
const canvas = $('scene');
let renderer;
try {
  renderer = new THREE.WebGLRenderer({
    canvas,
    antialias: true,
    powerPreference: 'high-performance',
  });
} catch (err) {
  $('fatal').classList.remove('hidden');
  throw err;
}
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setSize(window.innerWidth, window.innerHeight, false);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.VSMShadowMap;
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;

/* -------------------------------- escena -------------------------------- */
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x05080f);
scene.fog = new THREE.FogExp2(0x05080f, 0.018);

const camera = new THREE.PerspectiveCamera(
  46,
  window.innerWidth / window.innerHeight,
  0.05,
  250,
);

scene.add(new THREE.HemisphereLight(0x9fc4ff, 0x0a0f1a, 1.5));

const sun = new THREE.DirectionalLight(0xfff1d6, 2.2);
sun.position.set(4, 15, 3.5);
sun.castShadow = true;
sun.shadow.mapSize.set(1024, 1024);
sun.shadow.camera.near = 1;
sun.shadow.camera.far = 45;
sun.shadow.camera.left = -9;
sun.shadow.camera.right = 9;
sun.shadow.camera.top = 9;
sun.shadow.camera.bottom = -9;
sun.shadow.bias = -0.0002;
sun.shadow.radius = 6;
sun.shadow.blurSamples = 16;
scene.add(sun);

const rim = new THREE.DirectionalLight(0x4f8dff, 1.2);
rim.position.set(-8, 4, -7);
scene.add(rim);

const fill = new THREE.PointLight(0x2f7fff, 30, 40, 2);
fill.position.set(0, 7, -4);
scene.add(fill);

/* -------------------------------- suelo --------------------------------- */
const ground = new THREE.Mesh(
  new THREE.CircleGeometry(42, 96),
  new THREE.MeshStandardMaterial({ color: 0x0b1626, roughness: 0.94, metalness: 0.08 }),
);
ground.rotation.x = -Math.PI / 2;
ground.position.y = -3.6;
ground.receiveShadow = true;
scene.add(ground);

const grid = new THREE.GridHelper(60, 60, 0x1e3b60, 0x122238);
grid.position.y = -3.58;
grid.material.transparent = true;
grid.material.opacity = 0.55;
scene.add(grid);

const ring = new THREE.Mesh(
  new THREE.RingGeometry(2.35, 2.42, 128),
  new THREE.MeshBasicMaterial({
    color: 0x2a6f9e,
    transparent: true,
    opacity: 0.42,
    side: THREE.DoubleSide,
  }),
);
ring.rotation.x = -Math.PI / 2;
ring.position.y = -3.55;
scene.add(ring);

/* -------------------- marco sensor (Z arriba) -> Three.js ---------------- */
const sensorWorld = new THREE.Group();
sensorWorld.rotation.x = -Math.PI / 2;
scene.add(sensorWorld);

const attitude = new THREE.Group();
sensorWorld.add(attitude);

const axes = new THREE.AxesHelper(1.5);
axes.visible = false;
attitude.add(axes);

/* ------------------------------ avión ----------------------------------- */
function buildPlane() {
  const g = new THREE.Group();

  const bodyMat = new THREE.MeshStandardMaterial({ color: 0xe8eef8, metalness: 0.45, roughness: 0.3 });
  const wingMat = new THREE.MeshStandardMaterial({ color: 0xf4b942, metalness: 0.35, roughness: 0.38 });
  const accentMat = new THREE.MeshStandardMaterial({
    color: 0xe94f5c,
    metalness: 0.35,
    roughness: 0.32,
    emissive: 0x3a0409,
    emissiveIntensity: 0.6,
  });
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x111b28, metalness: 0.8, roughness: 0.22 });
  const glassMat = new THREE.MeshStandardMaterial({
    color: 0x0a2233,
    metalness: 0.95,
    roughness: 0.08,
    emissive: 0x0b3550,
    emissiveIntensity: 0.35,
  });

  const add = (geo, mat, x = 0, y = 0, z = 0) => {
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.set(x, y, z);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    g.add(mesh);
    return mesh;
  };

  // Fuselaje (eje X del sensor = morro).
  const fuselage = add(new THREE.CylinderGeometry(0.19, 0.235, 2.05, 28), bodyMat);
  fuselage.rotation.z = Math.PI / 2;

  const nose = add(new THREE.ConeGeometry(0.235, 0.6, 28), accentMat, 1.32, 0, 0);
  nose.rotation.z = -Math.PI / 2;

  const tailCone = add(new THREE.ConeGeometry(0.19, 0.42, 28), bodyMat, -1.22, 0, 0);
  tailCone.rotation.z = Math.PI / 2;

  // Cabina.
  const canopy = add(new THREE.SphereGeometry(0.21, 24, 16), glassMat, 0.42, 0, 0.16);
  canopy.scale.set(1.5, 0.8, 0.9);

  // Alas, con un poco de diedro.
  const wingGeo = new THREE.BoxGeometry(0.5, 1.68, 0.07);
  const wingL = add(wingGeo, wingMat, 0.06, 0.87, 0.01);
  wingL.rotation.x = 0.075;
  const wingR = add(wingGeo, wingMat, 0.06, -0.87, 0.01);
  wingR.rotation.x = -0.075;

  // Puntas de ala en rojo.
  const tipGeo = new THREE.BoxGeometry(0.4, 0.16, 0.075);
  const tipL = add(tipGeo, accentMat, 0.0, 1.66, 0.06);
  tipL.rotation.x = 0.075;
  const tipR = add(tipGeo, accentMat, 0.0, -1.66, 0.06);
  tipR.rotation.x = -0.075;

  // Estabilizadores.
  add(new THREE.BoxGeometry(0.42, 1.25, 0.06), wingMat, -1.06, 0, 0.05);
  add(new THREE.BoxGeometry(0.44, 0.07, 0.58), accentMat, -1.08, 0, 0.35);

  // Hélice.
  const prop = new THREE.Group();
  prop.position.set(1.66, 0, 0);
  const spinner = new THREE.Mesh(new THREE.ConeGeometry(0.075, 0.2, 18), accentMat);
  spinner.rotation.z = -Math.PI / 2;
  spinner.position.x = 0.02;
  spinner.castShadow = true;
  prop.add(spinner);
  const bladeGeo = new THREE.BoxGeometry(0.035, 0.9, 0.07);
  for (let i = 0; i < 2; i++) {
    const blade = new THREE.Mesh(bladeGeo, darkMat);
    blade.rotation.x = (i * Math.PI) / 2;
    blade.castShadow = true;
    prop.add(blade);
  }
  g.add(prop);

  // Tren de aterrizaje.
  const strutGeo = new THREE.CylinderGeometry(0.018, 0.018, 0.34, 8);
  const wheelGeo = new THREE.CylinderGeometry(0.085, 0.085, 0.055, 16);
  for (const side of [1, -1]) {
    const strut = new THREE.Mesh(strutGeo, darkMat);
    strut.position.set(0.12, side * 0.5, -0.26);
    strut.castShadow = true;
    g.add(strut);
    const wheel = new THREE.Mesh(wheelGeo, darkMat);
    wheel.rotation.z = Math.PI / 2;
    wheel.position.set(0.12, side * 0.5, -0.44);
    wheel.castShadow = true;
    g.add(wheel);
  }

  // Luces de navegación (roja a la izquierda +Y, verde a la derecha -Y).
  const navGeo = new THREE.SphereGeometry(0.045, 10, 8);
  const navRed = new THREE.Mesh(navGeo, new THREE.MeshBasicMaterial({ color: 0xff4455, transparent: true }));
  navRed.position.set(0.16, 1.73, 0.09);
  g.add(navRed);
  const navGreen = new THREE.Mesh(navGeo, new THREE.MeshBasicMaterial({ color: 0x44ff99, transparent: true }));
  navGreen.position.set(0.16, -1.73, 0.09);
  g.add(navGreen);

  g.userData.prop = prop;
  g.userData.nav = [navRed, navGreen];
  return g;
}

const plane = buildPlane();
attitude.add(plane);

/* ------------------------------- estela --------------------------------- */
const TRAIL_MAX = 900;
const trailData = new Float32Array(TRAIL_MAX * 3);
const trailGeo = new THREE.BufferGeometry();
const trailAttr = new THREE.BufferAttribute(trailData, 3);
trailAttr.setUsage(THREE.DynamicDrawUsage);
trailGeo.setAttribute('position', trailAttr);
trailGeo.setDrawRange(0, 0);
const trail = new THREE.Line(
  trailGeo,
  new THREE.LineBasicMaterial({
    color: 0x57d8ff,
    transparent: true,
    opacity: 0.28,
    depthWrite: false,
  }),
);
trail.frustumCulled = false;
sensorWorld.add(trail);

// Puntos luminosos sobre la estela (line width no es fiable en WebGL).
function makeDotTexture() {
  const size = 64;
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const ctx = c.getContext('2d');
  const grad = ctx.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
  grad.addColorStop(0, 'rgba(210,248,255,1)');
  grad.addColorStop(0.35, 'rgba(90,215,255,0.6)');
  grad.addColorStop(1, 'rgba(30,120,255,0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

const trailDotsGeo = new THREE.BufferGeometry();
const trailDotsAttr = new THREE.BufferAttribute(trailData, 3);
trailDotsAttr.setUsage(THREE.DynamicDrawUsage);
trailDotsGeo.setAttribute('position', trailDotsAttr);
trailDotsGeo.setDrawRange(0, 0);
const trailDots = new THREE.Points(
  trailDotsGeo,
  new THREE.PointsMaterial({
    color: 0xa8ecff,
    size: 0.2,
    map: makeDotTexture(),
    transparent: true,
    opacity: 0.8,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    sizeAttenuation: true,
  }),
);
trailDots.frustumCulled = false;
sensorWorld.add(trailDots);

let trailCount = 0;
let trailLast = null;

function pushTrail(p) {
  if (trailLast && p.distanceToSquared(trailLast) < 4e-4) return;
  if (trailCount >= TRAIL_MAX) {
    trailData.copyWithin(0, 3);
    trailCount = TRAIL_MAX - 1;
  }
  const o = trailCount * 3;
  trailData[o] = p.x;
  trailData[o + 1] = p.y;
  trailData[o + 2] = p.z;
  trailCount += 1;
  trailGeo.setDrawRange(0, trailCount);
  trailDotsGeo.setDrawRange(0, trailCount);
  trailAttr.needsUpdate = true;
  trailDotsAttr.needsUpdate = true;
  trailLast = p.clone();
}

function clearTrail() {
  trailCount = 0;
  trailGeo.setDrawRange(0, 0);
  trailDotsGeo.setDrawRange(0, 0);
  trailLast = null;
}

/* ------------------------------- estado --------------------------------- */
const state = {
  targetQ: new THREE.Quaternion(),
  currentQ: new THREE.Quaternion(),
  targetP: new THREE.Vector3(),
  currentP: new THREE.Vector3(),
  positionOn: true,
  axesOn: false,
  latest: null,
  lastRx: 0,
  connected: false,
  openedAt: performance.now(),
  statusKind: '',
  statusText: '',
};
const ZERO = new THREE.Vector3();
const planeWorld = new THREE.Vector3();
const followTarget = new THREE.Vector3();

/* --------------------------------- HUD ---------------------------------- */
const fmt = (v, digits = 1, signed = false) => {
  if (!Number.isFinite(v)) return '—';
  return (signed && v >= 0 ? '+' : '') + v.toFixed(digits);
};
const fmtVec = (v, digits = 2) =>
  v.map((x) => fmt(x, digits, true).padStart(digits + 4)).join(' ');

function setStatus(kind, text) {
  if (state.statusKind === kind && state.statusText === text) return;
  state.statusKind = kind;
  state.statusText = text;
  $('status').dataset.state = kind;
  $('statusText').textContent = text;
}

function updateHud(now) {
  const d = state.latest;
  let kind = 'idle';
  let label = 'esperando…';

  if (!state.connected) {
    kind = 'error';
    label = 'reconectando…';
  } else if (d) {
    const age = now - state.lastRx;
    if (age > 1500) {
      kind = 'warn';
      label = 'sin datos';
    } else if (d.mode === 'calib') {
      kind = 'calib';
      label = 'calibrando';
    } else if (d.mode === 'demo') {
      kind = 'demo';
      label = 'demo';
    } else {
      kind = 'live';
      label = 'en vivo';
    }
  } else if (now - state.openedAt > 2500) {
    kind = 'warn';
    label = 'sin datos';
  }
  setStatus(kind, label);

  if (!d) return;

  $('roll').textContent = fmt(d.e[0], 1);
  $('pitch').textContent = fmt(d.e[1], 1);
  $('yaw').textContent = fmt(d.e[2], 1);
  $('acc').textContent = fmtVec(d.a, 2);
  $('gyr').textContent = fmtVec(d.g, 2);
  $('hz').textContent = `${fmt(d.hz, 1)} Hz`;
  const b = d.b || [0, 0, 0];
  $('bias').textContent = `bias ${(Math.hypot(b[0], b[1], b[2]) * 1000).toFixed(1)} mdps`;

  const calibrating = d.mode === 'calib';
  $('calib').classList.toggle('hidden', !calibrating);
  if (calibrating) {
    $('calibBar').style.width = `${Math.round(clamp(d.cal ?? 0, 0, 1) * 100)}%`;
  }

  // En modo demo no tiene sentido calibrar el giroscopio sintético.
  $('btnCalib').disabled = d.mode === 'demo';
}

/* ------------------------------- SSE ------------------------------------ */
const es = new EventSource('/events');

es.onopen = () => {
  state.connected = true;
  state.openedAt = performance.now();
  updateHud(performance.now());
};

es.onerror = () => {
  state.connected = false;
  updateHud(performance.now());
};

es.onmessage = (event) => {
  let d;
  try {
    d = JSON.parse(event.data);
  } catch {
    return;
  }
  state.connected = true;
  state.latest = d;
  state.lastRx = performance.now();

  state.targetQ.set(d.q[1], d.q[2], d.q[3], d.q[0]);
  state.targetP.set(d.p[0], d.p[1], d.p[2]);

  if (d.reset) clearTrail();
  if (state.positionOn && d.mode !== 'calib') pushTrail(state.targetP);
};

/* ------------------------------ controles ------------------------------- */
async function post(path) {
  try {
    const res = await fetch(path, { method: 'POST' });
    return await res.json();
  } catch {
    return null;
  }
}

$('btnReset').addEventListener('click', async () => {
  clearTrail();
  state.targetP.set(0, 0, 0);
  state.currentP.set(0, 0, 0);
  await post('/api/reset');
});

$('btnCalib').addEventListener('click', async () => {
  $('calib').classList.remove('hidden');
  $('calibBar').style.width = '0%';
  clearTrail();
  await post('/api/calibrate');
});

$('btnPos').addEventListener('click', () => {
  state.positionOn = !state.positionOn;
  $('btnPos').classList.toggle('on', state.positionOn);
  $('btnPos').setAttribute('aria-pressed', String(state.positionOn));
  clearTrail();
});

$('btnAxes').addEventListener('click', () => {
  state.axesOn = !state.axesOn;
  axes.visible = state.axesOn;
  $('btnAxes').classList.toggle('on', state.axesOn);
  $('btnAxes').setAttribute('aria-pressed', String(state.axesOn));
});

window.addEventListener('keydown', (event) => {
  if (event.target instanceof HTMLInputElement || event.metaKey || event.ctrlKey) return;
  const key = event.key.toLowerCase();
  if (key === 'r') $('btnReset').click();
  else if (key === 'c') $('btnCalib').click();
  else if (key === 'p') $('btnPos').click();
  else if (key === 'a') $('btnAxes').click();
});

/* -------------------------------- cámara -------------------------------- */
const DEFAULT_VIEW = { yaw: -0.68, pitch: 0.38, dist: 7.6 };
const orbit = {
  ...DEFAULT_VIEW,
  target: new THREE.Vector3(0, 0.2, 0),
};

function updateCamera() {
  const cp = Math.cos(orbit.pitch);
  camera.position.set(
    orbit.target.x + orbit.dist * cp * Math.sin(orbit.yaw),
    orbit.target.y + orbit.dist * Math.sin(orbit.pitch),
    orbit.target.z + orbit.dist * cp * Math.cos(orbit.yaw),
  );
  camera.lookAt(orbit.target);
}

function resetView() {
  orbit.yaw = DEFAULT_VIEW.yaw;
  orbit.pitch = DEFAULT_VIEW.pitch;
  orbit.dist = DEFAULT_VIEW.dist;
  orbit.target.set(state.currentP.x, state.currentP.z + 0.2, -state.currentP.y);
  updateCamera();
}
updateCamera();
canvas.addEventListener('dblclick', resetView);

let drag = null;
canvas.addEventListener('pointerdown', (event) => {
  if (event.button !== 0) return;
  drag = { x: event.clientX, y: event.clientY };
  canvas.setPointerCapture(event.pointerId);
});
canvas.addEventListener('pointermove', (event) => {
  if (!drag) return;
  const dx = event.clientX - drag.x;
  const dy = event.clientY - drag.y;
  drag = { x: event.clientX, y: event.clientY };
  orbit.yaw -= dx * 0.006;
  orbit.pitch = clamp(orbit.pitch + dy * 0.005, -0.05, 1.42);
  updateCamera();
});
const endDrag = (event) => {
  drag = null;
  try {
    canvas.releasePointerCapture(event.pointerId);
  } catch {
    /* el puntero ya se libero */
  }
};
canvas.addEventListener('pointerup', endDrag);
canvas.addEventListener('pointercancel', endDrag);
canvas.addEventListener(
  'wheel',
  (event) => {
    event.preventDefault();
    orbit.dist = clamp(orbit.dist * Math.exp(event.deltaY * 0.0012), 3.2, 26);
    updateCamera();
  },
  { passive: false },
);

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(window.innerWidth, window.innerHeight, false);
});

/* ------------------------------ animación -------------------------------- */
let lastFrame = performance.now();
let lastHud = 0;
let simTime = 0;

function animate(now) {
  requestAnimationFrame(animate);

  const dt = Math.min((now - lastFrame) / 1000, 0.08);
  lastFrame = now;
  simTime += dt;

  // Suavizado (la entrada llega a ~100 Hz, el navegador dibuja a ~60 Hz).
  state.currentQ.slerp(state.targetQ, 1 - Math.exp(-dt * 16));
  attitude.quaternion.copy(state.currentQ);

  const posTarget = state.positionOn ? state.targetP : ZERO;
  state.currentP.lerp(posTarget, 1 - Math.exp(-dt * 9));
  attitude.position.copy(state.currentP);

  // La cámara orbita alrededor del avión (no alrededor del origen), así el
  // modelo nunca se sale del encuadre aunque se integre la posición.
  planeWorld.set(state.currentP.x, state.currentP.z, -state.currentP.y);
  followTarget.set(planeWorld.x, planeWorld.y + 0.2, planeWorld.z);
  orbit.target.lerp(followTarget, 1 - Math.exp(-dt * 4));
  updateCamera();

  const ud = plane.userData;
  if (ud.prop) ud.prop.rotation.x += dt * 26;
  if (ud.nav) {
    const blink = (Math.sin(simTime * 5.0) + 1) * 0.5;
    ud.nav[0].material.opacity = 0.25 + 0.75 * blink;
    ud.nav[1].material.opacity = 0.25 + 0.75 * (1 - blink);
  }

  if (now - lastHud > 120) {
    lastHud = now;
    updateHud(now);
  }

  renderer.render(scene, camera);
}
requestAnimationFrame(animate);
