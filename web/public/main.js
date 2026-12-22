import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { CSS2DRenderer, CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import { buildWorld, updateHeads, CROSSWALKS } from './world.js';
import { Simulation } from './sim.js';
import { PicoClient } from './pico.js';
import { setupPolice, MICS } from './police.js';
import { setupDevices } from './devices.js';

const $ = id => document.getElementById(id);

// ------------------------------------------------------------------ 3D scene --
const host = $('scene');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
host.appendChild(renderer.domElement);

const labels = new CSS2DRenderer();
labels.domElement.style.cssText = 'position:absolute;top:0;left:0;pointer-events:none';
host.appendChild(labels.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xa9c8e8);
scene.fog = new THREE.Fog(0xa9c8e8, 110, 220);

const camera = new THREE.PerspectiveCamera(45, 1, 0.5, 600);
camera.position.set(32, 54, 51);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 0);
controls.maxPolarAngle = Math.PI * 0.47;
controls.minDistance = 12;
controls.maxDistance = 180;
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xdfefff, 0x4a5a3a, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(40, 70, 25);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -70, right: 70, top: 70, bottom: -70, far: 200 });
scene.add(sun);

const world = buildWorld(scene);

// Magnify the 14 cm footprint in screen space while preserving its orientation.
const micMarker = new CSS2DObject($('mic-marker'));
micMarker.position.set(0, 0.12, 0);
scene.add(micMarker);
const pins = micMarker.element.querySelectorAll('span');
const triangle = micMarker.element.querySelector('polygon');
function orientMics() {
  const angle = controls.getAzimuthalAngle();
  const c = Math.cos(angle), s = Math.sin(angle);
  const tilt = Math.max(0.65, Math.cos(controls.getPolarAngle()));
  triangle.setAttribute('points', MICS.map(([x, z], i) => {
    const scale = 66 / Math.hypot(x, z);
    const u = (x * c - z * s) * scale;
    const v = (x * s + z * c) * scale * tilt;
    pins[i].style.transform = `translate(-50%, -50%) translate(${u}px, ${v}px)`;
    return u + ',' + v;
  }).join(' '));
}
controls.addEventListener('change', orientMics);
orientMics();

function resize() {
  const w = host.clientWidth, h = host.clientHeight;
  renderer.setSize(w, h);
  labels.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
resize();

// ---------------------------------------------------------- controller link --
const pico = new PicoClient();
const log = [];
function addLog(text) {
  const t = new Date().toLocaleTimeString('en-GB', { hour12: false });
  log.unshift(`${t}  ${text}`);
  log.length = Math.min(log.length, 12);
  $('log').innerHTML = log.map(l => `<li>${l}</li>`).join('');
}

const sim = new Simulation(scene, (e) => {
  pico.send(e);
  if (e.type === 'ped') addLog(`ped button -> road ${e.road}`);
});

const devices = setupDevices(host, scene, camera, sim, pico);
pico.sensorFrame = () => sim.sensors.frame;
const stopSiren = setupPolice(sim, pico, addLog);
let lastStateName = '';
pico.onState((s) => {
  if (s.state !== lastStateName) {
    if (lastStateName) addLog(`signal ${lastStateName} -> ${s.state}`);
    lastStateName = s.state;
  }
});

// ------------------------------------------------------------------- panel --
const fmt = (v, unit = '') => (v === undefined || v === null ? '–' : `${(+v).toFixed(1)}${unit}`);
const history = [];   // {t, keep, sw, green}

function updatePanel() {
  const s = pico.state;
  const online = pico.online;
  $('conn').textContent = online ? 'connected' : 'offline';
  $('conn').className = 'pill ' + (online ? 'on' : 'off');
  $('rtt').textContent = online ? `${pico.rtt.toFixed(0)} ms` : '';
  showController();
  const banner = $('banner');
  if (!online) {
    banner.textContent = `Controller not reachable – all signals held RED. ${pico.lastError || ''}`;
    banner.classList.remove('hidden');
  } else banner.classList.add('hidden');

  const sig = pico.signals();
  for (const ph of ['A', 'B']) $('hud-' + ph).className = 'lamp ' + sig.signals[ph];
  $('hud-state').textContent = s && online ? s.state : 'OFFLINE';

  if (s && online) {
    const max = s.t_keep_max || 45;
    $('bar-keep').style.width = `${Math.min(100, (s.t_keep / max) * 100)}%`;
    $('bar-keep').style.background = sig.signals.A === 'green' || sig.signals.B === 'green' ? '' : 'var(--yellow)';
    $('bar-min').style.left = `${(s.t_keep_min / max) * 100}%`;
    $('bar-sw').style.left = `${Math.min(99.5, (s.t_sw / max) * 100)}%`;
    $('bar-max-label').textContent = `T_keepMax ${max}s`;
    $('v-tkeep').textContent = fmt(s.t_keep, ' s');
    $('v-tsw').textContent = fmt(s.t_sw, ' s');
    $('v-f').textContent = fmt(s.f, ' /min');
    $('v-wc').textContent = s.w_c;
    $('v-wt').textContent = fmt(s.w_t, ' s');
    $('v-pt').textContent = fmt(s.p_t, ' s');
  }
  devices.panel();

  for (const btn of document.querySelectorAll('.peds button')) {
    const road = CROSSWALKS[btn.dataset.cw].road;
    btn.classList.toggle('req', !!s?.ped_request?.[road]);
    btn.classList.toggle('walk', sig.ped[road] === 'walk');
    btn.querySelector('small').textContent = `crosses ${road} · ${sig.ped[road].replace('_', ' ')}`;
  }
}

function drawChart() {
  const c = $('chart'), g = c.getContext('2d');
  const W = c.width, H = c.height, span = 90;
  g.clearRect(0, 0, W, H);
  const now = performance.now() / 1000;
  while (history.length && history[0].t < now - span) history.shift();
  const max = (pico.state?.t_keep_max || 45) + 5;
  const X = t => W - ((now - t) / span) * W;
  const Y = v => H - 14 - (v / max) * (H - 20);
  // phase strip
  for (let i = 1; i < history.length; i++) {
    const h = history[i];
    g.fillStyle = h.green === 'A' ? '#4ea1ff' : h.green === 'B' ? '#c77dff' : '#ffc233';
    g.fillRect(X(history[i - 1].t), H - 8, X(h.t) - X(history[i - 1].t) + 1, 8);
  }
  const line = (key, color) => {
    g.strokeStyle = color; g.lineWidth = 2; g.beginPath();
    history.forEach((h, i) => (i ? g.lineTo(X(h.t), Y(h[key])) : g.moveTo(X(h.t), Y(h[key]))));
    g.stroke();
  };
  line('sw', '#ffffff');
  line('keep', '#2fd36b');
  g.fillStyle = '#8b97a6'; g.font = '18px system-ui';
  g.fillText(`${max - 5}s`, 4, 20);
}

pico.onState((s) => {
  history.push({ t: performance.now() / 1000, keep: s.t_keep, sw: s.t_sw, green: s.green });
});

// sliders + presets
const PRESETS = { empty: [0, 0, 0], balanced: [10, 10, 3], rushA: [30, 5, 3], rushB: [5, 30, 3] };
function bindSlider(id, key) {
  const el = $(id), out = $('o-' + id);
  const apply = () => { sim.rates[key] = +el.value; out.textContent = el.value; };
  el.addEventListener('input', apply);
  apply();
}
bindSlider('rateA', 'A'); bindSlider('rateB', 'B'); bindSlider('rateP', 'P');
{
  const el = $('turn');
  const apply = () => { sim.turnShare = el.value / 100; $('o-turn').textContent = el.value; };
  el.addEventListener('input', apply);
  apply();
}
for (const b of document.querySelectorAll('[data-preset]')) {
  b.addEventListener('click', () => {
    const [a, bb, p] = PRESETS[b.dataset.preset];
    for (const [id, v] of [['rateA', a], ['rateB', bb], ['rateP', p]]) {
      $(id).value = v; $(id).dispatchEvent(new Event('input'));
    }
  });
}
for (const b of document.querySelectorAll('.peds button')) {
  b.addEventListener('click', () => sim.spawnPed(b.dataset.cw, true));
}
$('reset').addEventListener('click', async () => {
  stopSiren();
  sim.clear();
  history.length = 0;
  await pico.reset();
  addLog('reset');
});

// The laptop bridge checks for a known USB firmware beacon. Direct Wi-Fi
// targets bypass the bridge and continue using the original HTTP API.
const mode = $('mode');
let target = '', activeMode = 'auto', previousProcessor = '';
const localUrl = url => /^https?:\/\/(?:localhost|127\.0\.0\.1)(?::\d+)?\/?$/i.test(url);

function showController() {
  const link = pico.online && pico.state?.transport;
  const usb = link?.active === 'usb';
  const processor = !pico.online ? 'No controller' : usb ? 'Pico USB ' + link.port
    : link?.active === 'local' ? 'Local simulation'
    : !target ? 'Checking controller' : localUrl(target) ? 'Local simulation' : 'Wi-Fi target';
  $('processor').textContent = processor;
  $('processor').classList.toggle('usb', usb);
  const note = !pico.online ? pico.lastError || 'Connecting...'
    : usb ? 'Running on the board. Sensor data sent via USB.'
    : link?.mode === 'auto' ? (link.message || 'Looking for Pico USB') + '. Auto-retry enabled.'
    : activeMode === 'wifi' ? target : 'Processing on this computer.';
  $('target-now').textContent = note;
  if (previousProcessor !== processor) {
    if (previousProcessor) addLog('Processing on ' + processor);
    previousProcessor = processor;
  }
}

async function showTarget() {
  target = await pico.getTarget();
  if (localUrl(target)) {
    activeMode = (await pico.transport()).mode;
  } else {
    activeMode = 'wifi';
    $('target').value = target;
  }
  mode.value = activeMode;
  $('target').hidden = activeMode !== 'wifi';
}

mode.onchange = () => { $('target').hidden = mode.value !== 'wifi'; };
$('target-set').addEventListener('click', async () => {
  const choice = mode.value;
  const address = $('target').value.trim();
  if (choice === 'wifi' && !address) {
    $('target').focus();
    return;
  }
  $('target-set').disabled = true;
  try {
    stopSiren();
    // Keep a custom loopback port when switching modes on the same bridge.
    if (choice === 'wifi' || !localUrl(target)) {
      target = await pico.setTarget(choice === 'wifi' ? address : '127.0.0.1:8080');
    }
    if (choice !== 'wifi') await pico.transport(choice);
    activeMode = choice;
    sim.clear();
    history.length = 0;
    await pico.reset();
    addLog('Connection mode: ' + choice);
  } catch (e) {
    addLog('Connection failed. Check the controller service.');
  } finally {
    $('target-set').disabled = false;
  }
});
$('target').addEventListener('keydown', e => { if (e.key === 'Enter') $('target-set').click(); });
showTarget().catch(() => addLog('Controller settings unavailable'));

// tuning parameters
$('tuning').addEventListener('toggle', async (e) => {
  if (!e.target.open) return;
  try {
    const params = await pico.getConfig();
    $('params').innerHTML = Object.entries(params)
      .map(([k, v]) => `<span>${k}</span><input data-k="${k}" value="${v}">`).join('');
  } catch {
    $('params').innerHTML = '<span class="muted">Controller does not expose /api/config</span>';
  }
});
$('params-apply').addEventListener('click', async () => {
  const p = {};
  for (const i of document.querySelectorAll('#params input')) p[i.dataset.k] = +i.value;
  await pico.setConfig(p);
  addLog('parameters updated');
});

// --------------------------------------------------------------------- loop --
const clock = new THREE.Clock();
let panelTimer = 0;
pico.reset().then(() => pico.flush());

function frame() {
  requestAnimationFrame(frame);
  const dt = Math.min(clock.getDelta(), 0.1);
  pico.tick();
  const sig = pico.signals();
  sim.step(dt, sig);
  updateHeads(world, sig, pico.online ? pico.state?.ped_request : null, clock.elapsedTime);
  controls.update();
  renderer.render(scene, camera);
  labels.render(scene, camera);
  devices.draw();
  panelTimer += dt;
  if (panelTimer > 0.1) { panelTimer = 0; updatePanel(); drawChart(); }
}
frame();
