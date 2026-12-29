// Two arms, one button. The arm stands still; the button pulls its parts straight out and names the important ones.
import * as THREE from 'three';
import {warmUp} from 'teardown-kit/warm.js';
import * as scara from './scara.js';
import * as robot from './robot.js';
import {important} from './names.js';

const V3 = THREE.Vector3, M4 = THREE.Matrix4, BG = '#dfe6ec', TIME = 1.7, TAG = 15, GAP = 10;
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x));
const ease = (x) => (x < .5 ? 4 * x ** 3 : 1 - (-2 * x + 2) ** 3 / 2);
// the view of each arm (degrees), how far the parts are pulled (1 = as in the Blender file) and parts that need their own way out (mm)
const VIEW = {scara: {az: 72, el: 13, pull: 1}, robot: {az: 58, el: 12, pull: 1.35}};
const OWN = {scara: [], robot: [[/^Tendon_/, [285, 0, -54]], [/^Return_/, [110, 0, -54]], [/^Foot_Screw/, [0, 0, 60]]]};
// extra pull (mm), so the motors come clear of the covers in front of them
const MORE = {scara: [[/^(Hood|Cable_Hose|Gland_Elbow|Gland_Shoulder|Status_Lamp|Lamp_Nut|Shaft_Seal|Seal_Screw_\d+)$/, [0, 0, 110]], [/^(Gripper_Servo|Servo_Screw_\d+)$/, [115, 0, 0]]], robot: [[/^Elbow_(Motor|Motor_Lid|Motor_Shaft|Lid_Screw_\d+|Motor_Screw_\d+)$/, [0, 150, 0]]]};
const app = document.getElementById('app');
app.innerHTML = `<canvas aria-label="3D model of the robot arm"></canvas><div class="tags"><svg width="1" height="1"><path fill="none" stroke="#5d6f7c" stroke-width=".8"/><path fill="#17232e"/><path fill="none" stroke="#c2410c" stroke-width="2"/></svg><ul></ul></div>
<div class="bar"><div class="arms" role="group" aria-label="Choose an arm"><button data-arm="scara">SCARA</button><button data-arm="robot">New robot arm</button></div><div class="acts"><button id="go"></button><button id="close" hidden>Close</button></div></div>`;
// opened from the simulation: a button (and Esc) to go back to it
if (parent !== window) {
  const back = () => parent.postMessage('close-parts', location.origin);
  app.querySelector('#close').hidden = false;
  app.querySelector('#close').onclick = back;
  addEventListener('keydown', (e) => { if (e.key === 'Escape') back(); });
}
const canvas = app.querySelector('canvas'), tags = app.querySelector('.tags'), list = tags.querySelector('ul'), [lines, dots, hotLine] = tags.querySelectorAll('path'), go = app.querySelector('#go');

const renderer = new THREE.WebGLRenderer({canvas, antialias: true, powerPreference: 'high-performance'});
renderer.toneMapping = THREE.NeutralToneMapping;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFShadowMap;
const scene = new THREE.Scene();
scene.background = new THREE.Color(BG);
const camera = new THREE.PerspectiveCamera(20, 1, .05, 60);
{
  const env = new THREE.Scene();
  env.background = new THREE.Color('#aebac5');
  const lamp = (w, h, p, k) => { const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({color: new THREE.Color(1, 1, 1).multiplyScalar(k), side: THREE.DoubleSide})); m.position.set(...p); m.lookAt(0, 0, 0); env.add(m); };
  lamp(10, 10, [0, 13, 2], 2); lamp(3, 13, [-12, 4, 6], 2.6); lamp(3, 13, [12, 4, -3], 1.8); lamp(14, 2, [0, 3, 13], 1.2);
  const pm = new THREE.PMREMGenerator(renderer);
  scene.environment = pm.fromScene(env, .02).texture;
  scene.environmentIntensity = .7;
}
const sun = new THREE.DirectionalLight('#ffffff', 2);
sun.position.set(-1.1, 2.4, 1.5);
sun.castShadow = true;
Object.assign(sun.shadow.camera, {left: -1.2, right: 1.2, top: 1.2, bottom: -1.2, near: .2, far: 7});
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.radius = 5; sun.shadow.bias = -.0008; sun.shadow.normalBias = .002;
scene.add(sun, new THREE.HemisphereLight('#ffffff', '#b9c4cd', .5));
const flat = new THREE.Group();
flat.rotation.x = -Math.PI / 2;
scene.add(flat);
flat.add(new THREE.Mesh(new THREE.PlaneGeometry(30, 30), new THREE.ShaderMaterial({
  depthWrite: false,
  uniforms: {uA: {value: new THREE.Color('#d5dde4')}, uL: {value: new THREE.Color('#b6c2cc')}, uB: {value: new THREE.Color(BG)}},
  vertexShader: 'varying vec2 p; void main(){ p = position.xy; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.); }',
  fragmentShader: `uniform vec3 uA, uL, uB; varying vec2 p;
    float grid(float s, float w){ vec2 g = abs(fract(p / s - .5) - .5) * s; vec2 f = fwidth(p); vec2 l = 1. - smoothstep(vec2(w), vec2(w) + f, g); return max(l.x, l.y); }
    void main(){ float d = length(p); vec3 c = mix(uA, uL, grid(.1, .0005) * .6); gl_FragColor = vec4(mix(c, uB, smoothstep(.6, 2.2, d)), 1.);
    #include <colorspace_fragment>
    }`,
})));
flat.children[0].renderOrder = -2;
const shade = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.ShadowMaterial({color: '#24323f', opacity: .26, depthWrite: false}));
shade.receiveShadow = true;
shade.renderOrder = -1;
flat.add(shade);

const ruler = document.createElement('canvas').getContext('2d');
async function load(arm, {INFO, DATA}) {
  const bytes = Uint8Array.from(atob(DATA), (c) => c.charCodeAt(0));
  const buf = await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
  const mats = {}, root = new THREE.Group(), groups = new Map(), corners = [], parts = [], b = new THREE.Box3();
  root.rotation.x = -Math.PI / 2;
  root.updateMatrixWorld(true);
  for (const [k, s] of Object.entries(INFO.mats)) mats[k] = new THREE.MeshStandardMaterial({color: new THREE.Color().setRGB(...s.color), metalness: s.metal * .35, roughness: Math.max(.4, s.rough), side: THREE.DoubleSide});
  ruler.font = '600 11px Inter, system-ui, sans-serif';
  for (const p of INFO.parts) {
    const m = INFO.meshes[p.mesh], pos = new Uint16Array(buf, m.at, m.n * 6), nor = new Int8Array(buf, m.at, m.n * 12), P = new Float32Array(m.n * 3), N = new Float32Array(m.n * 3);
    for (let i = 0; i < m.n; i++) for (let a = 0; a < 3; a++) { P[i * 3 + a] = m.lo[a] + pos[i * 6 + a] / 65535 * m.size; N[i * 3 + a] = nor[i * 12 + 8 + a] / 127; }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(P, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(N, 3));
    g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, m.at + m.n * 12, m.count), 1));
    const o = new THREE.Mesh(g, mats[p.mat]);
    new M4().fromArray(p.m).decompose(o.position, o.quaternion, o.scale);
    o.castShadow = o.receiveShadow = true;
    root.add(o);
    const own = OWN[arm].find(([re]) => re.test(p.name))?.[1];
    const way = own ? new V3(...own).multiplyScalar(.001) : new V3(p.out[12] - p.m[12], p.out[13] - p.m[13], p.out[14] - p.m[14]).multiplyScalar(VIEW[arm].pull);
    const more = MORE[arm].find(([re]) => re.test(p.name))?.[1];
    if (more) way.add(new V3(...more).multiplyScalar(.001));
    g.computeBoundingSphere();
    const part = {name: p.name, o, mat: o.material, home: o.position.clone(), way};
    parts.push(part);
    o.userData.part = part;
    o.updateMatrixWorld(true);
    const keep = () => { b.setFromObject(o); for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) corners.push(new V3(x, y, z)); };
    keep();
    o.position.add(way); o.updateMatrixWorld(true);
    keep();
    const label = important(arm, p.name);
    if (!label) continue;
    if (!groups.has(label)) { const li = document.createElement('li'); li.textContent = label; groups.set(label, {label, li, parts: [], w: Math.ceil(ruler.measureText(label).width) + 13, tx: null}); }
    const k = groups.get(label);
    k.parts.push(part); part.kind = k;
  }
  root.visible = false;
  scene.add(root);
  return {arm, root, parts, kinds: [...groups.values()], corners, mid: new THREE.Box3().setFromPoints(corners).getCenter(new V3())};
}
await document.fonts.load('600 11px Inter');
const arms = {scara: await load('scara', scara), robot: await load('robot', robot)};
// W, H: size of the drawing in its own pixels; fit: drawing to window; zoom, px, py: looking closer
const S = {arm: 'scara', k: 0, goal: 0, az: 0, el: 0, zoom: 1, px: 0, py: 0, w: 1, h: 1, W: 1, H: 1, fit: 1, top: 74, hot: null, dist: 3};
const right = new V3(), upv = new V3(), dir = new V3(), v = new V3();
const axes = () => { const a = S.az * Math.PI / 180, e = S.el * Math.PI / 180; dir.set(Math.cos(e) * Math.cos(a), Math.sin(e), Math.cos(e) * Math.sin(a)); right.set(dir.z, 0, -dir.x).normalize(); upv.crossVectors(dir, right).normalize(); };

/** one drawing that holds the tags on both sides and the arm between them, whatever the window's shape */
function plan() {
  const A = arms[S.arm], n = Math.ceil(A.kinds.length / 2), ws = A.kinds.map((k) => k.w).sort((a, b) => b - a);
  let side = 0;
  axes();
  // how wide and tall the arm is on screen, together and apart; the picture is centred on that and then stays still
  const x = [1e9, -1e9], y = [1e9, -1e9];
  for (const c of A.corners) { const a = v.copy(c).sub(A.mid).dot(right), b = v.dot(upv); x[0] = Math.min(x[0], a); x[1] = Math.max(x[1], a); y[0] = Math.min(y[0], b); y[1] = Math.max(y[1], b); }
  A.mid.addScaledVector(right, (x[0] + x[1]) / 2).addScaledVector(upv, (y[0] + y[1]) / 2);
  const w = (x[1] - x[0]) / 2, h = (y[1] - y[0]) / 2;
  // two tag columns a side, or one on a tall window: whichever leaves the names bigger
  let best = 0;
  for (const cols of A.kinds.length > 30 ? [2, 1] : [1]) for (let f = 1.45; f > .1; f *= .98) {
    const W = S.w / f, H = S.h / f, room = H - S.top / f - 16, sd = cols > 1 ? ws[0] + ws[4] + GAP * 2 + 8 : ws[0] + GAP * 2;
    if (room / n < (TAG + 3) / cols || W - 2 * sd - 30 < Math.min(room * w / h * .92, cols > 1 ? 520 : 400)) continue;
    if (f > best * 1.05) { best = f; side = sd; A.cols = cols; Object.assign(S, {fit: f, W, H}); }
    break;
  }
  A.side = side;
  const top = S.top / S.fit + 6, room = S.H - top - 10, cw = S.W - 2 * side - 30, tan = Math.tan(camera.fov * Math.PI / 360);
  S.dist = Math.max(h / (tan * room / S.H), w / (tan * cw / S.H)) * 1.05;
}

/** finds a point on the visible side of every named part: draws the pulled-apart arm once with a flat colour per name */
const eye = new THREE.WebGLRenderTarget(1, 1), black = new THREE.MeshBasicMaterial({color: 0, side: THREE.DoubleSide}), flatMats = [];
let seen = '';
const hotMat = new THREE.MeshStandardMaterial({color: '#e8590c', roughness: .5, side: THREE.DoubleSide});
function look(A) {
  const key = [A.arm, S.az, S.el, S.w, S.h, S.dist].join();
  if (key === seen) return;
  seen = key;
  const w = 720, h = Math.round(w * S.h / S.w), px = new Uint8Array(w * h * 4), bg = scene.background, tone = renderer.toneMapping;
  eye.setSize(w, h);
  A.kinds.forEach((k, i) => { flatMats[i] ||= new THREE.MeshBasicMaterial({color: new THREE.Color().setRGB((i + 1) * 8 / 255, 0, 0), side: THREE.DoubleSide}); });
  for (const p of A.parts) { p.o.position.copy(p.home).add(p.way); p.o.material = p.kind ? flatMats[A.kinds.indexOf(p.kind)] : black; }
  camera.setViewOffset(S.w, S.h, 0, 0, S.w, S.h);
  scene.background = null; flat.visible = false; renderer.shadowMap.autoUpdate = false; renderer.toneMapping = THREE.NoToneMapping;
  renderer.setRenderTarget(eye); renderer.setClearColor(0, 1); renderer.clear(); renderer.render(scene, camera);
  renderer.readRenderTargetPixels(eye, 0, 0, w, h, px);
  renderer.setRenderTarget(null);
  scene.background = bg; flat.visible = true; renderer.shadowMap.autoUpdate = true; renderer.toneMapping = tone;
  for (const p of A.parts) p.o.material = p.kind && p.kind === S.hot ? hotMat : p.mat;
  const id = (x, y) => (x < 0 || y < 0 || x >= w || y >= h ? 0 : Math.round(px[(y * w + x) * 4] / 8)), spots = A.kinds.map(() => []);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { const n = id(x, y); if (n && spots[n - 1]) spots[n - 1].push([x, y]); }
  A.kinds.forEach((k, i) => {
    k.seen = spots[i].length;
    if (!k.seen) { const o = k.parts[0].o; o.updateMatrixWorld(true); v.copy(o.geometry.boundingSphere.center).applyMatrix4(o.matrixWorld).project(camera); k.at = {x: (v.x + 1) / 2 * S.W, y: (1 - v.y) / 2 * S.H}; return; }
    // well inside the part if there is room, and as near its middle as can be
    const inside = (d) => spots[i].filter(([x, y]) => [[d, 0], [-d, 0], [0, d], [0, -d]].every(([a, b]) => id(x + a, y + b) === i + 1));
    const L = [4, 2, 1].map(inside).find((l) => l.length) || spots[i], cx = L.reduce((s, p) => s + p[0], 0) / L.length, cy = L.reduce((s, p) => s + p[1], 0) / L.length;
    const [x, y] = L.reduce((a, p) => (Math.hypot(p[0] - cx, p[1] - cy) < Math.hypot(a[0] - cx, a[1] - cy) ? p : a));
    k.at = {x: (x + .5) / w * S.W, y: (1 - (y + .5) / h) * S.H};
  });
}

/** gives every tag a row: sorted by height, two staggered columns a side, so the lines of the outer one pass between the inner tags */
function place(A) {
  const top = S.top / S.fit + 6 + TAG / 2, room = S.H - top - 10 - TAG / 2;
  const order = [...A.kinds].sort((a, b) => a.at.x - b.at.x), half = Math.ceil(order.length / 2);
  for (const [s, L] of [[-1, order.slice(0, half)], [1, order.slice(half)]]) {
    for (const k of L) { k.s = s; }
    L.sort((a, b) => a.at.y - b.at.y);
    const step = Math.min(A.cols > 1 ? 13 : 22, room / (L.length - 1)), K = Math.floor(room / step + 1e-6);
    let last = -1;
    for (const k of L) last = k.row = Math.max(last + 1, Math.round((k.at.y - top) / step));
    last = K + 1;
    for (let i = L.length - 1; i >= 0; i--) last = L[i].row = Math.min(last - 1, L[i].row);
    const inner = Math.max(...L.map((k, i) => (A.cols > 1 && k.row % 2 ? 0 : k.w)), 0);
    for (const k of L) {
      const edge = GAP + (A.cols > 1 && k.row % 2 ? inner + GAP : 0), base = s < 0 ? A.side : S.W - A.side;
      k.ex = base + s * (edge - GAP); k.bx = base;
      k.gx = s < 0 ? k.ex - k.w : k.ex; k.gy = top + k.row * step;
    }
  }
}

function draw(dt = 1) {
  const A = arms[S.arm], K = ease(S.k), tan = Math.tan(camera.fov * Math.PI / 360);
  axes();
  const per = 2 * tan * S.dist / S.H, z = S.zoom * S.fit;
  camera.position.copy(A.mid).addScaledVector(upv, (S.top / S.fit - 4) / 2 * per).addScaledVector(dir, S.dist);
  camera.up.set(0, 1, 0);
  camera.lookAt(v.copy(camera.position).sub(dir));
  camera.near = Math.max(.05, S.dist - 3); camera.far = S.dist + 14;
  camera.updateMatrixWorld();
  if (S.k > .7) look(A);
  for (const p of A.parts) p.o.position.copy(p.home).addScaledVector(p.way, K);
  camera.setViewOffset(S.w, S.h, -S.px / S.zoom, -S.py / S.zoom, S.w / S.zoom, S.h / S.zoom);
  camera.updateMatrixWorld();
  A.root.updateMatrixWorld(true);
  renderer.render(scene, camera);
  const show = clamp((S.k - .8) / .2);
  tags.style.opacity = show;
  tags.style.visibility = show ? 'visible' : 'hidden';
  if (!show) return false;
  tags.style.transform = `translate(${S.px}px,${S.py}px) scale(${z})`;
  place(A);
  const q = S.k < 1 ? 1 : 1 - Math.exp(-dt / .07);
  let a = '', d = '', h = '', moving = false;
  for (const k of A.kinds) {
    if (k.tx === null) { k.tx = k.gx; k.ty = k.gy; }
    k.tx += (k.gx - k.tx) * q; k.ty += (k.gy - k.ty) * q;
    if (Math.abs(k.gx - k.tx) + Math.abs(k.gy - k.ty) > .3) moving = true; else { k.tx = k.gx; k.ty = k.gy; }
    k.li.style.transform = `translate(${k.tx.toFixed(1)}px,${(k.ty - TAG / 2).toFixed(1)}px)`;
    const e = k.s < 0 ? k.tx + k.w : k.tx, line = `M${e.toFixed(1)} ${k.ty.toFixed(1)}H${k.bx.toFixed(1)}L${k.at.x.toFixed(1)} ${k.at.y.toFixed(1)}`;
    if (k === S.hot) h = line; else a += line;
    d += `M${(k.at.x - 2.6).toFixed(1)} ${k.at.y.toFixed(1)}a2.6 2.6 0 1 0 5.2 0a2.6 2.6 0 1 0-5.2 0`;
  }
  lines.setAttribute('d', a); dots.setAttribute('d', d); hotLine.setAttribute('d', h);
  return moving;
}
let last = 0, asked = 0, busy = false;
const wake = () => { if (!asked) { if (!busy) last = performance.now(); asked = requestAnimationFrame(tick); } };
function tick(now) {
  asked = 0;
  const dt = clamp((now - last) / 1000, .001, 1);
  last = now;
  if (S.k !== S.goal) S.k = matchMedia('(prefers-reduced-motion: reduce)').matches ? S.goal : clamp(S.k + (S.goal ? dt : -dt) / TIME);
  busy = draw(dt) || S.k !== S.goal;
  if (busy) wake();
}
function hot(k) {
  if (k === S.hot) return;
  for (const p of S.hot?.parts || []) p.o.material = p.mat;
  S.hot?.li.classList.remove('hot');
  S.hot = k;
  for (const p of k?.parts || []) p.o.material = hotMat;
  k?.li.classList.add('hot');
  wake();
}
function words() {
  go.textContent = S.goal ? 'Put it back together' : 'Separate all parts';
  for (const b of app.querySelectorAll('[data-arm]')) b.setAttribute('aria-pressed', b.dataset.arm === S.arm);
}
function choose(arm) {
  hot(null);
  for (const a of Object.values(arms)) a.root.visible = a.arm === arm;
  Object.assign(S, {arm, k: 0, goal: 0, zoom: 1, px: 0, py: 0, az: VIEW[arm].az, el: VIEW[arm].el});
  history.replaceState(null, '', '#' + arm);
  for (const k of arms[arm].kinds) k.tx = null;
  list.replaceChildren(...arms[arm].kinds.map((k) => k.li));
  plan(); words(); wake();
}
go.onclick = () => { hot(null); S.goal = 1 - S.goal; words(); wake(); };
for (const b of app.querySelectorAll('[data-arm]')) b.onclick = () => choose(b.dataset.arm);
for (const A of Object.values(arms)) for (const k of A.kinds) { k.li.onpointerenter = () => hot(k); k.li.onpointerleave = () => hot(null); }

const limit = () => { S.px = clamp(S.px, S.w * (1 - S.zoom), 0); S.py = clamp(S.py, S.h * (1 - S.zoom), 0); };
function zoom(f, x, y) {
  const z = clamp(S.zoom * f, 1, 8), g = z / S.zoom;
  S.px = x - (x - S.px) * g; S.py = y - (y - S.py) * g; S.zoom = z;
  limit(); wake();
}
app.addEventListener('wheel', (e) => { e.preventDefault(); zoom(Math.exp(-e.deltaY * (e.ctrlKey ? .01 : .0016)), e.clientX, e.clientY); }, {passive: false});
app.addEventListener('contextmenu', (e) => e.preventDefault());
const touch = new Map(), ray = new THREE.Raycaster(), at = new THREE.Vector2();
canvas.addEventListener('pointerdown', (e) => { canvas.setPointerCapture(e.pointerId); touch.set(e.pointerId, [e.clientX, e.clientY]); hot(null); });
canvas.addEventListener('pointermove', (e) => {
  const p = touch.get(e.pointerId);
  if (!p) {
    if (S.k < 1 || e.pointerType === 'touch') return;
    at.set(e.clientX / S.w * 2 - 1, 1 - e.clientY / S.h * 2);
    ray.setFromCamera(at, camera);
    hot(ray.intersectObject(arms[S.arm].root, true)[0]?.object.userData.part.kind || null);
    return;
  }
  const dx = e.clientX - p[0], dy = e.clientY - p[1], other = [...touch].find(([id]) => id !== e.pointerId)?.[1];
  if (other) { S.px += dx / 2; S.py += dy / 2; zoom(Math.hypot(e.clientX - other[0], e.clientY - other[1]) / Math.max(20, Math.hypot(p[0] - other[0], p[1] - other[1])), (e.clientX + other[0]) / 2, (e.clientY + other[1]) / 2); }
  else if (e.buttons & 2 || e.shiftKey) { S.px += dx; S.py += dy; limit(); }
  else { S.az += dx * .3; S.el = clamp(S.el + dy * .25, 0, 80); }
  touch.set(e.pointerId, [e.clientX, e.clientY]);
  wake();
});
for (const t of ['pointerup', 'pointercancel']) canvas.addEventListener(t, (e) => touch.delete(e.pointerId));

function resize() {
  S.w = innerWidth; S.h = innerHeight;
  renderer.setPixelRatio(Math.min(2, devicePixelRatio));
  renderer.setSize(S.w, S.h, false);
  camera.aspect = S.w / S.h;
  const keep = [S.az, S.el];
  Object.assign(S, {zoom: 1, px: 0, py: 0, az: VIEW[S.arm].az, el: VIEW[S.arm].el});
  plan();
  [S.az, S.el] = keep;
  wake();
}
resize();
addEventListener('resize', resize);
for (const a of Object.values(arms)) a.root.visible = true;
await warmUp(renderer, camera, [{scene}]);
choose(location.hash === '#robot' ? 'robot' : 'scara');
window.PAGE = {S, arms, draw, choose, hot};
