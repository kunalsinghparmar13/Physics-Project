// gestures.py in JavaScript, so an online visitor's own browser reads the camera pictures instead of the server.
// The maths and numbers must stay the same as in gestures.py; tests/test_hands_js.py compares the two.
// MediaPipe finds the 21 hand points. The library and its hand model come from Google's official addresses.
const LIB = 'https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@1.5.0';
const MODEL = 'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task';

const FINGERS = ['index', 'middle', 'ring', 'little'];
const CHAINS = {index: [0, 5, 6, 7, 8], middle: [0, 9, 10, 11, 12], ring: [0, 13, 14, 15, 16], little: [0, 17, 18, 19, 20]};
const PALM = [0, 5, 9, 13, 17], OPEN = .15, PINCH = .6, FIST = 1, THUMB_CLEAR = .4;
const BEND = {index: [0, 28, 102, 184], middle: [0, 31, 144, 196], ring: [0, 36, 160, 198], little: [0, 39, 168, 196]};
const SHORTER = [[.1, .25, .45, .64, .81, .95, 1], [165, 135, 100, 88, 62, 38, 0]];
const REST = 22, FULL = 215, FOLDED = 0, FIST_ON = [105, 120], FIST_OFF = [85, 100], THUMB_UP = .75, PINCH_ON = .38, PINCH_OFF = .55;
const START_CM = 50, VIEW_CM = 41, SIDE_CM = 8.7, TOP_CM = 10.3, TIP = [[9, 21, 32, 47], [0, 25, 40, 50]], START_FRAMES = 12;

const DEG = 180 / Math.PI, sub = (a, b) => a.map((v, i) => v - b[i]), norm = a => Math.sqrt(a.reduce((s, v) => s + v * v, 0));
const lim = (v, a, b) => Math.min(Math.max(v, a), b), sum = a => a.reduce((s, v) => s + v, 0), dist = (a, b) => norm(sub(a, b));
const middle = a => [...a].sort((p, q) => p - q)[a.length >> 1];
function angle(a, b) { const n = norm(a) * norm(b); return n < 1e-12 ? 0 : DEG * Math.acos(lim(sum(a.map((v, i) => v * b[i])) / n, -1, 1)); }
function interp(x, xs, ys) {
  if (x <= xs[0]) return ys[0];
  for (let i = 1; i < xs.length; i++) if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys.at(-1);
}

class OneEuro {
  constructor({cutoff = 1.2, beta = .6, d = 1} = {}) { Object.assign(this, {cutoff, beta, d, x: null, t: null, dx: 0}); }
  next(x, t) {
    if (this.x === null || t - this.t > .7) { this.x = x; this.t = t; this.dx = 0; return x; }
    const dt = Math.max(t - this.t, 1e-3), alpha = cut => { const r = 2 * Math.PI * cut * dt; return r / (r + 1); };
    let a = alpha(this.d);
    this.dx = a * (x - this.x) / dt + (1 - a) * this.dx;
    a = alpha(this.cutoff + this.beta * Math.abs(this.dx));
    this.x = a * x + (1 - a) * this.x; this.t = t;
    return this.x;
  }
}

function totalBend(world, f) {
  const p = CHAINS[f].map(i => world[i]), v = p.slice(1).map((b, i) => sub(b, p[i]));
  return sum(v.slice(1).map((b, i) => angle(v[i], b)));
}
const width = w => Math.max(dist(w[5], w[17]), 1e-9), pinchGap = w => dist(w[4], w[8]) / width(w), thumbAcross = w => dist(w[4], w[17]) / width(w);
function fingerReach(img, aspect) {
  const p = img.map(([x, y]) => [x * aspect, y]), palm = Math.max(dist(p[0], p[9]), 1e-9);
  return FINGERS.map(f => dist(p[CHAINS[f][1]], p[CHAINS[f][4]]) / palm);
}
function fingerBends(world, pinching, reach, cal, fist) {
  const out = [], deg = [];
  FINGERS.forEach((f, i) => {
    const bend = Math.max((totalBend(world, f) - cal.rest[i]) / (FULL - cal.rest[i]) * BEND[f][3], interp(reach[i] / cal.reach[i], ...SHORTER));
    deg.push(bend); out.push(interp(bend, BEND[f], [0, OPEN, PINCH, FIST]));
  });
  const [first, rest] = fist ? FIST_OFF : FIST_ON, others = deg.slice(1), gap = pinchGap(world);
  if (deg[0] > first && sum(others) / 3 > rest && Math.min(...others) > first - 15) return [[gap < THUMB_UP ? FOLDED : OPEN, FIST, FIST, FIST, FIST], false];
  let thumb = interp(thumbAcross(world) / cal.thumb, [.6, .95], [PINCH, OPEN]);
  pinching = gap < (pinching ? PINCH_OFF : PINCH_ON) && out[0] < .85;
  if (pinching) thumb = out[0] = PINCH; else if (out[0] > PINCH) thumb = Math.min(thumb, THUMB_CLEAR);
  return [[thumb, ...out], pinching];
}
function palmPose(img, aspect) {
  const p = img.map(([x, y]) => [x * aspect, y]), c = [0, 1].map(k => sum(PALM.map(i => p[i][k])) / 5), up = sub(p[9], p[0]);
  return [c[0] / aspect, c[1], Math.max(norm(up), 1.35 * dist(p[5], p[17])), DEG * Math.atan2(up[0], -up[1])];
}
function palmScale(world, img, aspect) {
  const a = PALM.map(i => [img[i][0] * aspect, img[i][1]]), b = PALM.map(i => world[i].slice(0, 2));
  const [ca, cb] = [a, b].map(q => [0, 1].map(k => sum(q.map(p => p[k])) / 5));
  let top = 0, low = 0;
  a.forEach((p, i) => { for (const k of [0, 1]) { top += (p[k] - ca[k]) * (b[i][k] - cb[k]); low += (b[i][k] - cb[k]) ** 2; } });
  return Math.max(top, 0) / Math.max(low, 1e-12);
}
const palmMove = (u, v, near, aspect) => [(u - .5) * aspect * VIEW_CM / near, (.5 - v) * VIEW_CM / near, START_CM * (1 - 1 / near)];
const pictureEdge = (u, v, near, aspect) => [lim((u - .5) / Math.max(.5 - SIDE_CM / VIEW_CM * near / aspect, .15), -1, 1), lim((.5 - v) / Math.max(.5 - TOP_CM / VIEW_CM * near, .22), -1, 1)];
function palmSlope(world) { const d = sub(world[9], world[0]); return DEG * Math.atan2(-d[2], Math.hypot(d[0], d[1])); }

class Calibration {
  constructor() { Object.assign(this, {first: [], rest: Array(4).fill(REST), reach: [.95, 1.05, .97, .79], thumb: 1.6, top: null}); }
  update(world, reach) {
    const read = FINGERS.map(f => totalBend(world, f));
    if (this.first.length < 15) {
      this.first.push([...read, ...reach, thumbAcross(world)]);
      if (this.first.length == 15) {
        const mid = this.first[0].map((_, i) => middle(this.first.map(r => r[i])));
        for (let i = 0; i < 4; i++) if (mid[i] < 95 && mid[4 + i] > .6 * this.reach[i]) { this.rest[i] = mid[i]; this.reach[i] = mid[4 + i]; }
        if (mid[8] > 1.2) this.thumb = mid[8];
      }
    } else {
      this.rest = this.rest.map((r, i) => read[i] < r ? r + .1 * (Math.max(read[i], 5) - r) : r);
      this.top ??= this.reach.map(r => r * 1.05);
      this.reach = this.reach.map((r, i) => Math.min(reach[i], this.top[i]) > r ? r + .1 * (Math.min(reach[i], 1.3, this.top[i]) - r) : r);
    }
    return this;
  }
}

// hand points in, arm control values out: the same as GestureTracker.update in gestures.py
export class HandReader {
  constructor() { this.reset(); }
  reset() { Object.assign(this, {f: {}, fingers: new Calibration(), pinch: false, fist: false, spot: null, ref: null, sizes: [], slopes: [], level: null, tip: 0}); }
  smooth(name, x, t, how) { return (this.f[name] ??= new OneEuro(how)).next(x, t); }
  // hands: [{img: 21 mirrored points 0..1, world: 21 points in metres}], t in seconds
  update(hands, aspect, t) {
    let best = null;
    for (const h of hands) { const d = this.spot ? dist(this.spot, h.img[0]) : -dist(h.img[0], h.img[9]); if (!best || d < best.d) best = {d, ...h}; }
    if (!best) return {ok: false, hand: null, hint: 'Show your open palm to the camera'};
    const {img, world} = best, reach = fingerReach(img, aspect);
    this.spot = img[0];
    let bends; [bends, this.pinch] = fingerBends(world, this.pinch, reach, this.fingers.update(world, reach), this.fist);
    this.fist = Math.min(...bends.slice(1)) == FIST;
    bends = bends.map((b, i) => this.smooth('finger' + i, b, t, {cutoff: 2, beta: 2}));
    let [u, v, size, tilt] = palmPose(img, aspect);
    const sizes = [size, palmScale(world, img, aspect)];
    if (!this.ref) {
      this.sizes = [...this.sizes.filter(s => Math.abs(s[0] / size - 1) < .12), sizes];
      this.slopes = [...this.slopes, palmSlope(world)].slice(-START_FRAMES);
      if (this.sizes.length >= START_FRAMES) { this.level = middle(this.slopes); this.ref = [0, 1].map(k => Math.max(middle(this.sizes.map(s => s[k])), 1e-9)); }
    }
    const near = lim(this.smooth('near', this.ref ? Math.max(...sizes.map((s, k) => s / this.ref[k])) : 1, t, {cutoff: .8, beta: .8}), .4, 3);
    u = this.smooth('u', u, t); v = this.smooth('v', v, t);
    if (this.ref && !this.pinch && sum(bends.slice(1)) < 2) this.tip = interp(palmSlope(world) - this.level, ...TIP);
    const [side, top] = pictureEdge(u, v, near, aspect);
    return {ok: true, hint: '', hand: {points: img, bends, pinch: this.pinch, u, v, near, side, top, tip: this.smooth('tip', this.tip, t, {cutoff: 1, beta: .02}),
      move: this.ref ? palmMove(u, v, near, aspect) : null, tilt: this.smooth('tilt', tilt, t, {cutoff: 1, beta: .02})}};
  }
}

let finder = null;                                          // loaded once per page
export async function browserTracker() {
  finder ??= (async () => {
    const {FilesetResolver, HandLandmarker} = await import(LIB + '/vision_bundle.mjs'), files = await FilesetResolver.forVisionTasks(LIB + '/wasm');
    const make = delegate => HandLandmarker.createFromOptions(files, {baseOptions: {modelAssetPath: MODEL, delegate}, runningMode: 'VIDEO', numHands: 2,
      minHandDetectionConfidence: .55, minHandPresenceConfidence: .55, minTrackingConfidence: .55});
    return make('GPU').catch(() => make('CPU'));
  })().catch(e => { finder = null; throw e; });
  const found = await finder, reader = new HandReader();
  let last = 0;
  return {reset: () => reader.reset(), update(canvas) {
    const now = last = Math.max(performance.now(), last + 1), r = found.detectForVideo(canvas, now);
    return reader.update(r.landmarks.map((p, i) => ({img: p.map(q => [q.x, q.y]), world: r.worldLandmarks[i].map(q => [q.x, q.y, q.z])})), canvas.width / canvas.height, now / 1000);
  }};
}
