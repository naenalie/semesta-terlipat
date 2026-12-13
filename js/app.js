// The page: controls, animation loop, panels.

import { Sim } from './sim.js';
import { SHAPES } from './world.js';
import { toDomain } from './topo.js';
import { drawSurface } from './surface.js';
import { readColors, drawTile, tileLayout, MapView, drawChart } from './render.js';

const $ = (id) => document.getElementById(id);
const NAMES = { bidang: 'Bidang datar', silinder: 'Silinder', torus: 'Torus', mobius: 'Pita Möbius', klein: 'Botol Klein' };
const BINS = { bidang: [20, 20], silinder: [36, 12], torus: [36, 18], mobius: [44, 10], klein: [40, 18] };

let col = readColors();
let sim, mapView, running = false, speed = 1, seed = (Math.random() * 1e6) | 0, tileOverride = null;
let secret = true, trueShape = 'torus', lastDetect = 0, lastDetectT = -1, dist = 0, doneAt = null;
let surfCells = null, surfShape = null, surfOrigin = [0, 0];
const view3d = { yaw: 0.6, pitch: 0.95 };

function pickShape() {
  const v = $('shape').value;
  secret = v === 'rahasia';
  if (secret) { const all = Object.keys(SHAPES); trueShape = all[(Math.random() * all.length) | 0]; }
  else trueShape = v;
}

function build() {
  sim = new Sim({
    seed, shape: trueShape, tile: tileOverride,
    beams: +$('beams').value, lidarNoise: +$('noise').value, slip: +$('slip').value, gyroBias: +$('gyro').value,
    slam: $('slam').checked, useGluing: $('fold').checked,
  });
  tileOverride = sim.tile.slice();
  mapView = new MapView();
  lastDetect = 0; lastDetectT = -1; dist = 0; doneAt = null;
  surfCells = null; surfShape = null;
  setRunning(false);
  updateText();
}

function setRunning(v) {
  running = v;
  $('run').textContent = running ? 'Jeda' : (sim && sim.t > 0 ? 'Lanjut' : 'Mulai');
  $('tilehint').hidden = !(sim && sim.t === 0);
}

// ---------- detection + surface bins ----------
function detect() {
  sim.detect();
  lastDetectT = sim.t;
  buildSurface();
  updateText();
}

function buildSurface() {
  const g = sim.guess, m = sim.map, { w, h } = m;
  if (!g.shape) { surfCells = null; surfShape = null; return; }
  // centre of what the robot has seen: the "across" coordinate is measured from here
  let sx = 0, sy = 0, n = 0, x0 = w, x1 = 0, y0 = h, y1 = 0;
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) if (m.state(y * w + x)) {
    sx += x; sy += y; n++;
    if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
  }
  if (!n) return;
  surfOrigin = [sx / n, sy / n];
  const [nu, nv] = BINS[g.shape];
  const walls = new Float32Array(nu * nv), all = new Float32Array(nu * nv);
  const dom = (x, y) => g.shape === 'bidang'
    ? [(x - x0) / Math.max(1, x1 - x0 + 1), (y - y0) / Math.max(1, y1 - y0 + 1)]
    : toDomain([x, y], g, surfOrigin);
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const s = m.state(y * w + x);
    if (!s) continue;
    const d = dom(x + 0.5, y + 0.5);
    if (!d || d[1] < 0 || d[1] >= 1) continue;
    const i = Math.min(nv - 1, (d[1] * nv) | 0) * nu + Math.min(nu - 1, (d[0] * nu) | 0);
    all[i]++; if (s === 2) walls[i]++;
  }
  surfCells = new Float32Array(nu * nv);
  for (let i = 0; i < nu * nv; i++) surfCells[i] = all[i] ? (walls[i] / all[i] > 0.2 ? 1 : -1) : NaN;
  surfShape = g.shape;
  surfCells.bounds = [x0, x1, y0, y1];
}

function surfacePoint(p) {
  const g = sim.guess;
  if (!surfShape || g.shape !== surfShape) return null;
  if (surfShape === 'bidang') {
    const [x0, x1, y0, y1] = surfCells.bounds;
    return [(p[0] - x0) / Math.max(1, x1 - x0 + 1), (p[1] - y0) / Math.max(1, y1 - y0 + 1)];
  }
  const d = toDomain(p, g, surfOrigin);
  return d && d[1] >= 0 && d[1] < 1 ? d : null;
}

// ---------- text ----------
function updateText() {
  const g = sim.guess;
  const final = sim.status === 'peta lengkap';
  $('guess').textContent = g.shape ? NAMES[g.shape] : 'Belum tahu';
  $('guess-why').textContent = g.shape ? `Alasannya: ${g.why}.` : 'Peta masih terlalu kecil untuk melihat pola yang berulang.';
  let conf;
  if (!g.shape) conf = 'menunggu bukti';
  else if (final) conf = sim.sure ? 'kesimpulan akhir, sudah yakin' : 'kesimpulan akhir';
  else conf = sim.sure ? 'sejauh ini, sudah muncul berturut-turut' : 'sejauh ini, dugaan awal';
  $('guess-conf').textContent = conf;
  const reveal = $('reveal').checked;
  $('truth').textContent = reveal || !secret ? NAMES[trueShape] : 'rahasia';
  $('truth-ok').hidden = !(reveal || !secret) || !g.shape;
  $('truth-ok').textContent = g.shape === trueShape ? 'cocok' : 'belum cocok';
  $('truth-ok').dataset.ok = g.shape === trueShape ? '1' : '0';
  // evidence list
  const ev = $('evidence');
  ev.innerHTML = '';
  const conf2 = sim.evidence.filter((e) => e.hits >= 2);
  if (!conf2.length) {
    const li = document.createElement('li'); li.className = 'muted';
    li.textContent = 'Belum ada bagian peta yang terbukti berulang.'; ev.append(li);
  }
  for (const e of conf2.slice(0, 6)) {
    const c = e.c, li = document.createElement('li');
    const pct = Math.round((c.exact ?? c.match) * 100);
    li.textContent = c.kind === 'geser'
      ? `Salinan lurus, geser (${c.dx}, ${c.dy}) sel: ${pct}% dinding cocok, dari ${Math.round(c.overlap)} sel yang tumpang tindih.`
      : `Salinan terbalik, geser ${c.dx ?? c.dy} sel lalu dicerminkan: ${pct}% dinding cocok, dari ${Math.round(c.overlap)} sel.`;
    li.dataset.kind = c.kind;
    ev.append(li);
  }
}

function updateStats() {
  $('s-time').textContent = sim.t.toFixed(1) + ' dtk';
  $('s-dist').textContent = dist.toFixed(0) + ' sel';
  $('s-status').textContent = sim.status;
  $('s-err').textContent = sim.poseError(sim.est).toFixed(2) + ' sel';
  $('s-neff').textContent = sim.opt.slam ? Math.round(sim.pf.neff) + ' / ' + sim.pf.n : 'mati';
  $('s-spread').textContent = sim.opt.slam && sim.pf.spread != null ? sim.pf.spread.toFixed(2) + ' sel' : '-';
  $('s-explored').textContent = (sim.explored() * 100).toFixed(1) + '%';
}

// ---------- canvases ----------
function fit(c) {
  const r = c.getBoundingClientRect(), dpr = Math.min(2, window.devicePixelRatio || 1);
  const W = Math.max(50, Math.round(r.width)), H = Math.max(50, Math.round(r.height));
  if (c.width !== W * dpr || c.height !== H * dpr) { c.width = W * dpr; c.height = H * dpr; }
  const ctx = c.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return [ctx, W, H];
}

let hover = null;
function draw() {
  const reveal = $('reveal').checked || !secret;
  let [ctx, W, H] = fit($('tile'));
  drawTile(ctx, W, H, sim, col, { reveal, hover: sim.t === 0 ? hover : null });
  [ctx, W, H] = fit($('map'));
  mapView.draw(ctx, W, H, sim, col, { reveal: $('reveal').checked });
  [ctx, W, H] = fit($('surf'));
  if (surfShape) {
    const [nu, nv] = BINS[surfShape];
    const trail = [];
    for (const p of sim.trail.slice(-500)) { const d = surfacePoint(p); if (d) trail.push(d); }
    const rp = surfacePoint([sim.belief.x, sim.belief.y]);
    drawSurface(ctx, W, H, surfShape, surfCells, nu, nv, view3d, trail, rp,
      { unknown: col.surfUnknown, wall: col.surfWall, free: col.surfFree, trail: col.trail, robot: col.robot });
    $('surf-empty').hidden = true;
  } else { ctx.clearRect(0, 0, W, H); $('surf-empty').hidden = false; }
  [ctx, W, H] = fit($('chart'));
  drawChart(ctx, W, H, sim.history, col);
}

// ---------- loop ----------
function frame(now) {
  if (running) {
    const t0 = performance.now();
    for (let k = 0; k < speed; k++) {
      const p0 = sim.robot.pose, x = p0.x, y = p0.y;
      sim.step();
      dist += Math.hypot(sim.robot.pose.x - x, sim.robot.pose.y - y);
      if (performance.now() - t0 > 22) break;
    }
    const wantFinal = sim.status === 'peta lengkap' && sim.t > 10 && lastDetectT < sim.t - 0.5 && doneAt === null;
    if ((now - lastDetect > 600 && sim.t - lastDetectT >= 1) || wantFinal) { lastDetect = now; detect(); }
    if (sim.status === 'peta lengkap' && sim.t > 10) {
      if (doneAt === null) doneAt = sim.t;
      if (sim.t - doneAt > 3) { detect(); setRunning(false); $('run').textContent = 'Selesai'; }
    } else doneAt = null;
    if (sim.t > 600) setRunning(false);
    updateStats();
  }
  draw();
  requestAnimationFrame(frame);
}

// ---------- controls ----------
$('run').onclick = () => { if ($('run').textContent === 'Selesai') return; setRunning(!running); };
$('reset').onclick = () => { build(); updateStats(); };
$('fresh').onclick = () => { seed = (Math.random() * 1e6) | 0; tileOverride = null; pickShape(); build(); updateStats(); };
$('shape').onchange = () => { pickShape(); build(); updateStats(); };
for (const b of document.querySelectorAll('[data-speed]')) {
  b.onclick = () => {
    speed = +b.dataset.speed;
    for (const o of document.querySelectorAll('[data-speed]')) o.setAttribute('aria-pressed', o === b ? 'true' : 'false');
  };
}
$('reveal').onchange = updateText;
const live = () => {
  if (sim) {
  sim.opt.beams = +$('beams').value; sim.opt.lidarNoise = +$('noise').value;
  sim.robot.slip = +$('slip').value; sim.robot.gyroBias = +$('gyro').value;
  }
  $('v-beams').textContent = $('beams').value;
  $('v-noise').textContent = (+$('noise').value * 100).toFixed(1) + '%';
  $('v-slip').textContent = (+$('slip').value * 100).toFixed(0) + '%';
  $('v-gyro').textContent = (+$('gyro').value * 1000).toFixed(1);
};
for (const id of ['beams', 'noise', 'slip', 'gyro']) $(id).oninput = live;
$('slam').onchange = () => { sim.opt.slam = $('slam').checked; };
$('fold').onchange = () => { sim.opt.useGluing = $('fold').checked; if (!sim.opt.useGluing) sim.view = sim.map; else sim.view = sim.unfold(sim.guess.gens); };

// paint walls on the tile before the robot starts
const tc = $('tile');
function tileCell(ev) {
  const r = tc.getBoundingClientRect(), N = sim.world.N;
  const { s, ox, oy } = tileLayout(r.width, r.height, N);
  const x = Math.floor((ev.clientX - r.left - ox) / s), y = Math.floor((ev.clientY - r.top - oy) / s);
  return x >= 0 && y >= 0 && x < N && y < N ? [x, y] : null;
}
let painting = null;
tc.addEventListener('pointerdown', (ev) => {
  if (sim.t !== 0) return;
  const c = tileCell(ev); if (!c) return;
  painting = sim.tile[c[1] * sim.world.N + c[0]] ? 0 : 1;
  paint(c); tc.setPointerCapture(ev.pointerId);
});
tc.addEventListener('pointermove', (ev) => {
  hover = tileCell(ev);
  if (painting !== null && hover) paint(hover);
});
tc.addEventListener('pointerup', () => { if (painting !== null) { painting = null; build(); } });
tc.addEventListener('pointerleave', () => { hover = null; });
function paint([x, y]) {
  const N = sim.world.N;
  if (x < 1 || y < 1 || x >= N - 1 || y >= N - 1) return; // keep the seams open
  sim.tile[y * N + x] = painting;
  tileOverride = sim.tile.slice();
}

// rotate the surface by dragging
const sc = $('surf');
let drag = null;
sc.addEventListener('pointerdown', (ev) => { drag = [ev.clientX, ev.clientY]; sc.setPointerCapture(ev.pointerId); });
sc.addEventListener('pointermove', (ev) => {
  if (!drag) return;
  view3d.yaw += (ev.clientX - drag[0]) * 0.01;
  view3d.pitch = Math.max(0.05, Math.min(1.5, view3d.pitch + (ev.clientY - drag[1]) * 0.01));
  drag = [ev.clientX, ev.clientY];
});
sc.addEventListener('pointerup', () => { drag = null; });

window.addEventListener('resize', () => { col = readColors(); });

pickShape(); build(); live(); updateStats();
requestAnimationFrame(frame);
