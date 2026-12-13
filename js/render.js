// 2D drawing: the hidden tile, the robot's unrolled map and the error chart.

import { applyMotion } from './topo.js';

export function readColors(el = document.documentElement) {
  const cs = getComputedStyle(el), g = (n, d) => (cs.getPropertyValue(n).trim() || d);
  return {
    paper: g('--c-paper', '#fbf8f1'), ink: g('--c-ink', '#1d1d1f'), unknown: g('--c-unknown', '#e7e2d6'),
    free: g('--c-free', '#fffdf8'), wall: g('--c-wall', '#1d1d1f'), implied: g('--c-implied', '#cfe0f2'),
    impliedWall: g('--c-implied-wall', '#4f7cac'), robot: g('--c-robot', '#d2452c'), est: g('--c-est', '#1f6f50'),
    trail: g('--c-trail', '#d2452c'), path: g('--c-path', '#1f6f50'), hit: g('--c-hit', '#d2452c'),
    glue: g('--c-glue', '#2f5fa7'), mirror: g('--c-mirror', '#b0479a'), particle: g('--c-particle', '#1f6f50'),
    odom: g('--c-odom', '#9a8f7a'), slam: g('--c-slam', '#1f6f50'), surfFree: g('--c-surf-free', '#efe6d2'),
    surfWall: g('--c-surf-wall', '#3a3a40'), surfUnknown: g('--c-surf-unknown', '#c9c3b5'),
  };
}

const hexRgb = (h) => { const n = parseInt(h.replace('#', ''), 16); return [(n >> 16) & 255, (n >> 8) & 255, n & 255]; };

function arrowHead(ctx, x0, y0, x1, y1, s) {
  const a = Math.atan2(y1 - y0, x1 - x0);
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - s * Math.cos(a - 0.45), y1 - s * Math.sin(a - 0.45));
  ctx.lineTo(x1 - s * Math.cos(a + 0.45), y1 - s * Math.sin(a + 0.45));
  ctx.closePath(); ctx.fill();
}
function arrow(ctx, x0, y0, x1, y1, s = 8) {
  ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
  arrowHead(ctx, x0, y0, x1, y1, s);
}

// ---------- the real world: one tile ----------
export function tileLayout(W, H, N) {
  const pad = 2.2, s = Math.min(W, H) / (N + pad * 2);
  return { s, ox: (W - N * s) / 2, oy: (H - N * s) / 2 };
}

export function drawTile(ctx, W, H, sim, col, { reveal, hover }) {
  const N = sim.world.N, { s, ox, oy } = tileLayout(W, H, N);
  ctx.fillStyle = col.paper; ctx.fillRect(0, 0, W, H);
  ctx.fillStyle = col.free; ctx.fillRect(ox, oy, N * s, N * s);
  ctx.fillStyle = col.wall;
  for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) if (sim.tile[y * N + x]) ctx.fillRect(ox + x * s, oy + y * s, s + 0.5, s + 0.5);
  if (hover) { ctx.strokeStyle = col.robot; ctx.lineWidth = 2; ctx.strokeRect(ox + hover[0] * s, oy + hover[1] * s, s, s); }
  // lidar hits, folded back onto the tile
  const r = sim.robot.pose, sc = sim.scan, w = sim.world;
  ctx.fillStyle = col.hit;
  for (let k = 0; k < sc.ranges.length; k++) {
    if (!sc.hits[k] || Number.isNaN(sc.ranges[k])) continue;
    const a = r.th + sc.angles[k], d = sc.ranges[k];
    const f = w.foldPose({ x: r.x + Math.cos(a) * d, y: r.y + Math.sin(a) * d, th: 0 });
    ctx.fillRect(ox + f.x * s - 1.5, oy + f.y * s - 1.5, 3, 3);
  }
  // the true robot
  const p = w.foldPose(r);
  const rx = ox + p.x * s, ry = oy + p.y * s, rr = sim.radius * s;
  ctx.fillStyle = col.robot; ctx.beginPath(); ctx.arc(rx, ry, rr, 0, Math.PI * 2); ctx.fill();
  ctx.strokeStyle = col.paper; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(rx, ry); ctx.lineTo(rx + Math.cos(p.th) * rr, ry + Math.sin(p.th) * rr); ctx.stroke();
  // frame
  ctx.strokeStyle = col.ink; ctx.lineWidth = 2; ctx.strokeRect(ox, oy, N * s, N * s);
  if (reveal) drawGlueMarks(ctx, sim.world.rule, ox, oy, N * s, col);
}

// Classic gluing diagram: matching arrows on edges that are glued; a thick bar on solid edges.
function drawGlueMarks(ctx, rule, x, y, L, col) {
  const off = 14, m = L / 2;
  ctx.lineWidth = 3;
  const edge = (kind, side) => {
    if (kind === 'dinding') {
      ctx.strokeStyle = col.ink; ctx.lineWidth = 6;
      ctx.beginPath();
      if (side === 'x') { ctx.moveTo(x, y); ctx.lineTo(x, y + L); ctx.moveTo(x + L, y); ctx.lineTo(x + L, y + L); }
      else { ctx.moveTo(x, y); ctx.lineTo(x + L, y); ctx.moveTo(x, y + L); ctx.lineTo(x + L, y + L); }
      ctx.stroke(); ctx.lineWidth = 3; return;
    }
    const c = side === 'x' ? col.glue : col.mirror;
    ctx.strokeStyle = c; ctx.fillStyle = c;
    if (side === 'x') {
      // left edge always points down; the right edge points down (straight) or up (flipped)
      arrow(ctx, x - off, y + m - 24, x - off, y + m + 24, 10);
      if (kind === 'sambung') arrow(ctx, x + L + off, y + m - 24, x + L + off, y + m + 24, 10);
      else arrow(ctx, x + L + off, y + m + 24, x + L + off, y + m - 24, 10);
    } else {
      for (const yy of [y - off, y + L + off]) {
        arrow(ctx, x + m - 30, yy, x + m + 10, yy, 10);
        arrow(ctx, x + m - 10, yy, x + m + 30, yy, 10);
      }
    }
  };
  edge(rule.x, 'x');
  edge(rule.y, 'y');
}

// ---------- the robot's unrolled map ----------
export class MapView {
  constructor() { this.box = null; this.img = null; this.buf = null; }
  // keep the view on the part of the map that is known, with some room around it
  updateBox(sim) {
    const m = sim.view, { w, h } = m;
    let x0 = w, y0 = h, x1 = 0, y1 = 0;
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      if (!m.state(y * w + x)) continue;
      if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
    }
    if (x1 < x0) { x0 = x1 = sim.belief.x; y0 = y1 = sim.belief.y; }
    let cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, half = Math.max(x1 - x0, y1 - y0) / 2 + 6;
    half = Math.max(half, 24); half = Math.min(half, w / 2);
    const target = { cx, cy, half };
    if (!this.box) this.box = target;
    else for (const k of ['cx', 'cy', 'half']) this.box[k] += (target[k] - this.box[k]) * 0.08;
  }
  draw(ctx, W, H, sim, col, { reveal }) {
    const { w, h } = sim.map;
    if (!this.buf) { this.img = new ImageData(w, h); this.buf = document.createElement('canvas'); this.buf.width = w; this.buf.height = h; }
    const d = this.img.data, real = sim.map, view = sim.view;
    const cU = hexRgb(col.unknown), cF = hexRgb(col.free), cW = hexRgb(col.wall), cI = hexRgb(col.implied), cIW = hexRgb(col.impliedWall);
    for (let i = 0; i < w * h; i++) {
      const s = real.state(i);
      let c = s === 2 ? cW : s === 1 ? cF : cU;
      if (!s && view !== real) { const v = view.state(i); if (v === 2) c = cIW; else if (v === 1) c = cI; }
      d[i * 4] = c[0]; d[i * 4 + 1] = c[1]; d[i * 4 + 2] = c[2]; d[i * 4 + 3] = 255;
    }
    this.buf.getContext('2d').putImageData(this.img, 0, 0);
    this.updateBox(sim);
    const b = this.box, sc = Math.min(W, H) / (2 * b.half);
    const X = (x) => W / 2 + (x - b.cx) * sc, Y = (y) => H / 2 + (y - b.cy) * sc;
    ctx.fillStyle = col.unknown; ctx.fillRect(0, 0, W, H);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(this.buf, X(0), Y(0), w * sc, h * sc);
    // the robot's path through the plane
    if (sim.trail.length > 1) {
      ctx.strokeStyle = col.trail; ctx.lineWidth = 2; ctx.beginPath();
      sim.trail.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
      ctx.stroke();
    }
    if (reveal && sim.trueTrail.length > 1) {
      ctx.strokeStyle = col.odom; ctx.lineWidth = 1; ctx.setLineDash([3, 3]); ctx.beginPath();
      sim.trueTrail.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
      ctx.stroke(); ctx.setLineDash([]);
    }
    if (sim.path) {
      ctx.strokeStyle = col.path; ctx.lineWidth = 2; ctx.setLineDash([6, 4]); ctx.beginPath();
      sim.path.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
      ctx.stroke(); ctx.setLineDash([]);
    }
    if (sim.target) {
      ctx.strokeStyle = col.path; ctx.lineWidth = 2;
      const tx = X(sim.target[0] + 0.5), ty = Y(sim.target[1] + 0.5);
      ctx.beginPath(); ctx.moveTo(tx - 6, ty - 6); ctx.lineTo(tx + 6, ty + 6); ctx.moveTo(tx + 6, ty - 6); ctx.lineTo(tx - 6, ty + 6); ctx.stroke();
    }
    ctx.fillStyle = col.particle;
    for (const q of sim.pf.p) ctx.fillRect(X(q.x) - 1, Y(q.y) - 1, 2, 2);
    // gluings the robot believes in: an arrow from a spot to where that spot repeats
    const gens = sim.guess.gens || [];
    const ref = [sim.start[0], sim.start[1]];
    gens.forEach((g) => {
      const [gx, gy] = applyMotion(g, ref[0], ref[1]);
      const c = g.kind === 'geser' ? col.glue : col.mirror;
      ctx.strokeStyle = c; ctx.fillStyle = c; ctx.lineWidth = 3;
      arrow(ctx, X(ref[0]), Y(ref[1]), X(gx), Y(gy), 12);
      if (g.kind === 'pantul') {
        ctx.setLineDash([8, 5]); ctx.lineWidth = 2; ctx.beginPath();
        if (g.dir === 'x') { ctx.moveTo(0, Y(g.axis)); ctx.lineTo(W, Y(g.axis)); }
        else { ctx.moveTo(X(g.axis), 0); ctx.lineTo(X(g.axis), H); }
        ctx.stroke(); ctx.setLineDash([]);
      }
      ctx.font = '600 13px ' + getComputedStyle(document.body).fontFamily;
      const label = g.kind === 'geser' ? 'salinan' : 'salinan terbalik';
      const lx = X(gx) + 8, ly = Y(gy) - 8;
      ctx.lineWidth = 4; ctx.strokeStyle = col.paper; ctx.strokeText(label, lx, ly);
      ctx.fillText(label, lx, ly);
    });
    // estimated pose
    const e = sim.belief, rr = Math.max(4, sim.radius * sc);
    ctx.fillStyle = col.est; ctx.beginPath(); ctx.arc(X(e.x), Y(e.y), rr, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = col.paper; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(X(e.x), Y(e.y)); ctx.lineTo(X(e.x) + Math.cos(e.th) * rr, Y(e.y) + Math.sin(e.th) * rr); ctx.stroke();
    if (reveal) {
      const r = sim.robot.pose;
      ctx.strokeStyle = col.robot; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(X(r.x), Y(r.y), rr + 3, 0, Math.PI * 2); ctx.stroke();
    }
    ctx.strokeStyle = col.ink; ctx.lineWidth = 2; ctx.strokeRect(1, 1, W - 2, H - 2);
  }
}

// ---------- small line chart: SLAM error vs. odometry-only error ----------
export function drawChart(ctx, W, H, hist, col) {
  ctx.fillStyle = col.free; ctx.fillRect(0, 0, W, H);
  ctx.strokeStyle = col.ink; ctx.lineWidth = 1.5; ctx.strokeRect(0.75, 0.75, W - 1.5, H - 1.5);
  if (hist.length < 2) return;
  const t0 = hist[0].t, t1 = hist[hist.length - 1].t;
  let m = 1; for (const h of hist) m = Math.max(m, h.slam, h.odom);
  const X = (t) => 6 + (t - t0) / Math.max(1e-6, t1 - t0) * (W - 12), Y = (v) => H - 6 - v / m * (H - 22);
  for (const [k, c, wd] of [['odom', col.odom, 1.5], ['slam', col.slam, 2.5]]) {
    ctx.strokeStyle = c; ctx.lineWidth = wd; ctx.beginPath();
    hist.forEach((h, i) => (i ? ctx.lineTo(X(h.t), Y(h[k])) : ctx.moveTo(X(h.t), Y(h[k]))));
    ctx.stroke();
  }
  ctx.fillStyle = col.ink; ctx.font = '11px ' + getComputedStyle(document.body).fontFamily;
  ctx.fillText(`maks ${m.toFixed(1)} sel`, 8, 13);
}
