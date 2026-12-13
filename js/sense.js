// Lidar, occupancy-grid mapping and particle-filter localisation (a small SLAM loop).

import { distanceTransform, wrapAngle } from './util.js';

// ---------- lidar ----------
export function lidarScan(world, pose, { beams = 60, maxR = 30, noise = 0.03, dropout = 0.03, rng }) {
  const angles = new Float32Array(beams), ranges = new Float32Array(beams), hits = new Uint8Array(beams);
  const off = rng() * (2 * Math.PI / beams); // the spinning head never lines up exactly
  for (let k = 0; k < beams; k++) {
    const a = off + (k / beams) * 2 * Math.PI;
    angles[k] = a;
    const r = world.raycast(pose.x, pose.y, pose.th + a, maxR);
    if (rng() < dropout) { ranges[k] = NaN; continue; }
    hits[k] = r < maxR ? 1 : 0;
    ranges[k] = Math.max(0.05, r + rng.gauss(0.05 + noise * r));
  }
  return { angles, ranges, hits, maxR };
}

// ---------- occupancy grid (log-odds) ----------
export const L_OCC = 0.55, L_FREE = -0.3, L_MAX = 4.5;
export const MATCH_T = 1.6; // only walls seen several times are trusted for localisation
export const OCC_T = 0.6, FREE_T = -0.6;

export class OccMap {
  constructor(w, h) {
    this.w = w; this.h = h;
    this.L = new Float32Array(w * h);
    this.dist = null; this.dirty = true;
    this.match = null; this.matchDirty = true;
    this.bump = new Uint8Array(w * h); // walls felt by the bumper (planning only, never used for matching)
    this.occCount = 0;
  }
  idx(x, y) { return (x < 0 || y < 0 || x >= this.w || y >= this.h) ? -1 : y * this.w + x; }
  state(i) { const v = this.L[i]; return v > OCC_T ? 2 : v < FREE_T ? 1 : 0; } // 0 unknown, 1 free, 2 occ
  prob(i) { return 1 / (1 + Math.exp(-this.L[i])); }
  add(i, v) { if (i >= 0) this.L[i] = Math.max(-L_MAX, Math.min(L_MAX, this.L[i] + v)); }

  integrate(pose, scan) {
    const seen = new Set();
    const { angles, ranges, hits, maxR } = scan;
    for (let k = 0; k < angles.length; k++) {
      const r = ranges[k];
      if (Number.isNaN(r)) continue;
      const a = pose.th + angles[k];
      const len = Math.min(r, maxR);
      // a beam stops on the wall's face; push 0.3 cell in so the hit lands inside the wall cell
      const ex = pose.x + Math.cos(a) * (len + 0.3), ey = pose.y + Math.sin(a) * (len + 0.3);
      // walk the free cells (grid DDA), stopping just before the hit cell
      const dx = Math.cos(a), dy = Math.sin(a);
      let cx = Math.floor(pose.x), cy = Math.floor(pose.y);
      const hx = Math.floor(ex), hy = Math.floor(ey);
      const sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
      const tdx = dx === 0 ? 1e9 : Math.abs(1 / dx), tdy = dy === 0 ? 1e9 : Math.abs(1 / dy);
      let tx = dx === 0 ? 1e9 : (dx > 0 ? cx + 1 - pose.x : pose.x - cx) * tdx;
      let ty = dy === 0 ? 1e9 : (dy > 0 ? cy + 1 - pose.y : pose.y - cy) * tdy;
      let t = 0;
      while (t < len - 0.3) {
        if (cx === hx && cy === hy) break;
        const i = this.idx(cx, cy);
        if (i < 0) break;
        if (!seen.has(i)) { seen.add(i); this.add(i, L_FREE); }
        if (tx < ty) { t = tx; tx += tdx; cx += sx; } else { t = ty; ty += tdy; cy += sy; }
      }
      if (hits[k]) {
        const i = this.idx(hx, hy);
        if (i >= 0) { this.add(i, L_OCC - (seen.has(i) ? L_FREE : 0)); seen.add(i); }
      }
    }
    this.dirty = true; this.matchDirty = true;
  }
  matchField() {
    if (this.matchDirty || !this.match) {
      let n = 0;
      this.match = distanceTransform(this.w, this.h, (i) => { const o = this.L[i] > MATCH_T; if (o) n++; return o; }, 99);
      this.occCount = n;
      this.matchDirty = false;
    }
    return this.match;
  }
  distField() {
    if (this.dirty || !this.dist) {
      this.dist = distanceTransform(this.w, this.h, (i) => this.L[i] > OCC_T, 99);
      this.dirty = false;
    }
    return this.dist;
  }
}

// Bilinear lookup in a cell-centred distance field; outside the map counts as far.
// Cells nobody has seen yet are capped so the unexplored part does not punish a particle too hard.
export function sampleField(D, map, x, y) {
  const fx = x - 0.5, fy = y - 0.5;
  const x0 = Math.floor(fx), y0 = Math.floor(fy), tx = fx - x0, ty = fy - y0;
  const at = (cx, cy) => {
    const i = map.idx(cx, cy);
    if (i < 0) return 6;
    const d = D[i];
    return map.state(i) === 0 && d > 3 ? 3 : d;
  };
  const v = (at(x0, y0) * (1 - tx) + at(x0 + 1, y0) * tx) * (1 - ty) + (at(x0, y0 + 1) * (1 - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
  // distances are measured between cell centres; a wall's face sits half a cell from its centre
  return v > 0.5 ? v - 0.5 : 0;
}

// How well a scan fits the map from a given pose (log-likelihood over the beams that hit).
export function scanScore(scan, map, D, pose, sigma, step = 1) {
  const { angles, ranges, hits } = scan;
  const s2 = 2 * sigma * sigma;
  let ll = 0;
  for (let k = 0; k < angles.length; k += step) {
    if (!hits[k] || Number.isNaN(ranges[k])) continue;
    const a = pose.th + angles[k];
    const d = sampleField(D, map, pose.x + Math.cos(a) * ranges[k], pose.y + Math.sin(a) * ranges[k]);
    ll += Math.log(0.9 * Math.exp(-(d * d) / s2) + 0.0125);
  }
  return ll;
}

// Scan matching: nudge the pose (hill climbing) until the scan lines up with the walls already
// on the map, while staying close to what odometry said. Same idea as the "improved proposal" in GMapping.
export function scanMatch(scan, map, pose, { sigma = 0.6, sx = 0.8, sth = 0.06 } = {}) {
  const D = map.matchField();
  const prior = (p) => -(((p.x - pose.x) ** 2 + (p.y - pose.y) ** 2) / (2 * sx * sx) + wrapAngle(p.th - pose.th) ** 2 / (2 * sth * sth));
  let best = { ...pose }, bs = scanScore(scan, map, D, best, sigma) + prior(best);
  let st = [0.5, 0.5, 0.035], iters = 0;
  for (let round = 0; round < 4; round++) {
    let improved = true;
    while (improved && iters++ < 60) {
      improved = false;
      for (const [dx, dy, dt] of [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]) {
        const c = { x: best.x + dx * st[0], y: best.y + dy * st[1], th: wrapAngle(best.th + dt * st[2]) };
        const v = scanScore(scan, map, D, c, sigma) + prior(c);
        if (v > bs) { bs = v; best = c; improved = true; }
      }
    }
    st = st.map((v) => v / 2);
  }
  return { pose: best, score: bs, iters };
}

// ---------- particle filter ----------
export class ParticleFilter {
  constructor(n, pose, rng) {
    this.n = n; this.rng = rng;
    this.alpha = [0.003, 0.00003, 0.002, 0.0003]; // rot->rot, trans->rot, trans->trans, rot->trans
    this.sigma = 0.6;   // lidar fit spread (cells)
    this.beamStep = 2;
    this.p = [];
    for (let i = 0; i < n; i++) this.p.push({ x: pose.x, y: pose.y, th: pose.th, w: 1 / n });
    this.est = { ...pose };
    this.neff = n; this.resampled = false;
  }
  // Odometry motion model (Thrun, Probabilistic Robotics, sample_motion_model_odometry)
  predict(o0, o1) {
    const dx = o1.x - o0.x, dy = o1.y - o0.y;
    let trans = Math.hypot(dx, dy);
    let rot1 = trans < 1e-4 ? 0 : wrapAngle(Math.atan2(dy, dx) - o0.th);
    // driving backwards is not "turn around, drive, turn back"
    if (Math.abs(rot1) > Math.PI / 2) { rot1 = wrapAngle(rot1 - Math.PI); trans = -trans; }
    const rot2 = wrapAngle(o1.th - o0.th - rot1);
    if (trans < 1e-5 && Math.abs(rot2) < 1e-5) return;
    const [a1, a2, a3, a4] = this.alpha, g = this.rng.gauss;
    for (const q of this.p) {
      const r1 = rot1 - g(Math.sqrt(a1 * rot1 * rot1 + a2 * trans * trans));
      const t = trans - g(Math.sqrt(a3 * trans * trans + a4 * (rot1 * rot1 + rot2 * rot2))) * Math.sign(trans || 1);
      const r2 = rot2 - g(Math.sqrt(a1 * rot2 * rot2 + a2 * trans * trans));
      q.x += t * Math.cos(q.th + r1);
      q.y += t * Math.sin(q.th + r1);
      q.th = wrapAngle(q.th + r1 + r2);
    }
  }
  // Likelihood field: how close each beam end lands to a wall already on the map.
  weigh(scan, map) {
    const D = map.matchField();
    if (map.occCount < 120) return false; // map still too empty to trust
    const { angles, ranges, hits } = scan;
    const s2 = 2 * this.sigma * this.sigma;
    const zhit = 0.9, zrand = 0.1 / 8;
    let maxLog = -Infinity;
    const logs = new Float64Array(this.n);
    for (let j = 0; j < this.n; j++) {
      const q = this.p[j];
      let ll = 0;
      for (let k = 0; k < angles.length; k += this.beamStep) {
        if (!hits[k] || Number.isNaN(ranges[k])) continue;
        const a = q.th + angles[k];
        const ex = q.x + Math.cos(a) * ranges[k], ey = q.y + Math.sin(a) * ranges[k];
        const d = sampleField(D, map, ex, ey);
        ll += Math.log(zhit * Math.exp(-(d * d) / s2) + zrand);
      }
      logs[j] = ll + Math.log(q.w + 1e-300);
      if (logs[j] > maxLog) maxLog = logs[j];
    }
    let sum = 0;
    for (let j = 0; j < this.n; j++) { this.p[j].w = Math.exp(logs[j] - maxLog); sum += this.p[j].w; }
    let sq = 0;
    for (const q of this.p) { q.w /= sum; sq += q.w * q.w; }
    this.neff = 1 / sq;
    this.resampled = false;
    if (this.neff < this.n * 0.35) this.resample();
    return true;
  }
  resample() {
    const n = this.n, out = [];
    let r = this.rng() / n, c = this.p[0].w, i = 0;
    for (let m = 0; m < n; m++) {
      const u = r + m / n;
      while (u > c && i < n - 1) { i++; c += this.p[i].w; }
      const q = this.p[i];
      out.push({ x: q.x + this.rng.gauss(0.03), y: q.y + this.rng.gauss(0.03), th: q.th + this.rng.gauss(0.004), w: 1 / n });
    }
    this.p = out; this.resampled = true;
  }
  // Move the whole cloud by the correction scan matching found.
  shift(from, to) {
    const dth = wrapAngle(to.th - from.th), c = Math.cos(dth), s = Math.sin(dth);
    for (const q of this.p) {
      const rx = q.x - from.x, ry = q.y - from.y;
      q.x = to.x + c * rx - s * ry; q.y = to.y + s * rx + c * ry; q.th = wrapAngle(q.th + dth);
    }
  }
  estimate() {
    let x = 0, y = 0, c = 0, s = 0;
    for (const q of this.p) { x += q.w * q.x; y += q.w * q.y; c += q.w * Math.cos(q.th); s += q.w * Math.sin(q.th); }
    let sx = 0;
    for (const q of this.p) sx += q.w * ((q.x - x) ** 2 + (q.y - y) ** 2);
    this.est = { x, y, th: Math.atan2(s, c) };
    this.spread = Math.sqrt(sx);
    return this.est;
  }
}
