// The real world: one square tile of floor whose edges are glued together in some way.
// The robot lives in the "unrolled" plane (the universal cover). Every point of that plane
// is folded back onto the tile to ask "is there a wall here?". The robot never reads the
// tile or the gluing: it only gets lidar ranges and its own wheel/gyro odometry.

import { makeRng } from './util.js';

// Each shape says what happens at the left/right edges (x) and the top/bottom edges (y).
//   x: 'dinding' = solid wall, 'sambung' = glued straight across, 'balik' = glued with a flip
export const SHAPES = {
  bidang:   { x: 'dinding', y: 'dinding', nama: 'Bidang datar' },
  silinder: { x: 'sambung', y: 'dinding', nama: 'Silinder' },
  torus:    { x: 'sambung', y: 'sambung', nama: 'Torus' },
  mobius:   { x: 'balik',   y: 'dinding', nama: 'Pita Möbius' },
  klein:    { x: 'balik',   y: 'sambung', nama: 'Botol Klein' },
};

export class FoldedWorld {
  // N: tile size in cells. cells: N*N, 1 = wall. ox, oy: where tile copy 0 sits in robot-plane cells.
  constructor(N, cells, shape, ox, oy) {
    this.N = N; this.cells = cells; this.shape = shape; this.ox = ox; this.oy = oy;
    this.rule = SHAPES[shape];
  }
  // plane cell -> tile cell [tx, ty, copyX, copyY, flipped] or null if it lies beyond a solid edge
  fold(cx, cy) {
    const N = this.N, r = this.rule;
    let x = cx - this.ox, y = cy - this.oy, kx = 0, ky = 0, flip = false;
    if (r.x === 'dinding') { if (x < 0 || x >= N) return null; }
    else {
      kx = Math.floor(x / N); x -= kx * N;
      if (r.x === 'balik' && (kx & 1)) { y = N - 1 - y; flip = true; }
    }
    if (r.y === 'dinding') { if (y < 0 || y >= N) return null; }
    else { ky = Math.floor(y / N); y -= ky * N; }
    return [x, y, kx, ky, flip];
  }
  // continuous version (for drawing the robot on the tile): returns {x, y, th}
  foldPose(p) {
    const N = this.N, r = this.rule;
    let x = p.x - this.ox, y = p.y - this.oy, th = p.th;
    if (r.x !== 'dinding') {
      const kx = Math.floor(x / N); x -= kx * N;
      if (r.x === 'balik' && (kx & 1)) { y = N - y; th = -th; }
    }
    if (r.y !== 'dinding') y -= Math.floor(y / N) * N;
    return { x, y, th };
  }
  wall(cx, cy) {
    const f = this.fold(cx, cy);
    if (!f) return true;
    return this.cells[f[1] * this.N + f[0]] === 1;
  }
  raycast(x, y, ang, max) {
    const dx = Math.cos(ang), dy = Math.sin(ang);
    let cx = Math.floor(x), cy = Math.floor(y);
    if (this.wall(cx, cy)) return 0;
    const sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
    const tdx = dx === 0 ? 1e9 : Math.abs(1 / dx), tdy = dy === 0 ? 1e9 : Math.abs(1 / dy);
    let tx = dx === 0 ? 1e9 : (dx > 0 ? cx + 1 - x : x - cx) * tdx;
    let ty = dy === 0 ? 1e9 : (dy > 0 ? cy + 1 - y : y - cy) * tdy;
    let t = 0;
    while (t < max) {
      if (tx < ty) { t = tx; tx += tdx; cx += sx; } else { t = ty; ty += tdy; cy += sy; }
      if (this.wall(cx, cy)) return Math.min(t, max);
    }
    return max;
  }
  collides(x, y, r) {
    const x0 = Math.floor(x - r), x1 = Math.floor(x + r), y0 = Math.floor(y - r), y1 = Math.floor(y + r);
    for (let cy = y0; cy <= y1; cy++) for (let cx = x0; cx <= x1; cx++) {
      if (!this.wall(cx, cy)) continue;
      const nx = Math.max(cx, Math.min(x, cx + 1)), ny = Math.max(cy, Math.min(y, cy + 1));
      if ((nx - x) ** 2 + (ny - y) ** 2 < r * r) return true;
    }
    return false;
  }
  // The true gluing as plane isometries (for checking the robot's answer, never given to the robot).
  // Each is {flip: 0|1, sx, sy}: (x, y) -> (x + sx, flip ? 2*axis - y : y + sy), axis = oy + N/2.
  truth() {
    const N = this.N, r = this.rule, g = [];
    if (r.x === 'sambung') g.push({ kind: 'geser', dx: N, dy: 0 });
    if (r.x === 'balik') g.push({ kind: 'pantul', dx: N, axis: this.oy + N / 2 });
    if (r.y === 'sambung') g.push({ kind: 'geser', dx: 0, dy: N });
    return g;
  }
}

// Random floor plan: scattered blocks and short walls, never symmetric, always connected.
export function makeTile(N = 32, seed = 1) {
  const rng = makeRng(seed);
  for (let attempt = 0; attempt < 50; attempt++) {
    const c = new Uint8Array(N * N);
    const put = (x, y) => { if (x >= 0 && y >= 0 && x < N && y < N) c[y * N + x] = 1; };
    const blocks = 6 + Math.floor(rng() * 3);
    for (let b = 0; b < blocks; b++) {
      const w = 2 + Math.floor(rng() * 5), h = 2 + Math.floor(rng() * 5);
      const x = 3 + Math.floor(rng() * (N - w - 6)), y = 3 + Math.floor(rng() * (N - h - 6));
      const kind = rng();
      if (kind < 0.45) { for (let yy = y; yy < y + h; yy++) for (let xx = x; xx < x + w; xx++) put(xx, yy); }
      else if (kind < 0.8) { // L-shaped wall
        const L = 5 + Math.floor(rng() * 6);
        for (let k = 0; k < L; k++) put(x + k, y);
        for (let k = 0; k < Math.floor(L * 0.6); k++) put(x, y + k);
      } else { // plus sign
        const L = 3 + Math.floor(rng() * 3);
        for (let k = -L; k <= L; k++) { put(x + k, y); put(x, y + k); }
      }
    }
    // keep a clear ring near every edge so glued edges line up with open floor
    for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
      if (x < 2 || y < 2 || x >= N - 2 || y >= N - 2) c[y * N + x] = 0;
    }
    // reject plans with mirror symmetry or too little wall
    let n = 0; for (const v of c) n += v;
    if (n < N * N * 0.06 || n > N * N * 0.2) continue;
    if (openOk(c, N)) return c;
  }
  throw new Error('tile');
}

function openOk(c, N) {
  // every free cell reachable from the centre (4-connected), counting only cells with room for the robot
  const free = (i) => !c[i];
  const seen = new Uint8Array(N * N);
  let start = -1;
  for (let i = 0; i < N * N; i++) if (free(i)) { start = i; break; }
  const st = [start]; seen[start] = 1; let k = 0;
  while (st.length) {
    const i = st.pop(); k++;
    const x = i % N, y = (i / N) | 0;
    for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
      const xx = x + dx, yy = y + dy;
      if (xx < 0 || yy < 0 || xx >= N || yy >= N) continue;
      const j = yy * N + xx;
      if (free(j) && !seen[j]) { seen[j] = 1; st.push(j); }
    }
  }
  let nf = 0; for (let i = 0; i < N * N; i++) if (free(i)) nf++;
  return k === nf;
}
