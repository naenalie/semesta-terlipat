// Working out the shape of the world from the robot's own map.
//
// Idea: if the floor is glued to itself, the robot's unrolled map must contain the same walls
// again somewhere else, either shifted (a plain gluing) or shifted AND mirrored (a gluing with a
// twist). So we look for plane motions g with  map(g(p)) == map(p)  wherever both are known.
// Every motion is tested at once with FFT cross-correlation (one pass for shifts, one for
// shift+mirror across a horizontal line, one for shift+mirror across a vertical line).
// The motions that survive are the "deck transformations"; which ones exist tells the surface.

// ---------- 2D FFT (radix 2, in place) ----------
function fft1(re, im, off, stride, n, inv, tr, ti) {
  for (let i = 0; i < n; i++) { tr[i] = re[off + i * stride]; ti[i] = im[off + i * stride]; }
  for (let i = 1, j = 0; i < n; i++) {
    let bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { let t = tr[i]; tr[i] = tr[j]; tr[j] = t; t = ti[i]; ti[i] = ti[j]; ti[j] = t; }
  }
  for (let len = 2; len <= n; len <<= 1) {
    const ang = (inv ? 2 : -2) * Math.PI / len, wr = Math.cos(ang), wi = Math.sin(ang);
    for (let i = 0; i < n; i += len) {
      let cr = 1, ci = 0;
      for (let k = 0; k < len / 2; k++) {
        const a = i + k, b = a + len / 2;
        const xr = tr[b] * cr - ti[b] * ci, xi = tr[b] * ci + ti[b] * cr;
        tr[b] = tr[a] - xr; ti[b] = ti[a] - xi; tr[a] += xr; ti[a] += xi;
        const t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
      }
    }
  }
  for (let i = 0; i < n; i++) { re[off + i * stride] = tr[i]; im[off + i * stride] = ti[i]; }
}
export function fft2(re, im, P, inv = false) {
  const tr = new Float64Array(P), ti = new Float64Array(P);
  for (let y = 0; y < P; y++) fft1(re, im, y * P, 1, P, inv, tr, ti);
  for (let x = 0; x < P; x++) fft1(re, im, x, P, P, inv, tr, ti);
  if (inv) { const s = 1 / (P * P); for (let i = 0; i < re.length; i++) { re[i] *= s; im[i] *= s; } }
}
function spectrum(a, P) { const re = Float64Array.from(a), im = new Float64Array(P * P); fft2(re, im, P); return [re, im]; }
// out(s) += sum_x a(x) b(x+s)   given spectra A, B  (conj(A) * B)
function correlate(pairs, P) {
  const re = new Float64Array(P * P), im = new Float64Array(P * P);
  for (const [[ar, ai], [br, bi]] of pairs) {
    for (let i = 0; i < re.length; i++) { re[i] += ar[i] * br[i] + ai[i] * bi[i]; im[i] += ar[i] * bi[i] - ai[i] * br[i]; }
  }
  fft2(re, im, P, true);
  return re;
}

// ---------- layers from the occupancy map ----------
// occ: wall seen; near: within 1 cell of a wall (tolerance for drift); sure: free and far from walls;
// known: anything seen.
function layers(map, P) {
  const { w, h } = map, off = [(P - w) >> 1, (P - h) >> 1];
  const occ = new Float64Array(P * P), near = new Float64Array(P * P), sure = new Float64Array(P * P), known = new Float64Array(P * P);
  const st = new Uint8Array(w * h);
  for (let i = 0; i < w * h; i++) st[i] = map.state(i);
  let nOcc = 0;
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    const s = st[y * w + x], j = (y + off[1]) * P + x + off[0];
    if (s) known[j] = 1;
    if (s === 2) {
      occ[j] = 1; nOcc++;
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        const xx = x + dx, yy = y + dy;
        if (xx >= 0 && yy >= 0 && xx < w && yy < h) near[(yy + off[1]) * P + xx + off[0]] = 1;
      }
    }
  }
  for (let i = 0; i < P * P; i++) if (near[i]) known[i] = 1;
  for (let y = 2; y < h - 2; y++) for (let x = 2; x < w - 2; x++) {
    let ok = st[y * w + x] === 1;
    for (let dy = -2; dy <= 2 && ok; dy++) for (let dx = -2; dx <= 2 && ok; dx++) if (st[(y + dy) * w + x + dx] !== 1) ok = false;
    if (ok) sure[(y + off[1]) * P + x + off[0]] = 1;
  }
  return { occ, near, sure, known, off, nOcc };
}
// mirror an array: 'y' flips rows (y -> P-1-y), 'x' flips columns
function mirror(a, P, axis) {
  const o = new Float64Array(P * P);
  for (let y = 0; y < P; y++) for (let x = 0; x < P; x++) {
    o[y * P + x] = axis === 'y' ? a[(P - 1 - y) * P + x] : a[y * P + (P - 1 - x)];
  }
  return o;
}

// ---------- the search ----------
// Returns candidate motions in MAP cell coordinates:
//   {kind:'geser', dx, dy}                        p -> p + (dx, dy)
//   {kind:'pantul', dir:'x', dx, axis}            (x, y) -> (x + dx, 2*axis - y)   mirror across a horizontal line
//   {kind:'pantul', dir:'y', dy, axis}            (x, y) -> (2*axis - x, y + dy)   mirror across a vertical line
// each with  match (share of walls that land on walls), overlap (walls compared), clash (walls landing on open floor).
export function findGluings(map, { P = 256, minOverlap = 120, minMatch = 0.85, maxClash = 0.06, minShift = 8, minSpread = 3.5 } = {}) {
  const L = layers(map, P);
  if (L.nOcc < minOverlap) return { cands: [], nOcc: L.nOcc };
  const S = { occ: spectrum(L.occ, P), near: spectrum(L.near, P), sure: spectrum(L.sure, P), known: spectrum(L.known, P) };
  const out = [];
  const lim = (P - Math.max(map.w, map.h)) - 1; // shifts beyond this would wrap around the FFT
  for (const mode of ['geser', 'y', 'x']) {
    let occA, sureA;
    if (mode === 'geser') { occA = S.occ; sureA = S.sure; }
    else { occA = spectrum(mirror(L.occ, P, mode), P); sureA = spectrum(mirror(L.sure, P, mode), P); }
    const hit = correlate([[occA, S.near]], P);
    const cmp = correlate([[occA, S.known]], P);
    const clash = correlate([[occA, S.sure], [sureA, S.occ]], P);
    // gather local maxima of hit
    const val = (sx, sy) => hit[((sy + P) % P) * P + ((sx + P) % P)];
    const found = [];
    for (let sy = -lim; sy <= lim; sy++) for (let sx = -lim; sx <= lim; sx++) {
      const i = ((sy + P) % P) * P + ((sx + P) % P);
      const H = hit[i], C = cmp[i];
      if (C < minOverlap || H < minOverlap * minMatch) continue;
      const m = H / C, k = clash[i] / C;
      if (m < minMatch || k > maxClash) continue;
      if (mode === 'geser' && Math.hypot(sx, sy) < minShift) continue;
      // non-maximum suppression in a 5x5 window
      let peak = true;
      for (let dy = -2; dy <= 2 && peak; dy++) for (let dx = -2; dx <= 2 && peak; dx++) if ((dx || dy) && val(sx + dx, sy + dy) > H) peak = false;
      if (!peak) continue;
      found.push({ sx, sy, match: m, overlap: C, clash: k, score: H * (m - k) });
    }
    // convert array shifts to map motions
    for (const f of found) {
      if (mode === 'geser') out.push({ kind: 'geser', dx: f.sx, dy: f.sy, ...stats(f) });
      else if (mode === 'y') {
        // array: (X, Y) -> (X + sx, P-1-Y + sy); map y = Y - off  ->  y' = (P-1+sy-2off) - y
        const axis = (P - 1 + f.sy - 2 * L.off[1]) / 2 + 0.5; // +0.5: cell index -> continuous coordinate
        if (Math.abs(f.sx) < minShift) continue; // a pure mirror has a fixed line: a surface can't be glued like that
        out.push({ kind: 'pantul', dir: 'x', dx: f.sx, axis, ...stats(f) });
      } else {
        const axis = (P - 1 + f.sx - 2 * L.off[0]) / 2 + 0.5;
        if (Math.abs(f.sy) < minShift) continue;
        out.push({ kind: 'pantul', dir: 'y', dy: f.sy, axis, ...stats(f) });
      }
    }
  }
  out.sort((a, b) => b.score - a.score);
  // check the best few directly on the map: the walls that line up must not all sit on one
  // straight line (two long parallel walls line up under almost any shift, which proves nothing)
  const kept = [];
  for (const c of out.slice(0, 24)) {
    const v = verify(map, c);
    c.spread = v.spread; c.exact = v.match;
    if (v.spread >= minSpread && v.match >= minMatch * 0.9) kept.push(c);
  }
  return { cands: kept, nOcc: L.nOcc, raw: out.length };
}

export function applyMotion(c, x, y) {
  if (c.kind === 'geser') return [x + c.dx, y + c.dy];
  if (c.dir === 'x') return [x + c.dx, 2 * c.axis - y];
  return [2 * c.axis - x, y + c.dy];
}

// Direct check of one motion: share of walls that land within a cell of a wall, and how
// spread out (in both directions) the matching walls are.
export function verify(map, c) {
  const { w, h } = map;
  let n = 0, hit = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
  for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
    if (map.state(y * w + x) !== 2) continue;
    const [gx, gy] = applyMotion(c, x + 0.5, y + 0.5);
    const X = Math.floor(gx), Y = Math.floor(gy);
    if (X < 1 || Y < 1 || X >= w - 1 || Y >= h - 1) continue;
    let known = false, wall = false;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      const st = map.state((Y + dy) * w + X + dx);
      if (st) known = true;
      if (st === 2) wall = true;
    }
    if (!known) continue;
    n++;
    if (wall) { hit++; sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y; }
  }
  if (hit < 5) return { match: 0, spread: 0, n };
  const mx = sx / hit, my = sy / hit;
  const a = sxx / hit - mx * mx, b = sxy / hit - mx * my, d = syy / hit - my * my;
  const tr = a + d, det = a * d - b * b;
  const minor = tr / 2 - Math.sqrt(Math.max(0, tr * tr / 4 - det));
  return { match: hit / n, spread: Math.sqrt(Math.max(0, minor)), n };
}
const stats = (f) => ({ match: f.match, overlap: f.overlap, clash: f.clash, score: f.score });

// ---------- from motions to a surface ----------
const cross = (a, b) => a[0] * b[1] - a[1] * b[0];
const len = (a) => Math.hypot(a[0], a[1]);

// Pick a small set of generators: the shortest shift, a second shift not parallel to it,
// and the best mirror-shift. Then name the surface they make.
export function classify(cands, { closed = false } = {}) {
  const shifts = cands.filter((c) => c.kind === 'geser').map((c) => ({ ...c, v: [c.dx, c.dy] }));
  // the same shift appears as +v and -v; keep one, prefer shorter, then better score
  shifts.sort((a, b) => len(a.v) - len(b.v) || b.score - a.score);
  const gens = [];
  let t1 = null, t2 = null;
  for (const s of shifts) {
    if (!t1) { t1 = s; continue; }
    if (Math.abs(cross(t1.v, s.v)) > 0.5 * len(t1.v) * len(s.v)) { t2 = s; break; }
  }
  const mirrors = cands.filter((c) => c.kind === 'pantul');
  mirrors.sort((a, b) => Math.abs(a.dx ?? a.dy) - Math.abs(b.dx ?? b.dy) || b.score - a.score);
  const m = mirrors[0] || null;
  let shape, why;
  if (m) {
    const along = m.dir === 'x' ? [1, 0] : [0, 1];
    // a shift across the mirror line (not along it) as well -> Klein bottle
    const across = [t1, t2].find((t) => t && Math.abs(cross(along, t.v)) > 0.5 * len(t.v));
    if (across) { shape = 'klein'; gens.push(m, across); why = 'ada sambungan terbalik dan sambungan lurus yang memotongnya'; }
    else { shape = 'mobius'; gens.push(m); why = 'ada sambungan terbalik (geser lalu dicerminkan)'; }
  } else if (t1 && t2) { shape = 'torus'; gens.push(t1, t2); why = 'ada dua sambungan lurus ke arah berbeda'; }
  else if (t1) { shape = 'silinder'; gens.push(t1); why = 'ada satu sambungan lurus'; }
  else if (closed) { shape = 'bidang'; why = 'semua sisi tertutup dinding dan tidak ada yang berulang'; }
  else { shape = null; why = 'belum ada bukti, peta masih terlalu kecil'; }
  return { shape, gens, why };
}

// Fundamental-domain coordinates (u, v in 0..1) of a map point under the found generators,
// used to paint the robot's trail on the 3D surface.
export function toDomain(p, cls, origin) {
  const g = cls.gens;
  if (!cls.shape || cls.shape === 'bidang') return null;
  let x = p[0] - origin[0], y = p[1] - origin[1];
  if (cls.shape === 'silinder' || cls.shape === 'torus') {
    const a = g[0].v, b = g[1]?.v;
    if (!b) { // one shift: u along it, v across
      const L = len(a), ux = a[0] / L, uy = a[1] / L;
      let s = (x * ux + y * uy) / L; s -= Math.floor(s);
      const t = (-x * uy + y * ux) / L + 0.5;
      return [s, t];
    }
    const det = cross(a, b);
    let s = cross([x, y], b) / det, t = cross(a, [x, y]) / det;
    return [s - Math.floor(s), t - Math.floor(t)];
  }
  // mirror generators: work in the mirror's own frame (along = u, across = v)
  const m = g[0], L = Math.abs(m.dx ?? m.dy);
  let along, across;
  if (m.dir === 'x') { along = p[0] - origin[0]; across = p[1] - m.axis; }
  else { along = p[1] - origin[1]; across = p[0] - m.axis; }
  const sgn = Math.sign(m.dx ?? m.dy);
  let k = Math.floor((along * sgn) / L);
  let s = (along * sgn) / L - k;
  if (k & 1) across = -across;
  if (cls.shape === 'klein') {
    const tv = g[1].v, T = Math.abs(m.dir === 'x' ? tv[1] : tv[0]);
    let t = across / T + 0.5; t -= Math.floor(t);
    return [s, t];
  }
  return [s, across / L + 0.5];
}
