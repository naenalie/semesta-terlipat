// Planning on the robot's own map: inflated obstacles, A*, frontiers, path smoothing.

import { Heap } from './util.js';

// cost[i]: Infinity = blocked, otherwise step multiplier. Unknown cells are allowed but cost more
// (optimistic planning: assume the unknown is open until the lidar says otherwise).
export function costGrid(map, radius, unknownCost = 2.2) {
  const D = map.distField();
  const n = map.w * map.h, cost = new Float32Array(n);
  const hard = radius + 0.7, soft = radius * 2.4;
  const B = map.bump, br = Math.ceil(radius + 0.7);
  const bumped = new Uint8Array(n);
  for (let i = 0; i < n; i++) if (B[i]) {
    const x = i % map.w, y = (i / map.w) | 0;
    for (let yy = y - br; yy <= y + br; yy++) for (let xx = x - br; xx <= x + br; xx++) {
      if (xx < 0 || yy < 0 || xx >= map.w || yy >= map.h || (xx - x) ** 2 + (yy - y) ** 2 > br * br) continue;
      bumped[yy * map.w + xx] = 1;
    }
  }
  for (let i = 0; i < n; i++) {
    const st = map.state(i);
    if (bumped[i]) { cost[i] = Infinity; continue; }
    if (st === 2 || D[i] < hard) { cost[i] = Infinity; continue; }
    let c = st === 0 ? unknownCost : 1;
    if (D[i] < soft) c += (soft - D[i]) / soft * 2.5; // keep away from walls when there is room
    cost[i] = c;
  }
  return cost;
}

const N8 = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];

export function astar(w, h, cost, start, goal, maxIter = 200000) {
  const si = start[1] * w + start[0], gi = goal[1] * w + goal[0];
  if (!(cost[si] < Infinity) || !(cost[gi] < Infinity)) return null;
  const g = new Float32Array(w * h).fill(Infinity), from = new Int32Array(w * h).fill(-1);
  const closed = new Uint8Array(w * h);
  const hf = (x, y) => {
    const dx = Math.abs(x - goal[0]), dy = Math.abs(y - goal[1]);
    return (dx + dy) + (Math.SQRT2 - 2) * Math.min(dx, dy);
  };
  const open = new Heap();
  g[si] = 0; open.push(hf(start[0], start[1]), si);
  let it = 0, expanded = 0;
  while (open.size && it++ < maxIter) {
    const i = open.pop();
    if (closed[i]) continue;
    closed[i] = 1; expanded++;
    if (i === gi) break;
    const x = i % w, y = (i / w) | 0;
    for (const [dx, dy, l] of N8) {
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const j = ny * w + nx;
      if (closed[j] || !(cost[j] < Infinity)) continue;
      if (dx && dy && (!(cost[y * w + nx] < Infinity) || !(cost[ny * w + x] < Infinity))) continue; // no corner cutting
      const ng = g[i] + l * (cost[i] + cost[j]) / 2;
      if (ng < g[j]) { g[j] = ng; from[j] = i; open.push(ng + hf(nx, ny), j); }
    }
  }
  if (from[gi] < 0 && si !== gi) return null;
  const path = [];
  for (let c = gi; c !== -1; c = from[c]) path.push([c % w, (c / w) | 0]);
  path.reverse();
  path.expanded = expanded;
  path.length2 = g[gi];
  return path;
}

// Free, known cells that touch unknown ones, grouped into frontier blobs.
export function frontiers(map, cost) {
  const { w, h } = map;
  const isF = new Uint8Array(w * h);
  for (let y = 1; y < h - 1; y++) for (let x = 1; x < w - 1; x++) {
    const i = y * w + x;
    if (map.state(i) !== 1 || !(cost[i] < Infinity)) continue;
    if (map.state(i - 1) === 0 || map.state(i + 1) === 0 || map.state(i - w) === 0 || map.state(i + w) === 0) isF[i] = 1;
  }
  const seen = new Uint8Array(w * h), out = [];
  for (let s = 0; s < isF.length; s++) {
    if (!isF[s] || seen[s]) continue;
    const cells = [], st = [s]; seen[s] = 1;
    while (st.length) {
      const i = st.pop(); cells.push(i);
      const x = i % w, y = (i / w) | 0;
      for (const [dx, dy] of N8) {
        const j = (y + dy) * w + x + dx;
        if (isF[j] && !seen[j]) { seen[j] = 1; st.push(j); }
      }
    }
    if (cells.length < 3) continue;
    let cx = 0, cy = 0;
    for (const i of cells) { cx += i % w; cy += (i / w) | 0; }
    cx /= cells.length; cy /= cells.length;
    // target: the frontier cell nearest the blob centre
    let best = cells[0], bd = Infinity;
    for (const i of cells) { const d = (i % w - cx) ** 2 + (((i / w) | 0) - cy) ** 2; if (d < bd) { bd = d; best = i; } }
    out.push({ cells, size: cells.length, target: [best % w, (best / w) | 0] });
  }
  return out;
}

function clear(cost, w, x0, y0, x1, y1, limit) {
  const n = Math.ceil(Math.hypot(x1 - x0, y1 - y0) * 2) + 1;
  for (let k = 0; k <= n; k++) {
    const x = Math.floor(x0 + (x1 - x0) * k / n), y = Math.floor(y0 + (y1 - y0) * k / n);
    const c = cost[y * w + x];
    if (!(c < limit)) return false;
  }
  return true;
}

// Cell path -> fewer waypoints (cell centres), keeping line of sight on cheap cells.
export function smooth(path, cost, w) {
  if (!path || path.length < 3) return path ? path.map(([x, y]) => [x + 0.5, y + 0.5]) : null;
  const out = [[path[0][0] + 0.5, path[0][1] + 0.5]];
  let a = 0;
  while (a < path.length - 1) {
    let b = path.length - 1;
    while (b > a + 1 && !clear(cost, w, path[a][0] + 0.5, path[a][1] + 0.5, path[b][0] + 0.5, path[b][1] + 0.5, 1.6)) b--;
    out.push([path[b][0] + 0.5, path[b][1] + 0.5]);
    a = b;
  }
  return out;
}

export function pathLength(pts) {
  let s = 0;
  for (let i = 1; i < pts.length; i++) s += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  return s;
}

// One Dijkstra flood from the robot: cost to every reachable cell (used to pick a frontier).
export function dijkstra(w, h, cost, start, maxCost = Infinity) {
  const si = start[1] * w + start[0];
  const g = new Float32Array(w * h).fill(Infinity), from = new Int32Array(w * h).fill(-1);
  if (!(cost[si] < Infinity)) return { g, from };
  const open = new Heap(), done = new Uint8Array(w * h);
  g[si] = 0; open.push(0, si);
  while (open.size) {
    const i = open.pop();
    if (done[i]) continue;
    done[i] = 1;
    if (g[i] > maxCost) break;
    const x = i % w, y = (i / w) | 0;
    for (const [dx, dy, l] of N8) {
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const j = ny * w + nx;
      if (done[j] || !(cost[j] < Infinity)) continue;
      if (dx && dy && (!(cost[y * w + nx] < Infinity) || !(cost[ny * w + x] < Infinity))) continue;
      const ng = g[i] + l * (cost[i] + cost[j]) / 2;
      if (ng < g[j]) { g[j] = ng; from[j] = i; open.push(ng, j); }
    }
  }
  return { g, from };
}

export function walkBack(from, w, target) {
  const path = [];
  for (let c = target[1] * w + target[0]; c !== -1; c = from[c]) path.push([c % w, (c / w) | 0]);
  return path.reverse();
}

// Nearest cell that the planner allows, searching outward in rings.
export function nearestOpen(cost, w, h, x, y, maxR = 8) {
  const cx = Math.floor(x), cy = Math.floor(y);
  if (cost[cy * w + cx] < Infinity) return [cx, cy];
  for (let r = 1; r <= maxR; r++) {
    let best = null, bd = Infinity;
    for (let yy = cy - r; yy <= cy + r; yy++) for (let xx = cx - r; xx <= cx + r; xx++) {
      if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
      if (Math.max(Math.abs(xx - cx), Math.abs(yy - cy)) !== r) continue;
      if (!(cost[yy * w + xx] < Infinity)) continue;
      const d = (xx + 0.5 - x) ** 2 + (yy + 0.5 - y) ** 2;
      if (d < bd) { bd = d; best = [xx, yy]; }
    }
    if (best) return best;
  }
  return null;
}
