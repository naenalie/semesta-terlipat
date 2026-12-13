// Drawing the guessed surface in 3D (plain canvas, painter's algorithm, two-sided shading).

const TAU = Math.PI * 2;
// (u, v) in 0..1 -> point. u runs along the found gluing, v across it.
export const SURF = {
  bidang: (u, v) => [(u - 0.5) * 2.4, (v - 0.5) * 2.4, 0],
  silinder: (u, v) => [Math.cos(TAU * u), Math.sin(TAU * u), (v - 0.5) * 2],
  torus: (u, v) => { const R = 1.15, r = 0.48, c = R + r * Math.cos(TAU * v); return [c * Math.cos(TAU * u), c * Math.sin(TAU * u), r * Math.sin(TAU * v)]; },
  mobius: (u, v) => { const w = 0.9 * (v - 0.5), a = Math.PI * u, c = 1.1 + w * Math.cos(a); return [c * Math.cos(TAU * u), c * Math.sin(TAU * u), w * Math.sin(a)]; },
  // figure-8 immersion: going once around (u -> u+1) turns v into -v, the same twist as the gluing
  klein: (u, v) => {
    const th = TAU * u, t = TAU * v, r = 1.25, h = th / 2;
    const c = r + Math.cos(h) * Math.sin(t) - Math.sin(h) * Math.sin(2 * t);
    return [c * Math.cos(th) * 0.8, c * Math.sin(th) * 0.8, (Math.sin(h) * Math.sin(t) + Math.cos(h) * Math.sin(2 * t)) * 0.8];
  },
};

// cells: Float32Array nu*nv of -1 (open floor) .. +1 (wall), NaN unknown
export function drawSurface(ctx, W, H, shape, cells, nu, nv, view, trail, robot, colors) {
  ctx.clearRect(0, 0, W, H);
  const f = SURF[shape];
  if (!f) return;
  const cy = Math.cos(view.yaw), sy = Math.sin(view.yaw), cp = Math.cos(view.pitch), sp = Math.sin(view.pitch);
  const scale = Math.min(W, H) * 0.27 * (shape === 'klein' ? 1.05 : 1);
  const proj = (p) => {
    const x = p[0] * cy - p[1] * sy, y = p[0] * sy + p[1] * cy, z = p[2];
    const y2 = y * cp - z * sp, z2 = y * sp + z * cp;
    return [W / 2 + x * scale, H / 2 - z2 * scale, y2];
  };
  const MU = shape === 'mobius' ? nu : nu, quads = [];
  for (let i = 0; i < MU; i++) for (let j = 0; j < nv; j++) {
    const u0 = i / MU, u1 = (i + 1) / MU, v0 = j / nv, v1 = (j + 1) / nv;
    const P = [f(u0, v0), f(u1, v0), f(u1, v1), f(u0, v1)];
    const a = [P[1][0] - P[0][0], P[1][1] - P[0][1], P[1][2] - P[0][2]], b = [P[3][0] - P[0][0], P[3][1] - P[0][1], P[3][2] - P[0][2]];
    const n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const nl = Math.hypot(...n) || 1;
    // light from the viewer's upper left, both faces lit
    const lx = 0.4, ly = -0.5, lz = 0.75;
    const nx = (n[0] * cy - n[1] * sy) / nl, ny0 = (n[0] * sy + n[1] * cy) / nl, nz0 = n[2] / nl;
    const ny = ny0 * cp - nz0 * sp, nz = ny0 * sp + nz0 * cp;
    const shade = 0.45 + 0.55 * Math.abs(nx * lx + ny * ly + nz * lz);
    const pts = P.map(proj);
    const depth = (pts[0][2] + pts[1][2] + pts[2][2] + pts[3][2]) / 4;
    const c = cells ? cells[j * nu + i] : NaN;
    quads.push({ pts, depth, shade, c });
  }
  quads.sort((p, q) => q.depth - p.depth);
  for (const q of quads) {
    const base = Number.isNaN(q.c) ? colors.unknown : q.c > 0 ? colors.wall : colors.free;
    ctx.fillStyle = mix(base, q.shade);
    ctx.beginPath();
    ctx.moveTo(q.pts[0][0], q.pts[0][1]);
    for (let k = 1; k < 4; k++) ctx.lineTo(q.pts[k][0], q.pts[k][1]);
    ctx.closePath(); ctx.fill();
    ctx.strokeStyle = mix(base, q.shade * 0.85); ctx.lineWidth = 0.5; ctx.stroke();
  }
  // the robot's path, drawn on top (it would hide behind the surface; drawn thin and see-through)
  if (trail && trail.length > 1) {
    ctx.strokeStyle = colors.trail; ctx.lineWidth = 2; ctx.globalAlpha = 0.85;
    ctx.beginPath();
    let prev = null;
    for (const [u, v] of trail) {
      const p = proj(f(u, v));
      if (prev && Math.hypot(p[0] - prev[0], p[1] - prev[1]) < scale * 0.25) ctx.lineTo(p[0], p[1]);
      else ctx.moveTo(p[0], p[1]);
      prev = p;
    }
    ctx.stroke(); ctx.globalAlpha = 1;
  }
  if (robot) {
    const p = proj(f(robot[0], robot[1]));
    ctx.fillStyle = colors.robot; ctx.beginPath(); ctx.arc(p[0], p[1], 5, 0, TAU); ctx.fill();
  }
}

function mix(hex, k) {
  const n = parseInt(hex.slice(1), 16);
  const r = Math.min(255, ((n >> 16) & 255) * k), g = Math.min(255, ((n >> 8) & 255) * k), b = Math.min(255, (n & 255) * k);
  return `rgb(${r | 0},${g | 0},${b | 0})`;
}
