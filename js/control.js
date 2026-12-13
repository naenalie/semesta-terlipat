// Path following: pure pursuit, or a heading PID. Both output (v, omega) for the wheels.

import { wrapAngle, clamp } from './util.js';
import { PID } from './robot.js';

// Closest point on a polyline, and the point `ahead` further along it.
export function trackPoint(pts, x, y, ahead) {
  let best = Infinity, bi = 0, bt = 0;
  for (let i = 0; i < pts.length - 1; i++) {
    const [ax, ay] = pts[i], [bx, by] = pts[i + 1];
    const vx = bx - ax, vy = by - ay, L2 = vx * vx + vy * vy || 1e-9;
    const t = clamp(((x - ax) * vx + (y - ay) * vy) / L2, 0, 1);
    const d = (ax + vx * t - x) ** 2 + (ay + vy * t - y) ** 2;
    if (d < best) { best = d; bi = i; bt = t; }
  }
  if (pts.length === 1) return { cte: Math.hypot(pts[0][0] - x, pts[0][1] - y), look: pts[0], left: Math.hypot(pts[0][0] - x, pts[0][1] - y) };
  // walk forward `ahead`
  const [cx, cy] = [pts[bi][0] + (pts[bi + 1][0] - pts[bi][0]) * bt, pts[bi][1] + (pts[bi + 1][1] - pts[bi][1]) * bt];
  let rest = ahead, look = null, left = 0;
  for (let j = bi; j < pts.length - 1; j++) {
    const sx = j === bi ? cx : pts[j][0], sy = j === bi ? cy : pts[j][1];
    const seg = Math.hypot(pts[j + 1][0] - sx, pts[j + 1][1] - sy);
    left += seg;
    if (!look) {
      if (seg >= rest) {
        const f = rest / (seg || 1);
        look = [sx + (pts[j + 1][0] - sx) * f, sy + (pts[j + 1][1] - sy) * f];
      } else rest -= seg;
    }
  }
  if (!look) look = pts[pts.length - 1];
  return { cte: Math.sqrt(best), look, left };
}

export class Follower {
  constructor({ vmax, base, lookahead }) {
    this.vmax = vmax; this.base = base; this.Ld = lookahead;
    this.mode = 'pursuit';
    this.headPid = new PID(2.4, 0.15, 0.25, 4);
    this.out = { v: 0, w: 0, alpha: 0, kappa: 0, cte: 0, look: null, left: 0 };
  }
  step(pose, pts, dt) {
    const t = trackPoint(pts, pose.x, pose.y, this.Ld);
    const alpha = wrapAngle(Math.atan2(t.look[1] - pose.y, t.look[0] - pose.x) - pose.th);
    const wmax = (2 * this.vmax) / this.base;
    let v, w, kappa = 0;
    if (Math.abs(alpha) > 1.25) {
      // too far off: spin on the spot first
      v = 0; w = Math.sign(alpha) * wmax * 0.6;
      this.headPid.reset();
    } else if (this.mode === 'pursuit') {
      const Ld = Math.max(0.5, Math.hypot(t.look[0] - pose.x, t.look[1] - pose.y));
      kappa = (2 * Math.sin(alpha)) / Ld;
      v = this.vmax * clamp(1 - Math.abs(alpha) / 1.4, 0.25, 1);
      w = v * kappa;
    } else {
      w = this.headPid.step(alpha, dt) * wmax * 0.5;
      v = this.vmax * clamp(Math.cos(alpha) * 1.1 - 0.15, 0.2, 1);
      kappa = v > 1e-3 ? w / v : 0;
    }
    v *= clamp(t.left / (this.Ld * 1.2), 0.35, 1);
    // keep within what the wheels can do
    const lim = this.vmax * 1.1;
    let vl = v - (w * this.base) / 2, vr = v + (w * this.base) / 2;
    const s = Math.max(1, Math.abs(vl) / lim, Math.abs(vr) / lim);
    vl /= s; vr /= s;
    this.out = { v: (vl + vr) / 2, w: (vr - vl) / this.base, alpha, kappa, cte: t.cte, look: t.look, left: t.left, vl, vr };
    return this.out;
  }
}
