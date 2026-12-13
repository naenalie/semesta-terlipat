// Ties it together: folded world + robot + lidar + SLAM + frontier exploration + shape detection.

import { FoldedWorld, SHAPES, makeTile } from './world.js';
import { Robot } from './robot.js';
import { lidarScan, OccMap, ParticleFilter } from './sense.js';
import { costGrid, frontiers, smooth, dijkstra, walkBack, nearestOpen } from './plan.js';
import { Follower } from './control.js';
import { findGluings, classify, verify, applyMotion } from './topo.js';
import { makeRng, wrapAngle } from './util.js';

export const DT = 1 / 30, SENSE_DT = 0.1, PLAN_DT = 0.5;

function applyDelta(pose, o0, o1) {
  const dx = o1.x - o0.x, dy = o1.y - o0.y;
  const c = Math.cos(o0.th), s = Math.sin(o0.th);
  const lx = c * dx + s * dy, ly = -s * dx + c * dy;
  const C = Math.cos(pose.th), S = Math.sin(pose.th);
  return { x: pose.x + C * lx - S * ly, y: pose.y + S * lx + C * ly, th: wrapAngle(pose.th + o1.th - o0.th) };
}

export class Sim {
  constructor(opt = {}) {
    this.opt = {
      seed: 7, shape: 'torus', N: 32, M: 160, tile: null,
      beams: 90, maxR: 13, lidarNoise: 0.01, slip: 0.05, calib: 0.006, gyroBias: 0.0003, particles: 120, slam: true, ...opt,
    };
    const o = this.opt;
    this.rng = makeRng(o.seed);
    const N = o.N, M = o.M, O = (M - N) >> 1;
    this.tile = o.tile ? o.tile.slice() : makeTile(N, o.seed * 7 + 1);
    this.world = new FoldedWorld(N, this.tile, o.shape, O, O);
    this.radius = 0.85; this.vmax = 3.2;
    // start somewhere open inside tile copy 0
    let sx = O + N / 2, sy = O + N / 2;
    for (let k = 0; k < 500; k++) {
      const x = O + 3 + this.rng() * (N - 6), y = O + 3 + this.rng() * (N - 6);
      if (!this.world.collides(x, y, this.radius + 1.2)) { sx = x; sy = y; break; }
    }
    this.robot = new Robot({ x: sx, y: sy, th: this.rng() * 2 * Math.PI, radius: this.radius, vmax: this.vmax, rng: this.rng });
    this.robot.slip = o.slip; this.robot.calib = o.calib; this.robot.gyroBias = o.gyroBias;
    this.map = new OccMap(M, M);
    this.pf = new ParticleFilter(o.particles, this.robot.pose, this.rng);
    this.follower = new Follower({ vmax: this.vmax, base: this.robot.base, lookahead: 1.8 });
    this.est = { ...this.robot.pose }; this.belief = { ...this.robot.pose };
    this.lastOdom = { ...this.robot.odom };
    this.start = [sx, sy];
    this.t = 0; this.senseAcc = SENSE_DT; this.planAcc = PLAN_DT;
    this.path = null; this.target = null; this.frontierList = [];
    this.status = 'siap'; this.done = false; this.backup = 0;
    this.trail = []; this.trueTrail = [];
    this.history = [];
    this.found = { cands: [], nOcc: 0 };
    this.guess = { shape: null, gens: [], why: 'belum ada bukti, peta masih terlalu kecil' };
    this.streak = 0; this.detections = 0; this.firstSure = null;
    this.evidence = []; // gluings seen in at least one check: {c, hits}
    this.view = this.map; // the map plus what the confirmed gluings say must be there (for SLAM + planning)
    this.sense();
  }

  sense() {
    const r = this.robot;
    this.scan = lidarScan(this.world, r.pose, { beams: this.opt.beams, maxR: this.opt.maxR, noise: this.opt.lidarNoise, rng: this.rng });
    if (this.opt.slam) {
      this.pf.predict(this.lastOdom, r.odom);
      this.pf.weigh(this.scan, this.view);
      this.est = this.pf.estimate();
    } else this.est = { ...r.odom };
    this.lastOdom = { ...r.odom };
    this.map.integrate(this.est, this.scan);
    this.belief = { ...this.est };
  }

  plan() {
    const { w, h } = this.map;
    const cost = costGrid(this.view, this.radius);
    this.cost = cost;
    const me = nearestOpen(cost, w, h, this.belief.x, this.belief.y, 4);
    if (!me) { this.path = null; this.status = 'terjepit'; return; }
    const edge = 6;
    const fr = frontiers(this.view, cost).filter((f) => f.target[0] > edge && f.target[1] > edge && f.target[0] < w - edge && f.target[1] < h - edge);
    this.frontierList = fr;
    const { g, from } = dijkstra(w, h, cost, me);
    let best = null, bs = Infinity;
    for (const f of fr) {
      const c = g[f.target[1] * w + f.target[0]];
      if (!(c < Infinity)) continue;
      let score = c - Math.min(f.size, 30) * 0.3;
      if (this.target && Math.hypot(f.target[0] - this.target[0], f.target[1] - this.target[1]) < 3) score *= 0.7;
      if (score < bs) { bs = score; best = f; }
    }
    if (!best) { this.path = null; this.target = null; this.status = 'peta lengkap'; return; }
    const cells = walkBack(from, w, best.target);
    this.target = best.target;
    this.path = smooth(cells, cost, w);
    if (this.path.length === 1) this.path.push(this.path[0].slice());
    this.status = 'menjelajah';
  }

  // Look for repeated (or mirrored) copies of the map and name the surface.
  detect() {
    this.found = findGluings(this.map);
    // remember gluings across checks; a gluing has to show up twice before it counts
    for (const c of this.found.cands) {
      const e = this.evidence.find((e) => same(e.c, c));
      if (e) { e.hits++; e.c = c; e.seen = this.detections; } else this.evidence.push({ c, hits: 1, seen: this.detections });
    }
    // drop remembered gluings the map now argues against
    this.evidence = this.evidence.filter((e) => {
      if (e.seen === this.detections) return true;
      const v = verify(this.map, e.c);
      return !(v.n > 150 && v.match < 0.65) && (e.hits >= 2 || this.detections - e.seen < 3);
    });
    const confirmed = this.evidence.filter((e) => e.hits >= 2).map((e) => e.c);
    const closed = this.status === 'peta lengkap' && this.t > 10;
    const g = classify(confirmed, { closed });
    if (g.shape && g.shape === this.guess.shape) this.streak++;
    else this.streak = g.shape ? 1 : 0;
    this.guess = g; this.detections++;
    if (this.streak >= 2 && this.firstSure === null) this.firstSure = this.t;
    if (this.streak >= 2) this.sureShape = g.shape;
    if (this.opt.useGluing !== false) this.view = this.unfold(g.gens);
    return g;
  }

  // Copy what the robot has seen through the confirmed gluings: if the floor is glued, the
  // walls over there must be the same as the walls over here. Only real scans feed the
  // shape check; this filled-in map is used for localisation and planning.
  unfold(gens) {
    if (!gens.length) return this.map;
    const src = this.map, { w, h } = src;
    const full = new OccMap(w, h);
    full.L.set(src.L); full.bump = src.bump;
    const moves = [];
    for (const g of gens) {
      moves.push(g);
      moves.push(g.kind === 'geser' ? { kind: 'geser', dx: -g.dx, dy: -g.dy } : g.dir === 'x' ? { ...g, dx: -g.dx } : { ...g, dy: -g.dy });
    }
    for (let pass = 0; pass < 3; pass++) {
      const L = full.L.slice();
      for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
        const v = L[y * w + x];
        if (Math.abs(v) < 0.6) continue;
        for (const m of moves) {
          const [gx, gy] = applyMotion(m, x + 0.5, y + 0.5);
          const X = Math.floor(gx), Y = Math.floor(gy);
          if (X < 0 || Y < 0 || X >= w || Y >= h) continue;
          const j = Y * w + X;
          if (Math.abs(full.L[j]) < 0.6) full.L[j] = v * 0.8;
        }
      }
    }
    full.dirty = full.matchDirty = true;
    return full;
  }
  get sure() { return this.streak >= 2; }

  step(dt = DT) {
    if (this.done) return;
    const r = this.robot;
    this.t += dt; this.planAcc += dt;
    if (this.planAcc >= PLAN_DT || !this.path) { this.planAcc = 0; this.plan(); }
    if (this.backup > 0) {
      this.backup -= dt; r.drive(-this.vmax * 0.4, -this.vmax * 0.4);
      if (this.backup <= 0) this.planAcc = PLAN_DT;
    } else if (this.path) {
      const c = this.follower.step(this.belief, this.path, dt);
      r.drive(c.vl, c.vr);
    } else r.drive(0, 0);
    const o0 = { ...r.odom };
    r.step(this.world, dt);
    this.belief = applyDelta(this.belief, o0, r.odom);
    if (r.bumped && this.backup <= 0) {
      const dir = (r.wl + r.wr) >= 0 ? 0 : Math.PI;
      for (const da of [-0.5, 0, 0.5]) {
        const a = this.belief.th + dir + da, d = this.radius + 0.6;
        const i = this.map.idx(Math.floor(this.belief.x + Math.cos(a) * d), Math.floor(this.belief.y + Math.sin(a) * d));
        if (i >= 0) this.map.bump[i] = 1;
      }
      this.backup = 0.4;
    }
    this.senseAcc += dt;
    if (this.senseAcc >= SENSE_DT) { this.senseAcc = 0; this.sense(); }
    const last = this.trail[this.trail.length - 1];
    if (!last || Math.hypot(last[0] - this.belief.x, last[1] - this.belief.y) > 0.5) {
      this.trail.push([this.belief.x, this.belief.y]);
      this.trueTrail.push([r.pose.x, r.pose.y]);
    }
    if (this.history.length === 0 || this.t - this.history[this.history.length - 1].t >= 0.5) {
      this.history.push({ t: this.t, slam: this.poseError(this.est), odom: this.poseError(r.odom) });
      if (this.history.length > 800) this.history.shift();
    }
  }
  poseError(p) { return Math.hypot(p.x - this.robot.pose.x, p.y - this.robot.pose.y); }
  explored() { let k = 0; for (let i = 0; i < this.map.L.length; i++) if (this.map.state(i)) k++; return k / this.map.L.length; }
}

// How far the robot's answer is from the hidden truth (for the evaluation table).
function same(a, b) {
  if (a.kind !== b.kind) return false;
  if (a.kind === 'geser') return Math.hypot(a.dx - b.dx, a.dy - b.dy) < 2.5;
  if (a.dir !== b.dir) return false;
  return Math.abs((a.dx ?? a.dy) - (b.dx ?? b.dy)) < 2.5 && Math.abs(a.axis - b.axis) < 2;
}

export function compareWithTruth(sim) {
  const truth = sim.world.truth(), g = sim.guess;
  const ok = g.shape === sim.opt.shape;
  const errs = [];
  for (const t of truth) {
    let best = Infinity;
    for (const c of sim.found.cands) {
      if (t.kind === 'geser' && c.kind === 'geser') {
        for (const s of [1, -1]) best = Math.min(best, Math.hypot(c.dx - s * t.dx, c.dy - s * t.dy));
      }
      if (t.kind === 'pantul' && c.kind === 'pantul' && c.dir === 'x') {
        best = Math.min(best, Math.abs(Math.abs(c.dx) - t.dx) + Math.abs(c.axis - t.axis) % (t.dx));
      }
    }
    errs.push(best);
  }
  return { ok, errs };
}
