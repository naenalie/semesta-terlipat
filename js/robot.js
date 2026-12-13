// Differential-drive robot: two motors with lag, wheel PID loops, encoders that lie a little.

import { wrapAngle, clamp } from './util.js';

export class PID {
  constructor(kp, ki, kd, limit = 1) {
    Object.assign(this, { kp, ki, kd, limit });
    this.i = 0; this.prev = null; this.p = 0; this.d = 0; this.out = 0;
  }
  reset() { this.i = 0; this.prev = null; }
  step(err, dt) {
    this.p = this.kp * err;
    const der = this.prev === null ? 0 : (err - this.prev) / dt;
    this.prev = err;
    this.d = this.kd * der;
    const tryI = this.i + this.ki * err * dt;
    const raw = this.p + tryI + this.d;
    // anti-windup: only integrate when the output is not pinned against its limit
    if (Math.abs(raw) < this.limit || Math.sign(err) !== Math.sign(this.i)) this.i = clamp(tryI, -this.limit, this.limit);
    this.out = clamp(this.p + this.i + this.d, -this.limit, this.limit);
    return this.out;
  }
}

// Exact arc step for a differential drive.
export function arcStep(pose, dl, dr, base) {
  const ds = (dl + dr) / 2, dth = (dr - dl) / base;
  let x, y;
  if (Math.abs(dth) < 1e-6) {
    x = pose.x + ds * Math.cos(pose.th); y = pose.y + ds * Math.sin(pose.th);
  } else {
    const R = ds / dth;
    x = pose.x + R * (Math.sin(pose.th + dth) - Math.sin(pose.th));
    y = pose.y - R * (Math.cos(pose.th + dth) - Math.cos(pose.th));
  }
  return { x, y, th: wrapAngle(pose.th + dth) };
}

export class Robot {
  constructor({ x, y, th = 0, radius, vmax, rng }) {
    this.pose = { x, y, th };
    this.odom = { x, y, th };      // what the encoders believe
    this.radius = radius;
    this.base = radius * 1.7;
    this.vmax = vmax;
    this.rng = rng;
    this.wl = 0; this.wr = 0;      // real wheel speeds (cells/s)
    this.tau = 0.12;               // motor lag (s)
    this.pidL = new PID(1.1, 2.2, 0.02);
    this.pidR = new PID(1.1, 2.2, 0.02);
    this.targetL = 0; this.targetR = 0;
    this.uL = 0; this.uR = 0;
    this.slip = 0.05;              // random wheel slip (fraction)
    this.calib = 0.015;            // right encoder reads this much too long
    this.gyroBias = 0.0015;        // rad/s the gyro drifts
    this.gyroNoise = 0.0008;       // rad per step
    this.bumps = 0; this.bumped = false;
    this.travelled = 0;
  }
  // Set wanted wheel speeds; PID turns them into motor commands.
  drive(vl, vr) {
    const m = this.vmax * 1.15;
    this.targetL = clamp(vl, -m, m); this.targetR = clamp(vr, -m, m);
  }
  step(world, dt) {
    // wheel speed loops, measured by the encoders
    const encL = this.wl, encR = this.wr * (1 + this.calib);
    this.uL = this.pidL.step((this.targetL - encL) / this.vmax, dt);
    this.uR = this.pidR.step((this.targetR - encR) / this.vmax, dt);
    const k = Math.min(1, dt / this.tau);
    this.wl += (this.uL * this.vmax * 1.2 - this.wl) * k;
    this.wr += (this.uR * this.vmax * 1.2 - this.wr) * k;

    // the floor: what actually happens
    const s = this.slip;
    const dl = this.wl * dt * (1 + this.rng.gauss(s)), dr = this.wr * dt * (1 + this.rng.gauss(s));
    const next = arcStep(this.pose, dl, dr, this.base);
    const th0 = this.pose.th;
    this.bumped = false;
    if (world.collides(next.x, next.y, this.radius)) {
      this.bumped = true; this.bumps++;
      this.pose.th = next.th; // can still turn, can't push through
      this.wl *= 0.2; this.wr *= 0.2;
    } else {
      this.travelled += Math.hypot(next.x - this.pose.x, next.y - this.pose.y);
      this.pose = next;
    }
    // dead reckoning: distance from the encoders (they know nothing of slip or bumps),
    // turning from the gyro (small drift and noise)
    // the bumper switch tells it when it is pressed against a wall, so those wheel turns don't count
    const ds = this.bumped ? 0 : (this.wl + this.wr * (1 + this.calib)) / 2 * dt;
    const dth = wrapAngle(this.pose.th - th0) + this.gyroBias * dt + this.rng.gauss(this.gyroNoise);
    const mid = this.odom.th + dth / 2;
    this.odom = { x: this.odom.x + ds * Math.cos(mid), y: this.odom.y + ds * Math.sin(mid), th: wrapAngle(this.odom.th + dth) };
  }
}
