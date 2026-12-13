import { test } from 'node:test';
import assert from 'node:assert/strict';
import { FoldedWorld, makeTile, SHAPES } from '../js/world.js';
import { fft2, findGluings, classify, applyMotion, toDomain } from '../js/topo.js';
import { OccMap } from '../js/sense.js';
import { Sim } from '../js/sim.js';

test('folding: straight and flipped gluings', () => {
  const N = 8, cells = new Array(N * N).fill(0);
  cells[2 * N + 1] = 1;
  const torus = new FoldedWorld(N, cells, 'torus', 0, 0);
  assert.equal(torus.wall(1, 2), true);
  assert.equal(torus.wall(1 + N, 2 + 3 * N), true);
  assert.equal(torus.wall(1 - 2 * N, 2), true);
  const mob = new FoldedWorld(N, cells, 'mobius', 0, 0);
  assert.equal(mob.wall(1 + N, N - 1 - 2), true);   // one copy over: flipped
  assert.equal(mob.wall(1 + N, 2), false);
  assert.equal(mob.wall(1 + 2 * N, 2), true);       // two copies over: back to normal
  assert.equal(mob.wall(1, -1), true);              // beyond a solid edge
  const plane = new FoldedWorld(N, cells, 'bidang', 0, 0);
  assert.equal(plane.wall(-1, 3), true);
});

test('raycast stops at the first wall, also across a seam', () => {
  const N = 8, cells = new Array(N * N).fill(0);
  cells[4 * N + 2] = 1;
  const w = new FoldedWorld(N, cells, 'silinder', 0, 0);
  const r = w.raycast(6.5, 4.5, 0, 20); // goes right, wraps around to x = 8 + 2
  assert.ok(Math.abs(r - 3.5) < 1e-9, String(r));
});

test('FFT round trip', () => {
  const P = 16, re = new Float64Array(P * P), im = new Float64Array(P * P);
  for (let i = 0; i < re.length; i++) re[i] = Math.sin(i * 0.37) + (i % 5);
  const orig = re.slice();
  fft2(re, im, P); fft2(re, im, P, true);
  for (let i = 0; i < re.length; i++) assert.ok(Math.abs(re[i] - orig[i]) < 1e-8);
});

test('classify names each surface from its gluings', () => {
  const sh = (dx, dy) => ({ kind: 'geser', dx, dy, score: 1 });
  const mir = (dx) => ({ kind: 'pantul', dir: 'x', dx, axis: 80, score: 1 });
  assert.equal(classify([sh(32, 0)]).shape, 'silinder');
  assert.equal(classify([sh(32, 0), sh(-32, 0), sh(0, 32)]).shape, 'torus');
  assert.equal(classify([mir(32), sh(64, 0)]).shape, 'mobius');
  assert.equal(classify([mir(32), sh(0, 32)]).shape, 'klein');
  assert.equal(classify([], { closed: true }).shape, 'bidang');
  assert.equal(classify([]).shape, null);
});

test('mirror motion is its own kind of move', () => {
  const m = { kind: 'pantul', dir: 'x', dx: 32, axis: 10 };
  assert.deepEqual(applyMotion(m, 3, 4), [35, 16]);
  const d = toDomain([3, 10], { shape: 'mobius', gens: [m] }, [0, 0]);
  assert.ok(Math.abs(d[1] - 0.5) < 1e-9);
});

test('a map of a torus shows the two shifts', () => {
  // paint a perfect map straight from the world: 3 x 3 tile copies
  const N = 32, tile = makeTile(N, 11), M = 160, O = (M - N) >> 1;
  const w = new FoldedWorld(N, tile, 'torus', O, O);
  const m = new OccMap(M, M);
  for (let y = O - N; y < O + 2 * N; y++) for (let x = O - N; x < O + 2 * N; x++) m.L[y * M + x] = w.wall(x, y) ? 3 : -3;
  m.dirty = m.matchDirty = true;
  const { cands } = findGluings(m);
  const g = classify(cands);
  assert.equal(g.shape, 'torus');
  for (const t of g.gens) assert.equal(Math.abs(t.dx) + Math.abs(t.dy), N);
});

test('the robot finds a cylinder on its own (seed 4)', () => {
  const sim = new Sim({ seed: 4, shape: 'silinder' });
  for (let k = 0; k < 30 * 120 && !(sim.sure && sim.guess.shape === 'silinder'); k++) {
    sim.step();
    if (k % 60 === 59) sim.detect();
  }
  assert.equal(sim.guess.shape, 'silinder');
});

test('every shape has a name', () => {
  for (const k of Object.keys(SHAPES)) assert.ok(SHAPES[k].x && SHAPES[k].y);
});
