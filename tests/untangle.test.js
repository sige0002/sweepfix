import assert from "node:assert/strict";
import { test } from "node:test";
import { compile, scan } from "../src/sweep.js";
import { repair } from "../src/repair.js";
import { untangle } from "../src/untangle.js";

const slide = (name, parent, child, axis, velocity) => ({
  name,
  parent,
  child,
  axis,
  velocity,
  type: "prismatic",
  min: -2,
  max: 2,
});
const ball = (link, a, r) => ({ link, a, b: a, r });
function fixture({ xSpeed = 1.25, ySpeed = 0.4, obstacle = [0, 0, 0] } = {}) {
  return compile({
    joints: [
      slide("x", "world", "rail", [1, 0, 0], xSpeed),
      slide("y", "rail", "tip", [0, 1, 0], ySpeed),
    ],
    bodies: [ball("world", obstacle, 0.15), ball("tip", [0, 0, 0], 0.05)],
  });
}
const line = (n) =>
  Array.from({ length: n }, (_, i) => ({
    t: -2 + (4 * i) / (n - 1),
    q: [-1 + (2 * i) / (n - 1), 0],
  }));
const opts = {
  margin: 0.01,
  maxDelta: 0.3,
  locked: ["x"],
  respectVelocity: true,
};
function verify(model, input, report, options) {
  assert.equal(report.status, "repaired", report.reason);
  assert.equal(report.inserted, 0);
  assert.equal(report.frames.length, input.length);
  const { frames } = report;
  assert.equal(report.after.status, "clear");
  assert.equal(scan(model, frames, { margin: options.margin }).status, "clear");
  const joints = model.spec.joints.filter((j) => j.type !== "fixed");
  let peak = 0;
  for (const [i, { t, q }] of frames.entries()) {
    assert.equal(t, input[i].t);
    for (const [k, j] of joints.entries()) {
      const d = Math.abs(q[k] - input[i].q[k]);
      assert.ok(d <= options.maxDelta);
      if (options.locked?.includes(j.name)) assert.equal(d, 0);
      if (i && options.respectVelocity && j.velocity)
        assert.ok(
          Math.abs(q[k] - frames[i - 1].q[k]) / (t - frames[i - 1].t) <=
            j.velocity,
        );
      peak = Math.max(peak, d);
    }
  }
  assert.equal(report.maxChange, peak);
  return report.frames;
}
function reject(r) {
  assert.equal(r.status, "failed");
  assert.equal(r.frames, null);
  assert.equal(r.inserted, 0);
  assert.equal(r.maxChange, 0);
  assert.ok(r.probes <= 32000);
}

test("correcting a colliding knot leaves timestamps and distant poses unchanged", () => {
  const frames = line(41),
    model = fixture(),
    original = structuredClone(frames);
  reject(repair(model, frames, opts));
  const report = untangle(model, frames, opts);
  const out = verify(model, frames, report, opts);
  assert.deepEqual(frames, original);
  assert.deepEqual(untangle(model, frames, opts), report);
  assert.deepEqual(out[0], frames[0]);
  assert.deepEqual(out.at(-1), frames.at(-1));
  assert.ok(Math.abs(out[20].q[1]) > 0.21);
  assert.ok(Math.abs(out[15].q[1]) > 0);
  assert.ok(Math.abs(out[15].q[1]) < Math.abs(out[20].q[1]));
});

test("a between-knot crossing can require moving both endpoints", () => {
  const model = fixture(),
    input = line(2);
  const out = verify(model, input, untangle(model, input, opts), opts);
  assert.ok(out[0].q[1] * out[1].q[1] > 0);
  assert.ok(Math.abs(out[0].q[1] + out[1].q[1]) > 0.42);
});

test("the first and last recorded poses themselves may be in collision", () => {
  const model = fixture();
  const input = [
    { t: -1, q: [0, 0] },
    { t: -0.2, q: [0, 0] },
    { t: 0.4, q: [0, 0] },
  ];
  const out = verify(model, input, untangle(model, input, opts), opts);
  for (const f of out) assert.ok(Math.abs(f.q[1]) > 0.21);
});

test("simultaneous independent collisions require moving both branches", () => {
  const model = compile({
    joints: [
      { ...slide("left", "world", "a", [0, 1, 0], 1), xyz: [-1, 0, 0] },
      { ...slide("right", "world", "b", [0, 1, 0], 1), xyz: [1, 0, 0] },
      slide("spare", "world", "c", [0, 1, 0], 1),
    ],
    bodies: [
      ball("world", [-1, 0, 0], 0.15),
      ball("world", [1, 0, 0], 0.15),
      ball("a", [0, 0, 0], 0.05),
      ball("b", [0, 0, 0], 0.05),
    ],
  });
  const input = [
    { t: 0, q: [0, 0, 0.2] },
    { t: 1, q: [0, 0, 0.3] },
  ];
  const options = { ...opts, locked: [] };
  const out = verify(model, input, untangle(model, input, options), options);
  for (const [i, f] of out.entries()) {
    assert.ok(Math.abs(f.q[0]) > 0.21 && Math.abs(f.q[1]) > 0.21);
    assert.equal(f.q[2], input[i].q[2]);
  }
  reject(untangle(model, input, { ...opts, locked: ["right"] }));
});

test("a 200-pose record crossing four times passes an independent continuous distance calculation", () => {
  const frames = Array.from({ length: 200 }, (_, i) => ({
    t: 0.08 * i,
    q: [-Math.cos((4 * Math.PI * i) / 199), 0],
  }));
  const model = fixture();
  const out = verify(model, frames, untangle(model, frames, opts), opts);
  for (let i = 1; i < out.length; i++) {
    const [x, y] = out[i - 1].q,
      dx = out[i].q[0] - x,
      dy = out[i].q[1] - y;
    const u = Math.max(
      0,
      Math.min(1, -(x * dx + y * dy) / (dx * dx + dy * dy || 1)),
    );
    assert.ok(Math.hypot(x + u * dx, y + u * dy) > 0.21);
  }
});

test("speed limiting can use displacement on both sides of a jump", () => {
  const model = fixture({ xSpeed: 1, obstacle: [0, 1, 0] });
  const input = [
    { t: 0, q: [-1, 0] },
    { t: 1.5, q: [1, 0] },
  ];
  const options = { respectVelocity: true, maxDelta: 0.25 };
  const report = untangle(model, input, options);
  assert.equal(report.before.status, "clear");
  const out = verify(model, input, report, options);
  assert.deepEqual(
    out.map((f) => f.q[0]),
    [-0.75, 0.75],
  );
  reject(untangle(model, input, { ...options, maxDelta: 0.24 }));
  reject(untangle(model, input, { ...options, locked: ["x"] }));
  const untouched = untangle(model, input);
  assert.equal(untouched.status, "clear");
  assert.deepEqual(untouched.frames, input);
  assert.notEqual(untouched.frames[0].q, input[0].q);
});

test("speed projection is followed by a sweep and bounded collision edits", () => {
  const model = fixture({ xSpeed: 1 }),
    input = [
      { t: 0, q: [-1, 0] },
      { t: 1.5, q: [1, 0] },
    ];
  const options = { ...opts, locked: [] };
  verify(model, input, untangle(model, input, options), options);
});

test("no partial output on conflicting locks, a tight bound or an unresolved scan", () => {
  const input = line(21),
    model = fixture();
  for (const options of [
    { ...opts, locked: ["x", "y"] },
    { ...opts, maxDelta: 0.2 },
    { ...opts, maxDelta: 0 },
  ])
    reject(untangle(model, input, options));
  const near = [
    { t: 0, q: [0, 0.200000000000001] },
    { t: 1, q: [0, 0.200000000000001] },
  ];
  const result = untangle(model, near);
  assert.equal(result.before.status, "unknown");
  reject(result);
});

test("unknown lock names, bad bounds and original out-of-limit positions throw", () => {
  const model = fixture();
  assert.throws(() => untangle(model, line(2), { locked: ["unknown"] }));
  assert.throws(() => untangle(model, line(2), { maxDelta: NaN }));
  assert.throws(() =>
    untangle(model, [
      { t: 0, q: [0, 0] },
      { t: 1, q: [3, 0] },
    ]),
  );
});

test("roundoff in a speed cone still permits a bounded edit at decimal times", () => {
  const model = fixture({ xSpeed: 0.1, obstacle: [0, 1, 0] });
  const input = [
    { t: 0, q: [0.2, 0] },
    { t: 0.1, q: [0.95, 0] },
  ];
  const options = { respectVelocity: true, maxDelta: 0.5 };
  const result = untangle(model, input, options);
  verify(model, input, result, options);
  // Total correction of at least .75 - .1*.1 is required across the two poses.
  assert.ok(result.maxChange >= 0.37 - 1e-12 && result.maxChange < 0.371);
});
