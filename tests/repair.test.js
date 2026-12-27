import { test } from "node:test";
import assert from "node:assert/strict";
import { compile, scan } from "../src/sweep.js";
import { repair } from "../src/repair.js";

const x = [1, 0, 0],
  y = [0, 1, 0],
  z = [0, 0, 1];
const slide = (name, parent, child, axis) => ({
  name,
  parent,
  child,
  axis,
  type: "prismatic",
  min: -2,
  max: 2,
});
const ball = (link, a, r) => ({ link, a, b: a, r });
const pair = [
  { t: 0, q: [-1, 0] },
  { t: 2, q: [1, 0] },
];

function fixture(obstacles = [[0, 0]], dx = {}, dy = {}) {
  return compile({
    joints: [
      { ...slide("x", "root", "rail", x), ...dx },
      { ...slide("y", "rail", "tip", y), ...dy },
    ],
    bodies: [
      ball("tip", [0, 0, 0], 0.05),
      ...obstacles.map(([u, v]) => ball("root", [u, v, 0], 0.15)),
    ],
  });
}

// Exact point-to-segment closest approach for the XY slide, independent of scan.
function verifySlide(path, obstacles, margin) {
  for (const [i, f] of path.entries()) {
    if (!i) continue;
    const [a, b] = path[i - 1].q,
      u = f.q[0] - a,
      v = f.q[1] - b;
    assert.ok(f.t > path[i - 1].t);
    for (const [h, k] of obstacles) {
      const t = Math.min(
        1,
        Math.max(0, ((h - a) * u + (k - b) * v) / (u * u + v * v || 1)),
      );
      assert.ok(Math.hypot(a + t * u - h, b + t * v - k) > 0.2 + margin);
    }
  }
}

function failed(result) {
  assert.equal(result.status, "failed");
  assert.equal(result.frames, null);
  assert.equal(result.inserted, 0);
  assert.equal(result.maxChange, 0);
  assert.ok(result.reason.length);
  assert.ok(result.probes <= 24000);
}

test("a head-on crossing gets a repeatable bounded detour with exact original knots", () => {
  const input = structuredClone(pair);
  const model = fixture(undefined, { velocity: 1 }, { velocity: 0.45 });
  const opts = {
    margin: 0.015,
    maxDelta: 0.3,
    locked: ["x"],
    respectVelocity: true,
  };
  const r = repair(model, input, opts);
  assert.equal(r.status, "repaired");
  assert.equal(r.before.status, "hit");
  assert.equal(r.after.status, "clear");
  assert.deepEqual(r.after, scan(model, r.frames, { margin: 0.015 }));
  assert.ok(r.after.lowerBound > 0.015);
  assert.deepEqual(input, pair);
  assert.deepEqual(repair(model, input, opts), r);
  assert.equal(r.inserted, r.frames.length - 2);
  assert.ok(r.inserted > 0);
  assert.deepEqual([r.frames[0], r.frames.at(-1)], pair);
  assert.notEqual(r.frames[0].q, input[0].q);
  assert.equal(r.maxChange, Math.max(...r.frames.map((f) => Math.abs(f.q[1]))));
  assert.ok(r.maxChange <= 0.3);
  for (const [i, f] of r.frames.entries()) {
    assert.equal(f.q[0], f.t - 1);
    if (i)
      assert.ok(
        Math.abs(f.q[1] - r.frames[i - 1].q[1]) / (f.t - r.frames[i - 1].t) <=
          0.45,
      );
  }
  verifySlide(r.frames, [[0, 0]], opts.margin);
});

test("very little lateral room requires more than a single inserted point", () => {
  const r = repair(fixture(undefined, {}, { min: -0.201, max: 0 }), pair, {
    locked: ["x"],
    maxDelta: 0.201,
  });
  assert.equal(r.status, "repaired");
  assert.ok(r.inserted >= 2);
  assert.ok(r.frames.every((f) => f.q[1] >= -0.201 && f.q[1] <= 0));
  verifySlide(r.frames, [[0, 0]], 0);
});

test("two obstacles along one segment can require opposing detours", () => {
  const obstacles = [
    [-0.45, 0.09],
    [0.45, -0.09],
  ];
  const r = repair(fixture(obstacles), pair, { locked: ["x"], maxDelta: 0.14 });
  assert.equal(r.status, "repaired");
  assert.ok(r.frames.some((f) => f.q[1] < -0.11));
  assert.ok(r.frames.some((f) => f.q[1] > 0.11));
  assert.ok(r.maxChange <= 0.14);
  verifySlide(r.frames, obstacles, 0);
});

test("fixed joints and two moving branches can share a required displacement", () => {
  const model = compile({
    joints: [
      slide("lx", "hub", "l", x),
      slide("ly", "l", "left", y),
      {
        type: "continuous",
        name: "waist",
        parent: "world",
        child: "hub",
        axis: z,
      },
      { type: "fixed", name: "mount", parent: "hub", child: "bracket" },
      slide("rx", "bracket", "r", x),
      slide("ry", "r", "right", y),
    ],
    bodies: [ball("left", [0, 0, 0], 0.08), ball("right", [0, 0, 0], 0.08)],
  });
  const frames = [
    { t: 0, q: [-1, 0, -1, 1, 0] },
    { t: 2, q: [1, 0, 1, -1, 0] },
  ];
  const params = { locked: ["lx", "rx"], margin: 0.01, maxDelta: 0.1 };
  const r = repair(model, frames, params);
  assert.equal(r.status, "repaired");
  assert.ok(r.frames.every((f) => f.q[2] === f.t - 1));
  assert.ok(r.frames.some((f) => f.q[1] * f.q[4] < 0));
  assert.ok(r.maxChange <= 0.1);
  failed(repair(model, frames, { ...params, locked: ["lx", "rx", "ry"] }));
});

test("a revolute arm capsule can pitch around a fixed obstacle", () => {
  const model = compile({
    joints: [
      { ...slide("yaw", "world", "base", z), type: "revolute" },
      {
        ...slide("pitch", "base", "tool", y),
        type: "revolute",
        min: 0,
        max: 0.6,
      },
    ],
    bodies: [
      { link: "tool", a: [0.35, 0, 0], b: [0.7, 0, 0], r: 0.04 },
      ball("world", [0.62, 0, 0], 0.05),
    ],
  });
  const r = repair(model, pair, { locked: ["yaw"], margin: 0.01 });
  assert.equal(r.status, "repaired");
  assert.ok(
    r.frames.every((f) => f.q[0] === f.t - 1 && f.q[1] >= 0 && f.q[1] <= 0.5),
  );
  assert.ok(scan(model, r.frames, { margin: 0.01 }).lowerBound > 0.01);
});

test("negative times, stationary segments and repeated crossings keep all original frames", () => {
  const frames = [
    { t: -7, q: [-1, 0] },
    { t: -2, q: [1, 0] },
    { t: 0, q: [1, 0] },
    { t: 0.1, q: [-1, 0] },
  ];
  const r = repair(fixture(), frames, { locked: ["x"] });
  assert.equal(r.status, "repaired");
  assert.deepEqual(
    r.frames.filter((f) => frames.some((a) => a.t === f.t)),
    frames,
  );
  verifySlide(r.frames, [[0, 0]], 0);
});

test("off-center contacts are checked against analytical swept distance", () => {
  let seed = 0x0badcafe;
  function uniform() {
    seed = (Math.imul(1664525, seed) + 1013904223) >>> 0;
    return seed / 2 ** 32;
  }
  for (let i = 0; i < 30; i++) {
    const obstacles = [[1.1 * (uniform() - 0.5), 0.06 * (uniform() - 0.5)]];
    const r = repair(fixture(obstacles), pair, {
      locked: ["x"],
      margin: 0.01,
      maxDelta: 0.45,
    });
    assert.equal(r.status, "repaired");
    verifySlide(r.frames, obstacles, 0.01);
  }
});

test("velocity constraints apply to unmodified and inserted segments when opted in", () => {
  const slow = fixture(undefined, { velocity: 1 }, { velocity: 0.15 });
  assert.equal(repair(slow, pair).status, "repaired");
  failed(repair(slow, pair, { respectVelocity: true, locked: ["x"] }));
  const clear = fixture([[0, 1]], { velocity: 0.9 });
  const r = repair(clear, pair);
  assert.equal(r.status, "clear");
  assert.deepEqual(r.frames, pair);
  assert.notEqual(r.frames[0].q, pair[0].q);
  const bad = repair(clear, pair, { respectVelocity: true });
  failed(bad);
  assert.match(bad.reason, /velocity.*x/);
});

test("a knot inside the margin rejects the entire path, even after an earlier crossing", () => {
  const bad = repair(fixture(), [...pair, { t: 3, q: [0, 0.21] }], {
    margin: 0.02,
  });
  failed(bad);
  assert.match(bad.reason, /waypoint 2/);
});

test("an unresolved original path, no representable insertion time or infeasible limits yield no output", () => {
  const model = fixture();
  for (const opts of [
    { maxDelta: 0 },
    { maxDelta: 0.18 },
    { locked: ["x", "y"] },
    { locked: ["y"] },
  ])
    failed(repair(model, pair, opts));
  failed(
    repair(model, [
      { t: 1, q: [-1, 0] },
      { t: 1 + Number.EPSILON, q: [1, 0] },
    ]),
  );
  const almost = repair(model, [
    { t: 0, q: [0, 0.200000000000001] },
    { t: 1, q: [0, 0.200000000000001] },
  ]);
  assert.equal(almost.before.status, "unknown");
  failed(almost);
});

test("invalid options, times and positions throw before any plan is returned", () => {
  const model = fixture();
  for (const options of [
    null,
    [],
    { margin: -1 },
    { margin: NaN },
    { maxDelta: Infinity },
    { maxDelta: -1 },
    { locked: "x" },
    { locked: ["z"] },
    { locked: ["y", "y"] },
    { locked: new Array(1) },
    { respectVelocity: 1 },
  ])
    assert.throws(() => repair(model, pair, options));
  assert.throws(() => repair(model, [pair[0], pair[0]]));
  assert.throws(() => repair(model, [pair[0], { t: 1, q: [3, 0] }]));
});
