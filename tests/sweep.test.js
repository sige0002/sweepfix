import { test } from "node:test";
import assert from "node:assert/strict";
import { Euler, Matrix4, Vector3 } from "three";
import { compile, pose, nearest, scan } from "../src/sweep.js";

const close = (x, y, tol = 1e-10) =>
  assert.ok(Math.abs(x - y) <= tol, x + " ≠ " + y);
const closeAll = (a, b, tol) => {
  assert.equal(a.length, b.length);
  a.forEach((x, i) => close(x, b[i], tol));
};
const ball = (link, a, r = 0.04) => ({ link, a, b: a, r });
const fixed = (parent, child) => ({
  name: parent + "/" + child,
  parent,
  child,
  type: "fixed",
});
const path = (x, y) => [
  { t: -2, q: [x] },
  { t: 2, q: [y] },
];
const slide = {
  name: "travel",
  parent: "root",
  child: "slider",
  type: "prismatic",
  min: -1,
  max: 1,
};
const z = [0, 0, 1];
const origin = [0, 0, 0];
function slider(x = 0, y = 0, r = 0.04) {
  return compile({
    joints: [slide],
    bodies: [ball("root", [x, y, 0], r), ball("slider", origin, r)],
  });
}
function spin(center, r = 0.04) {
  return compile({
    joints: [{ ...fixed("root", "arm"), type: "continuous", axis: z }],
    bodies: [ball("root", center, r), ball("arm", [1, 0, 0], r)],
  });
}
function rng(seed) {
  return () => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    return seed / 4294967296;
  };
}

test("declaration order, local axes, URDF fixed-axis RPY and column-major transforms", () => {
  const spec = {
    joints: [
      {
        name: "extend",
        parent: "joint",
        child: "tip",
        type: "prismatic",
        axis: [-2, 3, 4],
        min: -1,
        max: 1,
        xyz: [0.03, -0.06, 0.11],
        rpy: [0.7, -0.4, 0.2],
      },
      {
        name: "turn",
        parent: "stand",
        child: "joint",
        type: "revolute",
        axis: [1, -3, 2],
        min: -2,
        max: 2,
        rpy: [0.1, 0.5, -0.8],
      },
      { ...fixed("world", "stand"), xyz: [0.3, 0.4, 0.9] },
    ],
    bodies: [ball("tip", [0.1, 0.2, 0.3])],
  };
  const original = structuredClone(spec),
    model = compile(spec);
  assert.deepEqual(model.names, ["extend", "turn"]);
  assert.deepEqual(spec, original);
  spec.joints[0].axis[1] = 27;
  assert.deepEqual(model.spec, original);
  assert.throws(() => {
    model.spec.joints[0].min = -8;
  }, TypeError);
  const q = [-0.7, 1.25],
    state = pose(model, q);
  let expected = new Matrix4();
  for (const j of [...original.joints].reverse()) {
    const local = new Matrix4().makeRotationFromEuler(
      new Euler(...(j.rpy ?? origin), "ZYX"),
    );
    local.setPosition(...(j.xyz ?? origin));
    expected.multiply(local);
    if (j.axis) {
      const axis = new Vector3(...j.axis).normalize();
      expected.multiply(
        j.type === "revolute"
          ? new Matrix4().makeRotationAxis(axis, q[1])
          : new Matrix4().makeTranslation(axis.multiplyScalar(q[0])),
      );
    }
    closeAll(state.transforms.get(j.child), expected.elements);
  }
  closeAll(
    state.bodies[0].a,
    new Vector3(0.1, 0.2, 0.3).applyMatrix4(expected).toArray(),
  );
  state.transforms.get("world")[0] = 5;
  state.bodies[0].a[2] = 200;
  assert.equal(pose(model, q).transforms.get("world")[0], 1);
  closeAll(
    pose(model, q).bodies[0].a,
    new Vector3(0.1, 0.2, 0.3).applyMatrix4(expected).toArray(),
  );
});

test("skip only same links and explicitly ignored unordered link pairs", () => {
  const spec = {
    joints: [fixed("root", "elbow"), fixed("elbow", "wrist")],
    bodies: [
      ball("elbow", origin),
      ball("elbow", origin),
      ball("wrist", [0.02, 0, 0]),
      ball("root", [0.91, 0, 0]),
      ball("root", [0.6, 0, 0]),
    ],
  };
  const first = nearest(compile(spec), []);
  assert.deepEqual(first.pair, ["elbow", "wrist"]);
  close(first.gap, -0.06);
  spec.ignore = [["wrist", "elbow"]];
  close(nearest(compile(spec), []).gap, 0.5);
  spec.ignore.push(["root", "wrist"], ["elbow", "root"]);
  const m = compile(spec);
  assert.deepEqual(nearest(m, []), { gap: Infinity, pair: null, points: null });
  assert.deepEqual(
    scan(m, [
      { t: 1, q: [] },
      { t: 2, q: [] },
    ]),
    { status: "clear", evaluations: 0, lowerBound: Infinity, witness: null },
  );
});

function distancePair(a, b) {
  const model = compile({
    joints: [fixed("root", "other")],
    bodies: [
      { link: "root", a: a[0], b: a[1], r: a[2] },
      { link: "other", a: b[0], b: b[1], r: b[2] },
    ],
  });
  return nearest(model, []);
}

test("closest points handle endpoints, point bodies, parallel and almost parallel interior minima", () => {
  const unit = [origin, [1, 0, 0], 0.01];
  for (const [segment, d] of [
    [[[2, 0, 0], [3, 0, 0], 0.02], 1],
    [[[0.4, 1, 0], [0.8, 1, 0], 0.02], 1],
    [[[0.7, 0, 0.6], [0.7, 0, 0.6], 0.02], 0.6],
    [[[0.4, -0.3, 0], [0.4, 0.7, 0], 0.02], 0],
    [[[0.3, 1e-10, 0], [0.9, -1e-10, 0], 0.02], 0],
    [[[0.4, -1, 0.05], [0.4, 1, 0.05], 0.02], 0.05],
  ]) {
    const f = distancePair(unit, segment),
      b = distancePair(segment, unit);
    close(f.gap, d - 0.03, 1e-12);
    close(b.gap, f.gap, 1e-12);
    close(
      Math.hypot(...f.points[0].map((x, i) => x - f.points[1][i])),
      d,
      1e-12,
    );
  }
});

// Independent oracle. Minimize squared point-to-segment distance along the
// other segment by ternary search, without using the line-line formula.
function referenceGap([a, b, r], [c, d, s]) {
  const ux = b[0] - a[0],
    uy = b[1] - a[1],
    uz = b[2] - a[2];
  const vx = d[0] - c[0],
    vy = d[1] - c[1],
    vz = d[2] - c[2],
    vv = vx * vx + vy * vy + vz * vz;
  function square(t) {
    const x = a[0] + t * ux - c[0],
      y = a[1] + t * uy - c[1],
      z = a[2] + t * uz - c[2];
    const u = vv
      ? Math.min(1, Math.max(0, (x * vx + y * vy + z * vz) / vv))
      : 0;
    return (x - u * vx) ** 2 + (y - u * vy) ** 2 + (z - u * vz) ** 2;
  }
  let lo = 0,
    hi = 1;
  for (let k = 0; k < 60; k++) {
    const x = lo + (hi - lo) / 3,
      y = hi - (hi - lo) / 3;
    if (square(x) <= square(y)) hi = y;
    else lo = x;
  }
  return (
    Math.sqrt(Math.min(square(0), square(1), square((lo + hi) / 2))) - r - s
  );
}

test("capsule gap agrees with a scalar minimizer over 500 seeded pairs", () => {
  const rand = rng(88214),
    p = () => [rand() - 0.5, rand() - 0.5, rand() - 0.5];
  for (let i = 0; i < 500; i++) {
    const a = [p(), p(), rand() * 0.2],
      b = [p(), p(), rand() * 0.2];
    if (i % 7 === 0) a[1] = a[0];
    if (i % 11 === 0) b[1] = b[0];
    close(distancePair(a, b).gap, referenceGap(a, b), 1e-9);
  }
});

test("a one-second crossing missed by 10,001 uniformly spaced samples", () => {
  const x = (Math.sqrt(5) - 1) / 2;
  const model = slider(x, 0, 1e-6);
  const frames = [
    { t: 0, q: [0] },
    { t: 1, q: [1] },
  ];
  for (let i = 0; i <= 10000; i++) assert.ok(Math.abs(x - i / 10000) > 2e-6);
  assert.equal(scan(model, frames, { maxDepth: 8 }).status, "unknown");
  const out = scan(model, frames, { maxDepth: 20 });
  assert.equal(out.status, "hit");
  assert.ok(out.evaluations <= 22);
  close(out.witness.t, out.witness.q[0]);
  assert.ok(out.witness.gap <= 0);
  close(out.witness.gap, nearest(model, out.witness.q).gap);
  assert.ok(out.lowerBound <= out.witness.gap);
});

test("rotation uses the whole unwrapped arc including identical endpoint poses", () => {
  const out = scan(spin([0, 1, 0]), path(0, 2 * Math.PI));
  assert.equal(out.status, "hit");
  close(out.witness.t, -1);
  close(out.witness.q[0], Math.PI / 2);
  close(out.witness.gap, -0.08);
  const midpoint = scan(spin([1, 0, 0]), path(-Math.PI + 0.02, Math.PI - 0.02));
  assert.equal(midpoint.status, "hit");
  close(midpoint.witness.t, 0);
});

test("a positive margin includes near misses, and exact sampled contact is a hit", () => {
  const m = slider(0, 0.125, 0.0625);
  const contact = scan(m, path(-1, 1));
  assert.equal(contact.status, "hit");
  assert.equal(contact.witness.gap, 0);
  const near = slider(0, 0.1251, 0.0625);
  const clear = scan(near, path(-1, 1));
  assert.equal(clear.status, "clear");
  assert.ok(clear.lowerBound > 0 && clear.lowerBound <= 0.0001 + 1e-12);
  const expanded = scan(near, path(-1, 1), { margin: 0.0002 });
  assert.equal(expanded.status, "hit");
  assert.ok(expanded.witness.gap > 0 && expanded.witness.gap < 0.0002);
});

test("budget cannot promote an unresolved crossing to clear or mask a later original knot", () => {
  const m = slider();
  for (const maxEvaluations of [0, 1, 2]) {
    const result = scan(m, path(-1, 1), { maxEvaluations });
    assert.equal(result.status, "unknown");
    assert.equal(result.witness, null);
    assert.ok(result.evaluations <= maxEvaluations);
    assert.ok(result.lowerBound <= -0.08);
  }
  assert.equal(scan(m, path(-1, 1), { maxDepth: 0 }).status, "unknown");
  const path3 = [...path(-1, 1), { t: 6, q: [0] }];
  for (const options of [{ maxDepth: 0 }, { maxEvaluations: 3 }]) {
    const r = scan(m, path3, options);
    assert.equal(r.status, "hit");
    assert.equal(r.witness.t, 6);
    assert.equal(r.witness.segment, 1);
    assert.equal(r.evaluations, 3);
  }
  assert.equal(scan(m, path(0, 0.8), { maxEvaluations: 1 }).status, "hit");
});

test("no inconsistent witness when timestamps have no representable midpoint", () => {
  const t = 2 ** 53;
  assert.equal(
    scan(slider(), [
      { t, q: [-1] },
      { t: t + 2, q: [1] },
    ]).status,
    "unknown",
  );
});

test("projection certifies a close parallel pass in two evaluations", () => {
  const m = compile({
    joints: [slide],
    bodies: [
      { link: "root", a: [-2, 0.081, 0], b: [2, 0.081, 0], r: 0.04 },
      ball("slider", origin),
    ],
  });
  const result = scan(m, path(-1, 1), { maxDepth: 0 });
  assert.equal(result.status, "clear");
  assert.equal(result.evaluations, 2);
  close(result.lowerBound, 0.001, 1e-10);
});

test("moving common ancestors cancel for two rigidly separated links", () => {
  const m = compile({
    joints: [
      { ...fixed("world", "base"), type: "continuous", axis: [1, -2, 3] },
      { ...slide, parent: "base" },
      { ...fixed("slider", "second"), xyz: [0, 0.081, 0] },
    ],
    bodies: [ball("slider", origin), ball("second", origin)],
  });
  const r = scan(
    m,
    [
      { t: 3, q: [-15, -1] },
      { t: 4, q: [30, 1] },
    ],
    { maxDepth: 0 },
  );
  assert.equal(r.status, "clear");
  assert.equal(r.evaluations, 2);
  close(r.lowerBound, 0.001, 1e-9);
});

test("reject malformed models, axes, positions, clocks and budgets", () => {
  const spec = {
    joints: [slide],
    bodies: [ball("root", origin), ball("slider", origin)],
  };
  for (const broken of [
    { joints: [{ ...slide, axis: [0, 0, 0] }] },
    { joints: [{ ...slide, type: "planar" }] },
    { joints: [{ ...slide, xyz: [1, 2] }] },
    { joints: [{ ...slide, rpy: [0, Infinity, 0] }] },
    { joints: [{ ...slide, min: 2 }] },
    { joints: [{ ...slide, max: undefined }] },
    { joints: [{ ...slide, velocity: -1 }] },
    { joints: [slide, { ...slide, child: "other" }] },
    { joints: [slide, fixed("world", "slider")] },
    { joints: [slide, fixed("slider", "root")] },
    { joints: [slide, fixed("a", "b")] },
    { joints: [slide, fixed("a", "b"), fixed("b", "a")] },
    { bodies: [ball("missing", origin)] },
    { bodies: [ball("root", origin, -1)] },
    { bodies: [ball("root", [NaN, 0, 1])] },
    { ignore: [["slider", "bad"]] },
    { ignore: [["slider"]] },
  ])
    assert.throws(() => compile({ ...spec, ...broken }));
  const m = compile(spec);
  for (const q of [
    [],
    [1, 2],
    [Infinity],
    [NaN],
    ["0"],
    [1.001],
    [-2],
    new Array(1),
  ]) {
    assert.throws(() => pose(m, q));
    assert.throws(() => nearest(m, q));
    // Invalid later frames must be rejected even after an earlier hit.
    assert.throws(() => scan(m, [...path(0, 1), { t: 3, q }]));
  }
  for (const t of [-2, -3, Infinity, NaN, "3"])
    assert.throws(() =>
      scan(m, [
        { t: -2, q: [0] },
        { t, q: [1] },
      ]),
    );
  for (const opts of [
    { margin: NaN },
    { margin: -1 },
    { maxDepth: -1 },
    { maxDepth: 0.5 },
    { maxEvaluations: Infinity },
    { maxEvaluations: -1 },
    null,
  ])
    assert.throws(() => scan(m, path(0, 1), opts));
  assert.throws(() => scan(m, []));
  assert.throws(() => scan(m, path(0, 1).slice(0, 1)));
});

// Mixed motion oracle. It uses explicit trigonometry instead of pose(), and
// a scalar minimizer instead of nearest(). Continuous scans get no samples
// from the reference sweep.
function oracleModel() {
  const joints = [{ ...fixed("world", "base"), type: "continuous", axis: z }];
  const bodies = [ball("world", [0.05, 0.31, 0.03], 0.053)];
  for (const [side, x] of [
    ["a", -0.31],
    ["b", 0.31],
  ]) {
    joints.push(
      {
        ...fixed("base", side + "Yaw"),
        type: "continuous",
        axis: z,
        xyz: [x, 0, 0],
      },
      {
        ...fixed(side + "Yaw", side + "Reach"),
        type: "prismatic",
        min: -0.06,
        max: 0.24,
        xyz: [0.19, 0, 0],
      },
      { ...fixed(side + "Reach", side), type: "continuous", axis: [0, 1, 0] },
    );
    bodies.push({ link: side, a: [0, 0, 0], b: [0.24, 0, 0], r: 0.039 });
  }
  return compile({ joints, bodies });
}
function mixedGap(q) {
  const [base] = q;
  function segment(x, theta, extension, pitch) {
    const a = [
      x * Math.cos(base) + (0.19 + extension) * Math.cos(theta + base),
      x * Math.sin(base) + (0.19 + extension) * Math.sin(theta + base),
      0,
    ];
    return [
      a,
      [
        a[0] + 0.24 * Math.cos(pitch) * Math.cos(theta + base),
        a[1] + 0.24 * Math.cos(pitch) * Math.sin(theta + base),
        -0.24 * Math.sin(pitch),
      ],
      0.039,
    ];
  }
  const a = segment(-0.31, q[1], q[2], q[3]);
  const b = segment(0.31, q[4], q[5], q[6]);
  const fixed = [[0.05, 0.31, 0.03], [0.05, 0.31, 0.03], 0.053];
  return Math.min(
    referenceGap(a, b),
    referenceGap(a, fixed),
    referenceGap(b, fixed),
  );
}

test("48 mixed two-arm sweeps against an independent 2,049-pose oracle", (context) => {
  const m = oracleModel(),
    rand = rng(553881);
  const yaw = () => 4 * rand() - 2;
  const config = () => [
    2 * yaw(),
    yaw(),
    0.3 * rand() - 0.06,
    yaw(),
    Math.PI + yaw(),
    0.3 * rand() - 0.06,
    yaw(),
  ];
  let hits = 0,
    clear = 0,
    interior = 0,
    unknown = 0,
    total = 0;
  for (let i = 0; i < 48; i++) {
    const q0 = config(),
      q1 = config(),
      margin = (i % 3) * 0.004;
    const qAt = (u) => q0.map((v, k) => v + (q1[k] - v) * u);
    const result = scan(
      m,
      [
        { t: 0, q: q0 },
        { t: 1, q: q1 },
      ],
      { margin },
    );
    total += result.evaluations;
    let sampled = Infinity;
    for (let k = 0; k <= 2048; k++) {
      const q = qAt(k / 2048),
        observed = mixedGap(q);
      sampled = Math.min(sampled, observed);
      if (k % 256 === 0) close(observed, nearest(m, q).gap, 1e-9);
    }
    assert.ok(result.lowerBound <= sampled + 1e-9);
    if (result.status === "clear") {
      clear++;
      assert.ok(result.lowerBound > margin);
      assert.ok(sampled > margin);
    } else if (result.status === "hit") {
      hits++;
      if (mixedGap(q0) > margin && mixedGap(q1) > margin) interior++;
      const w = result.witness;
      assert.equal(w.segment, 0);
      closeAll(qAt(w.t), w.q);
      close(w.gap, mixedGap(w.q), 1e-9);
      assert.ok(w.gap <= margin);
    } else {
      unknown++;
    }
  }
  context.diagnostic(JSON.stringify({ hits, interior, clear, unknown, total }));
  assert.ok(interior > 5 && clear > 5 && hits > 10);
  assert.equal(unknown, 0);
});

test("axis normalization preserves rigid rotations at extreme scales", () => {
  for (const scale of [Number.MIN_VALUE, Number.MAX_VALUE]) {
    const m = compile({
      joints: [
        {
          ...fixed("base", "tip"),
          type: "continuous",
          axis: [scale, scale, 0],
        },
      ],
      bodies: [ball("tip", [1, 0, 0])],
    });
    closeAll(pose(m, [Math.PI]).bodies[0].a, [0, 1, 0]);
  }
  assert.throws(
    () =>
      compile({ joints: [{ ...slide, mimic: { joint: "a" } }], bodies: [] }),
    /mimic/,
  );
});
