import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import {
  compile,
  pose,
  bodyDirections,
  retarget,
  residuals,
  openarmRig,
  makeRig,
  refine,
  scan,
  untangle,
} from "../src/index.js";
import { longestRun } from "../src/vision.js";

const data = (name) =>
  JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name + ".json", import.meta.url),
    ),
  );
const model = compile(data("model")),
  rig = makeRig(model);

function observation(q, t) {
  const tf = pose(model, q).transforms;
  const point = (name) => tf.get(name).slice(12, 15);
  function arm(keys) {
    const [a, b, c] = keys.map(point);
    return [b.map((x, i) => x - a[i]), c.map((x, i) => x - b[i])];
  }
  return { t, left: arm(openarmRig.left), right: arm(openarmRig.right) };
}
function landmarks() {
  const pts = Array(25);
  function add(i, x, y, z) {
    pts[i] = { x, y, z, visibility: 0.95 };
  }
  add(11, 1, 0, 0);
  add(12, -1, 0, 0);
  add(13, 1, 1, 0);
  add(14, -2, 0, 0);
  add(15, 1, 1, -1);
  add(16, -3, 0, 0);
  add(23, 0.4, 1, 0);
  add(24, -0.4, 1, 0);
  return pts;
}

test("directions preserve anatomical side and reject uncertain tracking", () => {
  const points = landmarks();
  const answer = bodyDirections(points);
  assert.deepEqual(answer.left, [
    [0, 0, -1],
    [1, 0, 0],
  ]);
  assert.deepEqual(answer.right, [
    [0, -1, 0],
    [0, -1, 0],
  ]);
  const rotated = points.map(({ x, y, z }) => ({
    x: 3 + 2 * y,
    y: 7 - 2 * x,
    z: 2 * z,
  }));
  // Equivalent rotations can produce signed zero.
  for (const side of ["left", "right"]) {
    const values = bodyDirections(rotated)[side].flat();
    answer[side]
      .flat()
      .forEach((v, i) => assert(Math.abs(v - values[i]) < 1e-12));
  }
  points[13].visibility = 0.001;
  assert.throws(() => bodyDirections(points), /confidence/);
  for (const cutoff of [-1, 1.1, NaN])
    assert.throws(() => bodyDirections(points, cutoff));
});

test("recover independent FK wrist and elbow trajectories", () => {
  const rows = Array.from({ length: 24 }, (_, k) => {
    const q = [...openarmRig.seed];
    q[0] -= 0.015 * k;
    q[2] += 0.01 * k;
    q[8] += 0.009 * k;
    q[10] += 0.011 * k;
    return observation(q, k / 15);
  });
  const frames = retarget(rig, rows, { smooth: false });
  const errors = residuals(rig, frames, rows).flat();
  assert(Math.max(...errors.map((e) => e.wrist)) < 0.002);
  assert(Math.max(...errors.map((e) => e.elbow)) < 0.004);
  assert.deepEqual(
    frames.map((f) => f.t),
    rows.map((r) => r.t),
  );
  assert.throws(
    () =>
      residuals(
        rig,
        frames,
        rows.map((x) => ({ ...x, t: x.t + 0.1 })),
      ),
    /timestamp/,
  );
  assert.throws(() => retarget(rig, [rows[0], rows[0]]), /increase/);
  assert.throws(
    () =>
      retarget(rig, [
        rows[0],
        {
          ...rows[1],
          left: [
            [0, 0, 0],
            [0, 0, 0],
          ],
        },
      ]),
    /degenerate/,
  );
});

test("locked axes remain fixed and unknown locks fail", () => {
  const j = model.names[0];
  const hard = makeRig(model, { ...openarmRig, locked: [j] });
  const q = [...openarmRig.seed];
  q[0] = 0.4;
  const frames = retarget(hard, [observation(q, 0), observation(q, 1)]);
  assert(frames.every((f) => f.q[0] === openarmRig.seed[0]));
  assert.throws(
    () => makeRig(model, { ...openarmRig, locked: ["typo"] }),
    /locked/,
  );
  assert.throws(
    () => makeRig(model, { ...openarmRig, left: openarmRig.right }),
    /shared/,
  );
});

test("a gap is never bridged by tracking the longest run", () => {
  const rows = [0, 0.1, 0.2, 0.6, 0.7, 0.8, 0.9].map((t) => ({ t }));
  assert.deepEqual(longestRun({ rows }), rows.slice(3));
  assert.throws(() => longestRun({ rows: rows.slice(0, 2) }));
});

test("reprojection accepts only verified, bounded improvements", () => {
  const { q0, q1 } = data("challenges").cross[0];
  const frames = Array.from({ length: 22 }, (_, i) => ({
    t: i * 0.1,
    q: i === 21 ? q1 : q0.map((x, j) => x + ((q1[j] - x) * i) / 21),
  }));
  const rows = frames.map((f) => observation(f.q, f.t));
  const opts = { margin: 0.005, maxDelta: 0.5, respectVelocity: true };
  const first = untangle(model, frames, opts);
  assert.equal(first.status, "repaired");
  const second = refine(rig, rows, frames, first, opts);
  assert.equal(scan(model, second.frames, opts).status, "clear");
  const loss = (f) =>
    residuals(rig, f, rows)
      .flat()
      .reduce((sum, x) => sum + x.wrist ** 2, 0);
  assert(loss(second.frames) <= loss(first.frames));
  for (const [i, f] of second.frames.entries()) {
    assert.equal(f.t, frames[i].t);
    f.q.forEach((x, j) => {
      assert(Math.abs(x - frames[i].q[j]) <= opts.maxDelta);
      if (i)
        assert(
          Math.abs(x - second.frames[i - 1].q[j]) <=
            0.1 *
              model.spec.joints.find((v) => v.name === model.names[j])
                .velocity +
              1e-10,
        );
    });
  }
});
