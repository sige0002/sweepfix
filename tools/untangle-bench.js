// Deterministic timestamp-preserving stress cases derived from the OpenArm examples.
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { readFileSync } from "node:fs";
import { compile, nearest, pose, scan } from "../src/sweep.js";
import { untangle } from "../src/untangle.js";

const read = (name) =>
  JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name, import.meta.url),
      "utf8",
    ),
  );
const data = read("challenges.json"),
  model = compile(read("model.json"));
const joints = model.spec.joints.filter((j) => j.type !== "fixed");
const center = joints.map((j) => (j.min + j.max) / 2);
const count = 200,
  duration = 1.5,
  margin = 0.005;
const timed = process.argv.includes("--timing");

function path({ q0, q1 }, mirror) {
  return Array.from({ length: count }, (_, i) => {
    const u = i / (count - 1),
      q = q0.map((x, k) => (u === 1 ? q1[k] : x + u * (q1[k] - x)));
    // Reflect the left arm across the sagittal plane with OpenArm joint signs.
    if (mirror)
      for (let j = 0; j < 7; j++) q[j + 7] = (j === 3 ? 1 : -1) * q[j];
    return { t: (i * duration) / (count - 1), q };
  });
}

// Favor sparse edits. Try a constant bias on each single joint first,
// then move every joint toward midrange. Both policies clip to joint limits.
// Scalar transformations are 1-Lipschitz and preserve speed caps.
function bias(input, maxDelta) {
  function trial(axis, sign, d) {
    function shift({ t, q }) {
      const out = [...q];
      if (axis < 0) {
        for (let j = 0; j < out.length; j++)
          out[j] += Math.max(-d, Math.min(d, center[j] - q[j]));
      } else {
        const { max, min } = joints[axis];
        out[axis] = Math.min(max, Math.max(min, q[axis] + sign * d));
      }
      return { t, q: out };
    }
    if (
      [100, 50, 150, 0, 199].some(
        (i) => nearest(model, shift(input[i]).q).gap <= margin,
      )
    )
      return null;
    const candidate = input.map(shift);
    return scan(model, candidate, { margin }).status === "clear"
      ? candidate
      : null;
  }
  const axes = joints.flatMap((_, i) => [
    [i, 1],
    [i, -1],
  ]);
  for (const family of [axes, [[-1, 0]]]) {
    for (let step = 1; step <= 8; step++) {
      for (const [j, sign] of family) {
        let hi = ((maxDelta * step) / 8) * (1 - 1e-12),
          lo = (maxDelta * (step - 1)) / 8;
        let best = trial(j, sign, hi);
        if (!best) continue;
        for (let k = 0; k < 5; k++) {
          const mid = (lo + hi) / 2;
          const smaller = trial(j, sign, mid);
          if (smaller) {
            hi = mid;
            best = smaller;
          } else lo = mid;
        }
        return best;
      }
    }
  }
  return null;
}

function wristMovement(input, output) {
  let sum = 0;
  for (let i = 0; i < count; i++) {
    const a = pose(model, input[i].q).transforms,
      b = pose(model, output[i].q).transforms;
    for (const link of [
      "openarm_left_ee_base_link",
      "openarm_right_ee_base_link",
    ]) {
      const p = a.get(link),
        q = b.get(link);
      sum += Math.hypot(p[12] - q[12], p[13] - q[13], p[14] - q[14]);
    }
  }
  return (1000 * sum) / (2 * count);
}

function validate(input, output, maxDelta) {
  if (!output) return null;
  assert.equal(output.length, count);
  let sum = 0,
    peak = 0;
  for (let i = 0; i < count; i++) {
    const { t, q } = output[i];
    assert.equal(input[i].t, t);
    assert.equal(q.length, joints.length);
    for (const [j, v] of q.entries()) {
      assert.ok(v >= joints[j].min && v <= joints[j].max);
      if (i)
        assert.ok(
          Math.abs(v - output[i - 1].q[j]) / (t - output[i - 1].t) <=
            joints[j].velocity,
        );
      const edit = Math.abs(v - input[i].q[j]);
      assert.ok(edit <= maxDelta);
      sum += edit;
      peak = Math.max(peak, edit);
    }
  }
  assert.equal(scan(model, output, { margin }).status, "clear");
  return {
    peak,
    mae: sum / (count * joints.length),
    wrist: wristMovement(input, output),
  };
}

const round = (x) => Number(x.toFixed(6));
function quantile(x, p) {
  if (!x.length) return null;
  x.sort((a, b) => a - b);
  const i = (x.length - 1) * p,
    lo = Math.floor(i),
    hi = Math.ceil(i);
  return round(x[lo] + (x[hi] - x[lo]) * (i - lo));
}
function run(cases, mirror, maxDelta) {
  const options = { margin, maxDelta, respectVelocity: true };
  const hash = createHash("sha256"),
    rejected = [],
    times = [],
    biasTimes = [],
    solved = [],
    common = [];
  let biasSolved = 0;
  for (const [index, row] of cases.entries()) {
    const input = path(row, mirror);
    const tic = performance.now();
    const result = untangle(model, input, options);
    times.push(performance.now() - tic);
    assert.equal(result.before.status, "hit");
    const plan = validate(input, result.frames, maxDelta);
    if (plan) {
      assert.equal(result.status, "repaired");
      assert.ok(plan.peak <= maxDelta);
      assert.equal(result.maxChange, plan.peak);
      solved.push(plan);
    } else {
      assert.equal(result.status, "failed");
      rejected.push(index);
    }
    hash.update(JSON.stringify(result.frames));
    const biasStart = performance.now();
    const shifted = bias(input, maxDelta);
    biasTimes.push(performance.now() - biasStart);
    const ref = validate(input, shifted, maxDelta);
    if (ref) biasSolved++;
    if (ref && plan) common.push({ ref, plan });
  }
  return {
    cases: cases.length,
    mirror,
    maxDelta,
    biasSolved,
    untangleSolved: solved.length,
    peakMedian: quantile(
      solved.map((r) => r.peak),
      0.5,
    ),
    commonSolved: common.length,
    biasMedianMAE: quantile(
      common.map((r) => r.ref.mae),
      0.5,
    ),
    untangleMedianMAE: quantile(
      common.map((r) => r.plan.mae),
      0.5,
    ),
    biasWristMm: quantile(
      common.map((r) => r.ref.wrist),
      0.5,
    ),
    untangleWristMm: quantile(
      common.map((r) => r.plan.wrist),
      0.5,
    ),
    failedIndices: rejected,
    outputSha256: hash.digest("hex"),
    ...(timed
      ? {
          biasMedianMs: quantile(biasTimes, 0.5),
          medianMs: quantile(times, 0.5),
          p95Ms: quantile(times, 0.95),
          maxMs: round(Math.max(...times)),
        }
      : {}),
  };
}
console.log(
  JSON.stringify(
    {
      count,
      duration,
      margin,
      original: run([...data.cross, ...data.torso], false, 0.5),
      mirrored: run(data.torso, true, 0.5),
      tight: run(data.torso, true, 0.05),
    },
    null,
    2,
  ),
);
