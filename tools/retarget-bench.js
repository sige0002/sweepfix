// Synthetic arm directions. No camera input, detector, network or hardware.
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { readFileSync } from "node:fs";
import { parseArgs } from "node:util";
import { compile, pose, scan } from "../src/sweep.js";
import { makeRig, residuals, retarget, refine } from "../src/retarget.js";
import { untangle } from "../src/untangle.js";

const { values } = parseArgs({
  options: {
    rows: { type: "boolean" },
    timing: { type: "boolean" },
    seed: { type: "string", default: "123" },
    "noise-mm": { type: "string", default: "5" },
  },
});
const seed = Number(values.seed),
  noise = Number(values["noise-mm"]);
if (
  !Number.isInteger(seed) ||
  seed < 0 ||
  seed > 0xffffffff ||
  !Number.isFinite(noise) ||
  noise < 0
)
  throw new Error("Use a uint32 seed and nonnegative finite noise in mm");
const read = (name) =>
  JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name, import.meta.url),
      "utf8",
    ),
  );
const data = read("challenges.json"),
  model = compile(read("model.json")),
  rig = makeRig(model);
const joints = model.spec.joints.filter((j) => j.type !== "fixed");
const count = 32,
  dt = 0.08,
  options = { margin: 0.005, maxDelta: 0.5, respectVelocity: true };
let state = seed;
function jitter() {
  state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
  return (state / 2 ** 32 - 0.5) * ((2 * noise) / 1000);
}

// Only noisy upper-arm and forearm vectors are supplied to retarget/refine.
// Keep unperturbed wrist positions in a separate evaluation-only array.
function synthesize({ q0, q1 }) {
  const source = [],
    wrists = [];
  function direction(a, b) {
    return [0, 1, 2].map((i) => b[12 + i] - a[12 + i] + jitter());
  }
  for (let i = 0; i < count; i++) {
    const u = i / (count - 1),
      q = q0.map((x, k) => (u === 1 ? q1[k] : x + u * (q1[k] - x)));
    const tf = pose(model, q).transforms,
      row = { t: dt * i };
    for (const { links, side } of rig.arms) {
      const [s, e, w] = links.map((link) => tf.get(link));
      row[side] = [direction(s, e), direction(e, w)];
      wrists.push(w.slice(12, 15));
    }
    source.push(row);
  }
  return { source, wrists };
}

// Any admissible edit can shorten a pairwise excursion by at most 2*maxDelta.
function rateBound(frames) {
  let lower = { rad: 0 };
  for (const [i, a] of frames.entries()) {
    for (let k = i + 1; k < frames.length; k++) {
      const b = frames[k];
      for (const [j, joint] of joints.entries()) {
        const rad =
          (Math.abs(b.q[j] - a.q[j]) - joint.velocity * (b.t - a.t)) / 2;
        if (rad > lower.rad) lower = { rad, joint: joint.name, from: i, to: k };
      }
    }
  }
  return lower;
}

function verify(input, result) {
  if (result.status === "failed") {
    assert.equal(result.frames, null);
    return;
  }
  const { frames } = result;
  assert.equal(frames.length, count);
  assert.equal(scan(model, frames, options).status, "clear");
  let peak = 0;
  for (const [i, { q, t }] of frames.entries()) {
    assert.equal(t, input[i].t);
    for (const [j, axis] of joints.entries()) {
      assert.ok(q[j] >= axis.min && q[j] <= axis.max);
      if (i)
        assert.ok(
          Math.abs(q[j] - frames[i - 1].q[j]) / (t - frames[i - 1].t) <=
            axis.velocity,
        );
      peak = Math.max(peak, Math.abs(q[j] - input[i].q[j]));
    }
  }
  assert.ok(peak <= options.maxDelta);
  assert.equal(peak, result.maxChange);
}

const mean = (xs) => xs.reduce((a, b) => a + b, 0) / xs.length;
function metrics(frames, input, { source, wrists }) {
  const errors = residuals(rig, frames, source).flat();
  const clean = [];
  let change = 0;
  for (const [i, { q }] of frames.entries()) {
    const tf = pose(model, q).transforms;
    for (const { links } of rig.arms) {
      const w = tf.get(links[2]),
        [x, y, z] = wrists[clean.length];
      clean.push(Math.hypot(w[12] - x, w[13] - y, w[14] - z));
    }
    for (const [k, v] of q.entries()) change += Math.abs(v - input[i].q[k]);
  }
  return {
    wristMm: 1000 * mean(errors.map((e) => e.wrist)),
    cleanWristMm: 1000 * mean(clean),
    elbowMm: 1000 * mean(errors.map((e) => e.elbow)),
    jointEditRad: change / (count * joints.length),
  };
}

const outputHash = createHash("sha256");
function evaluate(group, index, example) {
  const observations = synthesize(example);
  const start = performance.now();
  const input = retarget(rig, observations.source);
  const fitMs = performance.now() - start;
  const initial = scan(model, input, options);
  const original = structuredClone(input);
  const correcting = performance.now();
  const baseline = untangle(model, input, options);
  const untangleMs = performance.now() - correcting;
  // Score the exact same initial solution with and without the extra step.
  const copy = structuredClone(baseline);
  const tic = performance.now();
  const final = refine(rig, observations.source, input, copy, options);
  const elapsed = performance.now() - tic;
  assert.deepEqual(original, input);
  assert.equal(baseline.before.status, initial.status);
  assert.equal(final.status, baseline.status);
  verify(input, baseline);
  verify(input, final);
  outputHash.update(JSON.stringify([baseline.frames, final.frames]));
  const row = {
    id: group + "[" + index + "]",
    group,
    initial: baseline.before.status,
    status: final.status,
    refined: !!final.refined,
    rateBound: rateBound(input),
    raw: metrics(input, input, observations),
    baseline: baseline.frames && metrics(baseline.frames, input, observations),
    final: final.frames && metrics(final.frames, input, observations),
    ...(values.timing
      ? {
          fitMs,
          untangleMs,
          refineMs: elapsed,
        }
      : {}),
  };
  if (!final.frames) row.reason = final.reason;
  return row;
}

function distribution(xs) {
  if (!xs.length) return null;
  xs.sort((a, b) => a - b);
  function q(p) {
    const k = (xs.length - 1) * p,
      i = Math.floor(k);
    return xs[i] + (k - i) * (xs[Math.ceil(k)] - xs[i]);
  }
  return { median: q(0.5), p95: q(0.95), max: xs.at(-1) };
}
function coverage(rows) {
  const n = (f) => rows.filter(f).length;
  return {
    cases: rows.length,
    initialHits: n((r) => r.initial === "hit"),
    initialClear: n((r) => r.initial === "clear"),
    rawSpeedViolations: n((r) => r.rateBound.rad > 0),
    speedRequiresLargerEdit: n((r) => r.rateBound.rad > options.maxDelta),
    repairedHits: n((r) => r.initial === "hit" && r.final),
    unchanged: n((r) => r.status === "clear"),
    failures: n((r) => !r.final),
    adoptedRefinements: n((r) => r.refined),
  };
}
function scores(rows, key) {
  const get = (metric) => distribution(rows.map((r) => r[key][metric]));
  return {
    wristMm: get("wristMm"),
    cleanWristMm: get("cleanWristMm"),
    elbowMm: get("elbowMm"),
    jointEditRad: get("jointEditRad"),
    meanWristUnder20mm: rows.filter((r) => r[key].wristMm < 20).length,
    meanWristOver100mm: rows.filter((r) => r[key].wristMm > 100).length,
  };
}
function paired(rows, key) {
  const diffs = rows.map((r) => r.baseline[key] - r.final[key]);
  return {
    lower: diffs.filter((d) => d > 0).length,
    equal: diffs.filter((d) => d === 0).length,
    higher: diffs.filter((d) => d < 0).length,
  };
}

const rows = ["cross", "torso"].flatMap((group) =>
  data[group].map((row, i) => evaluate(group, i, row)),
);
const solved = rows.filter((r) => r.initial === "hit" && r.final);
const out = {
  inputs: { seed, noiseMm: noise, count, dt, ...options },
  coverage: coverage(rows),
  cross: coverage(rows.filter((r) => r.group === "cross")),
  torso: coverage(rows.filter((r) => r.group === "torso")),
  pairedHits: solved.length,
  raw: scores(solved, "raw"),
  baseline: scores(solved, "baseline"),
  final: scores(solved, "final"),
  wristErrorChange: paired(solved, "wristMm"),
  cleanWristErrorChange: paired(solved, "cleanWristMm"),
  elbowErrorChange: paired(solved, "elbowMm"),
  worstFinalWrist: [...solved]
    .sort((a, b) => b.final.wristMm - a.final.wristMm)
    .slice(0, 3)
    .map((r) => ({
      id: r.id,
      rawMm: r.raw.wristMm,
      baselineMm: r.baseline.wristMm,
      finalMm: r.final.wristMm,
    })),
  failures: rows
    .filter((r) => !r.final)
    .map(({ id, initial, rateBound, reason }) => ({
      id,
      initial,
      rateBound,
      reason,
    })),
  outputSha256: outputHash.digest("hex"),
  ...(values.timing
    ? {
        timingOnPairedHits: {
          fitMs: distribution(solved.map((r) => r.fitMs)),
          untangleMs: distribution(solved.map((r) => r.untangleMs)),
          refineMs: distribution(solved.map((r) => r.refineMs)),
        },
      }
    : {}),
  ...(values.rows ? { rows } : {}),
};
console.log(
  JSON.stringify(
    out,
    (_, v) => (typeof v === "number" ? Number(v.toFixed(6)) : v),
    2,
  ),
);
