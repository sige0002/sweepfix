// JSON-lines bridge. Both planners share the capsule model and motion checker.
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { readFileSync } from "node:fs";
import { createInterface } from "node:readline";
import { compile, nearest, scan, pose } from "../src/sweep.js";
import { repair } from "../src/repair.js";

const read = (name) =>
  JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name, import.meta.url),
      "utf8",
    ),
  );
const digest = (object) =>
  createHash("sha256").update(JSON.stringify(object)).digest("hex");
const spec = read("model.json"),
  cases = read("challenges.json");
const model = compile(spec);
const axes = spec.joints.filter((j) => j.type !== "fixed");
const options = { margin: 0.005, maxDelta: 0.5, respectVelocity: true };
const T = 1.5,
  samples = 129;
const clear = (frames) => scan(model, frames, options).status === "clear";

function line(a, b, s) {
  if (s === 0) return a;
  if (s === 1) return b;
  return a.map((v, i) => v + (b[i] - v) * s);
}
function sample(frames, t) {
  const i = frames.findIndex((f) => f.t >= t);
  const b = frames[i],
    a = frames[i - 1];
  return t === b.t ? b.q : line(a.q, b.q, (t - a.t) / (b.t - a.t));
}
function wrists(q) {
  const { transforms } = pose(model, q);
  return ["openarm_left_ee_base_link", "openarm_right_ee_base_link"].map(
    (name) => transforms.get(name).slice(12, 15),
  );
}
function score({ q0, q1 }, frames) {
  assert.deepEqual(frames[0], { t: 0, q: q0 });
  assert.deepEqual(frames.at(-1), { t: T, q: q1 });
  const checked = scan(model, frames, options);
  assert.equal(checked.status, "clear");
  assert.ok(checked.lowerBound > options.margin);
  let lengthRad = 0,
    peakRad = 0,
    maxSpeedFraction = 0;
  for (let k = 1; k < frames.length; k++) {
    const a = frames[k - 1],
      b = frames[k];
    assert.ok(b.t > a.t);
    const ref = line(q0, q1, b.t / T);
    const step = b.q.map((v, i) => Math.abs(v - a.q[i]));
    lengthRad += Math.hypot(...step);
    for (const [i, joint] of axes.entries()) {
      peakRad = Math.max(peakRad, Math.abs(b.q[i] - ref[i]));
      maxSpeedFraction = Math.max(
        maxSpeedFraction,
        step[i] / ((b.t - a.t) * joint.velocity),
      );
    }
  }
  assert.ok(peakRad <= options.maxDelta + 1e-12);
  assert.ok(maxSpeedFraction <= 1 + 1e-12);
  // Rope shortcuts may leave redundant vertices. Count a slope change
  // only if the vertex differs from its timed chord by over 1e-10 rad.
  let bends = 0;
  for (let i = 1; i < frames.length - 1; i++) {
    const a = frames[i - 1],
      b = frames[i],
      c = frames[i + 1];
    const ref = line(a.q, c.q, (b.t - a.t) / (c.t - a.t));
    if (b.q.some((v, j) => Math.abs(v - ref[j]) > 1e-10)) bends++;
  }
  let joint = 0,
    wrist = 0;
  for (let j = 0; j < samples; j++) {
    const s = j / (samples - 1),
      ref = line(q0, q1, s),
      q = sample(frames, s * T);
    for (let i = 0; i < q.length; i++) joint += (q[i] - ref[i]) ** 2;
    const a = wrists(ref),
      b = wrists(q);
    for (let i = 0; i < a.length; i++)
      for (let h = 0; h < 3; h++) wrist += (a[i][h] - b[i][h]) ** 2;
  }
  return {
    jointRad: Math.sqrt(joint / (axes.length * samples)),
    wristMm: 1000 * Math.sqrt(wrist / (2 * samples)),
    lengthRad,
    peakRad,
    maxSpeedFraction,
    knots: frames.length - 2,
    bends,
  };
}

// An extra postprocessor for OMPL. First try putting each whole joint
// back on the original line, then shrink all remaining edits together.
// The bounds on position, speed and deviation are convex. Each trial
// still needs a fresh collision check.
function contract({ q0, q1 }, frames) {
  const ref = frames.map(({ t }) => line(q0, q1, t / T));
  const weight = (i) =>
    Math.max(...frames.map(({ q }, k) => Math.abs(q[i] - ref[k][i])));
  const order = axes.map((_, i) => i).sort((a, b) => weight(b) - weight(a));
  let best = frames;
  for (const i of order) {
    if (weight(i) === 0) continue;
    const trial = best.map(({ t, q }, k) => ({
      t,
      q: q.map((v, j) => (i === j ? ref[k][i] : v)),
    }));
    if (clear(trial)) best = trial;
  }
  const start = best;
  let low = 0,
    high = 1;
  for (let n = 0; n < 12; n++) {
    const s = (low + high) / 2;
    const trial = start.map(({ t, q }, k) => ({ t, q: line(ref[k], q, s) }));
    if (clear(trial)) {
      high = s;
      best = trial;
    } else low = s;
  }
  return best;
}

function ask([tag, ...args]) {
  if (tag === "spec")
    return {
      axes,
      options,
      T,
      samples,
      cases,
      inputSha256: digest(cases),
      modelSha256: digest(spec),
    };
  if (tag === "pose") return nearest(model, args[0]).gap > options.margin;
  if (tag === "edge") return clear(args.map((q, t) => ({ q, t })));
  const [group, index, pairs] = args;
  const row = cases[group][index];
  if (tag === "sweep" || tag === "track") {
    const { q0, q1 } = row;
    const result = repair(
      model,
      [
        { t: 0, q: q0 },
        { t: T, q: q1 },
      ],
      tag === "sweep"
        ? options
        : {
            ...options,
            track: ["openarm_left_ee_base_link", "openarm_right_ee_base_link"],
          },
    );
    assert.equal(result.before.status, "hit");
    return result.status === "repaired" ? score(row, result.frames) : null;
  }
  if (tag === "external") return score(row, pairs);
  if (tag === "ompl") {
    const frames = pairs.map(([t, q]) => ({ t, q }));
    const contracted = contract(row, frames);
    return {
      simplified: score(row, frames),
      contracted: score(row, contracted),
      frames: { simplified: frames, contracted },
    };
  }
  throw new Error("Unknown request");
}
for await (const message of createInterface({ input: process.stdin }))
  console.log(JSON.stringify(ask(JSON.parse(message))));
