// The JS half of the OpenArm mesh benchmark. No mesh queries are used in repair.
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { readFileSync } from "node:fs";
import { compile, nearest, scan } from "../src/sweep.js";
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
const spec = read("model.json");
const cases = read("challenges.json");
const model = compile(spec);
const joints = spec.joints.filter((j) => j.type !== "fixed");
const options = { margin: 0.005, maxDelta: 0.5, respectVelocity: true };
const duration = 1.5;
const samples = 65;

function gaps(frames) {
  const out = [];
  for (let i = 1; i < frames.length; i++) {
    const a = frames[i - 1].q,
      b = frames[i].q;
    // Include both endpoints, counting a shared knot only once.
    for (let k = i === 1 ? 0 : 1; k < samples; k++) {
      const q =
        k === samples - 1
          ? b
          : a.map((v, j) => v + ((b[j] - v) * k) / (samples - 1));
      out.push(nearest(model, q).gap);
    }
  }
  return out;
}

function verify(original, frames) {
  assert.deepEqual(frames[0], original[0]);
  assert.deepEqual(frames.at(-1), original[1]);
  const check = scan(model, frames, { margin: options.margin });
  assert.equal(check.status, "clear");
  assert.ok(check.lowerBound > options.margin);
  let delta = 0,
    velocityFraction = 0;
  for (let k = 1; k < frames.length; k++) {
    const a = frames[k - 1],
      b = frames[k];
    assert.ok(b.t > a.t);
    for (let j = 0; j < joints.length; j++) {
      const speed = Math.abs(b.q[j] - a.q[j]) / (b.t - a.t);
      velocityFraction = Math.max(velocityFraction, speed / joints[j].velocity);
      const line =
        original[0].q[j] +
        ((original[1].q[j] - original[0].q[j]) * b.t) / duration;
      delta = Math.max(delta, Math.abs(b.q[j] - line));
    }
  }
  assert.ok(delta <= options.maxDelta + 1e-12);
  assert.ok(velocityFraction <= 1 + 1e-12);
  return { delta, velocityFraction, lowerBound: check.lowerBound };
}

const outcomes = [],
  summary = {};
for (const [group, batch] of Object.entries(cases)) {
  const totals = {
    paths: batch.length,
    hit: 0,
    repaired: 0,
    failed: 0,
    clear: 0,
  };
  for (const [index, { q0, q1 }] of batch.entries()) {
    const path = [
      { q: q0, t: 0 },
      { q: q1, t: duration },
    ];
    const snapshot = structuredClone(path);
    const result = repair(model, path, options);
    assert.deepEqual(path, snapshot);
    if (result.before.status === "hit") totals.hit++;
    totals[result.status]++;
    const row = {
      group,
      index,
      status: result.status,
      initial: result.before.status,
      originalGaps: gaps(path),
    };
    if (result.status === "repaired") {
      row.frames = result.frames;
      row.verification = verify(path, result.frames);
      row.repairedGaps = gaps(result.frames);
    }
    outcomes.push(row);
  }
  summary[group] = totals;
}
const run = {
  options,
  duration,
  samplesPerSegment: samples,
  joints: model.names,
  summary,
  inputSha256: digest(cases),
  modelSha256: digest(spec),
  pathSha256: digest(
    outcomes.map((row) => [
      row.group,
      row.index,
      row.status,
      row.frames ?? null,
    ]),
  ),
};
if (process.argv.length === 2) console.log(JSON.stringify(run, null, 2));
else if (process.argv.length === 3 && process.argv[2] === "--export")
  console.log(JSON.stringify({ ...run, outcomes }));
else throw new Error("Usage: node tools/check-mesh.js [--export]");
