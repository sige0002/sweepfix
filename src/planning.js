// Shared geometry, search budgets and input contracts for repair and untangle.
import { nearest, pose, scan } from "./sweep.js";

const EXHAUSTED = Symbol("bounded detour search exhausted");
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const difference = (a, b) => a.map((x, i) => x - b[i]);
const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));

function at(a, b, t) {
  const u = (t - a.t) / (b.t - a.t);
  return a.q.map((x, i) =>
    clamp(x + u * (b.q[i] - x), Math.min(x, b.q[i]), Math.max(x, b.q[i])),
  );
}

function tooFast(caps, frames) {
  for (let k = 1; k < frames.length; k++) {
    const a = frames[k - 1],
      b = frames[k],
      dt = b.t - a.t;
    for (let j = 0; j < caps.length; j++)
      if (Math.abs(b.q[j] - a.q[j]) / dt > caps[j]) return j;
  }
  return -1;
}

function probe(job, q) {
  if (job.probes >= job.limit) throw EXHAUSTED;
  job.probes++;
  return nearest(job.model, q);
}

function check(job, frames, limit) {
  const remaining = job.limit - job.probes;
  if (remaining < frames.length) throw EXHAUSTED;
  const result = scan(job.model, frames, {
    margin: job.margin,
    maxEvaluations: Math.min(remaining, limit),
  });
  job.probes += result.evaluations;
  return result;
}

// Positive and negative signs distinguish the two branches. Common
// ancestors rigidly move both links and have no relative effect.
function branches(job, pair) {
  const { parents, locked, joints } = job;
  const sides = pair.map((link) => {
    const chain = new Set();
    for (let j = parents.get(link); j; j = parents.get(j.parent)) {
      if (chain.has(j.name)) throw new Error("Cycle in model.spec");
      chain.add(j.name);
    }
    return chain;
  });

  return joints.map(({ name }) =>
    locked.has(name)
      ? 0
      : Number(sides[0].has(name)) - Number(sides[1].has(name)),
  );
}

// Relative point Jacobian at the active capsule pair.
function directions(job, a, b, hit, { includeDirect = false } = {}) {
  const { model, joints } = job;
  const { transforms } = pose(model, hit.q);
  const sides = branches(job, hit.pair);
  const usable = [];
  const columns = joints.map((j, i) => {
    const side = sides[i];
    if (!side) return [0, 0, 0];
    usable.push(i);
    const m = transforms.get(j.child);
    const [x, y, z] = j.axis ?? [1, 0, 0];
    const norm = Math.hypot(x, y, z);
    const axis = [0, 1, 2].map(
      (k) => (side * (m[k] * x + m[k + 4] * y + m[k + 8] * z)) / norm,
    );
    if (j.type === "prismatic") return axis;
    const point = hit.points[side > 0 ? 0 : 1];
    return cross(axis, difference(point, [m[12], m[13], m[14]]));
  });
  const v = [0, 1, 2].map((k) =>
    columns.reduce((sum, c, i) => sum + c[k] * (b.q[i] - a.q[i]), 0),
  );
  const v2 = dot(v, v);
  const results = [],
    seen = new Set();
  function add(d) {
    const size = d.reduce((m, x) => Math.max(m, Math.abs(x)), 0);
    if (!(size > 1e-12)) return;
    const unit = d.map((x) => (Math.abs(x) < 1e-8 * size ? 0 : x / size));
    for (const sign of [1, -1]) {
      const vector = unit.map((x) => sign * x);
      const key = vector.map((x) => Math.round(1e5 * x)).join(",");
      if (!seen.has(key)) {
        seen.add(key);
        results.push(vector);
      }
    }
  }
  // Try the contact normal and transverse motion first. A head-on
  // crossing may have zero normal, so always include a Cartesian basis.
  const normal = difference(hit.points[0], hit.points[1]);
  const basis = [normal, [1, 0, 0], [0, 1, 0], [0, 0, 1]];
  function project(n) {
    const grad = columns.map((c) => dot(c, n));
    add(grad);
    add(grad.map((x) => (Math.abs(x) > 1e-10 ? Math.sign(x) : 0)));
  }
  for (const n of basis)
    project(v2 > 1e-20 ? n.map((x, k) => x - (v[k] * dot(n, v)) / v2) : n);
  add(columns.map((c) => dot(c, normal)));
  for (const i of usable) add(joints.map((_, j) => Number(i === j)));
  if (includeDirect) for (const n of basis) project(n);
  return results;
}

function planning(model, frames, options, limit) {
  if (!options || typeof options !== "object" || Array.isArray(options))
    throw new TypeError("Expected planning options");
  const {
    margin = 0,
    maxDelta = 0.5,
    locked = [],
    respectVelocity = false,
  } = options;
  if (!Number.isFinite(maxDelta) || maxDelta < 0)
    throw new RangeError("maxDelta must be finite and nonnegative");
  if (
    !Array.isArray(locked) ||
    new Set(locked).size !== locked.length ||
    ![...locked].every((name) => model.names.includes(name))
  )
    throw new TypeError("locked must contain distinct movable joint names");
  if (typeof respectVelocity !== "boolean")
    throw new TypeError("respectVelocity must be boolean");
  if (!Number.isFinite(margin) || margin < 0)
    throw new RangeError("margin must be finite and nonnegative");
  const before = scan(model, frames, { margin });
  const joints = model.spec.joints.filter((j) => j.type !== "fixed");
  const caps = joints.map((j) =>
    respectVelocity && j.velocity != null ? j.velocity : Infinity,
  );
  const job = {
    limit,
    model,
    joints,
    margin,
    maxDelta,
    caps,
    locked: new Set(locked),
    parents: new Map(model.spec.joints.map((j) => [j.child, j])),
    attempts: 0,
    probes: 0,
  };
  function result(status, reason, output = null, after = null, maxChange = 0) {
    return {
      status,
      reason,
      frames: output,
      before,
      after,
      inserted: output ? output.length - frames.length : 0,
      maxChange,
      attempts: job.attempts,
      probes: job.probes,
    };
  }
  return { job, before, result };
}

export {
  EXHAUSTED,
  at,
  branches,
  check,
  clamp,
  directions,
  planning,
  probe,
  tooFast,
};
