// Timestamp-preserving trajectory edits. End poses may change in this mode.
import { scan } from "./sweep.js";
import {
  EXHAUSTED,
  at,
  branches,
  check,
  clamp,
  directions,
  planning,
  probe,
  tooFast,
} from "./planning.js";

const SEARCH_LIMIT = 32000;

// Form an endpoint of a speed cone using the same arithmetic as the
// final rate test. A nominal x + cap * dt may round just outside the cone.
function reach(x, sign, dt, cap) {
  const step = sign * dt * cap;
  let y = x + step;
  if (Math.abs(y - x) / dt > cap) y = x + step * (1 - 1e-12);
  return Math.abs(y - x) / dt > cap ? x : y;
}

// Intersect each knot's box with the positions reachable from either side.
// This step is exact for independent scalar rate bounds in real arithmetic.
// Collision feasibility is checked separately.
function windows(job, frames, delta = job.maxDelta) {
  const bounds = frames.map(({ q }) =>
    q.map((x, j) => {
      const joint = job.joints[j];
      const d = job.locked.has(joint.name) ? 0 : delta;
      // Round inward only when adding the full displacement would overshoot.
      let lower = x - d,
        upper = x + d;
      if (x - lower > d) lower = x - d * (1 - 1e-12);
      if (upper - x > d) upper = x + d * (1 - 1e-12);
      return [
        Math.max(lower, joint.min ?? -Infinity),
        Math.min(upper, joint.max ?? Infinity),
      ];
    }),
  );
  for (const step of [1, -1]) {
    for (let k = 1; k < frames.length; k++) {
      const i = step === 1 ? k : frames.length - 1 - k;
      const p = i - step,
        dt = Math.abs(frames[i].t - frames[p].t);
      for (let j = 0; j < job.caps.length; j++) {
        const cap = job.caps[j];
        if (!Number.isFinite(cap)) continue;
        if (job.locked.has(job.joints[j].name)) {
          if (Math.abs(frames[i].q[j] - frames[p].q[j]) / dt > cap) return null;
          continue;
        }
        const [lo, hi] = bounds[p][j];
        const b = bounds[i][j];
        b[0] = Math.max(b[0], reach(lo, -1, dt, cap));
        b[1] = Math.min(b[1], reach(hi, 1, dt, cap));
        if (b[0] > b[1]) return null;
      }
    }
  }
  return bounds;
}

// Work outwards from the chosen pose, clipping only when an axis would
// exceed its box or speed. Preserve distant poses whenever possible.
function project(job, path, anchor, offset, weights) {
  const out = new Array(path.length);
  function place(i, p) {
    const t = path[i].t,
      dt = p === i ? 0 : Math.abs(path[p].t - t);
    const q = path[i].q.map((x, j) => {
      if (job.locked.has(job.joints[j].name)) return x;
      const [lo, hi] = job.bounds[i][j];
      let next = clamp(offset ? x + weights[i] * offset[j] : x, lo, hi);
      if (i !== p) {
        const prev = out[p].q[j];
        if (Math.abs(next - prev) / dt > job.caps[j]) {
          next = clamp(
            reach(prev, Math.sign(next - prev), dt, job.caps[j]),
            lo,
            hi,
          );
        }
      }
      return next;
    });
    out[i] = { t, q };
  }
  place(anchor, anchor);
  for (let i = anchor - 1; i >= 0; i--) place(i, i + 1);
  for (let i = anchor + 1; i < path.length; i++) place(i, i - 1);
  return tooFast(job.caps, out) < 0 ? out : null;
}

// Gather a consecutive run of colliding knots. Use the sweep witness for
// the intervening segment when both of its end poses appear clear.
function region(job, path, hit) {
  const i = hit.segment;
  let lo = i,
    hi = i + 1;
  const measured = new Map();
  function knot(k) {
    if (!measured.has(k))
      measured.set(k, { ...path[k], ...probe(job, path[k].q) });
    return measured.get(k);
  }
  let focus = hit,
    anchor = i;
  if (knot(i).gap <= job.margin) hi = i;
  else if (knot(i + 1).gap <= job.margin) lo = i + 1;
  else return { lo, hi, focus, anchor };
  while (lo > 0 && knot(lo - 1).gap <= job.margin) lo--;
  while (hi + 1 < path.length && knot(hi + 1).gap <= job.margin) hi++;
  for (let k = lo; k <= hi; k++) {
    const point = knot(k);
    if (point.gap <= focus.gap) {
      focus = point;
      anchor = k;
    }
  }
  return { lo, hi, focus, anchor };
}

function adjust(job, path, hit) {
  const { lo, hi, focus, anchor } = region(job, path, hit);
  const left = Math.max(lo - 1, 0),
    right = Math.min(hi + 1, path.length - 1);
  const dirs = directions(job, path[left], path[right], focus, {
    includeDirect: true,
  });
  if (!dirs.length) return null;
  // A simultaneous contact can become visible only after another pair
  // separates. Include the joints on those branches in a combined edit.
  const active = new Set(),
    seenPairs = new Set();
  function record(pair) {
    const key = JSON.stringify(pair);
    if (seenPairs.has(key)) return;
    seenPairs.add(key);
    branches(job, pair).forEach((side, i) => {
      if (side) active.add(i);
    });
  }
  record(focus.pair);
  function blocked(q) {
    const v = probe(job, q);
    if (v.gap > job.margin) return false;
    record(v.pair);
    return true;
  }
  function* proposals() {
    yield* dirs;
    const center = job.joints.map(({ min, max }, i) => {
      if (!active.has(i) || !(max > min)) return 0;
      return (2 * ((min + max) / 2 - focus.q[i])) / (max - min);
    });
    // Try restoring range gradually, then at equal peak amplitude, then
    // only on axes close to a stop. Also include axes without stops.
    yield center;
    yield center.map(Math.sign);
    yield center.map((x) => (Math.abs(x) > 2 / 3 ? Math.sign(x) : 0));
    const all = center.map((_, i) => Number(active.has(i)));
    yield all;
    yield all.map((x) => -x);
  }
  const samples = [...new Set([anchor, lo, hi, Math.floor((lo + hi) / 2)])];
  const count = hi - lo + 1;
  function test(direction, size, weights) {
    if (job.attempts >= 4096) throw EXHAUSTED;
    job.attempts++;
    const delta = direction.map((x) => x * size * job.maxDelta);
    const trial = project(job, path, anchor, delta, weights);
    if (!trial) return null;
    if (hit.t > path[hit.segment].t && hit.t < path[hit.segment + 1].t) {
      const q = at(trial[hit.segment], trial[hit.segment + 1], hit.t);
      if (blocked(q)) return null;
    }
    for (const i of samples) if (blocked(trial[i].q)) return null;
    const local = check(job, trial.slice(left, right + 1), 2048);
    if (local.witness) record(local.witness.pair);
    return local.status === "clear" ? trial : null;
  }
  for (const radius of [Math.max(4, count / 2), Math.max(10, count * 2)]) {
    // Taper the displacement outside the hit region with a cubic smoothstep.
    const weights = path.map((_, i) => {
      const u = clamp(Math.max(lo - i, i - hi) / radius, 0, 1);
      return 1 - u * u * (3 - 2 * u);
    });
    for (const scale of [0.5, 1, 0.25, 0.125]) {
      for (const dir of proposals()) {
        if (!dir.some(Boolean)) continue;
        let best = test(dir, scale, weights);
        if (!best) continue;
        let good = scale,
          bad = 0;
        for (let k = 0; k < 5 && job.probes + 2200 < job.limit; k++) {
          const mid = (good + bad) / 2;
          const candidate = test(dir, mid, weights);
          if (candidate) {
            good = mid;
            best = candidate;
          } else bad = mid;
        }
        return best;
      }
    }
  }
  return null;
}

/** Allow bounded edits at any timestamp, including both ends. No retiming. */
export function untangle(model, frames, options = {}) {
  const { job, before, result } = planning(
    model,
    frames,
    options,
    SEARCH_LIMIT,
  );
  const fast = tooFast(job.caps, frames);
  if (before.status === "clear" && fast < 0)
    return result(
      "clear",
      "The original path is clear.",
      frames.map(({ t, q }) => ({ t, q: [...q] })),
      before,
    );
  if (before.status === "unknown")
    return result("failed", "Original motion is unresolved.");
  if (!job.maxDelta)
    return result("failed", "maxDelta leaves no room for edits.");
  job.bounds = windows(job, frames);
  if (!job.bounds)
    return result(
      "failed",
      "Unable to satisfy the requested velocity and position limits.",
    );
  let path = frames,
    after = before;
  if (fast >= 0) {
    // First minimize the displacement needed for speed alone. Keep the
    // full original budget available to address any collisions afterwards.
    let lo = 0,
      hi = job.maxDelta,
      best = null;
    for (let k = 0; k < 12; k++) {
      const mid = lo + (hi - lo) / 2;
      const bounds = windows(job, frames, mid);
      if (bounds) {
        hi = mid;
        best = bounds;
      } else lo = mid;
    }
    path =
      (best && project({ ...job, bounds: best }, path, 0)) ||
      project(job, path, 0);
    if (!path) return result("failed", "Unable to meet the velocity limits.");
    after = scan(model, path, { margin: job.margin });
  }
  try {
    for (let i = 0; i < 32 && after.status === "hit"; i++) {
      path = adjust(job, path, after.witness);
      if (!path)
        return result(
          "failed",
          "No verified edit near segment " + after.witness.segment + ".",
        );
      after = check(job, path, 20000);
    }
  } catch (error) {
    if (error !== EXHAUSTED) throw error;
    return result("failed", "Edit search budget exhausted.");
  }
  if (after.status !== "clear")
    return result(
      "failed",
      "Final sweep was " + after.status + ".",
      null,
      after,
    );
  if (tooFast(job.caps, path) >= 0)
    return result("failed", "Velocity check failed.");
  let peak = 0;
  for (let i = 0; i < frames.length; i++) {
    for (let j = 0; j < job.joints.length; j++) {
      const change = Math.abs(path[i].q[j] - frames[i].q[j]);
      if (
        change > job.maxDelta ||
        (job.locked.has(job.joints[j].name) && change !== 0)
      )
        return result("failed", "Unable to preserve the requested bounds.");
      peak = Math.max(peak, change);
    }
  }
  return result(
    "repaired",
    "Adjusted joint positions at the original timestamps. Final sweep cleared the requested margin.",
    path,
    after,
    peak,
  );
}
