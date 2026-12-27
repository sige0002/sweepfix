// Deterministic local detours. Only sweep.scan can accept a proposed motion.
import { follow } from "./track.js";
import { nearest, scan } from "./sweep.js";
import {
  EXHAUSTED,
  at,
  check,
  directions,
  planning,
  probe,
  tooFast,
} from "./planning.js";

const SEARCH_LIMIT = 24000;

// A tent has one inserted knot. A plateau repeats the same offset at
// two times, retaining the original slope between those times.
function shape(job, a, b, times, original) {
  const support = times.map((t) => ({ t, q: at(...original, t) }));
  const first = support[0],
    last = support.at(-1);
  const bounds = job.joints.map((j, i) => {
    const enter = job.caps[i] * (first.t - a.t),
      leave = job.caps[i] * (b.t - last.t);
    const lo = Math.max(
      -job.maxDelta,
      (j.min ?? -Infinity) - Math.min(first.q[i], last.q[i]),
      a.q[i] - first.q[i] - enter,
      b.q[i] - last.q[i] - leave,
    );
    const hi = Math.min(
      job.maxDelta,
      (j.max ?? Infinity) - Math.max(first.q[i], last.q[i]),
      a.q[i] - first.q[i] + enter,
      b.q[i] - last.q[i] + leave,
    );
    return [Math.min(lo, 0), Math.max(hi, 0)];
  });
  return (direction, scale) => {
    const offset = direction.map(
      (x, i) =>
        x * scale * (1 - 1e-12) * (x < 0 ? -bounds[i][0] : bounds[i][1]),
    );
    if (!offset.some((x) => x !== 0)) return null;
    const added = [];
    for (const base of support) {
      const q = base.q.map((x, i) => x + offset[i]);
      for (let i = 0; i < q.length; i++) {
        const j = job.joints[i];
        if (
          !Number.isFinite(q[i]) ||
          q[i] < (j.min ?? -Infinity) ||
          q[i] > (j.max ?? Infinity) ||
          Math.abs(q[i] - base.q[i]) > job.maxDelta
        )
          return null;
      }
      added.push({ t: base.t, q });
    }
    const path = [a, ...added, b];
    return tooFast(job.caps, path) < 0 ? path : null;
  };
}

function candidate(job, path, tests) {
  if (!path) return false;
  job.attempts++;
  // Cheap necessary conditions, never sufficient to return a path.
  for (const t of tests) {
    const i = path.findIndex((f) => f.t >= t);
    const q = path[i].t === t ? path[i].q : at(path[i - 1], path[i], t);
    if (!(probe(job, q).gap > job.margin)) return false;
  }
  return check(job, path, 1024).status === "clear";
}

function patch(job, a, b, witness, original, depth = 0) {
  const time = (u) => a.t + u * (b.t - a.t);
  const samples = [witness];
  let focus = witness;
  function sample(t) {
    if (!(t > a.t && t < b.t)) return;
    const q = at(...original, t);
    const v = { t, q, ...probe(job, q) };
    samples.push(v);
    if (v.gap < focus.gap) focus = v;
  }
  for (let i = 1; i < 16; i++) sample(time(i / 16));
  // Move from a possibly shallow witness toward a deeper conflict.
  for (let step = (b.t - a.t) / 32, i = 0; i < 6; i++, step /= 2) {
    const t = focus.t;
    sample(t - step);
    sample(t + step);
  }
  const directionsToTry = directions(job, a, b, focus);
  if (!directionsToTry.length) return null;
  const blocked = samples.filter((p) => p.gap <= job.margin).map((p) => p.t);
  const lo = Math.min(...blocked),
    hi = Math.max(...blocked);
  const tests = [...new Set([focus.t, witness.t, lo, hi, time(0.5)])].filter(
    (t) => t > a.t && t < b.t,
  );
  const center = lo + (hi - lo) / 2;
  const forms = [
    [focus.t],
    [lo - (lo - a.t) / 3, hi + (b.t - hi) / 3],
    [center],
    [time(0.5)],
    [time(0.15), time(0.85)],
  ].filter(
    (ts) =>
      ts[0] > a.t && ts.at(-1) < b.t && (ts.length === 1 || ts[0] < ts[1]),
  );
  const shapes = [
    ...new Map(
      forms.map((ts) => [ts.join(","), shape(job, a, b, ts, original)]),
    ).values(),
  ];
  for (const scale of [1, 0.5, 0.25, 0.125, 0.75]) {
    for (const make of shapes) {
      for (const dir of directionsToTry) {
        let best = make(dir, scale);
        if (!candidate(job, best, tests)) continue;
        // Reduce the edit along the first successful direction. Feasibility
        // need not be monotone. Always retain a verified upper trial.
        let low = 0,
          high = scale;
        for (let k = 0; k < 7 && job.probes + 1100 < SEARCH_LIMIT; k++) {
          const mid = (low + high) / 2,
            smaller = make(dir, mid);
          if (candidate(job, smaller, tests)) {
            best = smaller;
            high = mid;
          } else low = mid;
        }
        return best.slice(1, -1);
      }
    }
  }
  // Separated contact zones may require different directions. Try joining
  // two independent edits at a clear point on the original interpolation.
  if (depth >= 2) return null;
  const split = samples
    .filter((p) => p.t > lo && p.t < hi && p.gap > job.margin)
    .sort((x, y) => y.gap - x.gap)[0];
  if (!split) return null;
  const seam = { t: split.t, q: split.q };
  const edits = [];
  for (const [start, end] of [
    [a, seam],
    [seam, b],
  ]) {
    const test = check(job, [start, end], 2000);
    if (test.status === "unknown") return null;
    if (test.status === "hit") {
      const added = patch(job, start, end, test.witness, original, depth + 1);
      if (!added) return null;
      edits.push(...added);
    }
    if (end === seam) edits.push(seam);
  }
  return edits;
}

/** Preserve the user's knots and add only continuously checked intermediate poses. */
export function repair(model, frames, options = {}) {
  const { job, before, result } = planning(
    model,
    frames,
    options,
    SEARCH_LIMIT,
  );
  const { caps, margin, maxDelta, joints } = job;
  const links = options.track ?? [];
  const names = new Set(model.spec.joints.flatMap((j) => [j.parent, j.child]));
  if (
    !Array.isArray(links) ||
    links.length > 8 ||
    new Set(links).size !== links.length ||
    [...links].some((x) => !names.has(x))
  )
    throw new RangeError("track requires up to eight distinct link names");
  const fast = tooFast(caps, frames);
  if (fast >= 0)
    return result(
      "failed",
      "Original segment exceeds velocity cap for " + model.names[fast],
    );
  const copy = frames.map(({ t, q }) => ({ t, q: [...q] }));
  if (before.status === "clear")
    return result("clear", "The original path is clear.", copy, before);
  if (before.status !== "hit")
    return result("failed", "Original motion is unresolved.");
  if (!maxDelta)
    return result("failed", "maxDelta leaves no movement for a detour.");
  for (let i = 0; i < frames.length; i++) {
    if (nearest(model, frames[i].q).gap <= margin)
      return result(
        "failed",
        "Original waypoint " + i + " is inside the requested margin.",
      );
  }
  const output = [copy[0]];
  let peak = 0;
  try {
    for (let i = 0; i < copy.length - 1; i++) {
      const a = copy[i],
        b = copy[i + 1];
      const local =
        i === before.witness.segment ? before : check(job, [a, b], 20000);
      if (local.status === "unknown")
        return result("failed", "Unresolved segment " + i + ".");
      if (local.status === "hit") {
        let edits = patch(job, a, b, local.witness, [a, b]);
        if (!edits)
          return result(
            "failed",
            "No verified detour on segment " +
              i +
              " within the requested limits.",
          );
        if (links.length) edits = follow(job, a, b, edits, links);
        for (const f of edits) {
          const base = at(a, b, f.t);
          for (let j = 0; j < base.length; j++) {
            const change = Math.abs(f.q[j] - base[j]);
            if (
              change > maxDelta ||
              (job.locked.has(joints[j].name) && change !== 0)
            )
              return result(
                "failed",
                "Unable to preserve the requested bounds.",
              );
            peak = Math.max(peak, change);
          }
          output.push(f);
        }
      }
      output.push(b);
    }
  } catch (error) {
    if (error !== EXHAUSTED) throw error;
    return result("failed", "Detour search budget exhausted.");
  }
  if (tooFast(caps, output) >= 0)
    return result("failed", "Detour exceeds a velocity cap.");
  const after = scan(model, output, { margin });
  if (after.status !== "clear")
    return result(
      "failed",
      "Final sweep was " + after.status + ".",
      null,
      after,
    );
  return result(
    "repaired",
    "Added intermediate waypoints. Final sweep cleared the requested margin.",
    output,
    after,
    peak,
  );
}
