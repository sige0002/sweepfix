// Local task-space refinement for an already verified detour. The optimizer
// only proposes changes. Its samples are never used to certify a path.
import { pose, nearest, scan } from "./sweep.js";
import { at, branches, clamp, tooFast } from "./planning.js";

const diff = (a, b) => a.map((x, i) => x - b[i]);
const origin = (m) => [m[12], m[13], m[14]];
const zeros = (n) => new Float64Array(n);

function dot(a, b) {
  let sum = 0;
  for (let i = 0; i < a.length; i++) sum += a[i] * b[i];
  return sum;
}

// Cholesky factorization of the damped tracking cost. All dual coordinates
// and the unconstrained step reuse the same factorization.
function factor(A) {
  const n = A.length;
  for (let i = 0; i < n; i++)
    for (let j = 0; j <= i; j++) {
      let s = A[i][j];
      for (let k = 0; k < j; k++) s -= A[i][k] * A[j][k];
      A[i][j] = i === j ? Math.sqrt(s) : s / A[j][j];
    }
  return (rhs) => {
    const v = Float64Array.from(rhs);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < i; j++) v[i] -= A[i][j] * v[j];
      v[i] /= A[i][i];
    }
    for (let i = n - 1; i >= 0; i--) {
      for (let j = i + 1; j < n; j++) v[i] -= A[j][i] * v[j];
      v[i] /= A[i][i];
    }
    return v;
  };
}

// Minimize .5 dx' H dx - g' dx under row' dx >= bound. A bounded number
// of dual coordinate sweeps gives a search direction, possibly infeasible.
function problem(n) {
  const H = Array.from({ length: n }, () => zeros(n)),
    g = zeros(n),
    inequalities = [];
  for (let i = 0; i < n; i++) H[i][i] = 0.001;
  let solve;
  function cost(row, error, weight) {
    for (let i = 0; i < n; i++) {
      if (!row[i]) continue;
      const s = row[i] * weight;
      g[i] -= s * error;
      for (let j = 0; j <= i; j++) H[i][j] += s * row[j];
    }
  }
  function above(row, bound) {
    if (dot(row, row) > 1e-16) inequalities.push({ row, bound });
  }
  function range(row, lo, hi) {
    above(row, lo);
    above(
      row.map((x) => -x),
      -hi,
    );
  }
  function step() {
    solve ??= factor(H);
    const x = solve(g);
    for (const c of inequalities) {
      c.d ??= solve(c.row);
      c.scale ??= dot(c.row, c.d);
      c.lambda = 0;
    }
    for (let pass = 0; pass < 36; pass++) {
      let worst = 0;
      for (const c of inequalities) {
        const r = c.bound - dot(c.row, x);
        const move = Math.max(-c.lambda, r / c.scale);
        if (move === 0) continue;
        c.lambda += move;
        worst = Math.max(worst, Math.abs(move * c.scale));
        for (let j = 0; j < n; j++) x[j] += move * c.d[j];
      }
      if (worst < 1e-7) break;
    }
    return x;
  }
  return { above, range, cost, step };
}

// Point velocity from each joint in world coordinates. The joint axis
// is invariant under the joint's own rotation.
function jacobian(job, tf, link, point) {
  const active = branches(job, [link, null]);
  return job.joints.map((j, i) => {
    if (!active[i]) return [0, 0, 0];
    const m = tf.get(j.child);
    const [x, y, z] = j.axis ?? [1, 0, 0],
      len = Math.hypot(x, y, z);
    const axis = [0, 1, 2].map(
      (k) => (m[k] * x + m[k + 4] * y + m[k + 8] * z) / len,
    );
    if (j.type === "prismatic") return axis;
    const [a, b, c] = diff(point, origin(m));
    return [
      axis[1] * c - axis[2] * b,
      axis[2] * a - axis[0] * c,
      axis[0] * b - axis[1] * a,
    ];
  });
}

function sample(path, t) {
  const i = Math.max(
    1,
    path.findIndex((f) => f.t >= t),
  );
  const a = path[i - 1],
    b = path[i];
  const f = (t - a.t) / (b.t - a.t);
  // Coefficients on the two neighboring knots. The endpoints are constants.
  const row = (d) => {
    const m = d.length,
      x = zeros((path.length - 2) * m);
    for (let j = 0; j < m; j++) {
      if (i > 1) x[(i - 2) * m + j] = (1 - f) * d[j];
      if (i < path.length - 1) x[(i - 1) * m + j] = f * d[j];
    }
    return x;
  };
  return { q: at(a, b, t), row };
}

function contact(job, qp, center, trial, t) {
  const { row, q } = sample(trial, t);
  const hit = nearest(job.model, q);
  if (hit.gap > job.margin + 0.05 || !hit.points) return;
  const normal = diff(...hit.points),
    length = Math.hypot(...normal);
  if (length < 1e-9) return;
  const tf = pose(job.model, q).transforms;
  const [a, b] = hit.pair.map((link, i) =>
    jacobian(job, tf, link, hit.points[i]),
  );
  const grad = a.map((v, j) => dot(diff(v, b[j]), normal) / length);
  const offset = dot(grad, diff(q, sample(center, t).q));
  qp.above(row(grad), job.margin + 0.00075 - hit.gap + offset);
}

function fitStep(job, links, points, path) {
  const { model, joints, caps, locked, maxDelta } = job;
  const m = joints.length,
    n = m * (path.length - 2);
  const qp = problem(n);
  const first = path[0],
    last = path.at(-1);
  for (const { t, ref, targets } of points) {
    const { q, row } = sample(path, t);
    const tf = pose(model, q).transforms;
    for (const [i, link] of links.entries()) {
      const p = origin(tf.get(link)),
        J = jacobian(job, tf, link, p);
      for (let k = 0; k < 3; k++)
        qp.cost(
          row(J.map((d) => d[k])),
          p[k] - targets[i][k],
          1 / points.length,
        );
    }
    for (let i = 0; i < m; i++) {
      const e = zeros(m);
      e[i] = 1;
      const weight = joints[i].type === "prismatic" ? 0.3 : 0.005;
      qp.cost(row(e), q[i] - ref[i], weight / points.length);
    }
    contact(job, qp, path, path, t);
  }
  for (let k = 1; k < path.length; k++) {
    const a = path[k - 1],
      b = path[k],
      ref = at(first, last, b.t),
      prev = at(first, last, a.t);
    for (let i = 0; i < m; i++) {
      const j = joints[i],
        idx = (k - 1) * m + i;
      const row = zeros(n);
      if (k < path.length - 1) {
        row[idx] = 1;
        const range = locked.has(j.name) ? 0 : maxDelta;
        const lo = Math.max(j.min ?? -Infinity, ref[i] - range);
        const hi = Math.min(j.max ?? Infinity, ref[i] + range);
        qp.range(
          row.slice(),
          Math.max(lo - b.q[i], -0.2),
          Math.min(hi - b.q[i], 0.2),
        );
      }
      if (k > 1) row[idx - m] = -1;
      // Penalize changes of the edit over time to avoid needless joint travel.
      const drift = b.q[i] - a.q[i] - ref[i] + prev[i];
      qp.cost(
        row,
        drift,
        (0.003 *
          (j.type === "prismatic" ? 25 : 1) *
          0.25 *
          (last.t - first.t)) /
          (b.t - a.t),
      );
      if (Number.isFinite(caps[i])) {
        const delta = b.q[i] - a.q[i];
        const d = caps[i] * (b.t - a.t);
        qp.range(row, -d - delta, d - delta);
      }
    }
  }
  return qp;
}

// Project back to the edit envelope and speeds. Remaining time to the
// fixed final pose gives a backward reachable interval for each joint.
function proposal(job, path, step, scale) {
  const { joints, caps, maxDelta, locked } = job,
    m = joints.length;
  const first = path[0],
    last = path.at(-1),
    out = [first];
  for (let k = 1; k < path.length - 1; k++) {
    const { t, q } = path[k],
      a = out.at(-1);
    const ref = at(first, last, t);
    const v = q.map((x, i) => {
      const j = joints[i];
      if (locked.has(j.name)) return ref[i];
      const u = caps[i] * (t - a.t),
        w = caps[i] * (last.t - t);
      const lo = Math.max(
        j.min ?? -Infinity,
        ref[i] - maxDelta,
        a.q[i] - u,
        last.q[i] - w,
      );
      const hi = Math.min(
        j.max ?? Infinity,
        ref[i] + maxDelta,
        a.q[i] + u,
        last.q[i] + w,
      );
      if (lo > hi) return NaN;
      const pad = Math.min(1e-11, (hi - lo) / 3);
      return clamp(x + scale * step[(k - 1) * m + i], lo + pad, hi - pad);
    });
    if (
      v.some((x, i) => !Number.isFinite(x) || Math.abs(x - ref[i]) > maxDelta)
    )
      return null;
    out.push({ t, q: v });
  }
  out.push(last);
  return tooFast(caps, out) < 0 ? out : null;
}

function error(model, path, points, links) {
  let squared = 0;
  for (const { t, targets } of points) {
    const { transforms } = pose(model, sample(path, t).q);
    links.forEach((name, i) => {
      const v = diff(origin(transforms.get(name)), targets[i]);
      squared += dot(v, v);
    });
  }
  return squared;
}

export function follow(job, a, b, edits, links) {
  if (edits.length > 2 || job.joints.length > 24) return edits;
  return followSeed(job, a, b, edits, links);
}

// The benchmark can also refine longer, already verified OMPL detours.
// Keep their original knots. Production repairs retain the size guard above.
export function followSeed(job, a, b, edits, links) {
  let path = [a, ...edits, b];
  const mid = (x, y) => {
    const t = x.t + 0.5 * (y.t - x.t);
    return { t, q: at(x, y, t) };
  };
  const start = path;
  const [c, d] = edits;
  if (edits.length <= 2)
    path = d ? [a, c, mid(c, d), d, b] : [a, mid(a, c), c, mid(c, b), b];
  if (path.some(({ t }, i) => i > 0 && !(t > path[i - 1].t))) return edits;
  const points = Array.from({ length: 31 }, (_, i) => {
    const t = a.t + ((b.t - a.t) * (i + 1)) / 32;
    const ref = at(a, b, t);
    const { transforms } = pose(job.model, ref);
    return {
      t,
      ref,
      targets: links.map((link) => origin(transforms.get(link))),
    };
  });
  let best = start,
    loss = error(job.model, start, points, links);
  for (let pass = 0; pass < 6; pass++) {
    const qp = fitStep(job, links, points, path);
    let next = null;
    for (let attempt = 0; attempt < 5 && !next; attempt++) {
      const step = qp.step();
      const trial = proposal(job, path, step, 1);
      if (!trial) break;
      const checked = scan(job.model, trial, {
        margin: job.margin,
        maxEvaluations: 2048,
      });
      if (checked.status === "hit" && attempt < 4) {
        contact(job, qp, path, trial, checked.witness.t);
        continue;
      }
      for (const scale of [1, 0.5, 0.25, 0.125]) {
        const option = scale === 1 ? trial : proposal(job, path, step, scale);
        if (!option) continue;
        const cost = error(job.model, option, points, links);
        if (cost >= loss - 1e-12) continue;
        const status =
          scale === 1
            ? checked
            : scan(job.model, option, {
                margin: job.margin,
                maxEvaluations: 2048,
              });
        if (status.status === "clear") {
          next = option;
          loss = cost;
          break;
        }
      }
      break;
    }
    if (!next) break;
    path = best = next;
  }
  return best.slice(1, -1);
}
