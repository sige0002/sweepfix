// Kinematic reference generation, in a z-up / +x-forward robot base frame.
// No learned dynamics, gripper inference or physical execution.
import { Vector3 } from "three";
import { pose, nearest, scan } from "./sweep.js";

export const openarmRig = {
  left: [
    "openarm_left_link2",
    "openarm_left_link4",
    "openarm_left_ee_base_link",
  ],
  right: [
    "openarm_right_link2",
    "openarm_right_link4",
    "openarm_right_ee_base_link",
  ],
  seed: [-0.15, -0.2, 0, 0.62, 0, 0, 0, 0.15, 0.2, 0, 0.62, 0, 0, 0],
};
const sides = ["left", "right"];
const unit = (v) => {
  if (!Number.isFinite(v.lengthSq()) || v.length() < 1e-5)
    throw new RangeError("Missing or degenerate arm landmarks");
  return v.normalize();
};
const at = (tf, name) => {
  const m = tf.get(name);
  if (!m) throw new RangeError("Unknown landmark link " + name);
  return new Vector3(m[12], m[13], m[14]);
};
const sub = (a, b) => a.clone().sub(b);
const norm = (a, b) => unit(sub(a, b));
const direction = (m, [x, y, z]) =>
  unit(
    new Vector3(
      m[0] * x + m[4] * y + m[8] * z,
      m[1] * x + m[5] * y + m[9] * z,
      m[2] * x + m[6] * y + m[10] * z,
    ),
  );

// MediaPipe world landmarks. Shoulder line fixes yaw and torso tilt fixes pitch.
// Normalize each segment so that a human arm length never sets a robot scale.
export function bodyDirections(landmarks, minVisibility = 0.45) {
  if (!Number.isFinite(minVisibility) || minVisibility < 0 || minVisibility > 1)
    throw new RangeError("minVisibility must be in [0, 1]");
  if (!Array.isArray(landmarks)) throw new RangeError("Missing pose landmarks");
  const ref = (i) => {
    const p = landmarks[i];
    if (
      !p ||
      ![p.x, p.y, p.z, p.visibility ?? 1, p.presence ?? 1].every(
        Number.isFinite,
      ) ||
      (p.visibility ?? 1) < minVisibility ||
      (p.presence ?? 1) < minVisibility
    )
      throw new RangeError("Low landmark confidence");
    return new Vector3(p.x, p.y, p.z);
  };
  const l = ref(11),
    r = ref(12);
  const y = norm(l, r);
  const torso = l.clone().add(r).sub(ref(23)).sub(ref(24));
  const x = unit(y.clone().cross(unit(torso)));
  const z = unit(x.clone().cross(y));
  const local = (u) => [u.dot(x), u.dot(y), u.dot(z)];
  const arm = (k) => [
    local(norm(ref(k + 2), ref(k))),
    local(norm(ref(k + 4), ref(k + 2))),
  ];
  return { left: arm(11), right: arm(12) };
}

// A pivoted dense solve for the small damped normal equations.
function solve(a, b) {
  const n = b.length;
  for (let i = 0; i < n; i++) {
    let m = i;
    for (let j = i + 1; j < n; j++)
      if (Math.abs(a[j][i]) > Math.abs(a[m][i])) m = j;
    if (m !== i) {
      const t = a[m];
      a[m] = a[i];
      a[i] = t;
      const v = b[m];
      b[m] = b[i];
      b[i] = v;
    }
    for (let j = i + 1; j < n; j++) {
      const f = a[j][i] / a[i][i];
      for (let k = i; k < n; k++) a[j][k] -= a[i][k] * f;
      b[j] -= b[i] * f;
    }
  }
  for (let i = n - 1; i >= 0; i--) {
    for (let j = i + 1; j < n; j++) b[i] -= a[i][j] * b[j];
    b[i] /= a[i][i];
  }
  return b;
}
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));

export function makeRig(model, rig = openarmRig) {
  if (
    rig.locked !== undefined &&
    (!Array.isArray(rig.locked) ||
      rig.locked.some((n) => !model.names.includes(n)))
  )
    throw new RangeError("Unknown joint in locked list");
  const joints = model.names.map((name) =>
    model.spec.joints.find((j) => j.name === name),
  );
  const seed =
    rig.seed ??
    joints.map((j) => clamp(0, j.min ?? -Infinity, j.max ?? Infinity));
  const initial = pose(model, seed).transforms;
  const parent = new Map(model.spec.joints.map((j) => [j.child, j]));
  const chain = (key) => {
    const set = new Set();
    while (parent.has(key)) {
      const j = parent.get(key);
      set.add(j.name);
      key = j.parent;
    }
    return set;
  };
  const arms = sides.map((side) => {
    if (rig[side]?.length !== 3)
      throw new RangeError("Name shoulder, elbow and wrist links for each arm");
    const [s, e, w] = rig[side];
    const [p, a, b] = rig[side].map((n) => at(initial, n));
    const lengths = [p.distanceTo(a), a.distanceTo(b)];
    const keys = [s, e, w].map(chain);
    if (
      Math.min(...lengths) < 0.005 ||
      [...keys[0]].some((j) => !keys[1].has(j)) ||
      [...keys[1]].some((j) => !keys[2].has(j))
    )
      throw new RangeError(
        "Select ordered, non-coincident shoulder, elbow and wrist links",
      );
    const active = joints
      .map((j, i) => ({ ...j, i }))
      .filter((j) => keys[2].has(j.name) && !rig.locked?.includes(j.name));
    if (!active.length || active.some((j) => j.type === "prismatic"))
      throw new RangeError("Retargeting needs rotary arm joints");
    return { side, links: [s, e, w], keys, lengths, active };
  });
  const used = arms.flatMap((a) => a.active.map((j) => j.name));
  if (used.length !== new Set(used).size)
    throw new RangeError("Lock shared joints before retargeting");
  return { model, arms, seed: [...seed] };
}

function objective(arm, tf, target) {
  const [s, e, w] = arm.links.map((name) => at(tf, name));
  const a = sub(e, s),
    b = sub(w, s);
  const deltaA = target[0].clone().sub(a);
  const deltaB = target[1].clone().sub(b);
  return {
    s,
    e,
    w,
    deltaA,
    deltaB,
    cost: 0.4 * deltaA.lengthSq() + deltaB.lengthSq(),
  };
}

function fit(rig, arm, q, target, steps) {
  const fk = () => pose(rig.model, q).transforms;
  const prev = [...q],
    joints = arm.active;
  const weight = 0.4,
    anchor = 0.00035;
  const score = (g) =>
    g.cost +
    anchor * joints.reduce((sum, j) => sum + (q[j.i] - prev[j.i]) ** 2, 0);
  for (let iter = 0; iter < steps; iter++) {
    const tf = fk(),
      g = objective(arm, tf, target),
      base = score(g);
    if (g.cost < 1e-9) break;
    const cols = joints.map((j) => {
      const origin = at(tf, j.child);
      const axis = direction(tf.get(j.child), j.axis ?? [1, 0, 0]);
      const d = [g.s, g.e, g.w].map((p, i) =>
        arm.keys[i].has(j.name)
          ? axis.clone().cross(sub(p, origin))
          : new Vector3(),
      );
      return [d[1].sub(d[0]), d[2].sub(d[0])];
    });
    const mat = cols.map(([u, v], i) =>
      cols.map(
        ([a, b], j) =>
          weight * u.dot(a) + v.dot(b) + (i === j ? 0.0008 + anchor : 0),
      ),
    );
    const rhs = cols.map(
      ([u, v], i) =>
        weight * u.dot(g.deltaA) +
        v.dot(g.deltaB) +
        anchor * (prev[joints[i].i] - q[joints[i].i]),
    );
    const step = solve(mat, rhs);
    const before = [...q];
    let accepted = false;
    for (const scale of [1, 0.5, 0.25, 0.125]) {
      joints.forEach((j, i) => {
        q[j.i] = clamp(
          before[j.i] + scale * clamp(step[i], -0.32, 0.32),
          j.min ?? -Infinity,
          j.max ?? Infinity,
        );
      });
      if (score(objective(arm, fk(), target)) < base) {
        accepted = true;
        break;
      }
    }
    if (!accepted) {
      for (const j of joints) q[j.i] = before[j.i];
      break;
    }
  }
}
export function goals(rig, source) {
  return rig.arms.map((arm) => {
    const dirs = source[arm.side];
    if (!Array.isArray(dirs) || dirs.length !== 2)
      throw new RangeError("Missing segment directions");
    const [a, b] = dirs.map((vec, i) => {
      if (
        !Array.isArray(vec) ||
        vec.length !== 3 ||
        !vec.every(Number.isFinite)
      )
        throw new RangeError("Invalid segment direction");
      return unit(new Vector3(...vec)).multiplyScalar(arm.lengths[i]);
    });
    return [a, b.add(a)];
  });
}

export function residuals(rig, frames, observations) {
  if (frames.length !== observations.length)
    throw new RangeError("Pose count mismatch");
  return frames.map(({ q, t }, i) => {
    if (!Number.isFinite(t) || observations[i].t !== t)
      throw new RangeError("Pose timestamp mismatch");
    const tf = pose(rig.model, q).transforms;
    const desired = goals(rig, observations[i]);
    return rig.arms.map((arm, j) => {
      const g = objective(arm, tf, desired[j]);
      return { elbow: g.deltaA.length(), wrist: g.deltaB.length() };
    });
  });
}

export function retarget(rig, observations, { smooth = true } = {}) {
  if (!Array.isArray(observations) || observations.length < 2)
    throw new RangeError("Need two or more tracked frames");
  const raw = observations.map((source) => goals(rig, source));
  const q = [...rig.seed];
  return observations.map(({ t }, i) => {
    if (!Number.isFinite(t) || (i && t <= observations[i - 1].t))
      throw new RangeError("Timestamps must increase");
    rig.arms.forEach((arm, j) => {
      let target = raw[i][j];
      if (smooth && i > 0 && i < raw.length - 1)
        target = target.map((v, k) =>
          v
            .clone()
            .multiplyScalar(0.5)
            .addScaledVector(raw[i - 1][j][k], 0.25)
            .addScaledVector(raw[i + 1][j][k], 0.25),
        );
      fit(rig, arm, q, target, i === 0 ? 30 : 10);
    });
    return { t, q: [...q] };
  });
}

// Minimize wrist displacement after a feasible edit. The tangent constraint is
// only a search direction. Check the exact updated intervals before adoption.
export function refine(rig, source, original, result, options) {
  if (
    result.status !== "repaired" ||
    result.frames.length !== original.length ||
    source.length !== original.length
  )
    return result;
  const { model, arms } = rig;
  if (
    original.some((f, i) => f.t !== source[i].t || f.t !== result.frames[i].t)
  )
    throw new RangeError("Pose timestamp mismatch");
  const path = result.frames.map((f) => ({ t: f.t, q: [...f.q] }));
  const margin = options.margin ?? 0,
    cap = options.maxDelta ?? 0.5;
  const joints = arms.flatMap((a) => a.active);
  const index = new Map(model.spec.joints.map((j) => [j.child, j]));
  const branches = new Map();
  function ancestors(link) {
    if (!branches.has(link)) {
      const names = new Set();
      let j = index.get(link);
      while (j) {
        names.add(j.name);
        j = index.get(j.parent);
      }
      branches.set(link, names);
    }
    return branches.get(link);
  }
  const targets = source.map((x) => goals(rig, x));
  const unlocked = joints.filter((j) => !options.locked?.includes(j.name));
  const dot = (u, v) => u.reduce((s, x, i) => s + x * v[i], 0);
  function improve(k) {
    const { q, t } = path[k],
      tf = pose(model, q).transforms;
    const prev = path[k - 1],
      next = path[k + 1],
      ref = original[k].q;
    const neighbors = [prev, next].filter(Boolean);
    const contact = nearest(model, q);
    const points = contact.points.map((p) => new Vector3(...p));
    const normal = norm(points[0], points[1]);
    const derivative = unlocked.map((j) => {
      const origin = at(tf, j.child);
      const axis = direction(tf.get(j.child), j.axis ?? [1, 0, 0]);
      return (link, p) =>
        ancestors(link).has(j.name)
          ? axis.clone().cross(sub(p, origin))
          : new Vector3();
    });
    const gradient = derivative.map((d) =>
      normal.dot(
        d(contact.pair[0], points[0]).sub(d(contact.pair[1], points[1])),
      ),
    );
    const settle = 0.0004,
      smooth = 0.0015;
    const avg = unlocked.map(
      ({ i }) =>
        neighbors.reduce(
          (s, f) => s + f.q[i] - original[f === prev ? k - 1 : k + 1].q[i],
          0,
        ) / neighbors.length,
    );
    const score = (x, tf) => {
      const errors = arms.map((a, i) => objective(a, tf, targets[k][i]));
      return (
        errors.reduce(
          (s, g) => s + g.deltaB.lengthSq() + 0.1 * g.deltaA.lengthSq(),
          0,
        ) +
        unlocked.reduce(
          (s, { i }, j) =>
            s +
            settle * (x[i] - ref[i]) ** 2 +
            smooth * (x[i] - ref[i] - avg[j]) ** 2,
          0,
        )
      );
    };
    const obj = score(q, tf);
    const H = unlocked.map((_, i) =>
      unlocked.map((_, j) => (i === j ? settle + smooth + 0.0008 : 0)),
    );
    const b = unlocked.map(
      ({ i }, j) =>
        settle * (ref[i] - q[i]) + smooth * (ref[i] + avg[j] - q[i]),
    );
    arms.forEach((a, arm) => {
      const g = objective(a, tf, targets[k][arm]);
      const vectors = derivative.map((d) => {
        const a0 = d(a.links[0], g.s);
        return [d(a.links[1], g.e).sub(a0), d(a.links[2], g.w).sub(a0)];
      });
      for (const [i, [e, w]] of vectors.entries()) {
        b[i] += 0.1 * e.dot(g.deltaA) + w.dot(g.deltaB);
        for (const [j, [u, v]] of vectors.entries())
          H[i][j] += 0.1 * e.dot(u) + w.dot(v);
      }
    });
    const step = solve(
      H.map((row) => [...row]),
      b,
    );
    const lack = margin + 0.0005 - contact.gap - dot(gradient, step);
    if (lack > 0) {
      const response = solve(H, [...gradient]),
        denom = dot(gradient, response);
      if (denom > 1e-12)
        step.forEach((_, i) => (step[i] += (lack * response[i]) / denom));
    }
    const trial = [...q];
    for (const factor of [1, 0.5, 0.25, 0.125, 0.0625]) {
      unlocked.forEach((j, c) => {
        const i = j.i;
        let lo = Math.max(j.min ?? -Infinity, ref[i] - cap),
          hi = Math.min(j.max ?? Infinity, ref[i] + cap);
        if (options.respectVelocity && j.velocity)
          for (const f of neighbors) {
            const dx = j.velocity * Math.abs(f.t - t) * (1 - 1e-10);
            lo = Math.max(lo, f.q[i] - dx);
            hi = Math.min(hi, f.q[i] + dx);
          }
        trial[i] =
          lo < hi
            ? clamp(q[i] + factor * clamp(step[c], -0.17, 0.17), lo, hi)
            : q[i];
      });
      if (
        score(trial, pose(model, trial).transforms) >= obj - 1e-10 ||
        nearest(model, trial).gap <= margin
      )
        continue;
      if (
        scan(model, [prev, { t, q: trial }, next].filter(Boolean), {
          margin,
          maxEvaluations: 256,
        }).status === "clear"
      ) {
        path[k].q = trial;
        return true;
      }
    }
    return false;
  }
  for (let round = 0; round < 5; round++) {
    let changed = false;
    for (let n = 0; n < path.length; n++)
      if (improve(round % 2 ? path.length - 1 - n : n)) changed = true;
    if (!changed) break;
  }
  let maxChange = 0;
  for (const [k, f] of path.entries())
    for (const j of joints) {
      const diff = Math.abs(f.q[j.i] - original[k].q[j.i]);
      maxChange = Math.max(maxChange, diff);
      if (diff > cap || (options.locked?.includes(j.name) && diff !== 0))
        return result;
      if (
        k &&
        options.respectVelocity &&
        j.velocity &&
        Math.abs(f.q[j.i] - path[k - 1].q[j.i]) >
          j.velocity * (f.t - path[k - 1].t)
      )
        return result;
    }
  const after = scan(model, path, { margin });
  if (after.status !== "clear") return result;
  const loss = (frames) =>
    residuals(rig, frames, source)
      .flat()
      .reduce((total, r) => total + r.wrist ** 2, 0);
  if (loss(path) >= loss(result.frames)) return result;
  return { ...result, frames: path, after, maxChange, refined: true };
}
