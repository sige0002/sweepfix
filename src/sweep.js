// Column-major rigid transforms. Joint motion follows the URDF origin transform.
const identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
const zero = [0, 0, 0];
const records = new WeakMap();

function requireValue(condition, message) {
  if (!condition) throw new Error(message);
}

function number(x, label) {
  requireValue(Number.isFinite(x), label + " must be finite");
  return x;
}

function vector(x, label) {
  requireValue(
    Array.isArray(x) && x.length === 3,
    label + " must have three coordinates",
  );
  return [number(x[0], label), number(x[1], label), number(x[2], label)];
}

function name(x, label) {
  requireValue(
    typeof x === "string" && x.trim().length > 0,
    "Missing " + label,
  );
  return x;
}

function product(a, b) {
  const out = new Array(16);
  for (let k = 0; k < 16; k += 4) {
    const x = b[k],
      y = b[k + 1],
      z = b[k + 2];
    for (let i = 0; i < 3; i++)
      out[k + i] =
        a[i] * x + a[i + 4] * y + a[i + 8] * z + (k === 12 ? a[i + 12] : 0);
    out[k + 3] = k === 12 ? 1 : 0;
  }
  return out;
}

function rotation([x, y, z], angle) {
  const c = Math.cos(angle),
    s = Math.sin(angle),
    k = 1 - c;
  return [
    c + x * x * k,
    y * x * k + z * s,
    z * x * k - y * s,
    0,
    x * y * k - z * s,
    c + y * y * k,
    z * y * k + x * s,
    0,
    x * z * k + y * s,
    y * z * k - x * s,
    c + z * z * k,
    0,
    0,
    0,
    0,
    1,
  ];
}

function origin(xyz, [roll, pitch, yaw]) {
  const matrix = product(
    product(rotation([0, 0, 1], yaw), rotation([0, 1, 0], pitch)),
    rotation([1, 0, 0], roll),
  );
  for (let i = 0; i < 3; i++) matrix[12 + i] = xyz[i];
  return matrix;
}

function point(m, [x, y, z]) {
  return [
    m[0] * x + m[4] * y + m[8] * z + m[12],
    m[1] * x + m[5] * y + m[9] * z + m[13],
    m[2] * x + m[6] * y + m[10] * z + m[14],
  ];
}

function jointInfo(j, index) {
  requireValue(
    j && ["fixed", "continuous", "prismatic", "revolute"].includes(j.type),
    "Unsupported joint type",
  );
  const label = name(j.name, "joint name");
  requireValue(j.mimic == null, "Unsupported mimic joint " + label);
  const parent = name(j.parent, "parent link"),
    child = name(j.child, "child link");
  requireValue(
    parent !== child,
    "Joint " + label + " connects a link to itself",
  );
  const xyz = vector(j.xyz === undefined ? zero : j.xyz, label + " xyz");
  const rpy = vector(j.rpy === undefined ? zero : j.rpy, label + " rpy");
  const axis = vector(
    j.axis === undefined ? [1, 0, 0] : j.axis,
    label + " axis",
  );
  // Normalize after scaling to preserve a unit vector even for subnormal
  // components. A non-unit rotation axis would invalidate the motion bounds.
  const scale = Math.max(...axis.map(Math.abs));
  if (j.type !== "fixed") requireValue(scale > 0, "Invalid axis for " + label);
  const scaled = axis.map((v) => v / (scale || 1));
  const length = Math.hypot(...scaled);
  if (j.type === "revolute" || j.type === "prismatic") {
    requireValue(
      number(j.min, label + " min") <= number(j.max, label + " max"),
      "Reversed limits for " + label,
    );
  } else {
    requireValue(
      j.min == null && j.max == null,
      label + " cannot have position limits",
    );
  }
  if (j.velocity != null)
    requireValue(
      number(j.velocity, label + " velocity") > 0,
      label + " velocity must be positive",
    );
  return {
    name: label,
    parent,
    child,
    index: j.type === "fixed" ? -1 : index,
    min: j.min ?? -Infinity,
    max: j.max ?? Infinity,
    axis: scaled.map((v) => v / (length || 1)),
    type: j.type,
    offset: Math.hypot(...xyz),
    matrix: origin(xyz, rpy),
  };
}

function key(a, b, n) {
  return Math.min(a, b) * n + Math.max(a, b);
}

function freezeTree(value) {
  if (value && typeof value === "object" && !Object.isFrozen(value)) {
    Object.freeze(value);
    for (const child of Object.values(value)) freezeTree(child);
  }
  return value;
}

/** Validate a single rooted kinematic tree. Keep joint order independent of FK traversal order. */
export function compile(spec) {
  requireValue(
    spec && Array.isArray(spec.joints) && Array.isArray(spec.bodies),
    "Expected joint and body arrays",
  );
  const info = [],
    active = [],
    used = new Set(),
    children = new Map(),
    incoming = new Set(),
    links = new Set();
  for (const raw of spec.joints) {
    const j = jointInfo(raw, active.length);
    requireValue(!used.has(j.name), "Duplicate joint name " + j.name);
    requireValue(!incoming.has(j.child), "Multiple parents for " + j.child);
    used.add(j.name);
    links.add(j.parent);
    links.add(j.child);
    incoming.add(j.child);
    if (!children.has(j.parent)) children.set(j.parent, []);
    children.get(j.parent).push(j);
    if (j.index >= 0) active.push(j);
  }
  if (!links.size && spec.bodies.length)
    links.add(name(spec.bodies[0]?.link, "root link"));
  const roots = [...links].filter((link) => !incoming.has(link));
  requireValue(
    roots.length === 1,
    "Expected a single root link in a connected tree",
  );
  const order = [roots[0]],
    byName = new Map([[roots[0], 0]]);
  const paths = [[]];
  for (let i = 0; i < order.length; i++) {
    for (const j of children.get(order[i]) ?? []) {
      const id = order.length;
      order.push(j.child);
      byName.set(j.child, id);
      info.push({ ...j, source: i });
      paths.push([...paths[i], id]);
    }
  }
  requireValue(
    order.length === links.size,
    "Disconnected links or a cycle in the joint tree",
  );
  const bodies = [];
  for (const b of spec.bodies) {
    requireValue(byName.has(b?.link), "Body references an unknown link");
    const a = vector(b.a, b.link + " capsule a"),
      end = vector(b.b, b.link + " capsule b");
    const r = number(b.r, b.link + " radius");
    requireValue(r >= 0, "Negative capsule radius");
    bodies.push({
      link: b.link,
      id: byName.get(b.link),
      a,
      b: end,
      r,
      reach: Math.max(Math.hypot(...a), Math.hypot(...end)),
    });
  }
  const ignored = new Set();
  requireValue(
    spec.ignore === undefined || Array.isArray(spec.ignore),
    "Expected an ignore array",
  );
  for (const entry of spec.ignore ?? []) {
    requireValue(
      Array.isArray(entry) &&
        entry.length === 2 &&
        byName.has(entry[0]) &&
        byName.has(entry[1]),
      "Invalid ignored link pair",
    );
    ignored.add(key(byName.get(entry[0]), byName.get(entry[1]), order.length));
  }
  const pairs = [];
  let floor = Infinity;
  for (let i = 0; i < bodies.length; i++) {
    const a = bodies[i];
    for (let j = i + 1; j < bodies.length; j++) {
      const b = bodies[j];
      if (a.id === b.id || ignored.has(key(a.id, b.id, order.length))) continue;
      const x = paths[a.id],
        y = paths[b.id];
      let k = 0;
      while (k < x.length && x[k] === y[k]) k++;
      const branches = [
        x.slice(k).map((id) => info[id - 1]),
        y.slice(k).map((id) => info[id - 1]),
      ];
      const radius = number(a.r + b.r, "combined capsule radius");
      pairs.push({ i, j, common: k ? x[k - 1] : 0, branches, radius });
      floor = Math.min(floor, -radius);
    }
  }
  // Consumers such as repair read the public limits. Keep them consistent
  // with the validated joint data held privately for forward kinematics.
  const model = freezeTree({
    spec: structuredClone(spec),
    names: active.map((j) => j.name),
  });
  records.set(model, { info, order, bodies, active, pairs, floor });
  return model;
}

function unpack(model) {
  const data = records.get(model);
  requireValue(data, "Expected a model returned by compile()");
  return data;
}

function checkQ(data, q) {
  requireValue(
    Array.isArray(q) && q.length === data.active.length,
    "Wrong joint vector length",
  );
  for (let i = 0; i < q.length; i++) {
    const j = data.active[i];
    const value = number(q[i], j.name + " position");
    requireValue(
      value >= j.min && value <= j.max,
      j.name + " outside joint limits",
    );
  }
}

function forward(data, q) {
  const frames = [identity.slice()];
  for (const j of data.info) {
    const base = product(frames[j.source], j.matrix);
    if (j.index < 0) {
      frames.push(base);
    } else if (j.type === "prismatic") {
      const m = identity.slice();
      for (let i = 0; i < 3; i++) m[i + 12] = j.axis[i] * q[j.index];
      frames.push(product(base, m));
    } else {
      frames.push(product(base, rotation(j.axis, q[j.index])));
    }
  }
  const bodies = data.bodies.map((b) => ({
    link: b.link,
    a: point(frames[b.id], b.a),
    b: point(frames[b.id], b.b),
    r: b.r,
  }));
  return { frames, bodies };
}

/** Transform link-local capsules into the root frame. */
export function pose(model, q) {
  const data = unpack(model);
  checkQ(data, q);
  const { frames, bodies } = forward(data, q);
  return {
    transforms: new Map(data.order.map((name, i) => [name, frames[i]])),
    bodies,
  };
}

function clamp(x) {
  return Math.max(0, Math.min(1, x));
}

// A convex quadratic over [0,1]^2 reaches its minimum either on one of
// four edges or at the unconstrained closest points of the lines.
// A cross product avoids subtracting nearly equal squared dot products.
function closest(a, b) {
  const p = a.a,
    q = b.a;
  const ux = a.b[0] - p[0],
    uy = a.b[1] - p[1],
    uz = a.b[2] - p[2];
  const vx = b.b[0] - q[0],
    vy = b.b[1] - q[1],
    vz = b.b[2] - q[2];
  const wx = q[0] - p[0],
    wy = q[1] - p[1],
    wz = q[2] - p[2];
  const uu = ux * ux + uy * uy + uz * uz,
    vv = vx * vx + vy * vy + vz * vz;
  const uv = ux * vx + uy * vy + uz * vz;
  const uw = ux * wx + uy * wy + uz * wz,
    vw = vx * wx + vy * wy + vz * wz;
  let s = 0,
    t = 0,
    best = Infinity;
  function consider(i, j) {
    const dx = i * ux - j * vx - wx,
      dy = i * uy - j * vy - wy,
      dz = i * uz - j * vz - wz;
    const sq = dx * dx + dy * dy + dz * dz;
    if (sq < best) {
      best = sq;
      s = i;
      t = j;
    }
  }
  if (uu === 0) {
    consider(0, vv === 0 ? 0 : clamp(-vw / vv));
  } else if (vv === 0) {
    consider(clamp(uw / uu), 0);
  } else {
    consider(0, clamp(-vw / vv));
    consider(1, clamp((uv - vw) / vv));
    consider(clamp(uw / uu), 0);
    consider(clamp((uw + uv) / uu), 1);
    const nx = uy * vz - uz * vy,
      ny = uz * vx - ux * vz,
      nz = ux * vy - uy * vx;
    const det = nx * nx + ny * ny + nz * nz;
    if (det > 0) {
      const i =
        ((wy * vz - wz * vy) * nx +
          (wz * vx - wx * vz) * ny +
          (wx * vy - wy * vx) * nz) /
        det;
      const j =
        ((wy * uz - wz * uy) * nx +
          (wz * ux - wx * uz) * ny +
          (wx * uy - wy * ux) * nz) /
        det;
      if (i >= 0 && i <= 1 && j >= 0 && j <= 1) consider(i, j);
    }
  }
  if (!Number.isFinite(best))
    throw new Error("Capsule calculation exceeds numeric range");
  return {
    d: Math.sqrt(best),
    a: [p[0] + s * ux, p[1] + s * uy, p[2] + s * uz],
    b: [q[0] + t * vx, q[1] + t * vy, q[2] + t * vz],
  };
}

function separated(a, b, threshold) {
  if (threshold <= 0) return true;
  for (let k = 0; k < 3; k++) {
    if (
      Math.max(a.a[k], a.b[k]) + threshold < Math.min(b.a[k], b.b[k]) ||
      Math.max(b.a[k], b.b[k]) + threshold < Math.min(a.a[k], a.b[k])
    )
      return true;
  }
  return false;
}

function measurement(a, b, gap, c) {
  return { gap, pair: [a.link, b.link], points: [c.a, c.b] };
}

/** Signed capsule clearance. Witness points lie on the two center lines. */
export function nearest(model, q) {
  const data = unpack(model);
  checkQ(data, q);
  const { bodies } = forward(data, q);
  let result = { gap: Infinity, pair: null, points: null };
  for (const p of data.pairs) {
    const a = bodies[p.i],
      b = bodies[p.j];
    if (separated(a, b, result.gap + p.radius)) continue;
    const c = closest(a, b),
      gap = c.d - p.radius;
    if (gap < result.gap) result = measurement(a, b, gap, c);
  }
  return result;
}

// Length and curvature bounds in the frame of the last common link.
// The path parameter is normalized to [0,1] over one original segment.
function rates(data, p, q0, q1) {
  let speed = 0,
    curvature = 0;
  for (let side = 0; side < 2; side++) {
    let omega = 0;
    for (const j of p.branches[side]) {
      let length = j.offset,
        slide = 0;
      if (j.type === "prismatic") {
        length += Math.max(Math.abs(q0[j.index]), Math.abs(q1[j.index]));
        slide = Math.abs(q1[j.index] - q0[j.index]);
      }
      speed += omega * length + slide;
      curvature += omega * omega * length + 2 * omega * slide;
      if (j.type === "revolute" || j.type === "continuous")
        omega += Math.abs(q1[j.index] - q0[j.index]);
    }
    const reach = data.bodies[side ? p.j : p.i].reach;
    speed += omega * reach;
    curvature += omega * omega * reach;
  }
  return { speed, curvature };
}

// Project both capsules onto a fixed unit direction in the common frame.
// Even an imperfect closest-point direction still gives a lower bound.
function support(state, p, n) {
  const m = state.frames[p.common];
  const x = m[0] * n[0] + m[4] * n[1] + m[8] * n[2];
  const y = m[1] * n[0] + m[5] * n[1] + m[9] * n[2];
  const z = m[2] * n[0] + m[6] * n[1] + m[10] * n[2];
  const a = state.bodies[p.i],
    b = state.bodies[p.j];
  const initial =
    (a.a[0] - b.a[0]) * x + (a.a[1] - b.a[1]) * y + (a.a[2] - b.a[2]) * z;
  const alongA =
    (a.b[0] - a.a[0]) * x + (a.b[1] - a.a[1]) * y + (a.b[2] - a.a[2]) * z;
  const alongB =
    (b.b[0] - b.a[0]) * x + (b.b[1] - b.a[1]) * y + (b.b[2] - b.a[2]) * z;
  return initial + Math.min(0, alongA) - Math.max(0, alongB) - p.radius;
}

function feature(state, p, c) {
  const m = state.frames[p.common];
  const x = c.a[0] - c.b[0],
    y = c.a[1] - c.b[1],
    z = c.a[2] - c.b[2];
  const normal = [
    x * m[0] + y * m[1] + z * m[2],
    x * m[4] + y * m[5] + z * m[6],
    x * m[8] + y * m[9] + z * m[10],
  ];
  const length = Math.hypot(...normal);
  if (length === 0) return { normal: zero, lower: -p.radius };
  for (let i = 0; i < 3; i++) normal[i] /= length;
  return { normal, lower: support(state, p, normal) };
}

// Minimum of the endpoint chord minus (M/2) s (h - s), 0 <= s <= h.
function chord(a, b, mhh) {
  const delta = Math.abs(a - b);
  const low = Math.min(a, b);
  if (delta >= mhh / 2) return low;
  const u = 0.5 - delta / mhh;
  return low - 0.5 * mhh * u * u;
}

function lower(a, b, p, index, bounds, h, margin, pad) {
  const x = a.features[index],
    y = b.features[index];
  const first = (x.lower + y.lower - bounds.speed * h) / 2;
  if (first > margin + pad) return first - pad;
  const mhh = bounds.curvature * h * h;
  const left = chord(x.lower, support(b, p, x.normal), mhh);
  const right = chord(support(a, p, y.normal), y.lower, mhh);
  return Math.max(first, left, right) - pad;
}

function validate(data, frames) {
  requireValue(
    Array.isArray(frames) && frames.length >= 2,
    "Expected at least two path frames",
  );
  let scale = 1,
    angle = 1;
  for (const j of data.info) scale += j.offset;
  for (const b of data.bodies) scale += b.r + b.reach;
  let translation = 0;
  for (let i = 0; i < frames.length; i++) {
    const f = frames[i];
    number(f?.t, "frame time");
    if (i)
      requireValue(
        f.t > frames[i - 1].t && Number.isFinite(f.t - frames[i - 1].t),
        "Expected strictly increasing frame times",
      );
    checkQ(data, f.q);
    let r = 0;
    for (const j of data.active) {
      const magnitude = Math.abs(f.q[j.index]);
      if (j.type === "prismatic") r += magnitude;
      else angle = Math.max(angle, magnitude);
    }
    translation = Math.max(translation, r);
  }
  // Engineering allowance for FK, projection and interpolation roundoff.
  // This is not a directed-rounding interval arithmetic implementation.
  return number(
    64 *
      Number.EPSILON *
      (data.info.length + 2) *
      (scale + translation) *
      angle,
    "model scale",
  );
}

/** Bound continuous capsule clearance along every linearly interpolated segment. */
export function scan(model, frames, options = {}) {
  const data = unpack(model);
  requireValue(
    options && typeof options === "object" && !Array.isArray(options),
    "Invalid scan options",
  );
  const { margin = 0, maxDepth = 14, maxEvaluations = 20000 } = options;
  requireValue(
    Number.isFinite(margin) && margin >= 0,
    "Expected a nonnegative margin",
  );
  requireValue(
    Number.isSafeInteger(maxDepth) && maxDepth >= 0,
    "Invalid maxDepth",
  );
  requireValue(
    Number.isSafeInteger(maxEvaluations) && maxEvaluations >= 0,
    "Invalid maxEvaluations",
  );
  const pad = validate(data, frames);
  let evaluations = 0,
    witness = null,
    minimum = Infinity;
  const result = (status, lowerBound = data.floor) => ({
    status,
    evaluations,
    witness,
    lowerBound,
  });
  if (!data.pairs.length) return result("clear", Infinity);
  if (!maxEvaluations) return result("unknown");
  const indices = data.pairs.map((_, i) => i);

  function sample(frame, segment, subset) {
    evaluations++;
    const { frames: matrices, bodies } = forward(data, frame.q);
    const state = { frames: matrices, bodies, features: [] };
    for (const i of subset) {
      const p = data.pairs[i],
        a = bodies[p.i],
        b = bodies[p.j];
      const c = closest(a, b),
        gap = c.d - p.radius;
      if (gap <= margin) {
        if (!witness || gap < witness.gap) {
          witness = {
            segment,
            t: frame.t,
            q: frame.q.slice(),
            ...measurement(a, b, gap, c),
          };
        }
      } else {
        state.features[i] = feature(state, p, c);
      }
    }
    return state;
  }

  let left = sample(frames[0], 0, indices);
  if (witness) return result("hit");
  let unresolved = false;
  for (let segment = 0; segment < frames.length - 1; segment++) {
    if (evaluations >= maxEvaluations) return result("unknown");
    const start = frames[segment],
      end = frames[segment + 1];
    const right = sample(end, segment, indices);
    if (witness) return result("hit");
    const bounds = data.pairs.map((p) => rates(data, p, start.q, end.q));
    const laterKnots = frames.length - segment - 2;
    const stack = [
      { a: left, b: right, u: 0, v: 1, depth: 0, subset: indices },
    ];
    while (stack.length) {
      const { a, b, u, v, depth, subset } = stack.pop();
      const active = [];
      for (const i of subset) {
        const low = lower(
          a,
          b,
          data.pairs[i],
          i,
          bounds[i],
          v - u,
          margin,
          pad,
        );
        if (low > margin) minimum = Math.min(minimum, low);
        // Subdivision cannot improve a roundoff-limited static pair.
        else if (bounds[i].speed === 0) unresolved = true;
        else active.push(i);
      }
      if (!active.length) continue;
      const dt = end.t - start.t;
      const t = start.t + dt * ((u + v) / 2);
      // Keep the witness state consistent with the representable timestamp.
      // A large epoch can leave no representable time between two frames.
      const mid = (t - start.t) / dt;
      if (
        depth >= maxDepth ||
        evaluations + laterKnots >= maxEvaluations ||
        !(u < mid && mid < v)
      ) {
        unresolved = true;
        continue;
      }
      const q = start.q.map((x, j) => {
        const y = end.q[j];
        return Math.min(
          Math.max(x, y),
          Math.max(Math.min(x, y), x + (y - x) * mid),
        );
      });
      const middle = sample({ q, t }, segment, active);
      if (witness) return result("hit");
      stack.push({ a: middle, b, u: mid, v, depth: depth + 1, subset: active });
      stack.push({ a, b: middle, u, v: mid, depth: depth + 1, subset: active });
    }
    left = right;
  }
  return unresolved
    ? result("unknown")
    : result("clear", Math.max(data.floor, minimum));
}
