// Local inputs only. Mesh paths are identifiers in the selected file set.
import { XMLParser, XMLValidator } from "fast-xml-parser";
import { Vector3, Euler } from "three";
import { compile, nearest } from "./sweep.js";

const arr = (x) => (x == null ? [] : Array.isArray(x) ? x : [x]);
const zero = "0 0 0";
function number(value, positive = false) {
  if (
    typeof value !== "string" ||
    !/^[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?$/.test(value.trim()) ||
    !Number.isFinite(+value) ||
    (positive && +value <= 0)
  )
    throw new Error(
      "Missing or invalid number " + JSON.stringify(String(value).slice(0, 42)),
    );
  return Number(value);
}
function xyz(value) {
  if (typeof value !== "string") throw new Error("Missing 3-vector");
  const v = value
    .trim()
    .split(/\s+/)
    .map((x) => number(x));
  if (v.length !== 3) throw new Error("Expected a 3-vector");
  return v;
}
function identifier(name) {
  if (typeof name !== "string" || !/^[a-zA-Z0-9_/.:-]+$/.test(name))
    throw new Error("Use simple link and joint names.");
  return name;
}

function timeColumn(names) {
  if (!Array.isArray(names) || new Set(names).size !== names.length)
    throw new Error("Expected distinct joint names");
  for (const name of names) identifier(name);
  if (names.includes("t") && names.includes("time"))
    throw new Error("Reserve either t or time for the CSV timestamp");
  return names.includes("t") ? "time" : "t";
}

export function readCSV(text, names) {
  timeColumn(names);
  const rows = text
    .trim()
    .replace(/^\uFEFF/, "")
    .split(/\r?\n/)
    .map((r) =>
      r
        .trim()
        .split(",")
        .map((v) => v.trim()),
    );
  const keys = rows.shift();
  if (keys[0] !== "t" && keys[0] !== "time")
    throw new Error("CSV needs a header starting with t or time (seconds)");
  if (new Set(keys).size !== keys.length)
    throw new Error("CSV headers must be unique, including the time column");
  const order = names.map((k) => keys.indexOf(k, 1));
  if (keys.length !== names.length + 1 || order.includes(-1)) {
    const missing = names.filter((_, i) => order[i] < 0);
    const extra = keys.slice(1).filter((k) => !names.includes(k));
    throw new Error(
      [
        "Joint columns do not match the loaded robot.",
        missing.length ? "Missing " + missing.slice(0, 4).join(", ") + "." : "",
        extra.length
          ? "Unexpected " + extra.slice(0, 4).join(", ").slice(0, 120) + "."
          : "",
      ]
        .filter(Boolean)
        .join(" "),
    );
  }
  if (rows.length < 2) throw new Error("Supply two or more rows");
  let last = -Infinity;
  return rows.map((row, i) => {
    if (row.length !== keys.length)
      throw new Error("Wrong column count on line " + (i + 2));
    function cell(k) {
      try {
        return number(row[k]);
      } catch (err) {
        throw new Error(
          err.message + " on line " + (i + 2) + " in column " + keys[k],
        );
      }
    }
    const t = cell(0);
    if (t <= last || (i && !Number.isFinite(t - last)))
      throw new Error(
        "Timestamps must increase with finite intervals on line " + (i + 2),
      );
    last = t;
    return { t, q: order.map(cell) };
  });
}
export function csv(frames, names) {
  const rows = [[timeColumn(names), ...names].join(",")];
  if (!Array.isArray(frames) || frames.length < 2)
    throw new Error("Supply two or more rows");
  let last = -Infinity;
  for (const { t, q } of frames) {
    if (
      !Number.isFinite(t) ||
      t <= last ||
      (rows.length > 1 && !Number.isFinite(t - last))
    )
      throw new Error("Timestamps must increase with finite intervals");
    if (
      !Array.isArray(q) ||
      q.length !== names.length ||
      ![...q].every(Number.isFinite)
    )
      throw new Error("Expected one finite position per joint");
    rows.push([t, ...q].join(","));
    last = t;
  }
  return rows.join("\n") + "\n";
}
export function interpolate(frames, t) {
  if (t <= frames[0].t) return [...frames[0].q];
  if (t >= frames.at(-1).t) return [...frames.at(-1).q];
  let i = 0,
    j = frames.length - 1;
  while (j - i > 1) {
    const k = (i + j) >> 1;
    if (frames[k].t <= t) i = k;
    else j = k;
  }
  const a = frames[i],
    b = frames[j],
    u = (t - a.t) / (b.t - a.t);
  return a.q.map((v, k) => v + (b.q[k] - v) * u);
}

function box(size) {
  if (size.some((n) => n <= 0)) throw new Error("Non-positive box dimension");
  const k = size.indexOf(Math.max(...size)),
    a = [0, 0, 0],
    b = [...a];
  a[k] = -size[k] / 2;
  b[k] = size[k] / 2;
  return { a, b, r: Math.hypot(...size.filter((_, i) => k !== i)) / 2 };
}

// A display loader can silently drop damaged facets. Require a complete file
// before deriving a collision enclosure, including every solid in ASCII STL.
function asciiSTL(data, name) {
  if (new Uint8Array(data, 0, Math.min(data.byteLength, 84)).includes(0))
    throw new Error("Malformed STL " + name);
  let text;
  try {
    text = new TextDecoder("utf-8", { fatal: true }).decode(data);
  } catch {
    throw new Error("Malformed STL " + name);
  }
  if (!/^\s*solid\b/i.test(text) || text.includes("\0"))
    throw new Error("Malformed STL " + name);

  return (visit) => {
    const lines = text.matchAll(/[^\r\n]*(?:\r\n|\r|\n|$)/g);
    let line = 0;
    function next() {
      for (;;) {
        const { value, done } = lines.next();
        if (done) return "";
        line++;
        const s = value[0].trim();
        if (s) return s;
      }
    }
    function invalid() {
      throw new Error("Malformed ASCII STL " + name + " near line " + line);
    }
    function vector(raw) {
      try {
        return xyz(raw);
      } catch {
        invalid();
      }
    }
    for (let header = next(); header; header = next()) {
      const label = /^solid(?:\s+(.*))?$/i.exec(header);
      if (!label) invalid();
      let count = 0;
      for (;;) {
        const row = next();
        const end = /^endsolid(?:\s+(.*))?$/i.exec(row);
        if (end) {
          if (!count || (label[1] && end[1] && end[1] !== label[1])) invalid();
          break;
        }
        const normal = /^facet\s+normal\s+(.+)$/i.exec(row);
        if (!normal) invalid();
        vector(normal[1]);
        if (!/^outer\s+loop$/i.test(next())) invalid();
        for (let i = 0; i < 3; i++) {
          const vertex = /^vertex\s+(.+)$/i.exec(next());
          if (!vertex) invalid();
          visit(...vector(vertex[1]));
        }
        if (!/^endloop$/i.test(next()) || !/^endfacet$/i.test(next()))
          invalid();
        count++;
      }
    }
  };
}

function stl(data, name) {
  if (!(data instanceof ArrayBuffer) || !data.byteLength)
    throw new Error("Invalid STL " + name);
  const view = new DataView(data);
  const count = data.byteLength >= 84 ? view.getUint32(80, true) : 0;
  // A binary STL may also have a header beginning with 'solid'.
  if (84 + 50 * count !== data.byteLength) return asciiSTL(data, name);
  if (!count) throw new Error("Empty STL " + name);
  const value = (offset) => {
    const n = view.getFloat32(offset, true);
    if (!Number.isFinite(n)) throw new Error("Non-finite STL data in " + name);
    return n;
  };
  return (visit) => {
    for (let pos = 84; pos < data.byteLength; pos += 50) {
      for (let i = 0; i < 12; i += 4) value(pos + i);
      for (let i = pos + 12; i < pos + 48; i += 12)
        visit(value(i), value(i + 4), value(i + 8));
    }
  };
}

function mesh(shape, assets, paths) {
  const path = String(shape.filename).replaceAll("\\", "/");
  const name = path.split("/").pop();
  if (!/\.stl$/i.test(name) || !assets.has(name))
    throw new Error(
      "Select referenced collision STLs together with the URDF. Missing or unsupported mesh " +
        name,
    );
  if (paths.has(name) && paths.get(name) !== path)
    throw new Error(
      "Different mesh paths share the filename " +
        name +
        ". Give them unique filenames.",
    );
  paths.set(name, path);
  const vertices = stl(assets.get(name), name);
  const scale = xyz(shape.scale ?? "1 1 1");
  if (scale.includes(0)) throw new Error("Zero mesh scale for " + name);

  // Two passes avoid retaining a second mesh-sized array of coordinates.
  const lo = [Infinity, Infinity, Infinity],
    hi = [-Infinity, -Infinity, -Infinity];
  vertices((x, y, z) => {
    const point = [x, y, z];
    for (let k = 0; k < 3; k++) {
      const v = point[k] * scale[k];
      if (!Number.isFinite(v)) throw new Error("Invalid scaled mesh " + name);
      lo[k] = Math.min(lo[k], v);
      hi[k] = Math.max(hi[k], v);
    }
  });
  const mid = lo.map((x, k) => x / 2 + hi[k] / 2);
  const radii = [0, 0, 0];
  vertices((x, y, z) => {
    const dx = (x * scale[0] - mid[0]) ** 2,
      dy = (y * scale[1] - mid[1]) ** 2,
      dz = (z * scale[2] - mid[2]) ** 2;
    radii[0] = Math.max(radii[0], dy + dz);
    radii[1] = Math.max(radii[1], dx + dz);
    radii[2] = Math.max(radii[2], dx + dy);
  });
  const pad = 1e-6 * Math.max(1, ...hi.map(Math.abs), ...lo.map(Math.abs));
  let best = null;
  for (let k = 0; k < 3; k++) {
    const a = [...mid],
      b = [...mid];
    a[k] = lo[k];
    b[k] = hi[k];
    const r = Math.sqrt(radii[k]) + pad;
    const volume = r * r * (hi[k] - lo[k] + (4 * r) / 3);
    if (!Number.isFinite(volume))
      throw new Error("Mesh scale out of range for " + name);
    if (!best || volume < best.volume) best = { a, b, r, volume };
  }
  return best;
}

function fields(node, allowed, label) {
  if (!node || typeof node !== "object" || Array.isArray(node))
    throw new Error("Invalid " + label);
  for (const key of Object.keys(node))
    if (!allowed.includes(key))
      throw new Error("Unsupported " + label + " field " + key);
}

function origin(node) {
  if (node === undefined || node === "")
    return { xyz: xyz(zero), rpy: xyz(zero) };
  fields(node, ["xyz", "rpy"], "origin");
  return { xyz: xyz(node.xyz ?? zero), rpy: xyz(node.rpy ?? zero) };
}

function shape(c, assets, paths) {
  fields(c, ["name", "geometry", "origin"], "collision");
  const geo = c.geometry;
  if (!geo || Object.keys(geo).length !== 1)
    throw new Error("Each collision needs exactly one geometry");
  const type = Object.keys(geo)[0],
    item = geo[type];
  if (Array.isArray(item)) throw new Error("Repeated geometry in collision");
  if (type === "sphere") {
    fields(item, ["radius"], type);
    return { a: [0, 0, 0], b: [0, 0, 0], r: number(item.radius, true) };
  }
  if (type === "box") {
    fields(item, ["size"], type);
    return box(xyz(item.size));
  }
  if (type === "cylinder" || type === "capsule") {
    fields(item, ["length", "radius"], type);
    const half = number(item.length, true) / 2;
    return { a: [0, 0, -half], b: [0, 0, half], r: number(item.radius, true) };
  }
  if (type === "mesh") {
    fields(item, ["filename", "scale"], type);
    return mesh(item, assets, paths);
  }
  throw new Error("Unsupported collision geometry " + type);
}

function exclusions(spec, checkAdjacent) {
  const up = new Map(spec.joints.map((j) => [j.child, j]));
  function rigid(key) {
    const visited = new Set();
    while (up.get(key)?.type === "fixed") {
      if (visited.has(key)) throw new Error("Cycle in URDF");
      visited.add(key);
      key = up.get(key).parent;
    }
    return key;
  }
  const links = [...new Set(spec.bodies.map((b) => b.link))];
  const pairs = [];
  links.forEach((a, i) => {
    for (const b of links.slice(i + 1)) {
      const x = rigid(a),
        y = rigid(b);
      if (
        x === y ||
        (!checkAdjacent &&
          (rigid(up.get(x)?.parent) === y || rigid(up.get(y)?.parent) === x))
      )
        pairs.push([a, b]);
    }
  });
  return pairs;
}

export function readURDF(
  text,
  assets = new Map(),
  { checkAdjacent = false } = {},
) {
  if (typeof checkAdjacent !== "boolean")
    throw new TypeError("checkAdjacent must be boolean");
  if (
    text.length > 4e6 ||
    /<!\s*(?:DOCTYPE|ENTITY)|\bxacro:|\$\{|\$\(/i.test(text)
  )
    throw new Error("Supply a plain, expanded URDF without macros or entities");
  if (XMLValidator.validate(text) !== true)
    throw new Error("Malformed URDF XML");
  const doc = new XMLParser({
    ignoreAttributes: false,
    attributeNamePrefix: "",
    processEntities: false,
    parseTagValue: false,
  }).parse(text);
  if (!doc.robot || Array.isArray(doc.robot))
    throw new Error("Expected one robot in the URDF");
  const r = doc.robot,
    spec = {
      name: r.name ?? "Local model",
      joints: [],
      bodies: [],
      ignore: [],
    };
  const links = new Set(),
    paths = new Map(),
    empty = [];
  for (const l of arr(r.link)) {
    const link = identifier(l.name);
    if (links.has(link)) throw new Error("Duplicate link " + link);
    links.add(link);
    if (l.collision == null) empty.push(link);
    for (const c of arr(l.collision)) {
      const { a, b, r } = shape(c, assets, paths);
      if (Array.isArray(c.origin)) throw new Error("Repeated collision origin");
      const offset = origin(c.origin);
      const t = new Vector3(...offset.xyz),
        rot = new Euler(...offset.rpy, "ZYX");
      const apply = (v) => new Vector3(...v).applyEuler(rot).add(t).toArray();
      spec.bodies.push({ link, a: apply(a), b: apply(b), r });
    }
  }
  for (const j of arr(r.joint)) {
    // Misspelled axis or origin tags must not select the implicit defaults.
    fields(
      j,
      [
        "name",
        "type",
        "parent",
        "child",
        "origin",
        "axis",
        "limit",
        "mimic",
        "dynamics",
        "calibration",
        "safety_controller",
      ],
      "joint",
    );
    if (j.mimic !== undefined)
      throw new Error("Mimic joint " + j.name + " needs explicit modeling");
    if (
      ["origin", "axis", "parent", "child", "limit"].some((k) =>
        Array.isArray(j[k]),
      )
    )
      throw new Error("Repeated joint elements");
    fields(j.parent, ["link"], "parent");
    fields(j.child, ["link"], "child");
    if (j.axis !== undefined) fields(j.axis, ["xyz"], "axis");
    if (j.limit !== undefined) {
      fields(
        j.limit,
        [
          "lower",
          "upper",
          "effort",
          "velocity",
          "acceleration",
          "deceleration",
          "jerk",
        ],
        "limit",
      );
      if (
        ["fixed", "continuous"].includes(j.type) &&
        (j.limit.lower !== undefined || j.limit.upper !== undefined)
      )
        throw new Error(
          "Unexpected position limits for " + j.type + " joint " + j.name,
        );
    }
    const info = {
      name: identifier(j.name),
      type: j.type,
      parent: identifier(j.parent?.link),
      child: identifier(j.child?.link),
      ...origin(j.origin),
      axis: xyz(j.axis === undefined ? "1 0 0" : j.axis.xyz),
    };
    if (!links.has(info.parent) || !links.has(info.child))
      throw new Error("Undefined URDF link");
    if (["revolute", "prismatic"].includes(info.type)) {
      info.min = number(j.limit?.lower);
      info.max = number(j.limit?.upper);
    }
    if (j.type !== "fixed" && j.limit?.velocity != null)
      info.velocity = number(j.limit.velocity, true);
    spec.joints.push(info);
  }
  if (links.size !== spec.joints.length + 1)
    throw new Error("Expected a connected URDF tree");
  spec.ignore = exclusions(spec, checkAdjacent);
  const model = compile(spec);
  const middle = spec.joints
    .filter((j) => j.type !== "fixed")
    .map((j) => (j.min == null ? 0 : (j.min + j.max) / 2));
  if (nearest(model, middle).pair == null)
    throw new Error(
      checkAdjacent
        ? "No collision pairs remain after excluding rigid groups."
        : "No collision pairs remain after excluding rigid groups and direct neighbors. Try enabling adjacent checks.",
    );
  return { spec, empty };
}
