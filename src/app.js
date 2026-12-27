import { compare, rules, wrists } from "./compare.js";
import portfolio from "../examples/openarm/ompl.json";
import { camera } from "./capture.js";
import { bodyDirections } from "./retarget.js";
import { compile, nearest, scan } from "./sweep.js";
import { repair } from "./repair.js";
import { untangle } from "./untangle.js";
import { readCSV, readURDF, csv, interpolate } from "./io.js";
import { scene } from "./scene.js";
import { retarget, makeRig, residuals, refine } from "./retarget.js";
import spec from "../examples/openarm/model.json";
import cases from "../examples/openarm/challenges.json";

const $ = (id) => document.getElementById(id);
const text = (id, t) => {
  $(id).textContent = t;
};
const human = (name) => name.replace(/^openarm_/, "").replace(/_/g, " ");
const display = (d) =>
  Number.isFinite(d) ? (d * 1000).toFixed(1) + " mm" : "—";
const clock = (t) => t.toFixed(3) + " s";
let view,
  active,
  running = false,
  tick = 0,
  stamp,
  number = 0,
  mode,
  charts,
  clipURL,
  loading = false,
  revision = 0;
const names = {
  cross: "Arm crossing",
  torso: "Arm vs torso",
  dense: "Collision inside a recording",
  clear: "Clear motion",
  video: "Your motion",
};
try {
  view = scene($("left"), $("right"));
} catch (err) {
  notify(
    "3D unavailable. Enable WebGL 2 to orbit the model. The timeline and collision engine still work.",
  );
}
function notify(msg = "") {
  $("notice").hidden = !msg;
  text("notice", msg);
}
function reportError(error) {
  notify(String(error.message || error));
}
function pause() {
  running = false;
  text("play", "▶");
  $("play").setAttribute("aria-label", "Play");
}
function choose(type, index = 0, versus = active?.match != null) {
  const group = type === "torso" ? cases.torso : cases.cross;
  const n = (index + group.length) % group.length;
  const { q0, q1 } = group[n];
  let frames = [
    { t: 0, q: q0 },
    { t: 1.5, q: q1 },
  ];
  if (type === "dense")
    frames = Array.from({ length: 200 }, (_, k) => {
      const t = (1.5 * k) / 199;
      return { t, q: interpolate(frames, t) };
    });
  if (type === "clear") frames[1].q = q0.map((x, j) => 0.96 * x + 0.04 * q1[j]);
  $("strategy").value = type === "dense" ? "untangle" : "repair";
  apply({
    type,
    model: compile(spec),
    frames,
    name: names[type],
    real: true,
    benchmark: !!versus && (type === "cross" || type === "torso"),
    serial: n,
    total: group.length,
  });
  number = n;
}
function options() {
  const margin = $("margin").valueAsNumber / 1000,
    maxDelta = $("delta").valueAsNumber;
  if (
    !Number.isFinite(margin) ||
    margin < 0 ||
    margin > 0.5 ||
    !Number.isFinite(maxDelta) ||
    maxDelta <= 0 ||
    maxDelta > 4
  )
    throw new Error("Give a valid margin and a positive max change");
  return { margin, maxDelta, respectVelocity: $("velocity").checked };
}
function apply(input) {
  if (input.real && input.model.spec.name !== spec.name)
    throw new Error("Mismatched built-in model");
  const { model, frames, type, real, serial, total, name } = input;
  if (
    frames.length > 2000 ||
    model.names.length > 64 ||
    model.spec.bodies.length > 180
  )
    throw new Error(
      "Preview supports up to 2,000 rows, 64 axes and 180 collision shapes. Split larger files first.",
    );
  if (!model.names.length) throw new Error("The model has no moving joints");
  const opts = input.benchmark ? { ...rules } : options();
  if (!nearest(model, frames[0].q).pair)
    throw new Error("The model has no enabled collision pairs");
  let strategy = input.benchmark ? "track" : $("strategy").value;
  if (!real && strategy === "track") strategy = "repair";
  if (strategy === "track") opts.track = wrists;
  const method = strategy === "track" ? "repair" : strategy;
  const proposal = (method === "repair" ? repair : untangle)(
    model,
    frames,
    opts,
  );
  const result =
    type === "video" && method === "untangle"
      ? refine(makeRig(model), input.tracking.rows, frames, proposal, opts)
      : proposal;

  const before = result.before ?? scan(model, frames, opts);
  const w = before.witness;
  const after = result.frames;
  if (after && scan(model, after, opts).status !== "clear")
    throw new Error("Final interval verification failed. No export.");
  const match = input.benchmark
    ? compare(model, frames, portfolio[type][serial], after)
    : null;
  pause();
  active = {
    match,
    ...input,
    opts,
    method,
    result,
    after,
    before,
    start: frames[0].t,
    end: frames.at(-1).t,
    dirty: false,
  };
  if (type !== "video") forgetClip();
  else if (input.url !== clipURL) {
    forgetClip();
    clipURL = input.url;
    input.video.id = "clip";
    $("clip").replaceWith(input.video);
  }
  notify(
    [
      view ? "" : "WebGL 2 unavailable. Only timeline controls are available.",
      input.empty?.length
        ? "Partial geometry. No collision shapes on " +
          input.empty.length +
          " links. See model details."
        : "",
    ]
      .filter(Boolean)
      .join(" "),
  );
  $("trackOption").disabled = !real;
  $("strategy").value = strategy;
  $("versus").hidden = type !== "torso" && type !== "cross";
  $("tune").hidden = !!match;
  $("protocol").hidden = !match;
  text("versus", match ? "Show original" : "Compare OMPL");
  text("leftTitle", match ? "OMPL RRTConnect" : "01   Original");
  text("measure", match ? "Wrist deviation" : "Capsule gap");
  text("key0", match ? "OMPL" : "Original");
  text("key1", match ? "SweepFix" : "Result");
  text("jump", match ? "Focus difference" : "Focus conflict");
  $("auditFile").disabled = false;
  $("demo").value = total ? type : "local";
  $("recording").hidden = type !== "video";
  text("name", name);
  text(
    "robot",
    model.spec.name +
      "  /  " +
      model.names.length +
      " axes  ·  " +
      frames.length +
      " knots",
  );
  for (const key of ["id", "previous", "next"]) $(key).hidden = !total;
  text("id", total ? serial + 1 + " / " + total : "");
  $("trails").disabled = !real;
  $("proxy").disabled = !real;
  text(
    "rightTitle",
    after
      ? result.status === "clear"
        ? "02   Unchanged"
        : "02   Repaired"
      : "02   No result",
  );
  $("right").style.opacity = after ? "1" : ".22";
  $("jump").disabled = !w;
  $("save").disabled = !after;
  $("save").textContent = after ? "Download CSV ↓" : "Export unavailable";
  $("outcome").closest("section").classList.toggle("bad", !after);
  const kept = method === "repair";
  const hits = frames.filter(
    (f) => nearest(model, f.q).gap <= opts.margin,
  ).length;
  const beforeMsg = w
    ? !hits
      ? "Between knots at " + clock(w.t)
      : hits + " of " + frames.length + " input poses violate the margin"
    : "";
  const fixMsg = kept
    ? "Added " +
      result.inserted +
      " knot" +
      (result.inserted === 1 ? "" : "s") +
      " · Original rows preserved"
    : "Adjusted poses · All timestamps preserved";
  text(
    "outcome",
    !after
      ? "No verified output"
      : result.status === "clear"
        ? "No edits required"
        : fixMsg,
  );
  const explanation = !after
    ? result.reason + (kept && hits ? " Try allowing pose edits." : "")
    : result.status === "clear"
      ? "Input path clears the selected capsule margin."
      : "Rechecked all " +
        (after.length - 1) +
        " result intervals at " +
        display(opts.margin) +
        " margin.";
  text("detail", [beforeMsg, explanation].filter(Boolean).join(" · "));
  const exclusions = model.spec.ignore ?? [];
  $("excluded").hidden = !exclusions.length;
  text("pairList", exclusions.map((pair) => pair.join(" ↔ ")).join(", "));
  text(
    "spec",
    (real
      ? "OpenArm v2.0 example. Fixed fingers, no cameras, scene or carried objects. "
      : "Local collision model. ") +
      model.spec.bodies.length +
      " capsules, " +
      exclusions.length +
      " excluded link pairs. " +
      (input.empty?.length
        ? "Links without collision geometry: " + input.empty.join(", ") + ". "
        : "") +
      "See model JSON for the exact list. " +
      (opts.respectVelocity
        ? "Declared joint speed caps enabled. "
        : "Speed caps disabled. "),
  );
  if (input.tracking) videoMetrics();
  $("poseFile").hidden = !input.tracking;
  if (match) {
    text("robot", "OpenArm 2.0  /  Planner comparison · 1.5 s");
    text("rightTitle", "SweepFix");
    text(
      "outcome",
      "Wrist RMS · OMPL " +
        display(match.rms[0]) +
        " · SweepFix " +
        display(match.rms[1]),
    );
    text(
      "detail",
      "Lower is closer to the original motion. Both wrists, 129 timestamps, same endpoints.",
    );
    text("save", "SweepFix CSV ↓");
  }
  view?.set(
    model,
    match?.other ?? frames,
    after,
    real,
    type,
    match ? frames : null,
  );
  charts = match?.chart ?? computePlot();
  seek(match?.focus.t ?? w?.t ?? active.start);
  if (total && /^https?:$/.test(location.protocol)) {
    try {
      const params = new URLSearchParams({ example: type, id: String(serial) });
      if (match) params.set("compare", "ompl");
      history.replaceState(null, "", "?" + params);
    } catch {
      /* The embedded demo may have an opaque origin. */
    }
  }
}
function forgetClip() {
  if (clipURL) {
    $("clip").pause();
    $("clip").removeAttribute("src");
    $("clip").load();
    URL.revokeObjectURL(clipURL);
    clipURL = null;
  }
}
function videoMetrics() {
  const { model, frames, after, tracking } = active;
  const describe = (f) => {
    const dist = residuals(makeRig(model), f, tracking.rows)
      .flat()
      .map((x) => x.wrist)
      .sort((a, b) => a - b);
    return display(dist[Math.floor(0.5 * dist.length)]);
  };
  text(
    "trackStats",
    tracking.rows.length +
      " / " +
      tracking.total +
      " samples used at 10 Hz · median wrist error against estimated targets " +
      describe(frames) +
      (after && after.length === frames.length ? " → " + describe(after) : "") +
      ".",
  );
}
function showPose(t) {
  const { tracking, start } = active;
  const video = $("clip");
  const i = Math.max(
    0,
    Math.min(tracking.rows.length - 1, Math.round((t - start) * 10)),
  );
  if (Math.abs(video.currentTime - tracking.rows[i].t) > 0.015)
    video.currentTime = tracking.rows[i].t;
  const canvas = $("bones"),
    c = canvas.getContext("2d");
  canvas.width = video.videoWidth;
  canvas.height = video.videoHeight;
  const points = tracking.rows[i].xy.map(([x, y]) => [
    x * canvas.width,
    y * canvas.height,
  ]);
  c.lineWidth = canvas.width / 120;
  c.lineCap = "round";
  for (const path of [
    [0, 1],
    [0, 2, 4],
    [1, 3, 5],
  ]) {
    c.strokeStyle = path[0] ? "#f99373" : "#46efc3";
    c.beginPath();
    path.forEach((i) => c.lineTo(...points[i]));
    c.stroke();
  }
}
function seek(t) {
  if (!active) return;
  const { model, frames, after, start, end, opts, tracking } = active;
  tick = Math.max(start, Math.min(end, t));
  const q = interpolate(active.match?.other ?? frames, tick),
    u = interpolate(after ?? frames, tick);
  const a = nearest(model, q),
    b = after ? nearest(model, u) : null;
  const pair = a.gap <= opts.margin ? a.pair : null;
  view?.draw(q, u, opts.margin, $("proxy").checked, $("trails").checked, pair);
  [a, b].forEach((d, i) => {
    text("gap" + i, d ? (active.match ? "Gap " : "") + display(d.gap) : "—");
    $("gap" + i).classList.toggle("hit", !!d && d.gap <= opts.margin);
    const link = $("pair" + i);
    const label = active.match
      ? "Wrist RMS " + display(active.match.rms[i])
      : d?.gap <= opts.margin
        ? d.pair.map(human).join(" × ")
        : i && d && pair
          ? "Input pair highlighted"
          : "";
    link.replaceChildren();
    if (label) {
      const span = document.createElement("span");
      span.textContent = label;
      link.append(span);
    }
  });
  $("scrub").value = Math.round((10000 * (tick - start)) / (end - start));
  text("clock", clock(tick) + " / " + clock(end));
  if (tracking) showPose(tick);
  drawPlot();
}
function computePlot() {
  const { model, frames, after, start, end, opts } = active;
  const ts = Array.from(
    { length: 201 },
    (_, i) => start + ((end - start) * i) / 200,
  );
  if (active.before.witness) ts.push(active.before.witness.t);
  ts.sort((a, b) => a - b);
  const sets = [frames, ...(after ? [after] : [])].map((seq) =>
    ts.map((t) => nearest(model, interpolate(seq, t)).gap),
  );
  const lo = Math.min(0, ...sets.flat()),
    hi = Math.max(...sets.flat(), opts.margin, 0.001);
  const pad = (hi - lo) * 0.13;
  return { sets, ts, lo: lo - pad, hi: hi + pad };
}
function drawPlot() {
  if (!charts) return;
  const { sets, ts, lo, hi } = charts;
  const { start, end, opts, frames, after } = active;
  const canvas = $("chart"),
    c = canvas.getContext("2d"),
    w = canvas.clientWidth,
    h = canvas.clientHeight;
  if (!w || !h) return;
  const size = Math.min(2, devicePixelRatio);
  canvas.width = w * size;
  canvas.height = h * size;
  c.scale(size, size);
  const x = (t) => ((t - start) / (end - start)) * w,
    y = (g) => ((hi - g) / (hi - lo)) * h;
  if (!active.match) {
    c.fillStyle = "#ce624413";
    c.fillRect(0, y(opts.margin), w, h);
    c.lineWidth = 1;
    c.strokeStyle = "#496075";
    c.setLineDash([4, 5]);
    c.beginPath();
    c.moveTo(0, y(opts.margin));
    c.lineTo(w, y(opts.margin));
    c.stroke();
    c.setLineDash([]);
  }
  sets.forEach((ys, k) => {
    c.lineWidth = 2.5;
    c.strokeStyle = c.fillStyle = k ? "#56e9b3" : "#fa8769";
    c.beginPath();
    ts.forEach((t, i) => c.lineTo(x(t), y(ys[i])));
    c.stroke();
    const seq = k ? after : frames;
    if (!active.match && seq.length < 25)
      for (const { t, q } of seq) {
        c.beginPath();
        c.arc(x(t), y(nearest(active.model, q).gap), 4, 0, Math.PI * 2);
        c.fill();
      }
  });
  c.fillStyle = "#e8f8ff";
  c.fillRect(x(tick) - 0.8, 0, 1.6, h);
}
function animate(now) {
  if (!running) return;
  const dt = Math.min((now - stamp) / 1000, 0.1);
  stamp = now;
  const t = tick + Number($("rate").value) * dt;
  seek(t >= active.end ? active.start : t);
  requestAnimationFrame(animate);
}
$("play").onclick = () => {
  if (running) {
    pause();
    return;
  }
  running = true;
  stamp = performance.now();
  text("play", "Ⅱ");
  $("play").setAttribute("aria-label", "Pause");
  requestAnimationFrame(animate);
};
$("jump").onclick = () => {
  pause();
  const focus = active.match?.focus ?? active.before.witness;
  seek(focus.t);
  view?.focus(focus.points);
};
$("scrub").oninput = () => {
  pause();
  seek(
    active.start +
      (Number($("scrub").value) * (active.end - active.start)) / 10000,
  );
};
$("reset").onclick = () => view?.reset();
for (const key of ["trails", "proxy"]) $(key).onchange = () => seek(tick);
new ResizeObserver(drawPlot).observe($("chart"));
function attempt(fn) {
  try {
    fn();
  } catch (err) {
    reportError(err);
  }
}
$("versus").onclick = () =>
  attempt(() => choose(active.type, number, !active.match));
$("demo").onchange = () => attempt(() => choose($("demo").value));
for (const [key, i] of [
  ["next", 1],
  ["previous", -1],
])
  $(key).onclick = () => attempt(() => choose(active.type, number + i));
$("run").onclick = () => attempt(() => apply(active));
for (const id of ["margin", "delta", "strategy", "velocity"])
  $(id).oninput = () => {
    active.dirty = true;
    $("auditFile").disabled = true;
    $("save").disabled = true;
    notify("Settings changed. Recompute before exporting the result.");
  };
$("poseFile").onclick = () =>
  download(
    "directions.json",
    JSON.stringify(
      active.tracking.rows.map(({ t, left, right }) => ({ t, left, right })),
      null,
      2,
    ),
  );
function download(name, data) {
  const link = document.createElement("a");
  link.href = URL.createObjectURL(
    new Blob([data], { type: "application/octet-stream" }),
  );
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}
$("save").onclick = () => {
  if (active.after && !active.dirty)
    download("sweepfix.csv", csv(active.after, active.model.names));
};
$("originalFile").onclick = () =>
  download("original.csv", csv(active.frames, active.model.names));
$("modelFile").onclick = () =>
  download("robot.json", JSON.stringify(active.model.spec, null, 2));
$("auditFile").onclick = () =>
  download(
    "audit.json",
    JSON.stringify(
      {
        method: active.method,
        comparison: active.match
          ? { ompl: active.match.other, wristRmsMetres: active.match.rms }
          : undefined,
        options: active.opts,
        excludedPairs: active.model.spec.ignore ?? [],
        before: active.before,
        result: active.result,
      },
      null,
      2,
    ),
  );
function ask(kind) {
  pause();
  mode = kind;
  const video = kind === "video";
  $("adjacentOption").hidden = video;
  $("checkAdjacent").checked = false;
  $("capture").hidden = !video || location.protocol === "file:";
  $("startCam").disabled = loading;
  text("prompt", video ? "Try your own motion" : "Inspect a joint path");
  text(
    "instructions",
    video
      ? "Pick a short clip of one person facing the camera. Keep both arms, wrists and hips in view. Use MP4 or WebM up to 45 seconds."
      : "Select a CSV and, optionally, a plain URDF with its collision STL files or a model JSON. Use the exact moving joint names as headers after t. Units are seconds, radians and metres.",
  );
  text(
    "limits",
    video
      ? "Pose extraction runs in this browser. The model is downloaded from Google unless packaged locally. Video stays on this device. Only shoulder, elbow and wrist movement is used."
      : "CSV alone uses the current model. URDF imports skip rigid groups and, by default, adjacent links. Checking neighbors may flag intentional joint overlaps.",
  );
  const input = $("files");
  input.value = "";
  input.multiple = !video;
  input.accept = video ? "video/*" : ".csv,.urdf,.json,.stl";
  text("load", video ? "Track on OpenArm" : "Scan path");
  text("feedback", "");
  $("dialog").showModal();
}
$("input").onclick = () => ask("path");
$("movie").onclick = () => ask("video");
$("dialog").onclose = () => {
  revision++;
};
async function loadPath(list) {
  const files = (ext) => list.filter((f) => f.name.toLowerCase().endsWith(ext));
  const paths = files(".csv"),
    models = files(".json").concat(files(".urdf"));
  const stls = files(".stl");
  if (
    list.length !== paths.length + models.length + stls.length ||
    (stls.length && !files(".urdf").length)
  )
    throw new Error(
      "Use one CSV and optionally a model JSON or expanded .urdf with its referenced .stl files.",
    );
  if (paths.length !== 1 || models.length > 1)
    throw new Error("Choose one CSV and at most one model.");
  const checkAdjacent = $("checkAdjacent").checked;
  if (checkAdjacent && !files(".urdf").length)
    throw new Error("Select a URDF to enable adjacent link checks.");
  let model = active.model,
    real = active.real,
    empty = active.empty;
  if (models.length) {
    const raw = await models[0].text();
    real = false;
    empty = [];
    if (files(".json").length) {
      model = compile(JSON.parse(raw));
      const covered = new Set(model.spec.bodies.map((b) => b.link));
      empty = [
        ...new Set(model.spec.joints.flatMap((j) => [j.parent, j.child])),
      ].filter((link) => !covered.has(link));
    } else {
      const assets = new Map();
      for (const f of files(".stl")) {
        if (assets.has(f.name)) throw new Error("Duplicate mesh filename");
        assets.set(f.name, await f.arrayBuffer());
      }
      const result = readURDF(raw, assets, { checkAdjacent });
      model = compile(result.spec);
      empty = result.empty;
    }
  }
  const frames = readCSV(await paths[0].text(), model.names);
  return { type: "local", model, real, empty, frames, name: paths[0].name };
}
async function loadClip(file, rev) {
  if (location.protocol === "file:")
    throw new Error(
      "Video needs localhost or HTTPS. See the online app or run the local server described in the README.",
    );
  const { openVideo, extract, longestRun } = await import("./vision.js");
  const video = document.createElement("video");
  const url = URL.createObjectURL(file);
  try {
    await openVideo(video, url);
    text("feedback", "Loading pose model…");
    const data = await extract(video, {
      bodyDirections,
      cancelled: () => rev !== revision,
      onProgress: (i, n) => text("feedback", "Processing " + i + " / " + n),
    });
    const rows = longestRun(data);
    const model = compile(spec),
      frames = retarget(makeRig(model), rows);
    return {
      type: "video",
      name: names.video,
      model,
      frames,
      real: true,
      tracking: { rows, total: data.total },
      video,
      url,
    };
  } catch (err) {
    URL.revokeObjectURL(url);
    throw err;
  }
}
const stopCam = camera({
  preview: $("preview"),
  start: $("startCam"),
  finish: $("stopCam"),
  cancel: $("dialog"),
  status: (msg) => text("feedback", msg),
  ready: (file) => runInput([file]),
});
$("load").onclick = () => {
  if (loading) return;
  stopCam();
  runInput([...$("files").files]);
};
async function runInput(list) {
  if (loading) return;
  if (!list.length) {
    text("feedback", "Select a file first.");
    return;
  }
  if (list.reduce((a, f) => a + f.size, 0) > 250 * 1024 * 1024) {
    text("feedback", "Please select less than 250 MiB.");
    return;
  }
  const rev = ++revision;
  $("startCam").disabled = $("load").disabled = loading = true;
  let item;
  try {
    text("feedback", "Reading input…");
    item =
      mode === "video" ? await loadClip(list[0], rev) : await loadPath(list);
    if (rev !== revision) {
      if (item.url) URL.revokeObjectURL(item.url);
      return;
    }
    if (item.video) {
      $("strategy").value = "untangle";
    }
    apply(item);
    $("dialog").close();
  } catch (err) {
    if (item?.url && clipURL !== item.url) URL.revokeObjectURL(item.url);
    if (rev === revision) text("feedback", err.message || String(err));
  } finally {
    $("startCam").disabled = $("load").disabled = loading = false;
  }
}
const initial = new URLSearchParams(location.search);
const selected = initial.get("example");
choose(
  ["cross", "torso", "dense", "clear"].includes(selected) ? selected : "torso",
  Math.max(0, Math.min(180, parseInt(initial.get("id"), 10) || 0)),
  initial.get("compare") === "ompl",
);
