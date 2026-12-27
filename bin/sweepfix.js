#!/usr/bin/env node
import { mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { parseArgs } from "node:util";
import { basename, join } from "node:path";
import {
  compile,
  readCSV,
  readURDF,
  csv,
  scan,
  repair,
  untangle,
  refine,
  retarget,
  makeRig,
  residuals,
} from "../src/index.js";

const help = `SweepFix · offline robot motion checks
sweepfix demo --out DIR
sweepfix scan|repair|untangle path.csv [--model robot.urdf|model.json] [--stl file.stl ...] [--out DIR]
sweepfix retarget directions.json --out DIR [--model model.json --rig rig.json]

Defaults: OpenArm 2.0, --margin-mm 5, --max-delta 0.5, enforce declared speed limits during edits.
Options: --ignore-speed, --lock JOINT (repeatable). Scan checks geometry only.
Use --check-adjacent with a URDF to check neighbors across movable joints.
Use --track LINK (repeatable) on repair or demo to reduce link-origin drift.
Return 0 for verified output, 3 for a hit, unresolved sweep or unsuccessful repair, 2 for errors.
Use a fresh output directory. All commands are offline. No hardware control.`;
function asset(name) {
  return JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name, import.meta.url),
      "utf8",
    ),
  );
}
function read(path) {
  return readFileSync(path, "utf8");
}
function main() {
  const { values: v, positionals: pos } = parseArgs({
    options: {
      "margin-mm": { type: "string", default: "5" },
      "max-delta": { type: "string", default: "0.5" },
      "check-adjacent": { type: "boolean" },
      "ignore-speed": { type: "boolean" },
      track: { type: "string", multiple: true, default: [] },
      lock: { type: "string", multiple: true, default: [] },
      out: { type: "string" },
      model: { type: "string" },
      rig: { type: "string" },
      stl: { type: "string", multiple: true, default: [] },
      help: { type: "boolean", short: "h" },
    },
    allowPositionals: true,
  });
  if (v.help) {
    console.log(help);
    return 0;
  }
  const [cmd, file] = pos;
  if (
    !["demo", "scan", "repair", "untangle", "retarget"].includes(cmd) ||
    pos.length !== (cmd === "demo" ? 1 : 2) ||
    (!v.out && cmd !== "scan")
  )
    throw new Error(help);
  const opts = {
    margin: Number(v["margin-mm"]) / 1000,
    maxDelta: Number(v["max-delta"]),
    locked: v.lock,
    respectVelocity: !v["ignore-speed"],
  };
  if (
    !v["margin-mm"].trim() ||
    !Number.isFinite(opts.margin) ||
    opts.margin < 0 ||
    !Number.isFinite(opts.maxDelta) ||
    opts.maxDelta <= 0
  )
    throw new Error("Invalid margin or max delta");
  if (
    (cmd === "demo" && v.model) ||
    (v.rig && cmd !== "retarget") ||
    ((v.stl.length || v["check-adjacent"]) && !v.model?.endsWith(".urdf"))
  )
    throw new Error("Option does not apply to this command");
  if (v.track.length) {
    if (cmd !== "repair" && cmd !== "demo")
      throw new Error("--track requires repair or demo");
    opts.track = v.track;
  }
  if (cmd === "scan" && (v.lock.length || v["ignore-speed"]))
    throw new Error("Scan checks geometry only");
  if (cmd === "retarget" && v.model && !v.rig)
    throw new Error("Provide a named arm rig for a custom model");
  let spec;
  if (v.model?.endsWith(".urdf")) {
    const stls = new Map();
    for (const path of v.stl) {
      if (stls.has(basename(path))) throw new Error("Duplicate STL filename");
      const bytes = readFileSync(path);
      stls.set(
        basename(path),
        bytes.buffer.slice(
          bytes.byteOffset,
          bytes.byteOffset + bytes.byteLength,
        ),
      );
    }
    spec = readURDF(read(v.model), stls, {
      checkAdjacent: v["check-adjacent"],
    }).spec;
  } else spec = v.model ? JSON.parse(read(v.model)) : asset("model.json");
  const model = compile(spec);
  const geometry = new Set(spec.bodies.map((b) => b.link));
  const missing = [
    ...new Set(spec.joints.flatMap((j) => [j.parent, j.child])),
  ].filter((k) => !geometry.has(k));
  if (missing.length)
    console.error(
      "Links without individual collision shapes:",
      missing.join(", "),
    );
  let frames, rig, observations;
  if (cmd === "demo") {
    const ex = asset("challenges.json").cross[0];
    frames = [
      { t: 0, q: ex.q0 },
      { t: 1.5, q: ex.q1 },
    ];
  } else if (cmd === "retarget") {
    observations = JSON.parse(read(file));
    rig = makeRig(model, v.rig ? JSON.parse(read(v.rig)) : undefined);
    frames = retarget(rig, observations);
  } else frames = readCSV(read(file), model.names);
  const before = scan(model, frames, opts);
  if (
    !model.names.length ||
    !spec.bodies.length ||
    (!Number.isFinite(before.lowerBound) && before.status === "clear")
  )
    throw new Error("No checked moving path");
  const report = {
    operation: cmd,
    model: spec.name,
    options: opts,
    missing,
    excludedPairs: spec.ignore ?? [],
    before,
  };
  let ok = before.status === "clear",
    result;
  if (cmd !== "scan") {
    result = (cmd === "untangle" || cmd === "retarget" ? untangle : repair)(
      model,
      frames,
      opts,
    );
    if (rig && result.frames) {
      result = refine(rig, observations, frames, result, opts);
      report.wristErrorMetres = residuals(rig, result.frames, observations).map(
        (pair) => pair.map((d) => d.wrist),
      );
    }
    report.result = result;
    ok = !!result.frames && scan(model, result.frames, opts).status === "clear";
    if (!ok && result.frames)
      throw new Error("Final verification disagreed with solver");
  }
  if (v.out) {
    const original = csv(frames, model.names),
      output = result?.frames && csv(result.frames, model.names);
    mkdirSync(v.out);
    const save = (name, text) =>
      writeFileSync(join(v.out, name), text, { flag: "wx" });
    save("audit.json", JSON.stringify(report, null, 2) + "\n");
    save("input.csv", original);
    if (output) save("result.csv", output);
  }
  console.log(
    JSON.stringify({
      input: before.status,
      excludedPairs: v.model?.endsWith(".urdf") ? spec.ignore : undefined,
      firstWitness: before.witness?.pair,
      output: result?.status,
      reason: result?.reason,
      checked: before.evaluations,
      verified: ok,
    }),
  );
  return ok ? 0 : 3;
}
try {
  process.exitCode = main();
} catch (e) {
  console.error(e.message);
  process.exitCode = 2;
}
