// Replay the six-search wrist selection and run the same tracking pass on
// both detours. Use the original verification rules for all three paths.
import { readFileSync } from "node:fs";
import { compile, pose } from "../src/sweep.js";
import { repair } from "../src/repair.js";
import { planning } from "../src/planning.js";
import { followSeed } from "../src/track.js";
import { wrists, rules, compare } from "../src/compare.js";
import { interpolate } from "../src/io.js";

const read = (name) =>
  JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name + ".json", import.meta.url),
    ),
  );
const model = compile(read("model"));
const saved = read("ompl");
const rows = [];

// Virtual point, 200 mm along each wrist's local +Z. No new geometry.
function offsetRms(source, path, times) {
  let squared = 0;
  for (const t of times) {
    const [ref, actual] = [source, path].map(
      (frames) => pose(model, interpolate(frames, t)).transforms,
    );
    for (const link of wrists) {
      const a = ref.get(link),
        b = actual.get(link);
      for (let k = 0; k < 3; k++) {
        const delta = b[12 + k] - a[12 + k] + 0.2 * (b[8 + k] - a[8 + k]);
        squared += delta * delta;
      }
    }
  }
  return 1000 * Math.sqrt(squared / (times.length * wrists.length));
}

for (const [group, cases] of Object.entries(read("challenges"))) {
  for (const [index, { q0, q1 }] of cases.entries()) {
    const a = { t: 0, q: q0 },
      b = { t: 1.5, q: q1 },
      source = [a, b];
    const edits = saved[group][index];
    const { frames } = repair(model, source, { ...rules, track: wrists });
    const original = compare(model, source, edits, frames);
    const { job } = planning(model, source, rules, 24000);
    const refined = compare(
      model,
      source,
      followSeed(job, a, b, edits, wrists),
      frames,
    );
    rows.push({
      wrist: [original.rms[1], original.rms[0], refined.rms[0]].map(
        (x) => 1000 * x,
      ),
      offset: [frames, original.other, refined.other].map((path) =>
        offsetRms(source, path, original.chart.ts),
      ),
    });
  }
}

for (const key of ["wrist", "offset"]) {
  const means = [0, 1, 2].map(
    (i) => rows.reduce((s, r) => s + r[key][i], 0) / rows.length,
  );
  const lower = [1, 2].map(
    (i) => rows.filter((r) => r[key][0] < r[key][i]).length,
  );
  console.log(key, {
    paths: rows.length,
    sweepFixMm: means[0],
    omplMm: means[1],
    omplRefinedMm: means[2],
    sweepFixLowerThanSaved: lower[0],
    sweepFixLowerThanRefined: lower[1],
  });
}
