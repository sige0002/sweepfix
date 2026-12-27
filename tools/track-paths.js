// Export all verified paths for independent mesh evaluation.
import { readFileSync } from "node:fs";
import { compile } from "../src/sweep.js";
import { repair } from "../src/repair.js";
import { rules, wrists } from "../src/compare.js";
const read = (name) =>
  JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name + ".json", import.meta.url),
    ),
  );
const model = compile(read("model"));
for (const [group, rows] of Object.entries(read("challenges"))) {
  for (const [index, { q0, q1 }] of rows.entries()) {
    const input = [
      { t: 0, q: q0 },
      { t: 1.5, q: q1 },
    ];
    const { frames } = repair(model, input, { ...rules, track: wrists });
    console.log(JSON.stringify({ group, index, frames }));
  }
}
