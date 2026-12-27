import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { compile, repair, scan, interpolate } from "../src/index.js";
import { compare, rules, wrists } from "../src/compare.js";

const read = (name) =>
  JSON.parse(
    readFileSync(
      new URL("../examples/openarm/" + name + ".json", import.meta.url),
    ),
  );
const model = compile(read("model")),
  cases = read("challenges"),
  portfolio = read("ompl");
const path = ({ q0, q1 }) => [
  { t: 0, q: q0 },
  { t: 1.5, q: q1 },
];

test("wrist tracking preserves inputs and improves the first inter-arm example", () => {
  const input = path(cases.cross[0]),
    original = structuredClone(input);
  const base = repair(model, input, rules);
  const result = repair(model, input, { ...rules, track: wrists });
  assert.equal(result.status, "repaired");
  assert.deepEqual(input, original);
  assert.deepEqual(result.frames[0], input[0]);
  assert.deepEqual(result.frames.at(-1), input.at(-1));
  const { rms } = compare(
    model,
    input,
    base.frames.slice(1, -1),
    result.frames,
  );
  assert.ok(rms[1] < rms[0]);
  assert.equal(result.after.status, "clear");
  assert.equal(result.inserted, 3);
  assert.deepEqual(
    repair(model, input, { ...rules, track: wrists }).frames,
    result.frames,
  );
});

test("locked joints, strong limits and unknown target links", () => {
  const input = path(cases.torso[0]);
  const locked = model.names.filter((n) => n.startsWith("openarm_right_"));
  const opts = { ...rules, locked, track: wrists };
  const result = repair(model, input, opts);
  assert.ok(result.frames);
  for (const { q, t } of result.frames) {
    const original = interpolate(input, t);
    for (let i = 0; i < q.length; i++)
      if (locked.includes(model.names[i])) assert.equal(q[i], original[i]);
  }
  assert.equal(repair(model, input, { ...opts, maxDelta: 0.001 }).frames, null);
  for (const track of [
    ["unknown"],
    [wrists[0], wrists[0]],
    "arm",
    new Array(2),
  ])
    assert.throws(
      () => repair(model, input, { ...rules, track }),
      /link names/,
    );
});

test("all archived RRTConnect paths pass the app checks", () => {
  for (const [group, rows] of Object.entries(cases)) {
    assert.equal(portfolio[group].length, rows.length);
    for (const [i, row] of rows.entries()) {
      const input = path(row),
        other = portfolio[group][i];
      const output = compare(model, input, other, [
        input[0],
        ...other,
        input[1],
      ]);
      assert.ok(output.rms[0] > 0);
      assert.equal(output.rms[0], output.rms[1]);
    }
  }
});

test("comparisons retain examples where OMPL wins and reject invalid sweeps", () => {
  const input = path(cases.torso[31]);
  const result = repair(model, input, { ...rules, track: wrists });
  assert.equal(scan(model, input, rules).status, "hit");
  const r = compare(model, input, portfolio.torso[31], result.frames);
  assert.ok(r.rms[0] < r.rms[1]);
  assert.throws(() => compare(model, input, [], result.frames), /verify/);
  assert.throws(
    () => compare(model, input, portfolio.torso[31], null),
    /verify/,
  );
});
