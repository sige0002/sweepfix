import assert from "node:assert/strict";
import test from "node:test";
import {
  mkdtempSync,
  writeFileSync,
  rmSync,
  readFileSync,
  existsSync,
} from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { spawnSync } from "node:child_process";
import { fileURLToPath } from "node:url";

test("command checks separate verified results from rejected paths", (t) => {
  const dir = mkdtempSync(join(tmpdir(), "sweepfix-"));
  t.after(() => rmSync(dir, { recursive: true, force: true }));
  const cli = fileURLToPath(new URL("../bin/sweepfix.js", import.meta.url));
  const run = (...args) =>
    spawnSync(process.execPath, [cli, ...args], { cwd: dir, encoding: "utf8" });
  assert.equal(run("demo", "--out", "demo").status, 0);
  const output = readFileSync(join(dir, "demo/result.csv"));
  assert.equal(run("scan", "demo/input.csv").status, 3);
  assert.equal(run("scan", "demo/result.csv").status, 0);
  assert.equal(
    run("repair", "demo/input.csv", "--max-delta", ".0001", "--out", "failed")
      .status,
    3,
  );
  assert(!existsSync(join(dir, "failed/result.csv")));
  assert.equal(run("demo", "--out", "demo").status, 2);
  assert.equal(
    run("demo", "--track", "openarm_left_ee_base_link", "--out", "tracked")
      .status,
    0,
  );
  assert.equal(run("scan", "tracked/result.csv").status, 0);
  assert.equal(run("scan", "tracked/result.csv", "--track", "bad").status, 2);
  assert.equal(run("demo", "--track", "bad", "--out", "bogus").status, 2);
  assert(!existsSync(join(dir, "bogus")));
  assert.deepEqual(readFileSync(join(dir, "demo/result.csv")), output);
  assert.equal(
    run("repair", "demo/input.csv", "--lock", "typo", "--out", "bogus").status,
    2,
  );
});

test("adjacent checks expose a sliding link crossing its parent", (t) => {
  const dir = mkdtempSync(join(tmpdir(), "sweepfix-"));
  t.after(() => rmSync(dir, { recursive: true, force: true }));
  const cli = fileURLToPath(new URL("../bin/sweepfix.js", import.meta.url));
  const run = (...args) =>
    spawnSync(process.execPath, [cli, "scan", "path.csv", ...args], {
      cwd: dir,
      encoding: "utf8",
    });
  const links = ["base", "slider", "other"].map(
    (name) =>
      `<link name="${name}"><collision><geometry><sphere radius="0.04"/></geometry></collision></link>`,
  );
  const joints = ["slider", "other"].map(
    (name, i) => `<joint name="${name}_j" type="prismatic">
  <origin xyz="0 ${i} 0"/><axis xyz="1 0 0"/><parent link="base"/><child link="${name}"/>
  <limit lower="-1" upper="1" velocity="2" effort="1"/></joint>`,
  );
  writeFileSync(
    join(dir, "robot.urdf"),
    `<robot name="test">${links.join("")}${joints.join("")}</robot>`,
  );
  writeFileSync(join(dir, "path.csv"), "t,slider_j,other_j\n0,-1,0\n2,1,0\n");
  const model = ["--model", "robot.urdf"];
  const normal = run(...model);
  assert.equal(normal.status, 0);
  assert.deepEqual(JSON.parse(normal.stdout).excludedPairs, [
    ["base", "slider"],
    ["base", "other"],
  ]);
  const checked = run(...model, "--check-adjacent", "--out", "checked");
  assert.equal(checked.status, 3);
  const audit = JSON.parse(readFileSync(join(dir, "checked/audit.json")));
  assert.deepEqual(audit.excludedPairs, []);
  assert.deepEqual(audit.before.witness.pair, ["base", "slider"]);
  assert.equal(audit.before.witness.t, 1);
  assert.equal(audit.before.witness.gap, -0.08);
  assert.match(run("--check-adjacent").stderr, /does not apply/);
});
