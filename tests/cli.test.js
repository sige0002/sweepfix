import assert from "node:assert/strict";
import test from "node:test";
import { mkdtempSync, rmSync, readFileSync, existsSync } from "node:fs";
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
