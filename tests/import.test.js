import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { readCSV, readURDF, csv, interpolate } from "../src/io.js";
import { compile, nearest, scan } from "../src/sweep.js";

const close = (value, expected) =>
  assert.ok(Math.abs(value - expected) < 1e-10, `${value} vs ${expected}`);
const ball = '<sphere radius="0.025"/>';
const mesh = (path = "tip.stl", scale = "1 1 1") =>
  `<mesh filename="${path}" scale="${scale}"/>`;

function robot(a = ball, b = ball) {
  return `<robot name="test">
  <link name="root"><visual><geometry><mesh filename="unused.dae"/></geometry></visual></link>
  <link name="left"><collision><geometry>${a}</geometry></collision></link>
  <link name="right"><collision><origin xyz="1 0 0"/><geometry>${b}</geometry></collision></link>
  <joint name="rotate" type="continuous">
    <parent link="root"/><child link="left"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="move" type="prismatic">
    <parent link="root"/><child link="right"/>
    <limit lower="-.5" upper=".5" velocity="1e-1" effort="4"/>
  </joint>
</robot>`;
}

test("documented two-file example preserves names and reveals the midpoint overlap", () => {
  const doc = readFileSync(
    new URL("../docs/import.md", import.meta.url),
    "utf8",
  );
  const block = (tag) => doc.split("```" + tag + "\n")[1].split("```")[0];
  const { spec, empty } = readURDF(block("xml"));
  const model = compile(spec);
  const frames = readCSV(block("csv"), model.names);
  assert.deepEqual(model.names, ["turn", "slide"]);
  assert.deepEqual(empty, []);
  assert.deepEqual(frames[1].q, [Math.PI, 0]);
  for (const { q } of frames) assert.ok(nearest(model, q).gap > 1);
  close(nearest(model, interpolate(frames, 2)).gap, -0.05);
  const result = scan(model, frames);
  assert.deepEqual(result.witness.pair, ["tip", "target"]);
  close(result.witness.t, 2);
  assert.deepEqual(readCSV(csv(frames, model.names), model.names), frames);
});

test("CSV handles BOM, CRLF, decimal exponents, nonuniform times and reordered columns", () => {
  const frames = readCSV(
    "\uFEFFtime, gripper, arm/turn\r\n-.25, 1e-2, -3\r\n.5, 0, +3\r\n3, .1, 4\r\n",
    ["arm/turn", "gripper"],
  );
  assert.deepEqual(frames[0], { t: -0.25, q: [-3, 0.01] });
  assert.deepEqual(interpolate(frames, 0.125), [0, 0.005]);
  assert.deepEqual(interpolate(frames, 1.75), [3.5, 0.05]);
  const before = interpolate(frames, -2);
  before[0] = 123;
  assert.equal(frames[0].q[0], -3);
  assert.deepEqual(interpolate(frames, 20), [4, 0.1]);
});

test("a moving joint named t or time can be downloaded and reloaded", () => {
  for (const name of ["t", "time"]) {
    const text = name === "t" ? "time,t" : "t,time";
    const frames = readCSV(text + "\n0,1\n1,2", [name]);
    const saved = csv(frames, [name]);
    assert.equal(saved.split("\n")[0], text);
    assert.deepEqual(readCSV(saved, [name]), frames);
  }
  assert.throws(
    () => readCSV("t,t,time\n0,0,0\n1,0,0", ["t", "time"]),
    /Reserve/,
  );
  assert.throws(
    () => readCSV("t,right hand\n0,0\n1,1", ["right hand"]),
    /names/,
  );
});

test("CSV rejects missing, duplicate and invalid fields before interpolation", () => {
  for (const text of [
    "0,1,2\n1,2,3",
    "t,x,x\n0,1,2\n1,2,3",
    "t,x,z\n0,1,2\n1,2,3",
    "t,x,y\n0,1,2",
    "t,x,y\n0,1,2\n0,2,3",
    "t,x,y\n0,1,2\n-1,2,3",
    "t,x,y\n0,1,2\n1,2,",
    "t,x,y\n0,1,2\n1,2",
    "t,x,y\n0,1,2\n1,0xff,0",
    "t,x,y\n0,1,2\n1,1e999,0",
    "t,x,y\n0,1,2\n1,12deg,0",
    "t,x,y\n0,1,2\n1,NaN,0",
    "t,x,y\n-1e308,1,2\n1e308,2,3",
  ])
    assert.throws(() => readCSV(text, ["x", "y"]), Error, text);
  const first = { t: 0, q: [0] };
  for (const last of [
    { t: 0, q: [1] },
    { t: 1, q: [] },
    { t: 1, q: [Infinity] },
  ])
    assert.throws(() => csv([first, last], ["x"]));
});

test("CSV diagnostics identify mismatched joints and the invalid input cell", () => {
  assert.throws(
    () => readCSV("t,wrist,jaw\n0,0,0\n1,1,1", ["wrist", "grip"]),
    /Missing grip.*Unexpected jaw/,
  );
  assert.throws(
    () => readCSV("t,jaw,wrist\n0,0,0\n1,,1", ["wrist", "jaw"]),
    /line 3 in column jaw/,
  );
});

test("visual-only links are listed, joint defaults and declared limits survive import", () => {
  const { spec, empty } = readURDF(robot());
  assert.deepEqual(empty, ["root"]);
  assert.deepEqual(spec.joints[0].axis, [0, 0, 1]);
  assert.deepEqual(spec.joints[1].axis, [1, 0, 0]);
  assert.equal(spec.joints[1].velocity, 0.1);
  assert.equal(spec.joints[1].min, -0.5);
  assert.equal(spec.joints[1].max, 0.5);
  assert.throws(
    () => nearest(compile(spec), [0, 0.501]),
    /outside joint limits/,
  );
});

test("fixed groups and immediate neighbors are excluded while sibling links still collide", () => {
  const collision = `<collision><geometry>${ball}</geometry></collision>`;
  const xml = robot()
    .replace(
      '<link name="root">',
      `<link name="mount">${collision}</link>
    <joint name="bracket" type="fixed"><parent link="root"/><child link="mount"/></joint>
    <link name="root">${collision}`,
    )
    .replace(
      '<parent link="root"/><child link="left"/>',
      '<parent link="mount"/><child link="left"/>',
    );
  const { spec } = readURDF(xml);
  assert.equal(spec.ignore.length, 5);
  const adjacent = readURDF(xml, undefined, { checkAdjacent: true });
  assert.deepEqual(adjacent.spec.ignore, [["mount", "root"]]);
  assert.throws(
    () => readURDF(xml, undefined, { checkAdjacent: "false" }),
    /boolean/,
  );
  assert.deepEqual(nearest(compile(spec), [0, 0]).pair, ["left", "right"]);
  const onlyOne = robot()
    .replace("<collision>", "<visual>")
    .replace("</collision>", "</visual>");
  assert.throws(() => readURDF(onlyOne), /No collision pairs/);
});

test("box, cylinder and capsule enclosures respect the local collision transform", () => {
  const xml = robot(
    '<box size="2 .6 .8"/>',
    '<cylinder radius=".2" length=".8"/>',
  )
    .replace(
      "<collision>",
      `<collision><origin xyz="3 4 5" rpy="0 0 ${Math.PI / 2}"/>`,
    )
    .replace(
      "</collision>",
      '</collision><collision><geometry><capsule length="1" radius=".1"/></geometry></collision>',
    );
  const { spec } = readURDF(xml);
  const [box, capsule, cylinder] = spec.bodies;
  close(box.r, 0.5);
  [3, 3, 5].forEach((x, k) => close(box.a[k], x));
  [3, 5, 5].forEach((x, k) => close(box.b[k], x));
  assert.deepEqual(capsule.a, [0, 0, -0.5]);
  assert.deepEqual(cylinder.b, [1, 0, 0.4]);
});

test("a malformed explicit axis cannot silently change the collision result", () => {
  const xml = robot()
    .replace('xyz="1 0 0"', 'xyz="0 1 0"')
    .replace("<collision>", '<collision><origin xyz="1 0 0"/>');
  close(nearest(compile(readURDF(xml).spec), [Math.PI / 2, 0]).gap, -0.05);
  for (const replacement of [
    '<axis x="0" y="0" z="1"/>',
    '<axes xyz="0 0 1"/>',
    "<axis/>",
    '<axis xyz="0 0 0"/>',
  ])
    assert.throws(() =>
      readURDF(xml.replace('<axis xyz="0 0 1"/>', replacement)),
    );
});

test("malformed transformations, macros, geometry and tree errors stop URDF import", () => {
  for (const xml of [
    robot().replace('xyz="1 0 0"', 'xy="1 0 0"'),
    robot().replace('xyz="1 0 0"', 'quat_xyzw="0 0 1 0"'),
    robot().replace("<collision>", "<collision><origin/><origin/>"),
    robot().replace("<axis ", '<axis xyz="1 0 0"/><axis '),
    robot().replace("<axis ", '<mimic joint="move"/><axis '),
    robot().replace('velocity="1e-1"', 'velocity="0"'),
    robot().replace('velocity="1e-1"', 'max_velocity="1"'),
    robot().replace('lower="-.5"', 'lower="1"'),
    robot().replace('link="left"', 'link="missing"'),
    robot().replace('name="right"', 'name="left"'),
    robot().replace('type="prismatic"', 'type="floating"'),
    robot().replace('name="test"', 'name="${macro}"'),
    robot().replace("</robot>", ""),
    "<!DOCTYPE robot>" + robot(),
    robot('<sphere radius="0"/>'),
    robot('<sphere radius="1cm"/>'),
    robot('<ellipsoid size="1 2 3"/>'),
    robot('<box size="1 2 -3"/>'),
    robot(ball + ball),
  ])
    assert.throws(() => readURDF(xml), Error, xml);
});

const facet = (x) => `facet normal 1 0 0
 outer loop
  vertex ${x} 0 0
  vertex ${x} 0.01 0
  vertex ${x} 0 0.01
 endloop
endfacet`;
const ascii = (text) => new TextEncoder().encode(text).buffer;
const solid = (tail = "") => `solid test
${facet(0)}
${tail}
endsolid test`;
const load = (data, shape = mesh()) =>
  readURDF(robot(shape), new Map([["tip.stl", data]])).spec;

test("ASCII STL accepts all facets across keyword case and multiple solids", () => {
  const far = facet(1);
  for (const text of [
    solid(far),
    solid(far.toUpperCase()),
    solid() + "\r\n" + solid(far),
  ]) {
    const spec = load(ascii(text));
    // The second facet is centered at the other body's x coordinate.
    // Dropping it would produce an apparent 970 mm of clearance.
    assert.ok(nearest(compile(spec), [0, 0]).gap < -0.024);
  }
});

test("a valid first facet cannot hide a truncated or malformed second one", () => {
  const far = facet(1);
  for (const text of [
    solid(far.replace("endfacet", "")),
    solid(far.replace("endloop", "")),
    solid(far.replace("vertex 1 0 0", "")),
    solid(far.replace("vertex 1 0 0", "vertex 1 0 0\nvertex 1 0 0")),
    solid(far.replace("vertex 1 0 0", "vertex 1 0 0.1mm")),
    solid(far.replace("facet normal 1 0 0", "facet normal NaN 0 0")),
    solid(far).replace("endsolid test", ""),
    solid(far).replace("endsolid test", "endsolid wrong"),
    solid() + "\ntrailing garbage",
    "solid empty\nendsolid empty",
  ])
    assert.throws(() => load(ascii(text)), Error, text);
});

function binarySTL() {
  const data = new ArrayBuffer(84 + 2 * 50);
  new Uint8Array(data).set(new TextEncoder().encode("solid vendor binary"));
  const view = new DataView(data);
  view.setUint32(80, 2, true);
  for (const [i, x] of [0, 1000].entries()) {
    const coords = [1, 0, 0, x, 0, 0, x, 10, 0, x, 0, 10];
    coords.forEach((v, k) => view.setFloat32(84 + 50 * i + 4 * k, v, true));
  }
  return data;
}

test("binary meshes support solid headers and explicit millimetre scaling", () => {
  const spec = load(
    binarySTL(),
    mesh("package://fixture/tip.stl", ".001 .001 .001"),
  );
  assert.equal(spec.bodies[0].b[0], 1);
  assert.ok(nearest(compile(spec), [0, 0]).gap < -0.024);
  assert.throws(() => load(binarySTL(), mesh("tip.stl", "0 1 1")), /scale/);
});

test("binary STL rejects a count mismatch, truncation and non-finite coordinates", () => {
  const count = binarySTL(),
    bad = binarySTL();
  new DataView(count).setUint32(80, 1, true);
  new DataView(bad).setFloat32(84 + 50 + 12, NaN, true);
  for (const data of [
    count,
    bad,
    binarySTL().slice(0, -1),
    new ArrayBuffer(84),
  ])
    assert.throws(() => load(data), /STL/);
});

test("a basename cannot accidentally stand in for two different mesh files", () => {
  const assets = new Map([["tip.stl", ascii(solid())]]);
  const left = mesh("package://left/tip.stl"),
    right = mesh("package://right/tip.stl");
  assert.throws(
    () => readURDF(robot(left, right), assets),
    /share the filename/,
  );
  assert.equal(readURDF(robot(left, left), assets).spec.bodies.length, 2);
  assert.throws(() => readURDF(robot(left)), /Missing/);
  assert.throws(() => readURDF(robot(mesh("tip.dae")), assets), /unsupported/);
  assert.throws(
    () => readURDF(robot(left.replace("scale=", "scales=")), assets),
    /mesh/,
  );
});
