import { build } from "esbuild";
import { mkdir, writeFile, readFile, copyFile, rm } from "node:fs/promises";

const local = process.env.SWEEPFIX_MODEL;
await mkdir("dist/vision", { recursive: true });
const result = await build({
  entryPoints: ["src/app.js"],
  bundle: true,
  minify: true,
  write: false,
  format: "esm",
  target: "es2022",
  legalComments: "eof",
  external: ["./vision.js"],
});
const code = result.outputFiles[0].text;
const template = await readFile("index.html", "utf8");
const style = await readFile("src/style.css", "utf8");
const libs = [
  "three",
  "fast-xml-parser",
  "fast-xml-builder",
  "xml-naming",
  "is-unsafe",
  "path-expression-matcher",
  "strnum",
  "anynum",
  "@nodable/entities",
];
const licenses = await Promise.all(
  libs.map(async (name) => {
    const root = "node_modules/" + name + "/";
    const pkg = JSON.parse(await readFile(root + "package.json", "utf8"));
    let notice;
    try {
      notice = await readFile(root + "LICENSE", "utf8");
    } catch (err) {
      if (err.code !== "ENOENT" || pkg.license !== "MIT") throw err;
      const mit = await readFile("LICENSE", "utf8");
      notice =
        pkg.license +
        " · " +
        pkg.author +
        "\n" +
        mit.slice(mit.indexOf("Permission is hereby"));
    }
    return name + " " + pkg.version + "\n" + notice;
  }),
);
licenses.push(
  "OpenArm 2.0. Geometry adapted and simplified by SweepFix. Apache 2.0.\n" +
    (await readFile("examples/openarm/LICENSE.txt", "utf8")),
);
licenses.push(await readFile("LICENSE", "utf8"));
const proofs = licenses
  .join("\n\n")
  .replaceAll("&", "&amp;")
  .replaceAll("<", "&lt;");
const html = template
  .replace(
    "<!-- LICENSES -->",
    () =>
      '<details id="notices"><summary>Bundled source licenses</summary><pre style="white-space:pre-wrap;overflow-wrap:anywhere">' +
      proofs +
      "</pre></details>",
  )
  .replace(/<link rel="stylesheet".*?>/, () => "<style>" + style + "</style>")
  .replace(
    /<script type="module" src="src\/app.js"><\/script>/,
    () =>
      '<script type="module">' +
      (local ? "globalThis.SWEEPFIX_LOCAL_MODEL=true;" : "") +
      code.replace(/<\/script/gi, "<\\/script") +
      "</script>",
  );
if (!html.includes("<style>") || html.includes("src/app.js"))
  throw Error("Unexpected template");
await writeFile("dist/index.html", html);
await build({
  entryPoints: ["src/vision.js"],
  bundle: true,
  format: "esm",
  target: "es2022",
  minify: true,
  outfile: "dist/vision.js",
  legalComments: "eof",
});
const media = "node_modules/@mediapipe/tasks-vision/";
for (const suffix of ["js", "wasm"])
  await copyFile(
    media + "wasm/vision_wasm_internal." + suffix,
    "dist/vision/vision_wasm_internal." + suffix,
  );
for (const file of ["LICENSE", "NOTICE"])
  await copyFile(media + file, "dist/vision/" + file + ".txt");
await copyFile("examples/openarm/LICENSE.txt", "dist/openarm-license.txt");
await copyFile("node_modules/three/LICENSE", "dist/three-license.txt");
await copyFile("LICENSE", "dist/license.txt");
if (local) await copyFile(local, "dist/vision/pose.task");
else await rm("dist/vision/pose.task", { force: true });
