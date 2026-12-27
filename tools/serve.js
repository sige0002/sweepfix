import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { extname } from "node:path";
const mime = {
  ".html": "text/html; charset=UTF-8",
  ".js": "text/javascript; charset=UTF-8",
  ".txt": "text/plain; charset=UTF-8",
  ".wasm": "application/wasm",
  ".task": "application/octet-stream",
};
const port = Number(process.env.PORT ?? 4173);
const server = createServer(async (req, res) => {
  const path = req.url.split("?")[0];
  const name = path === "/" ? "index.html" : path.slice(1);
  try {
    if (
      !["GET", "HEAD"].includes(req.method) ||
      !/^((?:vision\/)?[a-zA-Z0-9_-]+)\.(html|js|txt|wasm|task)$/.test(name)
    )
      throw Error();
    const bytes = await readFile(new URL("../dist/" + name, import.meta.url));
    res.writeHead(200, {
      "Content-Type": mime[extname(name)],
      "X-Content-Type-Options": "nosniff",
      "Content-Length": bytes.length,
      "Cache-Control": "no-store",
    });
    res.end(req.method === "HEAD" ? undefined : bytes);
  } catch {
    res.writeHead(404);
    res.end("Missing file. Run npm run build first.");
  }
});
server.listen(port, "127.0.0.1", () =>
  console.log(
    "SweepFix is running at http://127.0.0.1:" + server.address().port + "/",
  ),
);
