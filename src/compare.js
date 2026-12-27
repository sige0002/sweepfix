// Replay a recorded RRTConnect solution. SweepFix is solved in the browser.
// Both paths pass the same continuous scanner before they can be compared.
import { pose, scan } from "./sweep.js";
import { interpolate } from "./io.js";

export const wrists = [
  "openarm_left_ee_base_link",
  "openarm_right_ee_base_link",
];
export const rules = { margin: 0.005, maxDelta: 0.5, respectVelocity: true };

function positions(model, q) {
  const tf = pose(model, q).transforms;
  return wrists.map((name) => Array.from(tf.get(name).slice(12, 15)));
}
function squared(point, target) {
  return point.reduce((s, v, k) => s + (v - target[k]) ** 2, 0);
}

export function compare(model, source, other, result) {
  const first = source[0],
    last = source.at(-1);
  const axes = model.spec.joints.filter((j) => j.type !== "fixed");
  const paths = [[first, ...other, last], result];
  for (const path of paths) {
    if (!path || scan(model, path, rules).status !== "clear")
      throw new Error("Cannot verify both comparison paths with this model");
    if (path[0].t !== first.t || path.at(-1).t !== last.t)
      throw new Error("Comparison timestamps differ");
    path.forEach(({ t, q }, i) => {
      const ref = interpolate(source, t);
      const old = path[i - 1];
      q.forEach((x, j) => {
        const edit = Math.abs(x - ref[j]);
        if ((!old || i === path.length - 1) && edit !== 0)
          throw new Error("Comparison endpoints differ");
        // The stored OMPL paths use an independent time parameterization.
        if (
          edit > rules.maxDelta + 1e-12 ||
          (old &&
            Math.abs(x - old.q[j]) / (t - old.t) >
              axes[j].velocity * (1 + 1e-12))
        )
          throw new Error("Comparison exceeds the edit or speed limit");
      });
    });
  }
  const ts = Array.from(
    { length: 129 },
    (_, i) => first.t + ((last.t - first.t) * i) / 128,
  );
  const sets = [[], []];
  let widest = -1,
    focus;
  for (const t of ts) {
    const ref = positions(model, interpolate(source, t));
    const current = paths.map((path) => positions(model, interpolate(path, t)));
    current.forEach((pair, k) =>
      sets[k].push(
        Math.sqrt((squared(pair[0], ref[0]) + squared(pair[1], ref[1])) / 2),
      ),
    );
    for (let i = 0; i < 2; i++) {
      const points = current.map((pair) => pair[i]);
      const dist = squared(...points);
      if (dist > widest) {
        widest = dist;
        focus = { t, points };
      }
    }
  }
  const rms = sets.map((set) =>
    Math.sqrt(set.reduce((s, d) => s + d * d, 0) / ts.length),
  );
  const ymax = Math.max(...sets.flat(), 0.001);
  return {
    other: paths[0],
    rms,
    focus,
    chart: { ts, sets, lo: -ymax * 0.04, hi: ymax * 1.1 },
  };
}
