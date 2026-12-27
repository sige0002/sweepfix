# Detour around a collision between waypoints

Use `repair` when every recorded pose matters. Both end poses and every original interior pose must already be clear. The result keeps each timestamp and joint vector and may add intermediate ones. Use [untangle](untangle.md) if recorded poses themselves need to move.

Run this example from the repository root with `node --input-type=module`. A two-axis slide carries a 50 mm radius tool straight through a 150 mm radius fixture. Both end poses are clear. The X command must stay on its original schedule. The tool can travel up to 300 mm sideways.

```js
import { compile } from "./src/sweep.js";
import { repair } from "./src/repair.js";

const model = compile({
  joints: [
    {
      type: "prismatic",
      name: "x",
      parent: "world",
      child: "rail",
      axis: [1, 0, 0],
      min: -2,
      max: 2,
      velocity: 1,
    },
    {
      type: "prismatic",
      name: "y",
      parent: "rail",
      child: "tip",
      axis: [0, 1, 0],
      min: -2,
      max: 2,
      velocity: 0.45,
    },
  ],
  bodies: [
    { link: "tip", a: [0, 0, 0], b: [0, 0, 0], r: 0.05 },
    { link: "world", a: [0, 0, 0], b: [0, 0, 0], r: 0.15 },
  ],
});
const frames = [
  { t: 0, q: [-1, 0] },
  { t: 2, q: [1, 0] },
];
const report = repair(model, frames, {
  margin: 0.015,
  maxDelta: 0.3,
  locked: ["x"],
  respectVelocity: true,
});
if (report.status === "failed") throw new Error(report.reason);
console.table(report.frames);
console.log(report.before.status, report.after.status, report.maxChange);
```

Reducing `maxDelta` to 0.18 makes this crossing impossible at X = 0. The function returns `status: "failed"` and `frames: null`. The same response can mean the search ran out of candidates. Check `reason` before changing the model or relaxing constraints.

## Contract

Use a model from `compile` and an array of at least two `{ t, q }` frames in strictly increasing seconds. Joint vectors follow `model.names`. Supply unwrapped radians for angular axes and metres for prismatic axes. Each segment is a straight line in joint coordinates. The input is left untouched. Only `t` and `q` are included in the output.

| Option            | Default | Meaning                                                                                                                                                     |
| ----------------- | ------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `margin`          | `0`     | Minimum capsule gap in metres. Equality counts as contact.                                                                                                  |
| `maxDelta`        | `0.5`   | Maximum absolute change **per axis** relative to the original interpolation at the same time. A single number applies in each joint's own units.            |
| `locked`          | `[]`    | Distinct movable joint names that must continue along the original interpolation.                                                                           |
| `respectVelocity` | `false` | Require every segment slope to obey each declared joint velocity cap. Missing caps are unconstrained. An overspeed input fails even if geometrically clear. |

Malformed inputs, invalid options and out-of-limit positions throw. A valid request returns a report.

- `clear` returns a copy of the unchanged path.
- `repaired` returns the full path with its new knots. Inspection of `before.witness` helps identify the original conflict. `after.status` must be `clear`.
- `failed` returns no path, including when only part of the motion could be resolved. The original report is in `before`. A failed final check is in `after` if one ran.
- `inserted` counts new waypoints. `maxChange` is the largest per-coordinate edit. `attempts` counts admissible trial paths tested and `probes` counts distance and sweep samples charged to the search budget. The initial scan, original knot checks and final scan are separate.

## How it searches

1. Sweep the original motion. Reject unresolved motion or an original knot inside the requested margin.
2. For each hit segment, sample around the witness to find a deeper conflict. Compute relative point velocities at the implicated capsules. An axis shared by both links cannot separate them by rigid motion alone. Locked axes and common ancestors are excluded from the proposed edits.
3. Try signed displacements along the projected contact normal, transverse Cartesian directions and individual joint axes. Each proposal inserts either one knot or a pair with the same offset from the original motion. The available displacement accounts for joint limits, `maxDelta` and optional entry and exit speed caps. Separate collisions may be split at a clear sample and patched independently, at most two levels deep.
4. A few point tests cheaply discard bad candidates. Each survivor must pass a continuous sweep. Reduce a successful edit along its chosen direction, keeping a verified candidate. The search stops after at most 24,000 charged samples per call.
5. Check the bounds and sweep the resulting path again at the requested margin. An inconclusive sweep never accepts a repair. The difference between the two interpolants is affine between successive output knots, so checking deviation at every knot also bounds every intermediate deviation.

## Limits

This deterministic local search can miss feasible paths and makes no optimality claim. A clear result concerns the modeled capsules, considered pairs and specified joint-linear interpolation. Inspect geometry, ignored pairs and coordinate conventions. A different interpolator or retiming needs a new check. A slope bound says nothing about acceleration, jerk, torque, tracking error, braking distance, object grasp, cable routing or end-effector task tolerances. Review solutions offline before considering execution.
