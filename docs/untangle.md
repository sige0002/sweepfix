# Keep the timestamps and move colliding poses

A retargeted video can put the wrist inside the torso for several consecutive frames. Inserting points between those frames leaves the original collisions in place. `untangle` can edit **any** pose, including the first and last, while retaining the number and times of samples. This preserves alignment with the source video. Use [repair](repair.md) when every original joint position must stay fixed.

## Reproduce an OpenArm edit

Run from the repository root in Node. This example resamples one of the generated torso crossings into 200 joint references. It locks the right arm and limits each left joint change to 0.5 radians.

```js
import { readFileSync } from "node:fs";
import { compile } from "./src/sweep.js";
import { untangle } from "./src/untangle.js";

const read = (file) =>
  JSON.parse(readFileSync("./examples/openarm/" + file, "utf8"));
const model = compile(read("model.json"));
const { q0, q1 } = read("challenges.json").torso[0];
const input = Array.from({ length: 200 }, (_, i) => ({
  t: (1.5 * i) / 199,
  q: q0.map((v, j) => (i === 199 ? q1[j] : v + (q1[j] - v) * (i / 199))),
}));
const report = untangle(model, input, {
  margin: 0.005,
  maxDelta: 0.5,
  locked: model.names.filter((name) => name.startsWith("openarm_right_")),
  respectVelocity: true,
});
if (report.status === "failed") throw new Error(report.reason);
console.log(report.before.status, report.after.status, report.frames.length);
console.log("Largest joint edit in radians", report.maxChange);
```

This prints `hit clear 200` and the largest edit. Use `report.frames` for offline review. Check the changed poses against the intended task before using them in a dataset. A small angle change near the shoulder can displace the wrist by many centimetres.

## What can change

The [options and report fields](repair.md#contract) match `repair`. `inserted` is always zero. `maxDelta` applies per axis against the original input throughout the search. Locked joints keep every original position. `clear` returns an unchanged copy, `repaired` returns an edited path, and `failed` returns `frames: null`. Malformed inputs and positions outside the model's limits throw.

When `respectVelocity` is enabled, the solver can also adjust an overspeed recording. The `before` and `after` reports describe geometry alone, so a speed correction can report `repaired` with both sweeps clear. Missing velocity caps stay unconstrained. The rate check uses strict floating-point comparisons. A motion at the exact theoretical limit can be rejected after rounding.

1. Intersect the position and edit limits at each sample. Propagate reachable intervals forward and backward under the selected speed limits. If the initial slopes exceed a cap, search for a small feasible edit bound and project the reference into these intervals.
2. Find the first reported contact. Gather adjacent colliding poses and start from the deepest measured overlap there. A collision between two clear poses uses the swept witness.
3. Try displacements along the [relative point Jacobian](repair.md#how-it-searches) and individual axes. If trials expose other blocked pairs, try moving the involved joints together, including toward the middle of their ranges. A cubic weight tapers the proposed offset over neighbouring samples. Project outward from the affected pose under the speed and position limits.
4. Check the affected interval with a [continuous sweep](continuous.md), shrink a successful edit and sweep the entire path again. A newly exposed contact starts another round. The search stops after 32 rounds, 4,096 trial edits or 32,000 charged distance and sweep samples. The original scan and any initial speed projection check are separate.

The cubic weight shapes the edit at the recorded knots. The returned path still uses **linear joint interpolation**. An unresolved check cannot approve the path. This bounded search can miss feasible alternatives. It does not constrain task space, acceleration, torque or tracking error. The geometry, ignored link pairs and interpolation determine what the sweep covers.

## Measured comparison

Run `node tools/untangle-bench.js` for results, failed input indices and output digests. Append `--timing` for local timings. The [script](../tools/untangle-bench.js) needs only the checked-in OpenArm model and [generated challenges](../examples/openarm/challenges.json). Each path has 200 evenly spaced samples over 1.5 seconds, a 5 mm clearance requirement and the declared joint velocity limits. Neither method locks any joints here.

| Generated inputs                         | Edit bound | Bias search solved | Untangle solved | Bias wrist shift | Untangle wrist shift |
| ---------------------------------------- | ---------: | -----------------: | --------------: | ---------------: | -------------------: |
| 67 arm crossings and 181 torso crossings |   0.50 rad |            243/248 |         248/248 |          44.1 mm |              28.1 mm |
| 181 torso crossings with mirrored arms   |   0.50 rad |            164/181 |         180/181 |         167.1 mm |             103.1 mm |
| Same mirrored inputs, tighter bound      |   0.05 rad |              0/181 |           1/181 |                — |                    — |

**Bias search** tries a constant positive or negative offset on each of the 14 axes, then a simultaneous shift toward each joint's range midpoint. It tries eight magnitudes per direction, clips to joint limits and refines the first successful offset with five bisections. Both methods must pass the same full sweep, timestamp, edit, position and speed checks. The script checks every returned path again. The comparison tests a simple alternative implemented here.

**Wrist shift** compares only the 243 and 164 paths solved by both methods. For each path we average the Euclidean displacement of both end-effector base origins over all samples, then take the median across paths. The baseline changed individual joint values slightly less on the first set. Its median per-path mean absolute joint edit was 0.02204 rad versus 0.02250 rad for Untangle. On mirrored inputs those figures were 0.19715 and 0.13273 rad.

**Scope and failures.** These are development cases on a single capsule model. The mirrored stress test replaces each right-arm vector with the left one, reversing the sign of all joints except joint 4 to match the axes. Overlapping contacts can involve both arms and the torso. Untangle failed on mirrored torso index 55 at 0.50 rad and on 180 paths at 0.05 rad. A returned path can still have substantial wrist displacement. These counts measure modeled clearance, without measuring real-world grasp retention or physical execution.

One Linux arm64 run on Node 24.15 took a median of 21.7 ms per original path and 27.8 ms per mirrored path for Untangle at 0.50 rad. The bias search took 31.4 ms and 27.4 ms respectively. Timing covers planning only, excluding input preparation and the extra verification pass. For the separate sparse-waypoint mesh comparison, see [mesh checks](mesh.md).
