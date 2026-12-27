# Checking motion between joint samples

Two endpoint poses can be clear while a wrist passes through the other arm between them. SweepFix follows the specified **joint interpolation**. A revolute joint sweeps an arc, and an unwrapped full turn still takes place even when the endpoint poses coincide.

```js
import { compile, nearest, scan } from "./src/sweep.js";

const model = compile({
  name: "One sliding link and a fixed body",
  joints: [
    {
      name: "slide",
      type: "prismatic",
      parent: "world",
      child: "tip",
      min: -1,
      max: 1,
    },
  ],
  bodies: [
    { link: "world", a: [0, 0, 0], b: [0, 0, 0], r: 0.04 },
    { link: "tip", a: [0, 0, 0], b: [0, 0, 0], r: 0.04 },
  ],
});

const path = [
  { t: 0, q: [-1] },
  { t: 1, q: [1] },
];

console.log(path.map(({ q }) => nearest(model, q).gap)); // [0.92, 0.92]
const result = scan(model, path);
console.log(result.status, result.witness.t, result.witness.gap); // hit 0.5 -0.08
```

The [implementation](../src/sweep.js) is a self-contained ES module. It requires no viewer or physics engine. For more background on subdivision in articulated trajectory optimization, see [Zhang et al.](https://arxiv.org/abs/2302.01135). For a broader planning framework with collision backends, see [Tesseract](https://github.com/tesseract-robotics/tesseract). The bounds below describe the algorithm implemented in SweepFix.

## Contract

- `compile(spec)` validates a single rooted tree. It keeps a frozen copy in `model.spec`. Edit the input and recompile to change limits or geometry.
- Joint positions follow `model.names`, the non-fixed joints in declaration order. Revolute and prismatic joints have inclusive `min` and `max` limits. Continuous angles are unwrapped. Fixed joints occupy no path coordinate. Units are radians, metres and seconds.
- Each joint origin uses fixed-axis roll, pitch, yaw, in that order, followed by motion around or along the local normalized axis. Defaults are zero translation, zero rotation and axis +X.
- Each body is a link-local line segment from `a` to `b` with radius `r`. Coincident endpoints represent a sphere. The core omits pairs on the same link and those listed in `spec.ignore`. Review the supplied list, including exclusions created during import.
- `pose(model, q)` returns a map of link names to column-major 4×4 world transforms and the transformed capsules. `nearest(model, q)` returns the smallest segment distance minus both radii, the link pair and a point on each **center line**. A negative gap means capsule overlap. It does not measure the contact depth of a triangle mesh.
- `scan(model, frames, options)` requires at least two finite, strictly increasing timestamps and complete joint vectors. It checks limits before searching. It does not check velocities. The separate [repair routine](repair.md) can enforce per-axis velocity caps.

| Result    | Meaning                                                                                                                                                                                             |
| --------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `hit`     | An evaluated state has `gap <= margin`. The witness includes the original segment index, time, joint vector, links and center-line points. Other contacts may begin earlier or overlap more deeply. |
| `clear`   | Every checked pair has an interval lower bound strictly above the requested margin throughout the path.                                                                                             |
| `unknown` | A budget, insufficient numerical separation or timestamp resolution prevented a decision. Inspect the path or refine it before relying on the result.                                               |

Defaults are `margin = 0`, `maxDepth = 14` and `maxEvaluations = 20000`. The evaluation count measures poses, including input knots. A subdivision checks only pairs that are still unresolved. The search reserves the remaining budget for original knots when possible. A later observed hit takes precedence over unresolved intervals. A model with no checked pairs returns infinite gap and lower bound.

On a clear result, `lowerBound` is a conservative estimate of the smallest signed gap along the whole modeled motion. On other results it falls back to the negative of the largest checked radius sum. The witness gap is an evaluated value. The lower bound may be much smaller.

## Why an interval can be cleared

Normalize one original joint segment to a parameter from 0 to 1. The following bounds use derivatives with respect to that parameter. They depend on joint increments, so changing the playback duration alone leaves the geometry unchanged.

### Relative motion

For each capsule pair use the coordinate frame of its last common ancestor. A shared rigid transform preserves distance. Only the two branches below that ancestor matter.

Consider any fixed material point on one center line. Its position is a sum of rotated joint-origin offsets, rotated prismatic translations and a rotated local endpoint or convex combination of endpoints. Walk down the branch with `W` equal to the sum of absolute angular increments already passed.

| Contribution                                                       | First derivative norm bound | Second derivative norm bound |
| ------------------------------------------------------------------ | --------------------------- | ---------------------------- |
| Origin offset of length L                                          | W L                         | W² L                         |
| Sliding translation with maximum length Q and absolute increment D | W Q + D                     | W² Q + 2 W D                 |
| Local attachment of maximum length B                               | W B                         | W² B                         |

Here `Q = max(abs(q0), abs(q1))` for that prismatic joint. For a capsule, `B = max(norm(a), norm(b))` bounds the whole center line. Add an angular increment to W **after** accounting for the corresponding origin. Fixed rotations have norm one.

The derivative of a product of rotations has norm at most W by the product rule. Differentiating again gives squared increments and twice the cross terms, bounded by W². A moving translation introduces the additional cross term 2 W D. Summing the two branches gives a speed bound V and a second derivative bound M for the relative position of **every** pair of material points.

### Directional bounds

Choose a unit direction in the common frame from the closest center-line points at an interval endpoint. Project both center lines onto that direction. Subtract the maximum projection on the second line from the minimum on the first, then subtract both radii. This is a lower bound on the gap even if the chosen direction is imperfect.

The scanner combines two tests on each interval of width h.

1. The smallest gap is Lipschitz with constant V because every material-point distance obeys that bound. If the two endpoint lower bounds are A and B, both `A − V s` and `B − V (h − s)` bound the gap from below. Their average gives `(A + B − V h) / 2` everywhere.
2. Keep a **single** direction fixed in the common frame and compute the projected lower bounds at both ends, P and Q. A fixed pair's projected separation has second derivative bounded by M. At a distance s into the interval the separation is bounded below by
   `P + (Q − P) s / h − M s (h − s) / 2`.
   This inequality holds simultaneously for all material-point pairs. Minimize that quadratic over the interval, then repeat with the other endpoint's direction.

The highest available bound, reduced by a floating-point allowance, is used for that pair. If it clears the margin, all child intervals inherit that decision. Otherwise, the algorithm samples an interior pose and subdivides. The second test can resolve a close parallel pass in just two poses even with a large relative speed.

## Falsifiable examples

Run `node --test tests/sweep.test.js` from the checkout after `npm ci`. The [tests](../tests/sweep.test.js) include the following checks.

- A one-second linear crossing has a four-microsecond contact interval centered at approximately 0.618033989 s. All 10,001 samples on a 10 kHz grid miss it. The default depth returns `unknown`. At depth 20, SweepFix finds a hit in 19 pose evaluations.
- A seeded set of 48 two-arm motions combines rotation, extension, pitch, a moving base and a stationary obstacle. A separate trigonometric implementation samples 2,049 poses per path and uses a scalar minimizer for capsule distance. SweepFix uses 227 evaluations across the set, reports 37 hits and 11 clear paths, and leaves none unresolved. In 28 of the hits both original endpoints are clear. Every reported bound was at or below the corresponding sampled minimum within the test tolerance. The dense reference can itself miss between-sample events.
- The [OpenArm mesh comparison](mesh.md) uses an independent forward-kinematics implementation and upstream STL collision geometry. It shows how often an enclosing capsule reports overlap before the mesh does.

## Limits

These calculations describe the modeled capsules and piecewise-linear joint positions only. They omit tracking error, backlash, interpolation inside a downstream controller, joint wrapping performed elsewhere and anything absent from the geometry. A model containing only selected links or ignored pairs can miss relevant contacts. Capsule overlap can also be a false alarm for the actual shapes.

JavaScript uses double precision. The implementation subtracts a scale-dependent numerical allowance and returns `unknown` for unresolved intervals. It does not use directed rounding or exact arithmetic. Keep units sensible, prefer timestamps relative to the start of the run and inspect nearly tangent cases. This offline checker offers no safety rating or assurance about physical execution.
