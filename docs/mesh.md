# Do the OpenArm capsules catch actual mesh intersections?

**All 496 endpoints were clear. All 248 original paths had an interior STL intersection.** SweepFix inserted a detour in every case. The independent mesh check found no contact and no mesh separation at or below 5 mm in 32,312 sampled poses on the repaired paths.

These are **synthetic challenges deliberately selected for strong capsule overlap** between two clear poses. They test a particular failure mode of endpoint checking. They cannot establish a general repair success rate. No physical robot was operated.

[Input paths](../examples/openarm/challenges.json) · [Numerical results](mesh-results.json) · [JS repair checks](../tools/check-mesh.js) · [Python mesh validation](../tools/mesh_bench.py)

## Test setup

Each path goes from `q0` at 0 s to `q1` at 1.5 s. The order is left joints 1–7, then right joints 1–7, in radians. The [repair](repair.md) uses a 5 mm capsule margin, maximum absolute change of 0.5 rad per joint relative to the original timed line, velocity caps enabled and no extra joint locks. Both endpoints and their times must be preserved exactly.

| Challenge     | Inputs | Original paths with mesh contact | Repaired | Repaired paths with sampled mesh contact | Added knots          |
| ------------- | -----: | -------------------------------: | -------: | ---------------------------------------: | -------------------- |
| Arm crossing  |     67 |                               67 |       67 |                                        0 | One in each          |
| Arm and torso |    181 |                              181 |      181 |                                        0 | One in 176, two in 5 |

The largest joint deviation was 0.500 rad and the largest segment speed reached 100% of its listed cap, rounded. The smallest [continuous capsule lower bound](continuous.md) after repair was approximately 5.000068 mm. Some paths use essentially the entire allowed change or speed. The test imposes no acceleration or jerk limits. Rounding, retiming or smoothing a returned path changes what has been checked.

## What does the approximation cost?

The mesh check uses 65 equally spaced configurations **per linear segment**, including both ends and counting a shared knot only once. Each input contributes 65 poses. A repaired path contributes 129 or 193 poses. Each count below refers to a pose where at least one checked pair satisfies the condition.

| Original samples |      Total | Mesh hits | Capsule hits | Capsule only | Mesh only |
| ---------------- | ---------: | --------: | -----------: | -----------: | --------: |
| Arm crossing     |      4,355 |     1,476 |        2,167 |          691 |         0 |
| Arm and torso    |     11,765 |     4,225 |        5,304 |        1,079 |         0 |
| **Combined**     | **16,120** | **5,701** |    **7,471** |    **1,770** |     **0** |

At zero margin, **23.7% of the reported capsule contacts** had no triangle contact at the same sampled pose. At the requested 5 mm threshold, 6,180 poses were within the mesh threshold and 7,961 within the capsule threshold. The 1,781 extra warnings reflect the geometry approximation. No sampled mesh proximity was missed at either threshold in this set.

The timing of a capsule witness matters. At the midpoint of `cross[8]`, the capsules overlap by 38.6 mm while the collision meshes have no contact. The meshes intersect earlier, at grid indices 17–30 out of 0–64. A mesh check at the two original endpoints and midpoint alone would miss paths `cross[8]`, `cross[19]`, `cross[45]` and `cross[53]`. All indices here are zero-based.

## Independent geometry check

The JavaScript scan uses [the capsule model](../examples/openarm/model.json). Separately, Python parses the [pinned Enactic OpenArm v2 URDF](https://raw.githubusercontent.com/enactic/openarm_description/1717c4fa8948cb8156fb1eea48307f5634a269e2/assets/robot/openarm_v2.0/urdf/example/v2.urdf), constructs the link transforms with SciPy and loads the original **collision** STL triangles with [Coal](https://github.com/coal-library/coal). The validation uses no rendered triangles or JavaScript transforms.

- The Python script checks the digest of the URDF and 16 unique STL files. It applies every collision origin and scale, including eight mirrored instances. The 26 instances contain 24,648 triangles. The supplied capsule for each instance encloses all its transformed local vertices. Convexity then gives enclosure of each triangle.
- Both checks use the same joint ordering, fingers fixed at zero travel, camera and sensor links omitted, and the model's 51 explicit link-pair exclusions. Same-link collisions are omitted. This leaves 229 pairs of bodies. Review exclusions before using any model with different hardware.
- At each sampled configuration, mesh bounding boxes rule out pairs separated by more than the query margin along a world axis. The remaining pairs use Coal triangle collision queries at zero margin, and distance queries for the 5 mm comparison.
- Python also checks joint limits and segment velocities against the URDF and tests the endpoint and deviation constraints. The deviation from the original line is piecewise linear, so checking the inserted knots bounds the deviation throughout each segment.

The independent mesh test samples time and can miss brief contacts. Triangle-surface intersection queries can also miss full containment of a closed body. A `clear` return from the JS scanner concerns the modeled capsule sweep with its stated numerical assumptions. Neither result covers missing geometry, cables, attachments, excluded pairs, compliance or real tracking error.

## How the challenges were selected

The input file preserves **every** path in the two selected sets in ascending order of maximum joint displacement. The selection used a fast capsule-distance screen, before mesh checks. Only endpoint coordinates are packaged. The files contain no repair hints. Reproduce the benchmark from those fixed coordinates, which were rounded to five decimal places.

- Each search drew 45 batches of 380 endpoint pairs from clipped Gaussian joint distributions. The crossing search used NumPy seed 17142 and held the right arm stationary in alternating batches. The torso search used seed 47113 and held the right arm stationary throughout.
- Each candidate needed an estimated endpoint clearance above 14 mm for crossings or 8 mm for the torso. The largest joint increment had to be below 1.8 rad. The estimated overlap at the midpoint had to be between 36 and 90 mm.
- The crossing set targeted left versus right contacts involving a gripper or link 5. Both implicated link origins had to be at least 0.20 m high and 0.16 m forward at the midpoint. The torso set targeted the left gripper or link 5 versus the body with at least one implicated link origin at or above 0.12 m.
- Successful detours and triangle outcomes were measured **after** this selection. The experiment has no random sample of ordinary motions, no comparison of trajectory optimality and no task-success evaluation.

## Reproduction

From a SweepFix checkout with Node 20 or later, run the capsule-only check directly.

```sh
node tools/check-mesh.js
```

For the mesh experiment, obtain [the pinned OpenArm source archive](https://github.com/enactic/openarm_description/archive/1717c4fa8948cb8156fb1eea48307f5634a269e2.tar.gz). Use the extracted directory containing `assets/`. The script checks the required source file hashes and invokes the Node step itself. A local copy of the assets is sufficient, and the benchmark runs offline.

```sh
python -m pip install 'coal==3.0.3' 'numpy==2.5.5' 'scipy==1.18.1'
python tools/mesh_bench.py openarm_description-1717c4fa8948cb8156fb1eea48307f5634a269e2 --out measured.json
```

The recorded run used Python 3.12 and Node 24.15.0. Compare parsed JSON values with [mesh-results.json](mesh-results.json). The input, model and returned path digests use Node's JSON serialization. Small floating-point differences across runtimes can change a path digest. The STL files and URDF come from [Enactic](https://github.com/enactic/openarm_description) under the [Apache 2.0 license](../examples/openarm/LICENSE.txt).
