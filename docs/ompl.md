# A fixed-time detour versus OMPL RRTConnect

On the [248 synthetic OpenArm challenges](mesh.md), every SweepFix repair and all three full-joint OMPL runs passed the same continuous capsule check. Both methods had to preserve the endpoint times, stay close to the original motion and respect the joint velocity caps.

**Fitting the wrist paths after a detour reduced mean wrist RMS from 45.14 to 23.43 mm.** For comparison, selecting the closest wrist motion from six RRTConnect searches per input gave 33.98 mm. SweepFix's optional wrist fit had lower wrist RMS on 246 of 248 inputs. The two exceptions matter, and the largest error was higher with SweepFix.

[Replay a typical difference](https://sige0002.github.io/sweepfix/?example=torso&id=30&compare=ompl) · [First OMPL win](https://sige0002.github.io/sweepfix/?example=torso&id=31&compare=ompl) · [Second OMPL win](https://sige0002.github.io/sweepfix/?example=torso&id=162&compare=ompl)

The comparison gives OMPL wrist-aware candidate selection and gives SweepFix a local optimizer that targets the wrist positions directly. RRTConnect does not optimize a continuous wrist objective internally. [Sharing the wrist optimizer](#shared-wrist-refinement) changes the ranking.

The browser recomputes SweepFix, loads [the selected OMPL paths](../examples/openarm/ompl.json) and checks both again. Switch between arm crossings and torso examples with the menu. White lines trace the original wrists. The number marked **Gap** is the instantaneous minimum capsule gap. The plotted metric is wrist deviation, averaged in squared distance over the two wrists and square-rooted at each instant.

[Inputs](../examples/openarm/challenges.json) · [Results](ompl-results.json) · [OMPL driver](../tools/ompl_bench.py) · [Shared validation](../tools/ompl-oracle.js)

## Results

All metric columns are means over passing paths. Lower values mean closer tracking of the original line, less travel or fewer changes of slope. The first four rows use the same 14 available joints.

| Method                                     |  Passed | Joint RMS (rad) | Wrist RMS (mm) | Joint path length (rad) | Slope changes |
| ------------------------------------------ | ------: | --------------: | -------------: | ----------------------: | ------------: |
| SweepFix `repair`                          | 248/248 |         0.05324 |          45.14 |                   1.844 |          1.02 |
| **SweepFix with wrist tracking**            | **248/248** | **0.05422** | **23.43** | **1.849** | **3.00** |
| RRTConnect + OMPL shortcuts                | 744/744 |         0.09514 |          53.04 |                   2.076 |          3.58 |
| Same + extra contraction                   | 744/744 |         0.06022 |          40.60 |                   1.842 |          3.58 |
| RRTConnect, moving joints only + shortcuts | 741/744 |         0.07549 |          45.08 |                   1.932 |          3.55 |
| Same + extra contraction                   | 741/744 |         0.06028 |          41.62 |                   1.845 |          3.55 |
| Six searches, select lowest joint RMS      | 248/248 |         0.04887 |          38.52 |                   1.787 |          3.44 |
| Six searches, select lowest wrist RMS      | 248/248 |         0.06142 |          33.98 |                   1.858 |          3.68 |
| Six searches, select shortest path         | 248/248 |         0.05004 |          39.39 |                   1.781 |          3.55 |

Each randomized configuration ran three seeds on the same 248 inputs. The 744 attempts do not represent 744 independent motions. The moving-joints-only variant fixed every joint with equal endpoint values. Its only failures were all three seeds of `torso[96]`. Every full-joint search cleared that input. The last three rows select a **single complete path** for each input from the six OMPL searches, considering their results both before and after the extra contraction. Different rows may choose different paths.

Against full-joint RRTConnect with OMPL shortcuts, the basic SweepFix repair had lower joint RMS on 696 of 744 paired attempts and lower wrist RMS on 569. After extra contraction the counts fell to 595 and 358. With selection by joint RMS, the basic SweepFix repair still had the smaller joint edit on 163 of 248 inputs, yet lost on mean joint RMS. Large edits on a few paths matter.

For example, `cross[36]` had 117.66 mm wrist RMS and a 3.216 rad path from SweepFix. Selecting OMPL's lowest-wrist-error path gave 31.53 mm and 1.323 rad. On `cross[20]`, SweepFix reached 15.42 mm against 24.41 mm for that same OMPL selection rule. Indices start at zero.

For the **tracked** repair compared with the lowest wrist RMS from six searches, the average reduction is 31.0%. OMPL had lower wrist RMS on `torso[31]` (80.67 vs 92.81 mm) and `torso[162]` (10.18 vs 12.34 mm). OMPL's shortest-path selection also gave less mean joint travel, and selecting by joint RMS gave smaller joint errors. A wrist target does not define a grasp or a tool orientation.

## Shared wrist refinement

How much of the advantage comes from the postprocessor? Run the [replay script](../tools/ompl-refine.js) after `npm ci` with Node 20 or newer.

```sh
node tools/ompl-refine.js
```

The script recomputes SweepFix and replays the saved wrist selection from six RRTConnect searches per input. It passes that selection through the same wrist optimizer, then rechecks all three paths with the browser comparison code. All 248 inputs passed for each method. The script does not rerun OMPL. To regenerate the searches, see [Reproduce](#reproduce).

| Mean per-path RMS over 248 inputs | SweepFix with wrist fit | Saved OMPL selection | OMPL selection + SweepFix wrist fit |
| --- | ---: | ---: | ---: |
| Wrist origin | 23.43 mm | 33.98 mm | 22.41 mm |
| Point 200 mm along each wrist’s local +Z | 21.84 mm | 21.94 mm | 21.20 mm |

For the wrist origin, SweepFix had lower error on 246 paths against the saved selection and 106 against the combined method. With the offset point those counts were 117 and 124. Both metrics use the same 129 timestamps and the original colliding path as the reference. The offset tests sensitivity to wrist rotation. It adds no tool geometry to collision checks.

The combined method keeps all interior knots when there are three or more, up to 14 here. With one or two knots it uses the usual subdivision to three. Production SweepFix skips refinement for more than two inserted knots. The benchmark shares the objective and iteration limits but allows the combined method more variables and six initial searches. These results cannot isolate the quality of the initial planner or rank runtime.

## How we chose the tracking weights

The [refinement](../src/track.js) starts with a verified detour. We tried six angular position and velocity penalty pairs on 199 inputs. The mean wrist RMS with no velocity penalty was 18.74 mm, at a cost of 2.242 rad mean travel. We chose (0.005, 0.003) for the lowest wrist error among the six settings with mean travel at or below the OMPL wrist selection on these inputs. The remaining 49 inputs were excluded from this choice.

| Inputs | SweepFix wrist RMS | OMPL wrist selection | Lower with SweepFix |
| --- | ---: | ---: | ---: |
| 199 for weight selection | 23.51 mm | 33.84 mm | 197/199 |
| 49 reserved for this step | 23.12 mm | 34.53 mm | 49/49 |

## What both methods must satisfy

- Start exactly at `q0` at 0 s and end exactly at `q1` at 1.5 s. Use the [same OpenArm model](../examples/openarm/model.json), joint limits, velocity caps, collision exclusions and finger configuration.
- Keep each coordinate within 0.5 rad of the original straight-line interpolation **at the same time**. For joint-linear paths the difference is affine between knots, so the largest absolute difference occurs at a knot.
- Require the gap to stay above 5 mm throughout every motion under the [continuous capsule check](continuous.md). Reject `hit` and `unknown`. Final verification rechecks the complete path, including positions, timestamps, the gap lower bound, maximum absolute deviation and each segment's speed. The last two arithmetic checks allow roundoff of 1e-12 rad and 1e-12 in the fraction of the velocity cap.
- Use 129 evenly spaced times including both endpoints for the tracking metrics only. Joint RMS averages squared angular differences over 14 axes and all times before taking the square root. Wrist RMS takes the root mean square of Euclidean displacement of the two `*_ee_base_link` origins over both wrists and all times. It omits orientation and finger motion. Both compare against the original colliding trajectory.
- Joint path length sums the 14-dimensional Euclidean lengths of all segments. To avoid counting redundant vertices added by shortcuts, a slope change counts only when a knot differs from interpolation through its neighbors at that time by more than 1e-10 rad on some joint. The result file records this as `bends` and all inserted vertices as `knots`. Counting leaves the validated path intact.

## How RRTConnect gets a fair chance

The runner calls OMPL's [RRTConnect](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1RRTConnect.html) through the Python bindings. The [original paper](https://www.kuffner.org/james/papers/kuffner_icra2000.pdf) describes geometric path planning. Here the application imposes a fixed schedule, so the benchmark gives the planner a time coordinate and a narrow search region around the requested motion.

1. Let `s` run from 0 to 1 and `L = ||q1 - q0||₂`. Search in a real vector space with first coordinate `s L` and the remaining coordinates joint offsets in ±0.5 rad. Decode to `t = s × 1.5 seconds` and `q = q0 + s (q1 - q0) + offset`. Linear interpolation in these coordinates remains linear in time and joint position.
2. A directed motion validator checks increasing time, joint limits and velocity caps. Candidate edges that pass those tests go through the same JavaScript sweep as SweepFix. [OMPL checks the goal tree's edges in forward order](https://github.com/ompl/ompl/blob/2.0.3/src/ompl/geometric/planners/rrt/src/RRTConnect.cpp#L143-L144). Exact solutions alone count.
3. Set planner range to 1.4 in the search coordinates. The termination condition requests a stop after 4,096 motion-validator calls during planning. Use seeds 104729, 1337 and 66557, starting a fresh process for each seed and each coordinate set. Each process uses the input file order.
4. Apply OMPL's [PathSimplifier](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1PathSimplifier.html) in sequence with vertex reduction, deterministic rope shortcuts, random partial shortcuts and vertex reduction again. The script gives the exact arguments.
5. The optional extra contraction is benchmark code. It tries returning each joint's entire trajectory to its original timed line, largest peak edits first. Then it tries 12 bisection steps scaling the remaining offsets together. Every accepted edit passes the continuous check. Feasibility can be nonmonotone, so this need not find the smallest change.

The 1.5 s limit is the motion's duration. Planning effort differs across methods. In particular, the OMPL adapter sends collision checks through a Python-to-Node pipe and the six-search strategy performs additional work. This experiment compares path quality and feasibility, with no runtime ranking.

## Reproduce

Run from a checkout with Node and Python. The recorded environment used Node 24.15.0 and Python 3.12.12 on Linux. The OMPL dependency is optional.

```sh
python -m pip install 'ompl==2.0.3'
python tools/ompl_bench.py --out measured.json --rows metrics.jsonl --best-wrist best.jsonl --browser ompl.json
python tools/ompl_bench.py --skip-ompl --external best.jsonl --out replay.json
```

The summary includes input and model digests, per-seed misses and metrics, means, medians and paired counts. Randomized outcomes can vary with platform and library builds. The optional row file lists each input's metrics in seed order. The last command revalidates the exported lowest-wrist-error paths without invoking OMPL. Its `external` results should match `bestWrist` in the first summary.

To score another planner, supply `--external` with one JSON object per line for every input. Each object has `group` (`cross` or `torso`), `index` (zero-based within the group) and `frames` (an array of `{t, q}` with a timestamp in seconds and 14 joint angles in radians, or `null` for failure). Missing, duplicate or invalid entries stop the benchmark.

## Independent wrist check

Use the [mesh environment and pinned OpenArm checkout](mesh.md#reproduction) to recompute transforms from the URDF. This checks the stored joint angles in a separate Python implementation. It samples both methods on the same time grid.

```sh
node tools/track-paths.js > tracked.jsonl
python tools/ompl_verify.py openarm_description-1717c4fa8948cb8156fb1eea48307f5634a269e2 tracked.jsonl best.jsonl --mesh-samples 1025
```

At 129 samples per path, the independent wrist RMS means agree to 0.01 mm. Increasing to 1,025 samples gives 23.51 mm for SweepFix and 34.09 mm for the OMPL selection. Both the [129-pose grid](ompl-mesh-129.json) and the [1,025-pose grid](ompl-mesh.json) found zero mesh distances at or below 5 mm. The denser grid covers 254,200 poses per method. The worst per-path wrist RMS at 129 times was 92.81 mm for the tracked repair and 82.46 mm for the wrist-selected OMPL paths. Sampling still leaves unsampled times. The triangle test uses the same excluded pairs and fixed fingers as the original model.

## Limits

The challenge generator [selected strong interior collisions between clear endpoints](mesh.md#how-the-challenges-were-selected). These inputs favor local repairs. The benchmark shares one collision checker across both methods. The earlier [triangle experiment](mesh.md) evaluates the original paths and the basic SweepFix repairs separately.

The summary separates 199 development inputs and 49 reserved inputs using `index % 5 == 4` within each group. This split supports subsequent experiments. Initial SweepFix and OMPL pilot measurements already included the whole dataset. Pilot checks informed the planner range and choice of shortcuts. Treat these baseline results as descriptive.

No physical robot was operated. The benchmark measures neither task success nor safety. Joint-linear paths can have discontinuous velocity at knots, and no checks here constrain acceleration, jerk, torque or actual tracking.
