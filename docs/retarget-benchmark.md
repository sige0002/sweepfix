# How much wrist motion survives a collision correction?

On **243 synthetic OpenArm trajectories** that needed and received a collision correction, adding wrist refinement reduced median tracking error from **34.2 to 11.6 mm**. Both versions cleared the same modeled 5 mm margin. The difficult cases still matter. After refinement, **25 trajectories averaged over 100 mm of error**.

This experiment starts with synthetic arm directions at the input to inverse kinematics. It bypasses camera capture, video decoding, landmark detection and human body calibration. Its purpose is to isolate one decision in motion retargeting. Given a collision correction, is it worth spending extra time fitting the wrists back toward the original targets?

## Reproduce it

From a checkout with dependencies installed (`npm ci`), run the [benchmark](../tools/retarget-bench.js) with Node 20 or newer. The benchmark uses local files and writes JSON to standard output.

```sh
node tools/retarget-bench.js
node tools/retarget-bench.js --rows --timing > retarget-results.json
node tools/retarget-bench.js --noise-mm=0
node tools/retarget-bench.js --seed=124
node tools/retarget-bench.js --seed=125
node tools/retarget-bench.js --noise-mm=15
```

The default run uses seed 123 and up to 5 mm of uniform noise per segment vector coordinate. `--rows` includes each case with zero-based indices into [challenges.json](../examples/openarm/challenges.json). `--timing` adds wall-clock measurements. Repeated default runs on Linux arm64 with Node 24.15 produced identical metrics and output digests. Runtime and floating-point details can vary across systems.

## Comparison

1. For each of 248 generated joint paths, interpolate 32 poses at 80 ms intervals. Use forward kinematics to get the two shoulder-to-elbow and two elbow-to-wrist vectors. Perturb each Cartesian component independently with a seeded pseudorandom draw. Keep clean wrist positions separately for evaluation. The source trajectories deliberately contain collisions, so these references measure tracking fidelity even when an exact replay would be invalid.
2. Give [retarget](../src/retarget.js) the perturbed vectors and timestamps. It normalizes directions, scales them to the robot's link lengths and fits poses with default smoothing. The original joint path and clean wrist positions stay hidden from the fit.
3. Run [untangle](untangle.md) once. This is the **baseline**. Each joint can change by at most 0.5 rad from the fitted position at each original timestamp. All declared speed caps apply.
4. Give `refine` a copy of that same solution. It adjusts poses to reduce wrist error while considering elbow fit, neighbouring edits and the closest modeled pair. It keeps the baseline if the new path fails verification or fails to reduce total squared wrist error. Both outcomes count in the comparison.
5. Recheck both outputs for equal timestamps, position limits, velocity caps, edit limits and a clear [continuous sweep](continuous.md). The benchmark stops if a returned path fails any check.

This compares two stages of the same implementation. On the 243 paired trajectories, median times for the 32-frame sequence were 5.8 ms for fitting, 4.0 ms for collision correction and **23.5 ms extra** for refinement. These measurements exclude synthesis, cloning, scoring and the benchmark's separate verification pass.

## Coverage

| Input group    | Paths | Margin violations after fitting | Violations corrected | Already clear and kept | No output |
| -------------- | ----: | ------------------------------: | -------------------: | ---------------------: | --------: |
| Arm crossing   |    67 |                              64 |                   64 |                      2 |         1 |
| Torso crossing |   181 |                             181 |                  179 |                      0 |         2 |
| Total          |   248 |                             245 |                  243 |                      2 |         3 |

Both methods returned the same 245 paths by case ID. The error comparison includes all 243 corrected hits, including the 13 that retained the unrefined correction. The two already-clear paths and three failures appear only in the coverage totals.

## Error distribution

For each path, average Euclidean distance over both wrists and all 32 timestamps. Then take percentiles across the paired paths. Distances in the first table measure error against the perturbed targets after scaling to robot link lengths, before temporal smoothing. The raw fit shows the accuracy cost of imposing the constraints. All 243 raw fits in this table violated the modeled clearance.

| Stage                      |  Median | 95th percentile | Worst mean | Mean under 20 mm | Mean over 100 mm |
| -------------------------- | ------: | --------------: | ---------: | ---------------: | ---------------: |
| Raw fit                    |  3.2 mm |        174.8 mm |   251.2 mm |              205 |               22 |
| Collision correction       | 34.2 mm |        197.9 mm |   273.4 mm |               57 |               27 |
| Correction with refinement | 11.6 mm |        192.1 mm |   273.4 mm |              176 |               25 |

The 20 and 100 mm cutoffs summarize the distribution. Actual tolerances depend on the task. Against the **hidden clean wrist positions**, median error fell from 34.4 to 14.8 mm. Both wrist metrics improved on 230 paths, stayed equal on 13 and worsened on zero in this run. Elbow error increased on 10 paths even though its median dropped from 16.9 to 6.6 mm.

### Where it struggles

- **Poor starting fits.** The three highest final mean wrist errors came from `torso[65]`, `torso[70]` and `torso[139]`. Their raw fits already averaged more than 200 mm of error. Refinement retained the baseline on all three. A clearance result alone cannot establish task fidelity.
- **Speed limits.** Twenty-one raw paths exceeded a declared speed. Three could not satisfy those caps within the allowed edit. For any two samples of one joint, displacement after editing must be at most `v_max × Δt`. Moving each endpoint by at most `D` can reduce their separation by at most `2D`. Therefore `D ≥ (|q₂ − q₁| − v_max × Δt) / 2`. The script evaluates this bound on every pair of timestamps.

| Rejected case | Joint and frame indices     | Lower bound on required edit, rounded |
| ------------- | --------------------------- | ------------------------------------: |
| `cross[44]`   | Left joint 4, frames 2–3    |                             0.638 rad |
| `torso[43]`   | Right joint 4, frames 13–14 |                             0.694 rad |
| `torso[116]`  | Right joint 3, frames 30–31 |                             0.568 rad |

Even the geometrically clear `cross[44]` must fail under the 0.5 rad edit bound. The other two had contacts as well.

### Sensitivity to observation noise

Each row reruns the same synthetic paths. Changes in the fitted poses can change which cases collide. Medians below use each run's own paired set and the **clean** wrist references.

| Per-coordinate noise | Seed | Corrected hits | Baseline median | Refined median |
| -------------------- | ---: | -------------: | --------------: | -------------: |
| Zero                 |  123 |        245/245 |         32.2 mm |        11.1 mm |
| ±5 mm                |  123 |        243/245 |         34.4 mm |        14.8 mm |
| ±5 mm                |  124 |        244/245 |         34.1 mm |        15.0 mm |
| ±5 mm                |  125 |        244/245 |         34.3 mm |        14.4 mm |
| ±15 mm               |  123 |        243/246 |         36.5 mm |        22.6 mm |

At ±15 mm, fitting the perturbed observations more closely made clean wrist error worse on 10 of 243 paths. These development cases reuse one robot model for synthesis and evaluation. They do not estimate accuracy on human video, robustness to missed detections, gripper orientation, grasp preservation or physical execution.
