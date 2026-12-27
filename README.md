# SweepFix

**Turn a short video into a dual-arm robot motion. See where it hits the robot, fix the path and download the joints.**

[**Open the motion studio**](https://sige0002.github.io/sweepfix/) · [Compare with OMPL](https://sige0002.github.io/sweepfix/?example=torso&id=30&compare=ompl) · [Try a 200-pose recording](https://sige0002.github.io/sweepfix/?example=dense) · [Bring a URDF](docs/import.md) · [日本語](docs/ja.md)

[![OpenArm wrist crossing the torso on the left and taking a detour on the right. A synchronized timeline plots the two clearances.](docs/preview.gif)](https://sige0002.github.io/sweepfix/?example=torso&id=0)

Both poses in [this CSV](examples/openarm/torso.csv) are clear. Play the motion. At **0.750 s** the left gripper passes through the torso. The modeled capsule gap is **−73.5 mm**. [One extra waypoint](examples/openarm/torso-repaired.csv) brings it to **+30.3 mm** at the same instant. The start, end and duration are identical. Scrub the timeline or select **Focus conflict** to inspect the pair.

### How far does the hand move off course?

Across 248 deliberately selected OpenArm collisions, **Keep knots + fit wrists** reduced mean wrist RMS deviation to **23.43 mm**. Selecting the closest wrist motion from six OMPL RRTConnect searches gave **33.98 mm**. Applying the **same wrist optimizer** to those selected OMPL paths changed the ranking. That combination reached **22.41 mm** and SweepFix's own detours had lower error on 106 of 248 inputs. All three cleared the same checks. The combined method can use more knots and search effort.

The point you track matters. Measuring 200 mm along each wrist’s local +Z gave **21.84, 21.94 and 21.20 mm** respectively. This virtual point does not model a tool or establish grasp success. [Reproduce the three-way comparison](docs/ompl.md#shared-wrist-refinement).

[Compare a typical case](https://sige0002.github.io/sweepfix/?example=torso&id=30&compare=ompl) · [See the biggest loss](https://sige0002.github.io/sweepfix/?example=torso&id=31&compare=ompl) · [Methods, tuning and replay](docs/ompl.md)

## Try it in the browser

- **Copy your movement.** Select **Use video**. Record eight seconds or open a short local clip with both arms and hips visible. Compare the raw fit and the adjusted motion on a 14-axis OpenArm. [How tracking works](docs/video.md)
- **Inspect a policy rollout.** Select **Load path** and choose a joint CSV, optionally with an expanded URDF and its collision STLs. URDF imports skip adjacent links by default. Select **Check adjacent links** on import to include neighbors across movable joints. Inspect the excluded pairs, scrub the motion in 3D and download the proposed CSV and JSON audit. [Supported inputs](docs/import.md)
- **Try a failure.** On [the torso example](https://sige0002.github.io/sweepfix/?example=torso&id=0), set **Max change** to `0.01` and recompute. The result export is disabled when the search cannot produce a verified path.

No accounts, ROS installation, motor constants or robot required. Files stay in the browser. Video import fetches a pose model from Google by default. The [local build](docs/video.md#local-model) also works with a local copy.

## Pick the constraint that matters

| Input | Operation | What stays fixed |
| --- | --- | --- |
| Sparse joint commands, original poses must be exact | [Keep all knots](docs/repair.md) | Every joint at every supplied timestamp. The solver can add points between them. |
| Recorded poses already collide | [Allow pose edits](docs/untangle.md) | All sample times and the row count. The solver may change endpoints too. |
| Human demonstration | [Retarget and refine](docs/retarget-benchmark.md) | Times in the retained tracking run. The solver tries to recover the wrist targets after removing collisions. |

The scanner bounds motion **between samples** under linear joint interpolation. It reports a witness for a violation. An unresolved interval blocks export. Edits respect joint limits, a per-axis change budget and, by default, declared velocity caps. [Continuous check and numerical assumptions](docs/continuous.md)

## Evidence

| Question | Result | Reproduce |
| --- | --- | --- |
| Would endpoint checks catch the problem? | **0 of 248** deliberately selected OpenArm paths. Independent triangle checks found an interior collision in **all 248**. After repair **0 of 32,312** sampled poses had a mesh gap ≤5 mm. | [Mesh validation with Coal](docs/mesh.md) |
| Why edit a local interval instead of applying one bias? | On 200-row versions of the same paths, local edits solved **248/248** versus **243/248**. Median mean wrist displacement on the common 243 dropped from **44.1 to 28.1 mm**. | [Bias search comparison](docs/untangle.md#measured-comparison) |
| Does collision correction destroy tracking? | On 243 corrected synthetic fits, a second pass reduced median mean wrist error against hidden clean targets from **34.4 to 14.8 mm**. Against the noisy targets, 25 corrected paths still averaged over 100 mm. | [Wrist experiment and failures](docs/retarget-benchmark.md) |

The rows reuse generated cases. They describe these tests only. The triangle check samples time, and capsule enclosures produced 1,770 extra contact warnings among 16,120 original samples. [Two real video imports](docs/video.md#browser-checks) exercise the full app without ground-truth joint labels.

## Local app and CLI

Use Node.js 20 or newer.

```sh
git clone https://github.com/sige0002/sweepfix.git
cd sweepfix
npm ci
npm run dev
```

Open [127.0.0.1:4173](http://127.0.0.1:4173/). For offline joint editing, download [the standalone HTML in a ZIP](https://github.com/sige0002/sweepfix/raw/refs/heads/main/docs/demo.zip), extract and open `demo.html` in a WebGL 2 browser. Use HTTPS or localhost for video.

```sh
node bin/sweepfix.js demo --out demo
node bin/sweepfix.js scan demo/result.csv
node bin/sweepfix.js repair examples/openarm/torso.csv --out detour
node bin/sweepfix.js scan examples/openarm/torso.csv  # exits 3
```

Each `--out` needs a new directory. Inspect `audit.json` before `result.csv`. The input is saved as `input.csv`. Exit code 0 means a clear geometry scan or verified output, 3 means a violation, unresolved interval or unsuccessful edit, 2 means a usage or input error. A plain `scan` checks geometry only.

```sh
node bin/sweepfix.js untangle rollout.csv --model robot.urdf --stl base.stl --stl arm.stl --out edit
node bin/sweepfix.js retarget directions.json --out fit
npm run check
```

For embedding, [the ES module](src/index.js) exports the same functions used by the CLI and browser. See [a two-axis detour](docs/repair.md) and [locking one arm](docs/untangle.md). Run `npm run format` to check formatting.

## Scope

This is an **offline kinematic editor**. Inspect the model, pair exclusions and tracking error. A green result only covers the enabled capsules and the specified interpolation. Missing geometry, the environment, carried objects, forces, acceleration, jerk and controller tracking remain outside the check. Gripper orientation and grasp success cannot be inferred from arm landmarks. Do not stream the CSV to hardware. Smoothing or retiming changes the motion and requires new validation.

[MIT for the code](LICENSE) · [OpenArm assets and third-party notices](NOTICE.md)
