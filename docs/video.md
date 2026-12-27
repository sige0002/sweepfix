# From a human demonstration to a robot joint path

[Open SweepFix](https://sige0002.github.io/sweepfix/), click **Use video** and record eight seconds or choose a local file. Face the camera. Keep a single person, both wrists, shoulders and hips in view. Start with a slow reach across your chest, then return your hand. The browser must be able to decode and seek through the file. Try MP4 or WebM up to 45 seconds and 250 MiB.

1. MediaPipe Pose Landmarker Lite estimates body landmarks at 10 Hz. SweepFix rejects low-confidence and degenerate directions. The display reports how many samples survived in the longest gap-free run. At least three consecutive samples are needed.
2. The shoulder line and torso define a body frame. Each upper arm and forearm becomes a unit vector in that frame. The solver scales these to the robot link lengths and fits elbow and wrist positions using constrained inverse kinematics.
3. **Allow pose edits** can change joint values at any frame while keeping timestamps. An optional wrist refinement pass tries to reduce tracking error within the same limits. Both the edit and the refinement must pass the modeled interval check for their results to be used. If the refinement fails, a verified edit can still be used.
4. Scrub the timeline and compare both views against the source. Check wrist error against **estimated** targets. Collision correction can move a wrist away from the intended task. No finger state, wrist orientation, object pose or force is measured.

A front-facing camera, good light and unoccluded arms help. Mirroring the source can exchange sides. A monocular detector can estimate incorrect depth. Missing clock intervals, fast motion and near-singular poses can make the motion unusable. A speed-constrained solution may require larger changes than allowed. The app withholds a result if the checks fail.

## Repeat the fit offline

In the model details, select **Arm directions** to save the observations without images. The JSON is an array. Each entry contains `t` in seconds, `left` and `right`. Each arm holds two XYZ vectors in order from shoulder to elbow and elbow to wrist. Axes point forward, left and up.

```sh
node bin/sweepfix.js retarget directions.json --out trial
node bin/sweepfix.js scan trial/result.csv
```

Use the same settings on both sides. Browser and Node floating-point differences can change the optimizer's path. The CLI can also use `--model robot.json --rig rig.json`. Supply three ordered link names in each of `left` and `right` for shoulder, elbow and wrist. Set `seed` to a feasible joint vector in model order and `locked` to an array of joint names. Lock shared joints. Active chains need rotary joints. The [OpenArm rig](../src/retarget.js) shows the format.

## Local model

Files and image frames stay on this device. The camera opens only on request, without audio. For video processing the app loads the MediaPipe runtime from its own origin and by default requests [the float16 Lite model, revision 1](https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task) from Google. This sends normal connection metadata to Google. The loader verifies the SHA-256 digest before use.

To keep the runtime local, download that model once, save it as `pose.task` outside the project and run the following from a checkout with dependencies installed.

```sh
SWEEPFIX_MODEL=/path/to/pose.task npm run dev
```

This build copies the weights to `dist/vision/pose.task` for local use. Open [localhost](http://127.0.0.1:4173/). The expected digest is `59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a`.

## Browser checks

We used two [TensorFlow.js pose detection fixtures](https://github.com/tensorflow/tfjs-models/tree/c731b9ebbd6f4c9e8bf99b0df76bbdbf9c25b07f/pose-detection/test_data) as actual file inputs in Chromium on Linux ARM64. The test used 5 mm margin, 0.5 rad maximum edit and declared speed caps. The videos are not distributed here. We converted each MP4 locally to WebM with the same command, substituting its filename.

```sh
ffmpeg -i pose_1.mp4 -an -vcodec libvpx-vp9 -crf 26 -b:v 0 -speed 7 -deadline realtime -threads 4 pose_1.webm
```

| Clip | Samples used | Raw poses violating margin | Before | After |
| --- | ---: | ---: | ---: | ---: |
| pose_1 | 40/40 | 6 | 7.6 mm | 0.5 mm |
| pose_squats | 130/130 | 72 | 9.3 mm | 32.4 mm |

Before and after are the displayed median wrist residuals over both wrists and all retained frames, relative to targets inferred from the same clip. These are **two integration checks**, without motion capture ground truth. The second clip illustrates a real tradeoff. The modeled path cleared, while the wrist fit got worse. Results can vary by browser, codec and platform. For a controlled experiment with known targets, see [the synthetic test](retarget-benchmark.md).
