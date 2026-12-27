import { PoseLandmarker } from "@mediapipe/tasks-vision";

const modelURL =
  "https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_lite/float16/1/pose_landmarker_lite.task";
const modelHash =
  "59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a";
let model;
async function weights() {
  if (model) return model;
  if (!globalThis.crypto?.subtle)
    throw new Error(
      "Open SweepFix over HTTPS or on localhost to verify the model",
    );
  const url = globalThis.SWEEPFIX_LOCAL_MODEL ? "./vision/pose.task" : modelURL;
  const response = await fetch(url, {
    credentials: "omit",
    referrerPolicy: "no-referrer",
  });
  if (!response.ok)
    throw new Error(
      "Cannot load the pose model. Check your connection or use the local model build.",
    );
  const bits = new Uint8Array(await response.arrayBuffer());
  const sum = new Uint8Array(await crypto.subtle.digest("SHA-256", bits));
  if (
    Array.from(sum, (n) => n.toString(16).padStart(2, "0")).join("") !==
    modelHash
  )
    throw new Error("Unexpected pose model bytes");
  model = bits;
  return model;
}

async function tracker() {
  const url = (path) => new URL("./vision/" + path, document.baseURI).href;
  const wasm = {
    wasmLoaderPath: url("vision_wasm_internal.js"),
    wasmBinaryPath: url("vision_wasm_internal.wasm"),
  };
  return PoseLandmarker.createFromOptions(wasm, {
    baseOptions: { modelAssetBuffer: await weights(), delegate: "CPU" },
    runningMode: "VIDEO",
    numPoses: 1,
    minPoseDetectionConfidence: 0.45,
    minTrackingConfidence: 0.45,
  });
}

function waitFor(video, event, init) {
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => failure(), 12000);
    function cleanup() {
      clearTimeout(timer);
      video.removeEventListener(event, done);
      video.removeEventListener("error", failure);
    }
    function done() {
      cleanup();
      resolve();
    }
    function failure() {
      cleanup();
      reject(
        new Error(
          "This browser could not read the clip. Try a short MP4 or WebM file.",
        ),
      );
    }
    video.addEventListener(event, done);
    video.addEventListener("error", failure);
    try {
      init();
    } catch (err) {
      cleanup();
      reject(err);
    }
  });
}
export async function openVideo(video, src) {
  video.playsInline = true;
  video.muted = true;
  video.preload = "auto";
  await waitFor(video, "loadeddata", () => {
    video.src = src;
    video.load();
  });
  // MediaRecorder WebM can lack a duration until the demuxer sees EOF.
  if (!Number.isFinite(video.duration)) {
    await waitFor(video, "seeked", () => {
      video.currentTime = 1e6;
    });
    await waitFor(video, "seeked", () => {
      video.currentTime = 0;
    });
  }
}

export async function extract(
  video,
  {
    bodyDirections,
    rate = 10,
    onProgress = () => {},
    cancelled = () => false,
  } = {},
) {
  if (
    !Number.isFinite(video.duration) ||
    video.duration <= 0 ||
    video.duration > 45
  )
    throw new Error("Choose a clip up to 45 seconds");
  if (!Number.isFinite(rate) || rate < 1 || rate > 30)
    throw new Error("Choose a rate from 1 to 30 Hz");
  const task = await tracker(),
    rows = [],
    missing = [];
  const n = Math.ceil(video.duration * rate);
  try {
    video.pause();
    for (let i = 0; i < n; i++) {
      if (cancelled()) throw new Error("Video import cancelled");
      const t = i / rate;
      if (Math.abs(video.currentTime - t) > 1e-5)
        await waitFor(video, "seeked", () => {
          video.currentTime = t;
        });
      if (Math.abs(video.currentTime - t) > 0.25 / rate)
        throw new Error(
          "Video seeking did not advance to the requested frame. Try a local WebM or MP4.",
        );
      const result = task.detectForVideo(video, Math.round(t * 1000));
      const keypoints = result.worldLandmarks?.[0];
      const points = result.landmarks?.[0];
      if (keypoints && points) {
        try {
          const pose = bodyDirections(keypoints);
          const xy = [11, 12, 13, 14, 15, 16, 23, 24].map((k) => [
            points[k].x,
            points[k].y,
          ]);
          rows.push({ t, ...pose, xy });
        } catch (error) {
          if (!(error instanceof RangeError)) throw error;
          missing.push(t);
        }
      } else missing.push(t);
      onProgress(i + 1, n);
    }
  } finally {
    task.close();
  }
  if (rows.length < 3)
    throw new Error(
      "Too few confident frames. Face the camera and keep both arms and hips visible.",
    );
  return { rows, missing, total: n };
}

export function longestRun(tracked, rate = 10) {
  let best = [],
    run = [];
  for (const row of tracked.rows) {
    if (run.length && row.t - run.at(-1).t > 1.51 / rate) run = [];
    run.push(row);
    if (run.length > best.length) best = run;
  }
  if (best.length < 3)
    throw new Error(
      "No continuous tracked motion. Keep both shoulders, wrists and hips visible.",
    );
  return best;
}
