// A user gesture opens a local, video-only stream. Nothing is persisted.
export function camera({ preview, start, finish, cancel, ready, status }) {
  let live = null,
    recording = null,
    chunks = [],
    generation = 0,
    timer = 0,
    stopTimer = 0;
  function release() {
    clearInterval(timer);
    clearTimeout(stopTimer);
    if (live) live.getTracks().forEach((track) => track.stop());
    live = null;
    recording = null;
    preview.srcObject = null;
    preview.hidden = true;
    start.disabled = false;
    finish.hidden = true;
  }
  function discard() {
    generation++;
    if (recording?.state === "recording") recording.stop();
    chunks = [];
    release();
  }
  cancel.addEventListener("close", discard);
  window.addEventListener("pagehide", discard);
  finish.onclick = () => {
    if (recording?.state === "recording") recording.stop();
  };
  start.onclick = async () => {
    if (start.disabled) return;
    start.disabled = true;
    const run = ++generation;
    try {
      if (!navigator.mediaDevices?.getUserMedia || !window.MediaRecorder)
        throw new Error(
          "Camera recording requires HTTPS or localhost and a browser with MediaRecorder support.",
        );
      const stream = await navigator.mediaDevices.getUserMedia({
        video: {
          facingMode: "user",
          width: { ideal: 768 },
          height: { ideal: 576 },
        },
        audio: false,
      });
      if (run !== generation) {
        stream.getTracks().forEach((t) => t.stop());
        return;
      }
      live = stream;
      preview.hidden = false;
      preview.srcObject = stream;
      preview.muted = true;
      await preview.play();
      if (run !== generation) return;
      chunks = [];
      const rec = (recording = new MediaRecorder(stream));
      rec.ondataavailable = (e) => {
        if (run === generation && e.data.size) chunks.push(e.data);
      };
      rec.onerror = () => {
        if (run === generation) {
          discard();
          status("Recording failed. Select a video file instead.");
        }
      };
      rec.onstop = () => {
        if (run !== generation) return;
        const file = new File(chunks, "camera-motion", { type: rec.mimeType });
        chunks = [];
        release();
        if (file.size) ready(file);
        else status("No recorded frames.");
      };
      const now = performance.now();
      status(
        "Recording for 8 seconds. Keep shoulders, wrists and hips visible.",
      );
      finish.hidden = false;
      rec.start();
      timer = setInterval(() => {
        status(
          "Recording · " +
            Math.max(0, 8 - Math.floor((performance.now() - now) / 1000)) +
            " s remaining",
        );
      }, 300);
      stopTimer = setTimeout(() => finish.click(), 8000);
    } catch (error) {
      if (run === generation) {
        discard();
        status(error.message || "Camera unavailable.");
      }
    }
  };
  return discard;
}
