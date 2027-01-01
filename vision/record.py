"""Bounded, asynchronous session logs. Overflow terminates the run."""
import csv
import json
from pathlib import Path
import queue
import threading
import time

import cv2


class Recorder:
    def __init__(self, directory, opts):
        self.path = Path(directory)
        self.path.mkdir(parents=True, exist_ok=False)
        self.opts = opts
        self._queue: queue.Queue = queue.Queue(maxsize=64)
        self._state = threading.Lock()
        self._closed = False
        self._failure = None
        metadata = dict(source=opts.source, mode=opts.mode, width=opts.width, height=opts.height,
                        color=opts.color, fps_requested=opts.fps, fast=opts.fast,
                        aim=opts.aim, min_area=opts.min_area, min_confidence=opts.confidence,
                        gate_px=opts.gate, hold_s=opts.hold, tau_s=opts.tau,
                        start_monotonic_s=time.monotonic(), uart=bool(opts.port))
        if opts.calibration:
            metadata["calibration"] = json.loads(opts.calibration.read_text(encoding="utf-8"))
        (self.path / "session.json").write_text(
            json.dumps(metadata, allow_nan=False, indent=2) + "\n", encoding="utf-8")
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def __call__(self, stream, item):
        with self._state:
            if self._closed:
                raise OSError("Session recorder already closed")
            self._enqueue(stream, item)

    def _enqueue(self, stream, item):
        if self._failure is not None:
            raise OSError("Session recorder failed") from self._failure
        # Keep the image source identifiable if vision.csv is copied without
        # its session metadata. A recorded video is always an offline input.
        if stream == "vision":
            item = dict(item, source=self.opts.source)
        try:
            if self.opts.source in ("synthetic", "video"):
                self._queue.put((stream, item), timeout=5)
            else:
                self._queue.put_nowait((stream, item))
        except queue.Full as exc:
            raise OSError("Session log queue overflow") from exc

    def _run(self):
        files, writers = {}, {}
        video = None
        try:
            last_flush = time.monotonic()
            while True:
                entry = self._queue.get()
                if entry is None:
                    break
                stream, item = entry
                if stream == "video":
                    if video is None:
                        video = cv2.VideoWriter(
                            str(self.path / "capture.avi"), cv2.VideoWriter.fourcc(*"MJPG"),
                            self.opts.fps, (self.opts.width, self.opts.height))
                        if not video.isOpened():
                            raise OSError("Cannot open MJPG writer")
                    video.write(item)
                    continue
                if stream not in files:
                    suffix = ".jsonl" if stream == "link" else ".csv"
                    files[stream] = (self.path / (stream + suffix)).open(
                        "x", newline="", encoding="utf-8")
                    if stream != "link":
                        writers[stream] = csv.DictWriter(files[stream], fieldnames=list(item))
                        writers[stream].writeheader()
                if stream == "link":
                    files[stream].write(json.dumps(item, allow_nan=False) + "\n")
                else:
                    writers[stream].writerow(item)
                if time.monotonic() - last_flush >= 1:
                    for file in files.values():
                        file.flush()
                    last_flush = time.monotonic()
        except Exception as exc:
            self._failure = exc
        finally:
            try:
                if video is not None:
                    video.release()
                for file in files.values():
                    file.close()
            except Exception as exc:
                self._failure = exc

    def close(self):
        with self._state:
            if not self._closed and self._thread.is_alive():
                try:
                    self._queue.put(None, timeout=5)
                except queue.Full as exc:
                    raise OSError("Session log could not drain") from exc
            self._closed = True
        self._thread.join(timeout=10)
        if self._failure is not None or self._thread.is_alive():
            raise OSError("Incomplete session log") from self._failure
