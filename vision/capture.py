"""Single-slot USB capture and paced, repeatable offline inputs."""
import math
import sys
import threading
import time

import cv2
import numpy as np


def synthetic_frame(index, width=640, height=480, color="red"):
    """Deterministic image stream with clutter and a short occlusion."""
    image = np.zeros((height, width, 3), np.uint8)
    if not 65 <= index % 150 < 75:
        x = round(width * (.5 + .18 * math.sin(.06 * index)))
        y = round(height * (.5 + .14 * math.cos(.04 * index)))
        bgr = (0, 0, 255) if color == "red" else (0, 255, 0)
        cv2.circle(image, (x, y), 13, bgr, -1)
        cv2.circle(image, (12, 12), 3, bgr, -1)
    return image


class Latest:
    """One producer owns VideoCapture. The consumer never waits on camera I/O."""
    def __init__(self, capture):
        self.capture = capture
        self._ready = threading.Condition()
        self._slot = self._error = self._release_error = None
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    def _run(self):
        try:
            index = 0
            while not self._stop.is_set():
                ok, frame = self.capture.read()
                captured = time.monotonic()
                if not ok or frame is None:
                    raise OSError("USB capture failed")
                with self._ready:
                    if self._stop.is_set():
                        break
                    self._slot = index, captured, frame
                    self._ready.notify()
                index += 1
        except Exception as exc:
            with self._ready:
                self._error = exc
                self._ready.notify()
        finally:
            try:
                self.capture.release()
            except Exception as exc:
                self._release_error = exc

    def take(self, timeout=.005):
        with self._ready:
            self._ready.wait_for(
                lambda: self._stop.is_set() or self._slot is not None or self._error is not None,
                timeout=timeout)
            if self._stop.is_set():
                raise RuntimeError("Camera is closed")
            if self._error is not None:
                raise self._error
            result, self._slot = self._slot, None
            return result

    def close(self):
        with self._ready:
            self._stop.set()
            self._slot = None
            self._ready.notify_all()
        self._worker.join(timeout=.5)
        if self._worker.is_alive():
            raise TimeoutError("Camera worker did not stop; release unconfirmed")
        if self._release_error is not None:
            raise OSError("Camera release failed") from self._release_error


def camera(index, width, height, fps):
    # Original USB/V4L2 preference, with default backend fallback.
    backends = [(index, cv2.CAP_V4L2), (index,)] if sys.platform.startswith("linux") else [(index,)]
    for args in backends:
        cap = cv2.VideoCapture(*args)
        try:
            if cap.isOpened():
                for prop, value in [(cv2.CAP_PROP_FRAME_WIDTH, width),
                                    (cv2.CAP_PROP_FRAME_HEIGHT, height),
                                    (cv2.CAP_PROP_FPS, fps), (cv2.CAP_PROP_BUFFERSIZE, 1)]:
                    cap.set(prop, value)
                return Latest(cap)
        except BaseException:
            cap.release()
            raise
        cap.release()
    raise OSError(f"Cannot open USB camera {index}")


def replay(opts):
    """Retain every offline input. Pacing never feeds a physical UART."""
    cap = None
    fps = opts.fps
    if opts.source == "video":
        cap = cv2.VideoCapture(str(opts.video))
        if not cap.isOpened():
            cap.release()
            raise OSError("Cannot open video")
        reported = cap.get(cv2.CAP_PROP_FPS)
        if math.isfinite(reported) and reported > 0:
            fps = reported
    try:
        i, start = 0, time.monotonic()
        while True:
            if not opts.fast:
                time.sleep(max(0, start + i / fps - time.monotonic()))
            if cap is None:
                frame = synthetic_frame(i, opts.width, opts.height, opts.color)
            else:
                ok, frame = cap.read()
                if not ok:
                    if i == 0:
                        raise OSError("Video contains no decodable frames")
                    return
            yield i, time.monotonic(), frame, i / fps
            i += 1
    finally:
        if cap is not None:
            cap.release()
