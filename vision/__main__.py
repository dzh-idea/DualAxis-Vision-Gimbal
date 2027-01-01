"""Raspberry Pi camera, offline replay and explicit MCU session entry point."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import math
import os
from pathlib import Path
import sys
import time

import cv2

from . import capture
from .link import Link, open_port
from .pipeline import Camera, Pipeline
from .record import Recorder


MOTION = ("track", "hold", "scan", "endurance", "rotate")
ONESHOT = ("stop", "clear", "disarmed")


def parse(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", choices=("synthetic", "video", "camera", "none"))
    p.add_argument("--camera", type=int, default=0)
    p.add_argument("--video", type=Path)
    p.add_argument("--calibration", type=Path)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=float, default=25)
    p.add_argument("--color", choices=("red", "green"), default="red")
    p.add_argument("--aim", type=float, nargs=2, metavar=("U", "V"))
    p.add_argument("--min-area", type=float, default=250)
    p.add_argument("--confidence", type=float, default=.60)
    p.add_argument("--gate", type=float, default=65)
    p.add_argument("--hold", type=float, default=.25, help="Blob association memory in seconds")
    p.add_argument("--tau", type=float, default=.045, help="Center EMA time constant in seconds")
    p.add_argument("--frames", type=int, help="Number of processed frames")
    p.add_argument("--seconds", type=float, help="Session time limit including prepositioning")
    p.add_argument("--preview", action="store_true", help="Requires GUI-enabled OpenCV")
    p.add_argument("--save-video", action="store_true")
    p.add_argument("--fast", action="store_true", help="Unpaced offline replay")
    p.add_argument("--out", type=Path, help="New log directory")
    p.add_argument("--port", help="Dedicated Pi-to-MCU UART only")
    p.add_argument("--mode", default="dry_run", choices=("dry_run",) + MOTION + ONESHOT)
    p.add_argument("--arm", action="store_true", help="Explicit request for a motion mode")
    a = p.parse_args(argv)
    if a.source is None:
        a.source = "none" if a.port else "synthetic"
    if a.mode != "dry_run" and not a.port:
        p.error("MCU modes require --port")
    if a.arm != (a.mode in MOTION):
        p.error("Motion modes require explicit --arm, omit it for nonmotion modes")
    if a.mode in ONESHOT and a.source != "none":
        p.error("Use --source none for a single command")
    if a.source == "none" and (not a.port or a.frames or a.preview or a.save_video):
        p.error("UART-only sessions do not use images")
    if a.mode == "track" and (a.source != "camera" or not a.calibration):
        p.error("TRACK requires real camera and measured axis calibration")
    if a.source in ("synthetic", "video") and a.port:
        p.error("Offline inputs cannot open a physical UART")
    if a.source == "synthetic" and a.calibration:
        p.error("Do not mix synthetic inputs and measured calibration")
    if (a.source == "video") != bool(a.video):
        p.error("Use --source video together with --video FILE")
    if a.fast and a.source not in ("synthetic", "video"):
        p.error("--fast is for offline replay only")
    limits = (a.width, a.height, a.fps, a.frames, a.seconds)
    if not all(x is None or (x > 0 and math.isfinite(x)) for x in limits):
        p.error("Image dimensions, FPS, frame count and duration must be positive")
    if a.source == "synthetic" and not a.frames and not a.seconds:
        a.frames = 150
    if a.preview:
        gui = getattr(cv2, "currentUIFramework", lambda: "unknown")()
        if not gui or (sys.platform.startswith("linux") and not (
                os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))):
            p.error("Preview requires a desktop and GUI OpenCV. Omit --preview for headless runs.")
    if a.out is None:
        a.out = Path("runs") / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    return a


def pipeline(a):
    options = dict(width=a.width, height=a.height, aim=a.aim, color=a.color,
                   min_area=a.min_area, gate_px=a.gate, hold_s=a.hold, tau_s=a.tau,
                   confidence=a.confidence)
    if a.source == "synthetic":
        return Pipeline.synthetic(**options)
    model = Camera.load(a.calibration) if a.calibration else None
    if a.mode == "track" and (model is None or model.axis is None):
        raise ValueError("TRACK requires measured intrinsics and axis map")
    return Pipeline(camera=model, **options)


def preview(image, row):
    view = image.copy()
    x, y = round(row["aim_u"]), round(row["aim_v"])
    cv2.drawMarker(view, (x, y), (255, 255, 255), cv2.MARKER_CROSS, 24, 2)
    text = f"#{row['frame_id']} {row['reason']}"
    if row["du"] is not None:
        xy = round(row["raw_u"]), round(row["raw_v"])
        cv2.circle(view, xy, 6, (0, 255, 255), 2)
        cv2.line(view, (x, y), xy, (0, 255, 255))
        text += f"  dx={row['du']:+.1f} dy={row['dv']:+.1f} px"
    cv2.putText(view, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2)
    cv2.imshow("Gimbal | q to stop", view)
    return (cv2.waitKey(1) & 255) in (ord("q"), 27)


def run(a):
    process = None if a.source == "none" else pipeline(a)
    count = 0
    with ExitStack() as stack:
        log = Recorder(a.out, a)
        stack.callback(log.close)
        live = offline = first = None
        if a.preview:
            stack.callback(cv2.destroyAllWindows)
        if a.source == "camera":
            if process is None:
                raise RuntimeError("Missing live camera pipeline")
            live = capture.camera(a.camera, a.width, a.height, a.fps)
            stack.callback(live.close)
            first = live.take(3.)
            if first is None:
                raise TimeoutError("No camera frame at startup")
            if first[2].shape[:2] != (a.height, a.width):
                raise ValueError("Camera resolution does not match requested size")
            if a.mode == "track":
                check = process.process(first[2], first[0], first[1])
                log("vision", check)
                if a.save_video:
                    log("video", first[2])
                if not check["valid"]:
                    raise RuntimeError("TRACK preflight needs a fresh, confident target")
                first = None
        elif a.source != "none":
            offline = capture.replay(a)
            stack.callback(offline.close)
        link = None
        if a.port:
            port = open_port(a.port)
            stack.callback(port.close)
            link = Link(port, log)
            if a.mode not in ONESHOT:
                stack.callback(link.stop)  # before video teardown, log flush or port close
            link.begin(a.mode)
            if a.mode in ONESHOT:
                print(f"{a.mode} acknowledged")
                return
        start = last_frame = time.monotonic()
        while a.seconds is None or time.monotonic() - start < a.seconds:
            if link:
                link.poll()
                if link.finished:
                    break
            if live:
                sample, first = (first if first is not None else live.take()), None
                if sample is None:
                    if time.monotonic() - last_frame > .24:
                        raise TimeoutError("Camera stalled")
                    continue
            elif offline:
                sample = next(offline, None)
                if sample is None:
                    break
            else:
                time.sleep(.003)
                continue
            if process is None:
                raise RuntimeError("Missing image pipeline")
            frame_id, last_frame, image = sample[:3]
            media_time = sample[3] if offline else None
            row = process.process(image, frame_id, last_frame, scene_s=media_time)
            if offline:
                row["media_s"] = media_time
            if link:
                link.target(row)
            log("vision", row)
            count += 1
            if a.save_video:
                log("video", image)
            if a.preview and preview(image, row):
                break
            if a.frames and count >= a.frames:
                break
        if link and a.mode in ("scan", "endurance", "rotate") and not link.finished:
            raise RuntimeError("Session ended before MCU completion. Check the telemetry log.")
    print(f"Processed {count} frames. Session logs in {a.out}")


def main(argv=None):
    try:
        run(parse(argv))
    except KeyboardInterrupt:
        print("Interrupted", file=sys.stderr)
        return 130
    except (OSError, ValueError, RuntimeError, KeyError, cv2.error) as exc:
        print(f"Stopped. {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
