"""Calibrate from saved checkerboards, then register axis signs using a fixed point."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from .pipeline import Camera


def calibrate(paths, columns, rows, square_mm):
    if min(columns, rows) < 3 or not np.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("Check inner corner counts and square size")
    grid = np.zeros((columns * rows, 3), np.float32)
    grid[:, :2] = np.mgrid[:columns, :rows].T.reshape(-1, 2) * square_mm
    views: list[np.ndarray] = []
    size = None
    for path in sorted(set(Path(p).resolve() for p in paths)):
        image = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"Unreadable image {path.name}")
        if size and image.shape[::-1] != size:
            raise ValueError("Mixed calibration image resolutions")
        size = image.shape[::-1]
        ok, corners = cv2.findChessboardCornersSB(image, (columns, rows))
        if ok and not any(np.array_equal(corners, old) for old in views):
            views.append(corners)
    if size is None or len(views) < 8:
        raise ValueError(f"Only {len(views)} checkerboards found, need at least 8 different views")
    rms, K, D, rs, ts = cv2.calibrateCamera([grid] * len(views), views, size, None, None)
    Camera(size[0], size[1], K, D)
    residuals = []
    for v, r, t in zip(views, rs, ts):
        projected, _ = cv2.projectPoints(grid, r, t, K, D)
        residuals.append(float(np.sqrt(np.mean(np.sum((v - projected) ** 2, axis=2)))))
    return dict(source="calibrated", width=size[0], height=size[1],
                K=K.tolist(), distortion=D.ravel().tolist(), axis_map=None,
                rms_px=rms, per_view_rms_px=residuals, views=len(views))


def register(camera, center, yaw, pitch, steps):
    """Estimate angular Jacobian from two measured rotations about the same pose."""
    if camera.synthetic:
        raise ValueError("Cannot register hardware with simulation intrinsics")
    if not all(.2 <= abs(s) <= 10 for s in steps):
        raise ValueError("Use measured local camera rotations of 0.2 to 10 degrees")
    if not all(0 <= p[i] < camera.size[i] for p in (center, yaw, pitch) for i in (0, 1)):
        raise ValueError("Point outside calibration resolution")
    a = camera.angles([center, yaw, pitch])
    slopes = -(a[1:] - a[0]).T / np.asarray(steps)
    if not np.isfinite(slopes).all() or np.linalg.cond(slopes) > 2:
        raise ValueError("Insufficient or collinear marker motion")
    mapping = np.linalg.inv(slopes)
    Camera(camera.size[0], camera.size[1], camera.K, camera.dist, mapping)
    return mapping


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    tasks = parser.add_subparsers(dest="task", required=True)
    intrinsic = tasks.add_parser("intrinsics")
    intrinsic.add_argument("images", nargs="+", type=Path)
    intrinsic.add_argument("--corners", type=int, nargs=2, default=(9, 6), metavar=("COLS", "ROWS"))
    intrinsic.add_argument("--square-mm", type=float, required=True)
    axis = tasks.add_parser("axes")
    axis.add_argument("input", type=Path)
    for name in ("center", "yaw", "pitch", "steps"):
        axis.add_argument("--" + name, type=float, nargs=2, required=True)
    for sub in (axis, intrinsic):
        sub.add_argument("--out", required=True, type=Path)
    args = parser.parse_args(argv)
    if args.task == "intrinsics":
        data = calibrate(args.images, args.corners[0], args.corners[1], args.square_mm)
    else:
        camera = Camera.load(args.input)
        data = json.loads(args.input.read_text(encoding="utf-8"))
        data["axis_map"] = register(camera, args.center, args.yaw, args.pitch, args.steps).tolist()
        data["axis_check"] = dict(center=args.center, yaw=args.yaw, pitch=args.pitch, steps=args.steps)
    encoded = json.dumps(data, indent=2, allow_nan=False)
    with args.out.open("x", encoding="utf-8") as f:
        f.write(encoded + "\n")
    print(encoded)


if __name__ == "__main__":
    main()
