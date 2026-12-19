"""Camera calibration from a GCS recording (or any video) of a printed checkerboard -> ROS camera_info YAML.

    python3 -m pawn_slam.tools.calibrate_camera <session dir or video> -o tello1.yaml [--square-mm 25] [--cols 9 --rows 6]

Pipeline: read every ``--step``-th frame, find the inner corners (``findChessboardCornersSB``), drop blurry
views, keep up to ``--max-views`` views that differ most from each other (farthest-point sampling on the
corner positions), calibrate with the plumb_bob model (k1, k2, p1, p2; k3 fixed at 0 unless ``--free-k3``), drop views whose reprojection
error is far above the rest, calibrate again, write the YAML that ``PinholeCamera.from_yaml`` loads.

k3 is fixed by default: on the Tello's narrow (~55 deg) video FOV a free k3 fits the observed corners no
better, but bends the image corners, where a hand-held board rarely reaches, by tens of pixels.
"""
from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


@dataclass
class Calibration:
    width: int
    height: int
    K: np.ndarray
    D: np.ndarray            # k1, k2, p1, p2, k3
    rms: float               # overall reprojection RMS, pixels
    view_errors: np.ndarray  # per-view RMS, pixels
    view_frames: list        # frame index of every view used
    std_K: np.ndarray        # 1-sigma of fx, fy, cx, cy
    coverage: np.ndarray     # 3x3 grid: fraction of cells hit by corners


def board_points(cols: int, rows: int, square: float) -> np.ndarray:
    """Inner-corner coordinates on the board plane (z = 0), row-major as OpenCV returns them."""
    g = np.zeros((rows * cols, 3), np.float32)
    g[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return g


def detect(gray: np.ndarray, cols: int, rows: int, max_blur: float) -> np.ndarray | None:
    """Inner corners (N, 2) or None when the board is not found or too blurry."""
    ok, corners = cv2.findChessboardCornersSB(gray, (cols, rows), flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok:
        return None
    if max_blur > 0:
        # average width of the black-to-white edge transitions, pixels: grows with motion/focus blur
        sharp, _ = cv2.estimateChessboardSharpness(gray, (cols, rows), corners)
        if sharp[0] > max_blur:
            return None
    return corners.reshape(-1, 2)


def read_detections(video: Path, cols: int, rows: int, step: int, max_blur: float, log=print):
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise SystemExit(f"cannot open {video}")
    size, dets, n, found = None, [], 0, 0
    i = -1
    while True:
        ok = cap.grab()
        if not ok:
            break
        i += 1
        if i % step:
            continue
        ok, frame = cap.retrieve()
        if not ok:
            break
        n += 1
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        c = detect(gray, cols, rows, max_blur)
        if c is not None:
            dets.append((i, c))
        if n % 100 == 0:
            log(f"  read {n} frames, {len(dets)} usable boards")
    cap.release()
    if size is None:
        raise SystemExit(f"no frames in {video}")
    return size, dets, n


def select_views(dets: list, max_views: int) -> list:
    """Farthest-point sampling on the corner positions: spreads the views over position, size and tilt."""
    if len(dets) <= max_views:
        return dets
    X = np.stack([c.ravel() for _, c in dets])
    chosen = [int(np.argmin(np.linalg.norm(X - X.mean(0), axis=1)))]
    d = np.linalg.norm(X - X[chosen[0]], axis=1)
    while len(chosen) < max_views:
        k = int(np.argmax(d))
        chosen.append(k)
        d = np.minimum(d, np.linalg.norm(X - X[k], axis=1))
    return [dets[k] for k in sorted(chosen)]


def _calibrate(obj, img, size, flags):
    rms, K, D, rvecs, tvecs, std_in, _, per_view = cv2.calibrateCameraExtended(obj, img, size, None, None, flags=flags)
    return rms, K, D.ravel()[:5], per_view.ravel(), std_in.ravel()[:4]


def calibrate(size, views: list, cols: int, rows: int, square: float, outlier_factor: float = 3.0,
              free_k3: bool = False, log=print) -> Calibration:
    if len(views) < 8:
        raise SystemExit(f"only {len(views)} usable views; need at least 8 (show the board from more angles)")
    P = board_points(cols, rows, square)
    obj = [P] * len(views)
    img = [c.astype(np.float32).reshape(-1, 1, 2) for _, c in views]
    flags = 0 if free_k3 else cv2.CALIB_FIX_K3
    rms, K, D, errs, std = _calibrate(obj, img, size, flags)
    limit = max(outlier_factor * float(np.median(errs)), 0.5)
    keep = errs <= limit
    if not keep.all() and keep.sum() >= 8:
        log(f"  dropping {int((~keep).sum())} views with reprojection error > {limit:.2f} px")
        views = [v for v, k in zip(views, keep) if k]
        img = [m for m, k in zip(img, keep) if k]
        rms, K, D, errs, std = _calibrate([P] * len(views), img, size, flags)
    w, h = size
    allc = np.concatenate([c for _, c in views])
    cells = np.zeros((3, 3))
    for x, y in allc:
        cells[min(int(3 * y / h), 2), min(int(3 * x / w), 2)] = 1
    return Calibration(w, h, K, D, float(rms), errs, [f for f, _ in views], std, cells)


def camera_info_yaml(cal: Calibration, name: str) -> str:
    K, D = cal.K, cal.D
    P = np.hstack([K, np.zeros((3, 1))])

    def row(a):
        return "[" + ", ".join(f"{float(v):.8g}" for v in np.ravel(a)) + "]"

    return (
        f"image_width: {cal.width}\n"
        f"image_height: {cal.height}\n"
        f"camera_name: {name}\n"
        f"camera_matrix:\n  rows: 3\n  cols: 3\n  data: {row(K)}\n"
        f"distortion_model: plumb_bob\n"
        f"distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: {row(D)}\n"
        f"rectification_matrix:\n  rows: 3\n  cols: 3\n  data: {row(np.eye(3))}\n"
        f"projection_matrix:\n  rows: 3\n  cols: 4\n  data: {row(P)}\n"
        f"# calibrate_camera: {len(cal.view_frames)} views, reprojection RMS {cal.rms:.3f} px\n"
    )


def report(cal: Calibration) -> str:
    fx, fy, cx, cy = cal.K[0, 0], cal.K[1, 1], cal.K[0, 2], cal.K[1, 2]
    hfov = np.degrees(2 * np.arctan(cal.width / (2 * fx)))
    vfov = np.degrees(2 * np.arctan(cal.height / (2 * fy)))
    sx, sy, scx, scy = cal.std_K
    lines = [
        f"views used        {len(cal.view_frames)}",
        f"reprojection RMS  {cal.rms:.3f} px   (per view: median {np.median(cal.view_errors):.3f}, max {cal.view_errors.max():.3f})",
        f"fx, fy            {fx:.2f} ± {sx:.2f}, {fy:.2f} ± {sy:.2f}",
        f"cx, cy            {cx:.2f} ± {scx:.2f}, {cy:.2f} ± {scy:.2f}   (image center {cal.width / 2:.0f}, {cal.height / 2:.0f})",
        f"k1 k2 p1 p2 k3    {' '.join(f'{v:+.5f}' for v in cal.D)}",
        f"FOV h x v         {hfov:.1f} x {vfov:.1f} deg",
        "corner coverage   (3x3 image grid, 1 = corners seen there)",
        *("                  " + " ".join(str(int(v)) for v in r) for r in cal.coverage),
    ]
    return "\n".join(lines)


def resolve_video(src: Path) -> Path:
    if src.is_dir():
        v = src / "video.mp4"
        if not v.exists():
            raise SystemExit(f"{src} has no video.mp4")
        return v
    return src


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("source", type=Path, help="GCS session folder (uses its video.mp4) or a video file")
    ap.add_argument("-o", "--output", type=Path, required=True, help="camera_info YAML to write")
    ap.add_argument("--cols", type=int, default=9, help="inner corners per row (default 9)")
    ap.add_argument("--rows", type=int, default=6, help="inner corners per column (default 6)")
    ap.add_argument("--square-mm", type=float, default=25.0, help="square edge, mm (default 25)")
    ap.add_argument("--step", type=int, default=3, help="use every N-th frame (default 3)")
    ap.add_argument("--max-views", type=int, default=60, help="views kept for calibration (default 60)")
    ap.add_argument("--max-blur", type=float, default=3.0,
                    help="drop views whose edge sharpness is worse than this, px (0 = off; default 3)")
    ap.add_argument("--free-k3", action="store_true", help="also estimate k3 (default: fixed at 0)")
    ap.add_argument("--name", default="tello", help="camera_name in the YAML (default tello)")
    ap.add_argument("--undistort-preview", type=Path,
                    help="also write a JPEG: a used frame, original | undistorted (straight edges should look straight)")
    a = ap.parse_args(argv)

    video = resolve_video(a.source)
    print(f"reading {video}")
    size, dets, n = read_detections(video, a.cols, a.rows, a.step, a.max_blur)
    print(f"{len(dets)} of {n} frames read have a sharp {a.cols}x{a.rows} board")
    views = select_views(dets, a.max_views)
    cal = calibrate(size, views, a.cols, a.rows, a.square_mm / 1000.0, free_k3=a.free_k3)
    print(report(cal))
    if cal.coverage.min() == 0:
        print("WARNING: some image regions have no corners; record again moving the board into every corner")
    if cal.rms > 1.0:
        print("WARNING: reprojection RMS above 1 px; check that the board is flat and the frames sharp")
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(camera_info_yaml(cal, a.name), "utf-8")
    print(f"wrote {a.output}")

    if a.undistort_preview:
        cap = cv2.VideoCapture(str(video))
        cap.set(cv2.CAP_PROP_POS_FRAMES, cal.view_frames[len(cal.view_frames) // 2])
        ok, frame = cap.read()
        cap.release()
        if ok:
            und = cv2.undistort(frame, cal.K, cal.D)
            cv2.imwrite(str(a.undistort_preview), np.hstack([frame, und]))
            print(f"wrote {a.undistort_preview}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
