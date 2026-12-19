import cv2
import numpy as np

from pawn_slam.common.camera_model import PinholeCamera
from pawn_slam.tools.calibrate_camera import (
    board_points, calibrate, camera_info_yaml, detect, select_views,
)
from pawn_slam.common.transforms import rot_from_rpy

COLS, ROWS, SQ = 9, 6, 0.025
TRUE = PinholeCamera(960, 720, [[920.0, 0, 482.0], [0, 917.0, 352.0], [0, 0, 1]], [0.01, -0.03, 0.0005, -0.003, 0.0])


def _board_texture(px_per_sq=60):
    """10x7 squares plus a one-square white margin; returns image and the inner-corner pixel grid origin."""
    m = px_per_sq
    img = np.full(((ROWS + 3) * m, (COLS + 3) * m), 255, np.uint8)
    for r in range(ROWS + 1):
        for c in range(COLS + 1):
            if (r + c) % 2 == 0:
                img[(r + 1) * m:(r + 2) * m, (c + 1) * m:(c + 2) * m] = 0
    return img, m


def _render(R, t):
    """Renders the board seen by TRUE (distortion applied by remapping the undistorted view)."""
    tex, m = _board_texture()
    # board-plane metric -> texture pixel: inner corner (0,0) sits at pixel (2m, 2m)
    A = np.array([[m / SQ, 0, 2 * m], [0, m / SQ, 2 * m], [0, 0, 1]])
    H = TRUE.K @ np.column_stack([R[:, 0], R[:, 1], t])  # board metric -> ideal pixel
    ideal = cv2.warpPerspective(tex, H @ np.linalg.inv(A), (TRUE.width, TRUE.height), borderValue=200)
    # for every output (distorted) pixel find the ideal pixel it came from
    u, v = np.meshgrid(np.arange(TRUE.width), np.arange(TRUE.height))
    xd = np.stack([(u.ravel() - TRUE.cx) / TRUE.fx, (v.ravel() - TRUE.cy) / TRUE.fy], 1)
    xu = TRUE.undistort(xd)
    mx = (xu[:, 0] * TRUE.fx + TRUE.cx).reshape(u.shape).astype(np.float32)
    my = (xu[:, 1] * TRUE.fy + TRUE.cy).reshape(u.shape).astype(np.float32)
    return cv2.remap(ideal, mx, my, cv2.INTER_LINEAR, borderValue=200)


def _views(n=14, seed=3):
    rng = np.random.default_rng(seed)
    center = board_points(COLS, ROWS, SQ).mean(0)
    out = []
    for i in range(n):
        R = rot_from_rpy(*np.radians(rng.uniform([-30, -30, -10], [30, 30, 10])))
        dist = rng.uniform(0.35, 0.55)
        off = np.array([rng.uniform(-0.12, 0.12), rng.uniform(-0.08, 0.08), dist])
        t = off - R @ center
        out.append(_render(R, t))
    return out


def test_recovers_synthetic_camera():
    views = []
    for i, img in enumerate(_views()):
        c = detect(img, COLS, ROWS, max_blur=0)
        if c is not None:
            views.append((i, c))
    assert len(views) >= 10
    cal = calibrate((TRUE.width, TRUE.height), select_views(views, 60), COLS, ROWS, SQ, log=lambda *a: None)
    assert cal.rms < 0.5
    assert np.allclose([cal.K[0, 0], cal.K[1, 1]], [TRUE.fx, TRUE.fy], rtol=0.01)
    assert np.allclose([cal.K[0, 2], cal.K[1, 2]], [TRUE.cx, TRUE.cy], atol=5)
    assert cal.D[4] == 0  # k3 fixed by default


def test_yaml_loads_into_camera_model(tmp_path):
    import yaml
    from pawn_slam.tools.calibrate_camera import Calibration
    cal = Calibration(960, 720, TRUE.K, TRUE.D, 0.3, np.array([0.3]), [0], np.zeros(4), np.ones((3, 3)))
    p = tmp_path / "cam.yaml"
    p.write_text(camera_info_yaml(cal, "t"), "utf-8")
    cam = PinholeCamera.from_yaml(p)
    assert np.allclose(cam.K, TRUE.K) and np.allclose(cam.D, TRUE.D)
    info = yaml.safe_load(p.read_text())
    assert len(info["projection_matrix"]["data"]) == 12


def test_select_views_spreads_and_caps():
    dets = [(i, np.full((COLS * ROWS, 2), float(i))) for i in range(100)]
    sel = select_views(dets, 10)
    frames = [f for f, _ in sel]
    assert len(sel) == 10 and 0 in frames and 99 in frames
