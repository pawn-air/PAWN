"""Unit tests for pure helper functions in pawn_gcs_bridge.bridge_node."""

from __future__ import annotations

import math
import struct
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from pawn_gcs_bridge.bridge_node import (
    _append_trail_point,
    _count_frontiers_marker_array,
    _encode_hud_jpeg,
    _extract_xy_from_pointcloud2,
)


def _make_pointcloud2(points: list[tuple[float, float, float]], big_endian: bool = False):
    fmt = ">fff" if big_endian else "<fff"
    data = b"".join(struct.pack(fmt, x, y, z) for x, y, z in points)
    fields = [
        SimpleNamespace(name="x", offset=0),
        SimpleNamespace(name="y", offset=4),
        SimpleNamespace(name="z", offset=8),
    ]
    return SimpleNamespace(fields=fields, point_step=12, is_bigendian=big_endian, data=data)


class TestEncodeHudJpeg(unittest.TestCase):
    def test_downscales_wide_frame_and_preserves_aspect(self) -> None:
        img = np.zeros((720, 960, 3), dtype=np.uint8)
        img[:, :, 1] = 180
        raw = img.tobytes()

        jpeg = _encode_hud_jpeg("bgr8", 960, 720, 960 * 3, raw, max_width=640, jpeg_quality=65)
        self.assertIsNotNone(jpeg)
        assert jpeg is not None
        decoded = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertIsNotNone(decoded)
        assert decoded is not None
        self.assertEqual(decoded.shape[1], 640)
        self.assertEqual(decoded.shape[0], 480)

    def test_does_not_upscale_smaller_frame(self) -> None:
        img = np.zeros((240, 320, 3), dtype=np.uint8)
        jpeg = _encode_hud_jpeg("rgb8", 320, 240, 320 * 3, img.tobytes(), max_width=640, jpeg_quality=200)
        self.assertIsNotNone(jpeg)
        assert jpeg is not None
        decoded = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        assert decoded is not None
        self.assertEqual(decoded.shape[:2], (240, 320))

    def test_rejects_invalid_inputs(self) -> None:
        self.assertIsNone(_encode_hud_jpeg("bgr8", 0, 10, 0, b""))
        self.assertIsNone(_encode_hud_jpeg("yuv422", 10, 10, 20, b"\x00" * 200))
        self.assertIsNone(_encode_hud_jpeg("bgr8", 10, 10, 30, b"\x00" * 10))


class TestExtractXyFromPointCloud2(unittest.TestCase):
    def test_little_endian_filters_non_finite(self) -> None:
        cloud = _make_pointcloud2(
            [(1.234, -2.345, 0.5), (math.nan, 1.0, 0.0), (0.0, math.inf, 0.0), (3.5, 4.5, 1.0)],
            big_endian=False,
        )
        pts = _extract_xy_from_pointcloud2(cloud, max_points=10)
        self.assertEqual(pts, [[1.23, -2.35], [3.5, 4.5]])

    def test_big_endian_and_decimation(self) -> None:
        raw_pts = [(float(i), float(-i), 0.0) for i in range(100)]
        cloud = _make_pointcloud2(raw_pts, big_endian=True)
        pts = _extract_xy_from_pointcloud2(cloud, max_points=10)
        self.assertEqual(len(pts), 10)
        self.assertEqual(pts[0], [0.0, 0.0])

    def test_missing_fields_or_empty(self) -> None:
        bad = SimpleNamespace(fields=[SimpleNamespace(name="x", offset=0)], point_step=4, data=b"\x00" * 8)
        self.assertEqual(_extract_xy_from_pointcloud2(bad), [])
        empty = _make_pointcloud2([])
        self.assertEqual(_extract_xy_from_pointcloud2(empty), [])


class TestTrailAndFrontiersHelpers(unittest.TestCase):
    def test_append_trail_threshold_and_cap(self) -> None:
        trail: list[list[float]] = []
        self.assertFalse(_append_trail_point(trail, math.nan, 0.0))
        self.assertTrue(_append_trail_point(trail, 0.0, 0.0, min_step_m=0.05, max_points=3))
        self.assertFalse(_append_trail_point(trail, 0.01, 0.01, min_step_m=0.05, max_points=3))
        self.assertTrue(_append_trail_point(trail, 0.1, 0.0, min_step_m=0.05, max_points=3))
        self.assertTrue(_append_trail_point(trail, 0.2, 0.0, min_step_m=0.05, max_points=3))
        self.assertTrue(_append_trail_point(trail, 0.3, 0.0, min_step_m=0.05, max_points=3))
        self.assertEqual(trail, [[0.1, 0.0], [0.2, 0.0], [0.3, 0.0]])

    def test_append_trail_inserts_break_on_large_jump_and_trims_leading_none(self) -> None:
        trail: list[list[float] | None] = []
        self.assertTrue(_append_trail_point(trail, 0.0, 0.0, min_step_m=0.05, max_points=4, max_jump_m=1.5))
        self.assertTrue(_append_trail_point(trail, 0.2, 0.0, min_step_m=0.05, max_points=4, max_jump_m=1.5))
        # Large teleport jump (> 1.5 m) must insert a None segment break
        self.assertTrue(_append_trail_point(trail, 5.0, 0.0, min_step_m=0.05, max_points=4, max_jump_m=1.5))
        self.assertEqual(trail, [[0.0, 0.0], [0.2, 0.0], None, [5.0, 0.0]])
        # Subsequent push trims leading items including any exposed leading None
        self.assertTrue(_append_trail_point(trail, 5.2, 0.0, min_step_m=0.05, max_points=4, max_jump_m=1.5))
        self.assertTrue(_append_trail_point(trail, 5.4, 0.0, min_step_m=0.05, max_points=4, max_jump_m=1.5))
        self.assertNotEqual(trail[0], None)
        self.assertEqual(trail, [[5.0, 0.0], [5.2, 0.0], [5.4, 0.0]])

    def test_count_frontiers_ignores_delete_markers(self) -> None:
        msg = SimpleNamespace(
            markers=[
                SimpleNamespace(action=0, points=[1, 2, 3]),
                SimpleNamespace(action=0, points=[]),
                SimpleNamespace(action=2, points=[1, 2]),
                SimpleNamespace(action=3, points=[]),
            ]
        )
        self.assertEqual(_count_frontiers_marker_array(msg), 4)
        self.assertEqual(_count_frontiers_marker_array(SimpleNamespace(markers=[])), 0)


if __name__ == "__main__":
    unittest.main()
