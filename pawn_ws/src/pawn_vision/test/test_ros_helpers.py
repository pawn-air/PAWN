"""Unit tests for pawn_vision.ros_helpers using stdlib unittest."""

import json
import unittest

import cv2
import numpy as np

from pawn_vision.ros_helpers import (
    encode_crop_thumbnail_jpeg,
    map_detection_to_contract,
    serialize_active_inspection_goals,
    serialize_risk_report,
)


class TestMapDetectionToContract(unittest.TestCase):
    def test_category_mappings(self) -> None:
        base_bbox = [100.0, 100.0, 300.0, 300.0]

        fall = map_detection_to_contract(
            "human_animal",
            {"status": "YERDE_YATIYOR_KRITIK", "bbox_xyxy": base_bbox},
            1000,
            1000,
        )
        self.assertEqual(fall["hazard_type"], "FALL_RISK")

        human = map_detection_to_contract(
            "human_animal",
            {"status": "NORMAL", "bbox_xyxy": base_bbox},
            1000,
            1000,
        )
        self.assertEqual(human["hazard_type"], "HUMAN")

        crack = map_detection_to_contract(
            "structural",
            {"class_name": "crack", "bbox_xyxy": base_bbox},
            1000,
            1000,
        )
        self.assertEqual(crack["hazard_type"], "CRACK")

        fire_by_cls = map_detection_to_contract(
            "fire_smoke",
            {"class_name": "Open_Fire", "bbox_xyxy": base_bbox},
            1000,
            1000,
        )
        self.assertEqual(fire_by_cls["hazard_type"], "FIRE")

        fire_by_desc = map_detection_to_contract(
            "fire_smoke",
            {"class_name": "flame", "description": "ACIK YANGIN TESPITI", "bbox_xyxy": base_bbox},
            1000,
            1000,
        )
        self.assertEqual(fire_by_desc["hazard_type"], "FIRE")

        smoke = map_detection_to_contract(
            "fire_smoke",
            {"class_name": "smoke", "description": "Yogun Duman", "bbox_xyxy": base_bbox},
            1000,
            1000,
        )
        self.assertEqual(smoke["hazard_type"], "SMOKE")

        sign = map_detection_to_contract(
            "hazard_signs",
            {"class_name": "toxic", "bbox_xyxy": base_bbox},
            1000,
            1000,
        )
        self.assertEqual(sign["hazard_type"], "HAZARD_SIGN")

    def test_unknown_category_raises(self) -> None:
        with self.assertRaises(ValueError):
            map_detection_to_contract("unknown_cat", {}, 640, 480)

    def test_normalization_and_raycast_fallback(self) -> None:
        det = {
            "bbox_xyxy": [100.0, 50.0, 300.0, 250.0],
            "confidence": 0.92,
            "severity_score_100": 75.0,
        }
        res = map_detection_to_contract("human_animal", det, 1000, 500)
        self.assertAlmostEqual(res["bbox_xywh"][0], 0.2)
        self.assertAlmostEqual(res["bbox_xywh"][1], 0.3)
        self.assertAlmostEqual(res["bbox_xywh"][2], 0.2)
        self.assertAlmostEqual(res["bbox_xywh"][3], 0.4)
        self.assertAlmostEqual(res["raycast_uv"][0], 0.2)
        self.assertAlmostEqual(res["raycast_uv"][1], 0.3)
        self.assertAlmostEqual(res["confidence"], 0.92)
        self.assertAlmostEqual(res["severity_score"], 7.5)

        det_with_pin = {
            "bbox_xyxy": [100.0, 50.0, 300.0, 250.0],
            "slam_pin_2d": {"norm_u": 0.42, "norm_v": 0.84},
            "severity_score": 6.4,
        }
        res_pin = map_detection_to_contract("structural", det_with_pin, 1000, 500)
        self.assertAlmostEqual(res_pin["raycast_uv"][0], 0.42)
        self.assertAlmostEqual(res_pin["raycast_uv"][1], 0.84)
        self.assertAlmostEqual(res_pin["severity_score"], 6.4)
        self.assertAlmostEqual(res_pin["confidence"], 0.8)

    def test_clamping_and_defaults(self) -> None:
        det_high = {
            "bbox_xyxy": [-200.0, -100.0, 1400.0, 1200.0],
            "slam_pin_2d": {"norm_u": 1.5, "norm_v": -0.2},
            "confidence": 1.8,
            "severity_score_100": 150.0,
        }
        res_high = map_detection_to_contract("hazard_signs", det_high, 1000, 1000)
        self.assertEqual(res_high["bbox_xywh"], [0.6, 0.55, 1.0, 1.0])
        self.assertEqual(res_high["raycast_uv"], [1.0, 0.0])
        self.assertEqual(res_high["confidence"], 1.0)
        self.assertEqual(res_high["severity_score"], 10.0)

        det_low = {
            "bbox_xyxy": [-50.0, -50.0, -10.0, -10.0],
            "confidence": -0.4,
            "severity_score": -3.0,
        }
        res_low = map_detection_to_contract("structural", det_low, 100, 100)
        self.assertEqual(res_low["bbox_xywh"], [0.0, 0.0, 0.4, 0.4])
        self.assertEqual(res_low["raycast_uv"], [0.0, 0.0])
        self.assertEqual(res_low["confidence"], 0.0)
        self.assertEqual(res_low["severity_score"], 0.0)

        det_default = {}
        res_default = map_detection_to_contract("structural", det_default, 640, 480)
        self.assertEqual(res_default["severity_score"], 5.0)
        self.assertEqual(res_default["confidence"], 0.8)


class TestEncodeCropThumbnailJpeg(unittest.TestCase):
    def setUp(self) -> None:
        self.img = np.full((480, 640, 3), 128, dtype=np.uint8)
        self.img[100:300, 200:400] = (40, 180, 220)

    def test_valid_crop_small(self) -> None:
        data = encode_crop_thumbnail_jpeg(self.img, [10.0, 20.0, 70.0, 60.0], max_side=160)
        self.assertTrue(data.startswith(b"\xff\xd8"))
        arr = np.frombuffer(data, dtype=np.uint8)
        decoded = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        self.assertIsNotNone(decoded)
        self.assertEqual(decoded.shape[:2], (40, 60))

    def test_aspect_preserving_downscale(self) -> None:
        # 400x200 crop -> 160x80
        data_wide = encode_crop_thumbnail_jpeg(self.img, [100.0, 100.0, 500.0, 300.0], max_side=160)
        decoded_wide = cv2.imdecode(np.frombuffer(data_wide, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertIsNotNone(decoded_wide)
        self.assertEqual(decoded_wide.shape[:2], (80, 160))

        # 100x320 crop -> 50x160
        data_tall = encode_crop_thumbnail_jpeg(self.img, [50.0, 50.0, 150.0, 370.0], max_side=160)
        decoded_tall = cv2.imdecode(np.frombuffer(data_tall, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertIsNotNone(decoded_tall)
        self.assertEqual(decoded_tall.shape[:2], (160, 50))

    def test_out_of_bounds_clamping(self) -> None:
        data = encode_crop_thumbnail_jpeg(self.img, [-30.0, -20.0, 80.0, 60.0], max_side=160)
        self.assertTrue(len(data) > 0)
        decoded = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertIsNotNone(decoded)
        self.assertEqual(decoded.shape[:2], (60, 80))

    def test_empty_and_invalid_crops_return_empty_bytes(self) -> None:
        self.assertEqual(encode_crop_thumbnail_jpeg(self.img, [700.0, 100.0, 800.0, 200.0]), b"")
        self.assertEqual(encode_crop_thumbnail_jpeg(self.img, [-100.0, -100.0, -10.0, -10.0]), b"")
        self.assertEqual(encode_crop_thumbnail_jpeg(self.img, [100.0, 100.0, 100.0, 200.0]), b"")
        self.assertEqual(encode_crop_thumbnail_jpeg(self.img, [200.0, 100.0, 100.0, 200.0]), b"")
        self.assertEqual(encode_crop_thumbnail_jpeg(self.img, [10.0, 20.0]), b"")
        self.assertEqual(encode_crop_thumbnail_jpeg(np.zeros((0, 0, 3), dtype=np.uint8), [0, 0, 10, 10]), b"")


class TestSerializers(unittest.TestCase):
    def test_serialize_active_inspection_goals_empty(self) -> None:
        self.assertIsNone(serialize_active_inspection_goals({"frame_idx": 5}))
        self.assertIsNone(
            serialize_active_inspection_goals({"frame_idx": 5, "active_inspection_goals": []})
        )

    def test_serialize_active_inspection_goals_non_empty(self) -> None:
        report = {
            "frame_idx": 42,
            "active_inspection_goals": [
                {"target_track_id": 3, "action": "STEP_BACK_AND_TILT", "delta_x_m": -0.8}
            ],
        }
        serialized = serialize_active_inspection_goals(report)
        self.assertIsNotNone(serialized)
        self.assertNotIn(" ", serialized)
        parsed = json.loads(serialized)
        self.assertEqual(parsed["frame_idx"], 42)
        self.assertEqual(len(parsed["goals"]), 1)
        self.assertEqual(parsed["goals"][0]["action"], "STEP_BACK_AND_TILT")

    def test_serialize_risk_report(self) -> None:
        report = {
            "frame_idx": 12,
            "fps": np.float64(31.4),
            "active_module": "mod2",
            "active_detections_count": np.int64(3),
            "risk_assessment": {"overall_risk_score_100": 68, "triage_code": "RED"},
            "active_inspection_goals": [],
        }
        serialized = serialize_risk_report(report)
        self.assertNotIn(": ", serialized)
        parsed = json.loads(serialized)
        self.assertEqual(
            set(parsed.keys()),
            {
                "frame_idx",
                "fps",
                "active_module",
                "active_detections_count",
                "risk_assessment",
                "active_inspection_goals",
            },
        )
        self.assertEqual(parsed["frame_idx"], 12)
        self.assertAlmostEqual(parsed["fps"], 31.4)
        self.assertEqual(parsed["active_module"], "mod2")
        self.assertEqual(parsed["active_detections_count"], 3)
        self.assertEqual(parsed["risk_assessment"]["triage_code"], "RED")
        self.assertEqual(parsed["active_inspection_goals"], [])


if __name__ == "__main__":
    unittest.main()
