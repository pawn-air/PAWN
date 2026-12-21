"""Unit tests for pawn_gcs.core.ros_feedback (pure stdlib, no FastAPI/OpenCV required)."""
from __future__ import annotations

import unittest

from pawn_gcs.core.ros_feedback import (
    VALID_AUTONOMY_ACTIONS,
    RosFeedbackStore,
    validate_autonomy_action,
)


class TestAutonomyValidation(unittest.TestCase):
    def test_valid_actions(self) -> None:
        self.assertEqual(
            VALID_AUTONOMY_ACTIONS, ("start_explore", "rth", "manual_override")
        )
        for action in VALID_AUTONOMY_ACTIONS:
            self.assertEqual(validate_autonomy_action(action), action)

    def test_invalid_actions(self) -> None:
        for bad in ("", "takeoff", "land", "START_EXPLORE", "hover"):
            with self.assertRaises(ValueError):
                validate_autonomy_action(bad)


class TestRosFeedbackStore(unittest.TestCase):
    def test_hud_storage_seq_and_empty_validation(self) -> None:
        store = RosFeedbackStore()
        self.assertIsNone(store.get_hud("tello1"))

        with self.assertRaises(ValueError):
            store.set_hud("tello1", b"")

        seq1 = store.set_hud("tello1", b"\xff\xd8FRAME1\xff\xd9", ts=100.5)
        seq2 = store.set_hud("tello1", b"\xff\xd8FRAME2\xff\xd9", ts=101.5)
        self.assertEqual(seq1, 1)
        self.assertEqual(seq2, 2)

        hud = store.get_hud("tello1")
        self.assertIsNotNone(hud)
        assert hud is not None
        seq, ts, jpeg = hud
        self.assertEqual(seq, 2)
        self.assertEqual(ts, 101.5)
        self.assertEqual(jpeg, b"\xff\xd8FRAME2\xff\xd9")

    def test_state_merging_and_copy_isolation(self) -> None:
        store = RosFeedbackStore()
        self.assertEqual(store.get_state("tello1"), {})

        patch1 = {
            "autopilot_state": "EXPLORE",
            "pose": {"x": 1.0, "y": 2.0, "z": 1.2, "yaw": 0.5},
        }
        merged1 = store.update_state("tello1", patch1)
        self.assertEqual(merged1["autopilot_state"], "EXPLORE")
        self.assertIn("updated_at", merged1)

        # Mutating caller input or returned dict must not affect stored state
        patch1["pose"]["x"] = 999.0
        merged1["autopilot_state"] = "CORRUPTED"
        self.assertEqual(store.get_state("tello1")["pose"]["x"], 1.0)
        self.assertEqual(store.get_state("tello1")["autopilot_state"], "EXPLORE")

        merged2 = store.update_state(
            "tello1",
            {
                "planned_path": [{"x": 1.0, "y": 2.0, "z": 1.2}],
                "hazards": [{"type": "FIRE", "x": 3.0, "y": -1.0}],
                "risk_report": {"level": "HIGH"},
                "active_perception": "inspect_fire_1",
            },
        )
        self.assertEqual(merged2["autopilot_state"], "EXPLORE")
        self.assertEqual(len(merged2["planned_path"]), 1)
        self.assertEqual(merged2["hazards"][0]["type"], "FIRE")
        self.assertEqual(merged2["risk_report"]["level"], "HIGH")
        self.assertEqual(merged2["active_perception"], "inspect_fire_1")

    def test_per_drone_isolation(self) -> None:
        store = RosFeedbackStore()
        seq_a = store.set_hud("tello1", b"A")
        seq_b = store.set_hud("tello2", b"B")
        self.assertEqual(seq_a, 1)
        self.assertEqual(seq_b, 1)
        self.assertEqual(store.get_hud("tello1")[2], b"A")  # type: ignore[index]
        self.assertEqual(store.get_hud("tello2")[2], b"B")  # type: ignore[index]

        store.update_state("tello1", {"autopilot_state": "EXPLORE"})
        store.update_state("tello2", {"autopilot_state": "RTH"})
        all_st = store.all_states()
        self.assertEqual(set(all_st.keys()), {"tello1", "tello2"})
        self.assertEqual(all_st["tello1"]["autopilot_state"], "EXPLORE")
        self.assertEqual(all_st["tello2"]["autopilot_state"], "RTH")

        all_st["tello1"]["autopilot_state"] = "MUTATED"
        self.assertEqual(store.get_state("tello1")["autopilot_state"], "EXPLORE")

    def test_record_autonomy_result_and_slam_fields(self) -> None:
        store = RosFeedbackStore()
        with self.assertRaises(ValueError):
            store.record_autonomy_result("tello1", "invalid_action", False, "nope")

        entry = store.record_autonomy_result(
            "tello1", "rth", False, "Cannot start RTH: no valid home/current pose", ts=200.5
        )
        self.assertEqual(entry["action"], "rth")
        self.assertFalse(entry["success"])
        self.assertEqual(entry["t"], 200.5)
        entry["message"] = "MUTATED"

        st = store.update_state(
            "tello1",
            {
                "slam_state": "TRACKING_OK",
                "map_points": [[0.5, -0.2], [1.0, 0.3]],
                "map_points_count": 2,
                "trail": [[0.0, 0.0], [0.1, 0.05]],
                "frontiers_count": 5,
            },
        )
        self.assertEqual(
            st["last_autonomy_result"]["message"],
            "Cannot start RTH: no valid home/current pose",
        )
        self.assertEqual(st["slam_state"], "TRACKING_OK")
        self.assertEqual(st["map_points_count"], 2)
        self.assertEqual(len(st["trail"]), 2)
        self.assertEqual(st["frontiers_count"], 5)
        self.assertEqual(st["updated_at"] >= 200.5, True)


if __name__ == "__main__":
    unittest.main()
