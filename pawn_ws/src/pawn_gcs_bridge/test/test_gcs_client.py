import io
import json
import unittest
from unittest.mock import patch

from pawn_gcs_bridge.gcs_client import PawnGcsHttpClient, resolve_drone_id


class _FakeHttpResponse(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False


class TestGcsHttpClient(unittest.TestCase):
    def test_status_frame_and_commands(self):
        recorded_requests = []

        def fake_urlopen(req, timeout=None):
            body = json.loads(req.data.decode("utf-8")) if req.data else None
            recorded_requests.append((req.get_method(), req.full_url, body))
            if req.full_url.endswith("/api/status"):
                return _FakeHttpResponse(json.dumps({"drones": {"tello1": {"connected": True}}}).encode())
            if req.full_url.endswith("/frame.jpg"):
                return _FakeHttpResponse(b"\xff\xd8MOCK\xff\xd9")
            return _FakeHttpResponse(json.dumps({"ok": True}).encode())

        client = PawnGcsHttpClient("http://127.0.0.1:8080")
        self.assertEqual(client.ws_base_url, "ws://127.0.0.1:8080")

        with patch("urllib.request.urlopen", side_effect=fake_urlopen):
            status = client.get_status()
            self.assertTrue(status["drones"]["tello1"]["connected"])

            frame = client.get_frame_jpeg("tello1")
            self.assertEqual(frame.jpeg_bytes, b"\xff\xd8MOCK\xff\xd9")

            resp = client.send_command("tello1", "takeoff")
            self.assertTrue(resp["ok"])

            client.hover("tello1")
            client.emergency("tello1")

        self.assertIn(
            ("POST", "http://127.0.0.1:8080/api/drones/tello1/command", {"text": "takeoff"}),
            recorded_requests,
        )
        self.assertIn(
            ("POST", "http://127.0.0.1:8080/api/drones/tello1/hover", {}),
            recorded_requests,
        )
        self.assertIn(
            ("POST", "http://127.0.0.1:8080/api/drones/tello1/emergency", {}),
            recorded_requests,
        )

    def test_resolve_drone_id_sim_and_real(self):
        sim_status = {"sim": True, "drones": [{"id": "sim1"}, {"id": "sim2"}]}
        self.assertEqual(resolve_drone_id(sim_status, 1), "sim1")
        self.assertEqual(resolve_drone_id(sim_status, 2), "sim2")
        self.assertIsNone(resolve_drone_id(sim_status, 3))

        real_status = {"sim": False, "drones": [{"id": "tello1"}]}
        self.assertEqual(resolve_drone_id(real_status, 1), "tello1")

        custom_status = {"sim": False, "drones": [{"id": "alpha"}, {"id": "bravo"}]}
        self.assertEqual(resolve_drone_id(custom_status, 2), "bravo")

    def test_post_vision_hud_and_ros_state(self):
        recorded_requests = []

        def fake_urlopen(req, timeout=None):
            headers = {k.lower(): v for k, v in req.header_items()}
            recorded_requests.append((req.get_method(), req.full_url, headers, req.data))
            if req.full_url.endswith("/vision/hud"):
                return _FakeHttpResponse(json.dumps({"ok": True, "seq": 1, "bytes": len(req.data)}).encode())
            if req.full_url.endswith("/ros/state"):
                return _FakeHttpResponse(json.dumps({"autopilot_state": "EXPLORE", "updated_at": 1.0}).encode())
            return _FakeHttpResponse(json.dumps({"ok": True}).encode())

        client = PawnGcsHttpClient("http://127.0.0.1:8080")
        jpeg = b"\xff\xd8HUD_MOCK\xff\xd9"
        state_patch = {
            "autopilot_state": "EXPLORE",
            "pose": {"x": 1.0, "y": 0.5, "z": 1.2, "yaw": 0.0},
        }

        with patch("urllib.request.urlopen", side_effect=fake_urlopen):
            hud_resp = client.post_vision_hud("sim1", jpeg)
            state_resp = client.post_ros_state("sim1", state_patch)

        self.assertEqual(hud_resp, {"ok": True, "seq": 1, "bytes": len(jpeg)})
        self.assertEqual(state_resp["autopilot_state"], "EXPLORE")

        self.assertEqual(recorded_requests[0][0], "POST")
        self.assertEqual(
            recorded_requests[0][1], "http://127.0.0.1:8080/api/drones/sim1/vision/hud"
        )
        self.assertEqual(recorded_requests[0][2].get("content-type"), "image/jpeg")
        self.assertEqual(recorded_requests[0][3], jpeg)

        self.assertEqual(recorded_requests[1][0], "POST")
        self.assertEqual(
            recorded_requests[1][1], "http://127.0.0.1:8080/api/drones/sim1/ros/state"
        )
        self.assertEqual(recorded_requests[1][2].get("content-type"), "application/json")
        self.assertEqual(json.loads(recorded_requests[1][3].decode("utf-8")), state_patch)

    def test_post_autonomy_result(self):
        recorded_requests = []

        def fake_urlopen(req, timeout=None):
            body = json.loads(req.data.decode("utf-8")) if req.data else None
            recorded_requests.append((req.get_method(), req.full_url, body))
            return _FakeHttpResponse(
                json.dumps({"ok": True, "action": "rth", "success": False, "message": "no pose"}).encode()
            )

        client = PawnGcsHttpClient("http://127.0.0.1:8080")
        with patch("urllib.request.urlopen", side_effect=fake_urlopen):
            resp = client.post_autonomy_result("tello1", "rth", False, "no pose")

        self.assertEqual(resp["action"], "rth")
        self.assertFalse(resp["success"])
        self.assertEqual(resp["message"], "no pose")
        self.assertEqual(
            recorded_requests,
            [
                (
                    "POST",
                    "http://127.0.0.1:8080/api/drones/tello1/autonomy/result",
                    {"action": "rth", "success": False, "message": "no pose"},
                )
            ],
        )


if __name__ == "__main__":
    unittest.main()
