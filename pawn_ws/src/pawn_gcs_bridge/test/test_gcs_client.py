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


if __name__ == "__main__":
    unittest.main()
