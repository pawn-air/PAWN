"""Pure-Python HTTP/WebSocket client for pawn_gcs.

Supports REST endpoints via Python stdlib (zero external dependencies) and optional
low-latency WebSocket streaming when ``websockets`` is installed.
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable
import urllib.error
import urllib.request

from pawn_gcs_bridge.protocol import VideoPacket, parse_video_packet


class PawnGcsHttpClient:
    """Synchronous REST client for pawn_gcs (http://host:port)."""

    def __init__(self, base_url: str, timeout: float = 2.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def _request(self, method: str, path: str, body: dict[str, Any] | None = None) -> bytes:
        url = f"{self.base_url}{path}"
        data = None
        headers: dict[str, str] = {}
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            return resp.read()

    def get_status(self) -> dict[str, Any]:
        raw = self._request("GET", "/api/status")
        return json.loads(raw.decode("utf-8"))

    def connect_drone(self, drone_id: str) -> dict[str, Any]:
        raw = self._request("POST", f"/api/drones/{drone_id}/connect", {})
        return json.loads(raw.decode("utf-8"))

    def send_command(self, drone_id: str, text: str) -> dict[str, Any]:
        raw = self._request("POST", f"/api/drones/{drone_id}/command", {"text": text})
        return json.loads(raw.decode("utf-8"))

    def hover(self, drone_id: str) -> dict[str, Any]:
        raw = self._request("POST", f"/api/drones/{drone_id}/hover", {})
        return json.loads(raw.decode("utf-8"))

    def emergency(self, drone_id: str) -> dict[str, Any]:
        raw = self._request("POST", f"/api/drones/{drone_id}/emergency", {})
        return json.loads(raw.decode("utf-8"))

    def _request_bytes(
        self, method: str, path: str, data: bytes, content_type: str
    ) -> bytes:
        url = f"{self.base_url}{path}"
        req = urllib.request.Request(
            url, data=data, headers={"Content-Type": content_type}, method=method
        )
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            return resp.read()

    def get_frame_jpeg(self, drone_id: str) -> VideoPacket:
        jpeg = self._request("GET", f"/api/drones/{drone_id}/frame.jpg")
        return VideoPacket(frame_id=0, unix_ms=time.time() * 1000.0, jpeg_bytes=jpeg)

    def post_vision_hud(self, drone_id: str, jpeg_bytes: bytes) -> dict[str, Any]:
        raw = self._request_bytes(
            "POST", f"/api/drones/{drone_id}/vision/hud", jpeg_bytes, "image/jpeg"
        )
        return json.loads(raw.decode("utf-8"))

    def post_ros_state(self, drone_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        raw = self._request("POST", f"/api/drones/{drone_id}/ros/state", payload)
        return json.loads(raw.decode("utf-8"))

    def post_autonomy_result(
        self, drone_id: str, action: str, success: bool, message: str
    ) -> dict[str, Any]:
        raw = self._request(
            "POST",
            f"/api/drones/{drone_id}/autonomy/result",
            {"action": str(action), "success": bool(success), "message": str(message)},
        )
        return json.loads(raw.decode("utf-8"))

    @property
    def ws_base_url(self) -> str:
        if self.base_url.startswith("https://"):
            return "wss://" + self.base_url[len("https://") :]
        if self.base_url.startswith("http://"):
            return "ws://" + self.base_url[len("http://") :]
        return f"ws://{self.base_url}"


def resolve_drone_id(status: dict[str, Any], ros_drone_id: int) -> str | None:
    """Resolve the pawn_gcs drone identifier (e.g. ``sim1`` or ``tello1``) from ``/api/status``."""
    drones = status.get("drones")
    ids: list[str] = []
    if isinstance(drones, list):
        ids = [str(d["id"]) for d in drones if isinstance(d, dict) and d.get("id")]
    elif isinstance(drones, dict):
        ids = [str(k) for k in drones.keys()]

    if not ids:
        return None

    preferred = (
        [f"sim{ros_drone_id}", f"tello{ros_drone_id}"]
        if status.get("sim")
        else [f"tello{ros_drone_id}", f"sim{ros_drone_id}"]
    )
    for candidate in preferred:
        if candidate in ids:
            return candidate

    idx = ros_drone_id - 1
    if 0 <= idx < len(ids):
        return ids[idx]
    return None


async def stream_video_ws(
    client: PawnGcsHttpClient,
    drone_id: str,
    on_frame: Callable[[VideoPacket], None],
    stop_flag: Callable[[], bool],
) -> None:
    """Stream binary video packets from ``/ws/video/{drone_id}`` using ``websockets``."""
    import websockets

    uri = f"{client.ws_base_url}/ws/video/{drone_id}"
    async with websockets.connect(uri, max_size=4 * 1024 * 1024) as ws:
        while not stop_flag():
            payload = await ws.recv()
            if isinstance(payload, (bytes, bytearray)):
                on_frame(parse_video_packet(bytes(payload)))


async def stream_control_ws(
    client: PawnGcsHttpClient,
    drone_id: str,
    on_telemetry: Callable[[dict[str, Any]], None],
    get_sticks: Callable[[], list[int] | None],
    stop_flag: Callable[[], bool],
    stick_rate_hz: float = 15.0,
    on_autonomy_request: Callable[[str], None] | None = None,
) -> None:
    """Bidirectional ``/ws`` session: receives telemetry/autonomy batches and transmits RC sticks."""
    import asyncio
    import websockets

    uri = f"{client.ws_base_url}/ws"
    period = 1.0 / max(1.0, stick_rate_hz)

    def _dispatch(item_topic: Any, item_data: Any) -> None:
        if not isinstance(item_data, dict) or item_data.get("drone") != drone_id:
            return
        if item_topic == "telemetry":
            on_telemetry(item_data)
        elif item_topic == "autonomy_request" and on_autonomy_request is not None:
            action = item_data.get("action")
            if action:
                on_autonomy_request(str(action))

    async with websockets.connect(uri) as ws:
        async def reader() -> None:
            while not stop_flag():
                raw = await ws.recv()
                if not isinstance(raw, str):
                    continue
                msg = json.loads(raw)
                topic = msg.get("topic")
                data = msg.get("data")
                if topic == "batch" and isinstance(data, list):
                    for item in data:
                        if isinstance(item, dict):
                            _dispatch(item.get("topic"), item.get("data"))
                else:
                    _dispatch(topic, data)

        async def writer() -> None:
            while not stop_flag():
                sticks = get_sticks()
                if sticks is not None:
                    await ws.send(
                        json.dumps({"type": "sticks", "drone": drone_id, "v": sticks})
                    )
                await asyncio.sleep(period)

        reader_task = asyncio.create_task(reader())
        writer_task = asyncio.create_task(writer())
        try:
            await asyncio.gather(reader_task, writer_task)
        finally:
            reader_task.cancel()
            writer_task.cancel()
