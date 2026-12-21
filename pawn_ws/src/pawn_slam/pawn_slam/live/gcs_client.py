"""Read-only listener on a running PAWN GCS: telemetry and video of one drone, over the GCS's WebSockets.

    /ws                 JSON batches; topic "telemetry": {"drone", "t" (unix s), "state" {...}, "raw", "rc"}
    /ws/video/{drone}   uint32 frame id, float64 unix ms (both little-endian), JPEG
    /api/status         (HTTP GET, once) the drones of the GCS, to find which GCS id drone number n has

It only ever receives. There is deliberately no send path in this file: the GCS is flown by a human, and nothing
on the SLAM side may reach the drone through it. (The WebSocket library still answers the protocol's own pings.)
No ROS here; ``nodes/gcs_bridge.py`` publishes what arrives. Reconnects by itself when the GCS restarts.
"""
from __future__ import annotations

import asyncio
import json
import logging
import struct
import threading
import urllib.request
from typing import Callable

import websockets

log = logging.getLogger("pawn_slam.gcs_client")
_VIDEO_HEADER = struct.Struct("<Id")


def pick_drone(status: dict, drone_id: int) -> str | None:
    """The GCS id of drone number ``drone_id`` from the GCS's ``/api/status``: tello<n> (sim<n> when the GCS runs its
    simulator) if it exists, else the n-th drone of the list, else None."""
    ids = [str(d["id"]) for d in status.get("drones") or [] if isinstance(d, dict) and d.get("id")]
    order = ("sim", "tello") if status.get("sim") else ("tello", "sim")
    for prefix in order:
        if f"{prefix}{drone_id}" in ids:
            return f"{prefix}{drone_id}"
    return ids[drone_id - 1] if 0 < drone_id <= len(ids) else None


def fetch_status(url: str, timeout: float = 3.0) -> dict:
    """GET ``/api/status`` of the GCS (a read, like the WebSockets: it changes nothing there)."""
    with urllib.request.urlopen(url.rstrip("/") + "/api/status", timeout=timeout) as r:
        return json.loads(r.read())


class GcsClient:
    """Calls ``on_telemetry(t, message)`` and ``on_image(t, jpeg bytes)`` from its own thread; t is the GCS's unix
    time in seconds, the same clock for both. ``on_status(text)`` reports connects and disconnects."""

    def __init__(self, url: str, drone: str, on_telemetry: Callable[[float, dict], None],
                 on_image: Callable[[float, bytes], None], on_status: Callable[[str], None] = log.info,
                 retry_s: float = 1.0) -> None:
        self.url = url.rstrip("/").replace("http://", "ws://", 1).replace("https://", "wss://", 1)
        self.drone, self.retry_s = drone, retry_s
        self.on_telemetry, self.on_image, self.on_status = on_telemetry, on_image, on_status
        self._loop = asyncio.new_event_loop()
        self._task: asyncio.Task | None = None
        self._thread = threading.Thread(target=self._run, name="gcs_client", daemon=True)

    def start(self) -> GcsClient:
        self._thread.start()
        return self

    def stop(self) -> None:
        if self._thread.is_alive():
            self._loop.call_soon_threadsafe(lambda: self._task.cancel() if self._task else None)
            self._thread.join(timeout=5)

    def _run(self) -> None:
        asyncio.set_event_loop(self._loop)
        self._task = self._loop.create_task(self._main())
        try:
            self._loop.run_until_complete(self._task)
        except asyncio.CancelledError:
            pass
        finally:
            rest = asyncio.all_tasks(self._loop)        # the library's own connection tasks
            for t in rest:
                t.cancel()
            self._loop.run_until_complete(asyncio.gather(*rest, return_exceptions=True))
            self._loop.close()

    async def _main(self) -> None:
        await asyncio.gather(self._listen("telemetry", f"{self.url}/ws", self._telemetry),
                             self._listen("video", f"{self.url}/ws/video/{self.drone}", self._video))

    async def _listen(self, what: str, url: str, handle) -> None:
        down = None
        while True:
            try:
                async with websockets.connect(url, max_size=None, open_timeout=5, close_timeout=1) as ws:
                    self.on_status(f"{what}: connected to {url}")
                    down = None
                    async for message in ws:
                        handle(message)
                    reason = f"closed by the GCS (code {ws.close_code})"
            except (OSError, asyncio.TimeoutError, websockets.WebSocketException) as e:
                reason = f"{type(e).__name__}: {e}"
            if reason != down:                      # once per outage, not once per retry
                self.on_status(f"{what}: {reason}; retrying {url}")
                down = reason
            await asyncio.sleep(self.retry_s)

    def _telemetry(self, message) -> None:
        msg = json.loads(message)
        for m in msg["data"] if msg.get("topic") == "batch" else [msg]:
            if m.get("topic") == "telemetry" and m["data"].get("drone") == self.drone:
                self.on_telemetry(float(m["data"]["t"]), m["data"])

    def _video(self, message) -> None:
        if isinstance(message, bytes) and len(message) > _VIDEO_HEADER.size:
            _, ms = _VIDEO_HEADER.unpack_from(message)
            self.on_image(ms / 1000.0, message[_VIDEO_HEADER.size:])
