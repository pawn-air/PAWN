"""GcsApp: wires the subsystems together. Owned by the web server's lifespan.

Add a new backend module here: give it the bus (``self.bus``) and/or a node
(``node.frame_listeners`` for video frames) and expose it in server.py.
"""
from __future__ import annotations

import asyncio
import logging
import threading
import time
from collections import deque

import cv2

from .config import ROOT, AppConfig, Settings
from .core.bus import EventBus
from .core.jobs import OfflineJobs
from .core.node import DroneNode
from .core.recorder import Recorder, SessionIndex
from .core.ros_feedback import RosFeedbackStore

log = logging.getLogger("pawn.app")
VERSION = "3.0.0"


class GcsApp:
    def __init__(self, cfg: AppConfig) -> None:
        self.cfg = cfg
        self.bus = EventBus()
        self.settings = Settings(cfg.data_dir / "settings.json")
        self.sessions = SessionIndex(cfg.recordings_dir)
        self.jobs = OfflineJobs(ROOT, self.bus.publish, lambda msg, level: self.bus.event(msg, level, src="jobs"))
        self.nodes: dict[str, DroneNode] = {}
        self.clients = 0
        self.events: deque = deque(maxlen=2000)   # everything the log panel shows, for late joiners
        self.started = time.time()
        self.ros_feedback = RosFeedbackStore()
        self._jpeg: dict[str, tuple[int, bytes]] = {}
        self._jpeg_lock = threading.Lock()
        self.bus.subscribe("event", lambda t, d: self.events.append({"type": "event", **d, "t": time.time()}))
        self.bus.subscribe("tello", lambda t, d: self.events.append({"type": "tello", **d}))
        self.bus.subscribe("command", self._log_cmd)

    def _log_cmd(self, t, d):
        if not d.get("cmd", "").startswith("rc "):
            self.events.append({"type": "command", **d})

    async def start(self) -> None:
        self.bus.bind_loop(asyncio.get_running_loop())
        for d in self.cfg.drones:
            node = DroneNode(d, self.bus, self.settings)
            node.recorder = Recorder(node, self.cfg.recordings_dir, self.settings)
            await node.start()
            self.nodes[d.id] = node
        self.bus.event(f"PAWN GCS {VERSION} ready - {len(self.nodes)} drone(s)", "success")

    async def stop(self) -> None:
        for n in self.nodes.values():
            if n.recorder:
                n.recorder.stop_log()
                n.recorder.flush()
            await n.stop()

    def node(self, drone_id: str) -> DroneNode:
        if drone_id not in self.nodes:
            raise KeyError(drone_id)
        return self.nodes[drone_id]

    def jpeg(self, node: DroneNode, fr) -> bytes:
        """Encode a frame once, share it with every viewer."""
        with self._jpeg_lock:
            cached = self._jpeg.get(node.id)
            if cached and cached[0] == fr.id:
                return cached[1]
        q = int(self.settings.get("video.jpeg_quality", 75))
        ok, buf = cv2.imencode(".jpg", fr.img, [cv2.IMWRITE_JPEG_QUALITY, q])
        data = buf.tobytes() if ok else b""
        with self._jpeg_lock:
            self._jpeg[node.id] = (fr.id, data)
        return data

    def status(self) -> dict:
        return {"version": VERSION, "uptime": round(time.time() - self.started),
                "clients": self.clients, "drones": [n.status() for n in self.nodes.values()]}
