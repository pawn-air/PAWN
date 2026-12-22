"""Recording: raw telemetry CSV, event/command JSONL, MP4 video, snapshots.

Each session is a folder ``recordings/<YYYYmmdd-HHMMSS>_<drone>/``:
    meta.json          drone, start/end time, SDK info
    telemetry.csv      every state packet as received: parsed fields + the raw string + rc sent by the GCS
    events.jsonl       events, commands (with reply + RTT), unsolicited drone messages
    udp.log            every datagram on the command port, both directions, rc and keepalives included
    video.mp4          FPV video (while video recording is on): every decoded frame exactly once,
                       presentation time = decode time (variable frame rate, no duplicated frames)
    frames.csv         one row per video.mp4 frame: frame index, decode time ``t`` (same clock as
                       telemetry.csv ``t``), decoder frame id (gaps = frames the writer had to drop)
    snapshots/*.jpg
meta.json ``video`` holds the frame count, dropped frames, first/last frame time and the encoder.
The web UI lists, downloads and replays sessions (Flight review tab).
"""
from __future__ import annotations

import csv
import json
import logging
import queue
import re
import shutil
import threading
import time
from datetime import datetime
from fractions import Fraction
from pathlib import Path
from typing import TYPE_CHECKING, Callable

import cv2

from .tello import STATE_FIELDS

if TYPE_CHECKING:
    from .node import DroneNode

log = logging.getLogger("pawn.rec")

TELEM_COLS = ["t", *STATE_FIELDS, "rc_lr", "rc_fb", "rc_ud", "rc_yw", "raw"]


_MS = Fraction(1, 1000)


class _VideoWriter(threading.Thread):
    """Writes every queued frame once; frames.csv maps each video frame to its decode time."""

    def __init__(self, path: Path, crf: int = 18) -> None:
        super().__init__(daemon=True, name="vidwriter")
        self.path = path
        self.crf = crf
        self.q: queue.Queue = queue.Queue(maxsize=120)
        self.frames = 0
        self.dropped = 0            # frames that never reached the queue (writer too slow)
        self.t_first: float | None = None
        self.t_last: float | None = None
        self.encoder = ""
        self._w = None
        self._pts = -1
        self._idx_f = open(path.with_name("frames.csv"), "w", newline="", encoding="utf-8")
        self._idx = csv.writer(self._idx_f)
        self._idx.writerow(["frame", "t", "src_id"])

    def _open(self, w: int, h: int) -> None:
        """Prefer H.264 via PyAV (plays in every browser, real timing); fall back to OpenCV mp4v."""
        try:
            import av
            self._c = av.open(str(self.path), "w")
            self._s = self._c.add_stream("libx264", rate=30)
            self._s.width, self._s.height, self._s.pix_fmt = w, h, "yuv420p"
            self._s.codec_context.time_base = _MS
            self._s.options = {"preset": "veryfast", "crf": str(self.crf)}
            self._av = av
            self._w = "av"
            self.encoder = f"libx264 crf {self.crf}, variable frame rate"
        except Exception as e:
            # mp4v has no per-frame timestamps: frames are still written once, but play back at a nominal
            # 30 fps - frames.csv is the only source of the real timing then
            log.info("PyAV H.264 writer unavailable (%s) - using OpenCV mp4v", e)
            self._w = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*"mp4v"), 30.0, (w, h))
            self.encoder = "opencv mp4v, nominal 30 fps (timing only in frames.csv)"

    def _write(self, img, t: float) -> None:
        if self._w == "av":
            fr = self._av.VideoFrame.from_ndarray(img, format="bgr24")
            self._pts = max(round((t - self.t_first) * 1000), self._pts + 1)  # strictly increasing
            fr.pts, fr.time_base = self._pts, _MS
            for pkt in self._s.encode(fr):
                self._c.mux(pkt)
        else:
            self._w.write(img)

    def run(self) -> None:
        while True:
            item = self.q.get()
            if item is None:
                break
            img, t, src_id = item
            if self._w is None:
                h, w = img.shape[:2]
                self.t_first = t
                self._open(w, h)
            self._write(img, t)
            self._idx.writerow([self.frames, f"{t:.6f}", src_id])
            self.frames += 1
            self.t_last = t
        if self._w == "av":
            for pkt in self._s.encode():
                self._c.mux(pkt)
            self._c.close()
        elif self._w is not None:
            self._w.release()
        self._idx_f.close()

    def summary(self) -> dict:
        return {"file": self.path.name, "index": "frames.csv", "frames": self.frames, "dropped": self.dropped,
                "t_first": self.t_first, "t_last": self.t_last, "encoder": self.encoder}


class Recorder:
    def __init__(self, node: "DroneNode", root: Path, settings) -> None:
        self.node = node
        self.root = root
        self.settings = settings
        self.session: Path | None = None
        self._csv = None
        self._csv_f = None
        self._ev_f = None
        self._wire_f = None
        self._t0 = 0.0
        self._vw: _VideoWriter | None = None
        self._meta: dict = {}
        self._lock = threading.Lock()
        self._finishers: list[threading.Thread] = []
        self._finishing: set[Path] = set()  # session folders whose video file is still being finalised
        self._was_connected = False
        self._stop_on_landing = False   # set by a takeoff: this recording ends when the motors stop
        self._motors_seen = False       # the motors ran since that takeoff
        b = node.bus
        b.subscribe("telemetry", self._on_telem)
        for topic in ("event", "command", "tello"):
            b.subscribe(topic, self._on_event)
        b.subscribe("link", self._on_link)
        node.frame_listeners.append(self._on_frame)
        node.link.on_wire = self._on_wire

    # ------------------------------------------------------------- sessions
    def status(self) -> dict:
        return {"logging": self.session is not None, "video": self._vw is not None,
                "session": self.session.name if self.session else None,
                "frames": self._vw.frames if self._vw else 0,
                "elapsed": round(time.time() - self._t0, 1) if self.session else 0}

    def _pub(self) -> None:
        self.node.bus.publish("recording", {"drone": self.node.id, **self.status()})

    def start_log(self) -> str:
        with self._lock:
            if self.session:
                return self.session.name
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            name, n = f"{stamp}_{self.node.id}", 2
            while (self.root / name).exists():            # never write into an earlier recording
                name, n = f"{stamp}_{self.node.id}_{n}", n + 1
            self.session = self.root / name
            (self.session / "snapshots").mkdir(parents=True, exist_ok=True)
            self._csv_f = open(self.session / "telemetry.csv", "w", newline="", encoding="utf-8")
            self._csv = csv.writer(self._csv_f)
            self._csv.writerow(TELEM_COLS)
            self._ev_f = open(self.session / "events.jsonl", "w", encoding="utf-8")
            self._wire_f = open(self.session / "udp.log", "w", encoding="utf-8")
            self._t0 = time.time()
            self._meta = {"drone": self.node.id, "name": self.node.cfg.name, "start": self._t0, "info": self.node.info}
            (self.session / "meta.json").write_text(json.dumps(self._meta, indent=2), "utf-8")
        self.node.bus.event(f"Logging started: {name}", "info", self.node.id, src="recorder")
        self._pub()
        return name

    def stop_log(self) -> None:
        self.stop_video()
        with self._lock:
            if not self.session:
                return
            self._meta.update({"end": time.time(), "duration_s": round(time.time() - self._t0, 1), "info": self.node.info})
            (self.session / "meta.json").write_text(json.dumps(self._meta, indent=2), "utf-8")
            for f in (self._csv_f, self._ev_f, self._wire_f):
                f.close()
            name = self.session.name
            self.session = None
            self._csv = self._csv_f = self._ev_f = self._wire_f = None
        self.node.bus.event(f"Logging stopped: {name}", "info", self.node.id, src="recorder")
        self._pub()

    def start_video(self) -> None:
        if self._vw:
            return
        if not self.session:
            self.start_log()
        self._vw = _VideoWriter(self.session / "video.mp4", int(self.settings.get("recording.video_crf", 18)))
        self._vw.start()
        self.node.bus.event("Video recording started", "info", self.node.id, src="recorder")
        self._pub()

    def stop_video(self) -> None:
        vw, self._vw = self._vw, None
        if vw:
            vw.q.put(None)
            self._finishing.add(vw.path.parent)
            self._pub()

            def _finish():  # flush the encoder off the event loop
                vw.join(timeout=30)
                self._save_video_meta(vw)
                self._finishing.discard(vw.path.parent)
                self.node.bus.event(f"Video saved ({vw.frames} frames, {vw.dropped} dropped)", "success",
                                    self.node.id, src="recorder")
                self._pub()
            t = threading.Thread(target=_finish, daemon=True)
            self._finishers.append(t)
            t.start()

    def _save_video_meta(self, vw: _VideoWriter) -> None:
        """Add the video summary to the meta.json of the session the video belongs to
        (the log may already be closed, or a new session started, when the encoder finishes)."""
        p = vw.path.with_name("meta.json")
        with self._lock:
            if self.session == vw.path.parent:
                self._meta["video"] = vw.summary()
                meta = self._meta
            else:
                try:
                    meta = json.loads(p.read_text("utf-8"))
                except Exception:
                    meta = {}
                meta["video"] = vw.summary()
            p.write_text(json.dumps(meta, indent=2), "utf-8")

    def on_takeoff(self) -> None:
        """A takeoff command is about to be sent. From the ground each takeoff gets a recording folder of its own
        (recording.session_per_takeoff): the open one is closed, a new one started. Then the video starts
        (recording.video_on_takeoff). In the air, or with the motor state unknown, the recording is not split."""
        if self.settings.get("recording.session_per_takeoff", True) and not self.node.motors_running:
            if self.session:
                self.stop_log()
            self.start_log()
        if self.settings.get("recording.video_on_takeoff", True) and not self._vw:
            self.start_video()
        if self.settings.get("recording.stop_on_landing", True) and self.session:
            self._stop_on_landing, self._motors_seen = True, False

    def _check_landing(self) -> None:
        """After a takeoff: once the motors ran and stopped again (land, emergency, or the drone landing by itself),
        the recording is closed, video included. A takeoff that never started the motors leaves it open."""
        if not self._stop_on_landing:
            return
        if self.node.motors_running:
            self._motors_seen = True
        elif self._motors_seen:
            self._stop_on_landing = False
            self.node.bus.event("Landed: recording stopped", "info", self.node.id, src="recorder")
            self.stop_log()

    def uses(self, folder: Path) -> bool:
        """True while this recorder still writes into ``folder`` (open log, or a video being finalised)."""
        folder = folder.resolve()
        vw = self._vw
        return any(p is not None and p.resolve() == folder
                   for p in (self.session, vw.path.parent if vw else None, *self._finishing))

    def flush(self, timeout: float = 30) -> None:
        """Wait for pending video files to be finalised (called on shutdown)."""
        for t in self._finishers:
            t.join(timeout)
        self._finishers.clear()

    def snapshot(self) -> str | None:
        fr = self.node.video.store.latest()
        if fr is None:
            self.node.bus.event("Snapshot failed: no video", "warn", self.node.id, src="recorder")
            return None
        folder = (self.session / "snapshots") if self.session else (self.root / "snapshots")
        folder.mkdir(parents=True, exist_ok=True)
        name = datetime.now().strftime("%H%M%S_%f")[:-3] + ".jpg"
        cv2.imwrite(str(folder / name), fr.img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.node.bus.event(f"Snapshot saved: {name}", "success", self.node.id, src="recorder")
        return name

    # ------------------------------------------------------------- handlers
    def _on_link(self, topic: str, d: dict) -> None:
        """Start the log when a connection is made, stop it on disconnect (LOG button still works in between)."""
        if d.get("drone") != self.node.id:
            return
        was, self._was_connected = self._was_connected, d["connected"]
        if not self.settings.get("recording.log_on_connect", True) or was == d["connected"]:
            return
        if d["connected"] and not self.session:
            self.start_log()
        elif not d["connected"] and self.session:
            self.stop_log()

    def _on_telem(self, topic: str, d: dict) -> None:
        if d.get("drone") != self.node.id:
            return
        self._check_landing()
        if not self._csv:
            return
        st = d["state"]
        row = [f"{d['t']:.3f}", *(st.get(k, "") for k in STATE_FIELDS), *d["rc"], d["raw"]]
        with self._lock:
            if self._csv:
                self._csv.writerow(row)

    def _on_event(self, topic: str, d: dict) -> None:
        if d.get("drone") not in (self.node.id, None) or not self._ev_f:
            return
        if topic == "command" and d.get("cmd", "").startswith("rc "):
            return
        self._write_ev({"type": topic, **d})

    def _write_ev(self, obj: dict) -> None:
        with self._lock:
            if self._ev_f:
                obj.setdefault("t", time.time())
                self._ev_f.write(json.dumps(obj, default=str) + "\n")
                self._ev_f.flush()

    def _on_wire(self, direction: str, text: str) -> None:
        with self._lock:
            if self._wire_f:
                self._wire_f.write(f"{time.time():.3f} {direction} {text}\n")

    def _on_frame(self, node, fr) -> None:
        vw = self._vw
        if vw:
            try:
                vw.q.put_nowait((fr.img, fr.t, fr.id))
            except queue.Full:
                vw.dropped += 1


# a session folder name: letters (any script), digits, space, . _ - ( ) +; no path parts, no leading dot
SESSION_NAME = re.compile(r"[^\W_][\w .()+-]{0,119}")
RESERVED = ("snapshots", "_exports")


class SessionIndex:
    def __init__(self, root: Path) -> None:
        self.root = root
        root.mkdir(parents=True, exist_ok=True)

    def list(self) -> list[dict]:
        out = []
        for p in self.root.iterdir():
            if not p.is_dir() or p.name in ("snapshots", "_exports"):
                continue
            meta = {}
            if (p / "meta.json").exists():
                try:
                    meta = json.loads((p / "meta.json").read_text("utf-8"))
                except Exception:
                    pass
            files = sorted(f.name for f in p.iterdir() if f.is_file())
            snaps = sorted(f.name for f in (p / "snapshots").glob("*.jpg")) if (p / "snapshots").exists() else []
            size = sum(f.stat().st_size for f in p.rglob("*") if f.is_file())
            out.append({"id": p.name, "meta": meta, "files": files, "snapshots": snaps, "size": size,
                        "open": "end" not in meta, "_t": meta.get("start") or p.stat().st_mtime})
        # newest first by recording start, not by folder name: a renamed session keeps its place
        out.sort(key=lambda s: (s["_t"], s["id"]), reverse=True)
        for s in out:
            del s["_t"]
        return out

    def path(self, session: str, file: str | None = None) -> Path:
        p = (self.root / Path(session).name)
        if file:
            parts = Path(file).parts
            p = p.joinpath(*[Path(x).name for x in parts])
        if not p.resolve().is_relative_to(self.root.resolve()):
            raise ValueError("bad path")
        return p

    def rename(self, session: str, new_name: str, busy: Callable[[Path], bool] = lambda p: False) -> str:
        """Rename the session's folder (the files inside keep their names). Returns the new id.
        ValueError: bad name · FileNotFoundError: no such session · FileExistsError: name taken ·
        RuntimeError: still being recorded."""
        new = " ".join(str(new_name).split())
        if not SESSION_NAME.fullmatch(new) or new.endswith(".") or new.lower() in RESERVED:
            raise ValueError("use letters, digits, space and . _ - ( ) + (max 120, starting with a letter or digit)")
        src = self.path(session)
        if session in RESERVED or not src.is_dir():
            raise FileNotFoundError(session)
        if new == src.name:
            return new
        dst = self.path(new)
        if dst.exists() and not (dst.resolve() == src.resolve()):   # a case-only rename on a case-insensitive disk is fine
            raise FileExistsError(new)
        if busy(src):
            raise RuntimeError("this session is in use: still being recorded, or cloud / vision still running on it")
        src.rename(dst)
        return new

    def delete(self, session: str) -> None:
        p = self.path(session)
        if p.exists():
            shutil.rmtree(p)
