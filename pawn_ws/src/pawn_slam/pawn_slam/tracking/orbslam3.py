"""ORB-SLAM3 (monocular) as a :class:`Tracker`, through the ``pawn_orbslam3`` driver program.

ORB-SLAM3 (Campos et al., IEEE T-RO 2021) is GPLv3. It runs as a separate program (backends/orbslam3/, built
outside the repo by scripts/build_orbslam3.sh) and pawn_slam talks to it over a pipe: one frame in, one pose out.
Monocular only: the Tello's 10 Hz attitude/velocity telemetry is no IMU (no gyro rates), so ORB-SLAM3's inertial
modes do not apply; phase 3 fuses the telemetry instead.

ORB-SLAM3 maps in a separate thread, so how fast frames arrive changes the result: by default frames are fed at
their recorded rate (``realtime``), as live. Its map frame is the first keyframe's camera, its scale arbitrary;
a lost track starts a new map (``map_id``), and maps can later merge. :meth:`finish` returns the final poses:
bundle adjustment and loop closing move past keyframes, and every frame pose is re-derived from its keyframe.
"""
from __future__ import annotations

import os
import shutil
import struct
import subprocess
import tempfile
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from ..common.camera_model import PinholeCamera
from ..common.transforms import Pose
from .base import Features, Landmarks, Tracker, TrackResult, TrackState

DEPS = Path(os.environ.get("PAWN_DEPS", Path.home() / "pawn_deps"))
DEFAULT_EXECUTABLE = DEPS / "bin" / "pawn_orbslam3"
DEFAULT_VOCABULARY = DEPS / "ORB_SLAM3" / "Vocabulary" / "ORBvoc.txt"
_STATES = {0: TrackState.INITIALIZING, 1: TrackState.OK, 2: TrackState.LOST}


def settings_yaml(cam: PinholeCamera, fps: float, n_features: int = 1500, scale_factor: float = 1.2,
                  n_levels: int = 8, ini_th_fast: int = 20, min_th_fast: int = 7) -> str:
    """ORB-SLAM3 settings (format 1.0) for a plumb_bob pinhole camera fed raw (distorted) gray images.

    ``fps`` is the rate frames are fed at: ORB-SLAM3 uses it for its keyframe spacing rules.
    ORB defaults are ORB-SLAM3's (TUM/EuRoC examples), with more features for the 960x720 Tello image.
    """
    k1, k2, p1, p2, k3 = (float(v) for v in cam.D)
    return f"""%YAML:1.0
# written by pawn_slam.tracking.orbslam3 from camera_info {cam.name!r}
File.version: "1.0"
Camera.type: "PinHole"
Camera1.fx: {cam.fx:.6f}
Camera1.fy: {cam.fy:.6f}
Camera1.cx: {cam.cx:.6f}
Camera1.cy: {cam.cy:.6f}
Camera1.k1: {k1:.8f}
Camera1.k2: {k2:.8f}
Camera1.p1: {p1:.8f}
Camera1.p2: {p2:.8f}
Camera1.k3: {k3:.8f}
Camera.width: {cam.width}
Camera.height: {cam.height}
Camera.fps: {max(1, round(fps))}
Camera.RGB: 0
ORBextractor.nFeatures: {n_features}
ORBextractor.scaleFactor: {scale_factor}
ORBextractor.nLevels: {n_levels}
ORBextractor.iniThFAST: {ini_th_fast}
ORBextractor.minThFAST: {min_th_fast}
Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500.0
"""


def _descriptors(hexes: list[str]) -> np.ndarray:
    return np.frombuffer(bytes.fromhex("".join(hexes)), np.uint8).reshape(-1, 32)


def _pose(v) -> Pose | None:
    v = np.asarray(v, float)
    return None if not np.all(np.isfinite(v)) else Pose.from_quat(v[:3], v[3:7])


class ORBSLAM3Tracker(Tracker):
    name = "ORB-SLAM3 mono"

    def __init__(self, cam: PinholeCamera, fps: float, *, n_features: int = 1500, realtime: bool = True,
                 executable: str | Path | None = None, vocabulary: str | Path | None = None,
                 workdir: str | Path | None = None, startup_timeout: float = 120.0) -> None:
        self.cam, self.fps, self.realtime = cam, fps, realtime
        self.executable = Path(executable or DEFAULT_EXECUTABLE)
        self.vocabulary = Path(vocabulary or DEFAULT_VOCABULARY)
        for what, p in (("driver", self.executable), ("vocabulary", self.vocabulary)):
            if not p.exists():
                raise FileNotFoundError(f"ORB-SLAM3 {what} {p} not found: run pawn_slam/scripts/build_orbslam3.sh")
        self._own_workdir = workdir is None
        self.workdir = Path(workdir or tempfile.mkdtemp(prefix="pawn_orbslam3_"))
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.settings = self.workdir / "settings.yaml"
        self.settings.write_text(settings_yaml(cam, fps, n_features), "utf-8")
        self.log_path = self.workdir / "orbslam3.log"
        self.startup_timeout = startup_timeout
        self._proc: subprocess.Popen | None = None
        self._map_offset = 0          # map ids keep increasing across reset()
        self._start()

    # ------------------------------------------------------------------ process
    def _start(self) -> None:
        self._log = open(self.log_path, "ab")
        self._proc = subprocess.Popen([str(self.executable), str(self.vocabulary), str(self.settings)],
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self._log,
                                      start_new_session=True)      # Ctrl+C is for us; it ends when we close it
        t0 = time.monotonic()
        line = self._readline()          # the vocabulary takes ~10 s to load
        if line != "READY":
            raise self._error(f"expected READY, got {line!r}")
        self._load_time = time.monotonic() - t0
        self._clock: tuple[float, float] | None = None
        self._last_map = None

    def _readline(self) -> str:
        line = self._proc.stdout.readline()
        if not line:
            raise self._error("driver exited")
        return line.decode().strip()

    def _error(self, msg: str) -> RuntimeError:
        self._log.flush()
        tail = self.log_path.read_text("utf-8", "replace").splitlines()[-15:]
        code = self._proc.poll() if self._proc else None
        return RuntimeError(f"pawn_orbslam3: {msg} (exit code {code}); log {self.log_path}:\n" + "\n".join(tail))

    def _send(self, data: bytes) -> None:
        try:
            self._proc.stdin.write(data)
            self._proc.stdin.flush()
        except BrokenPipeError:
            raise self._error("driver exited") from None

    def close(self) -> None:
        if self._proc is not None:
            if self._proc.poll() is None:
                self._proc.kill()
            self._proc.wait()
            for f in (self._proc.stdin, self._proc.stdout):
                f.close()
            self._proc = None
            self._log.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    # ----------------------------------------------------------------- tracking
    def track(self, t: float, image: np.ndarray) -> TrackResult:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        h, w = gray.shape
        if (w, h) != (self.cam.width, self.cam.height):
            raise ValueError(f"image {w}x{h}, camera {self.cam.width}x{self.cam.height}")
        if self.realtime:                # no faster than recorded: ORB-SLAM3's mapping thread must keep up
            now = time.monotonic()
            if self._clock is None:
                self._clock = (now, t)
            else:
                wait = (t - self._clock[1]) - (now - self._clock[0])
                if wait > 0:
                    time.sleep(wait)
                    self.idle_s += wait
        self._send(b"F" + struct.pack("<dii", float(t), w, h) + np.ascontiguousarray(gray, np.uint8).tobytes())
        f = self._readline().split()
        k = self._readline().split()
        if f[0] != "F" or k[0] != "K":
            raise self._error(f"unexpected reply {f[:3]} {k[:2]}")
        state = _STATES[int(f[2])]
        T = _pose(f[6:13]) if state is TrackState.OK else None
        kps = np.array(k[2:], float).reshape(-1, 2)
        return TrackResult(t, state if T is not None or state is not TrackState.OK else TrackState.LOST, T,
                           self._map_offset + int(f[3]), f[4] == "1", int(f[5]), kps)

    def map_points(self) -> np.ndarray:
        self._send(b"P")
        p = self._readline().split()
        if p[0] != "P":
            raise self._error(f"unexpected reply {p[:2]}")
        return np.array(p[2:], float).reshape(-1, 3)

    def landmarks(self) -> tuple[Landmarks, list[int]]:
        self._send(b"D")
        d = self._readline().split()
        if d[0] != "D":
            raise self._error(f"unexpected reply {d[:2]}")
        m = int(d[1])
        alive = [self._map_offset + int(v) for v in d[2:2 + m]]
        p = d[3 + m:]
        return Landmarks(np.array([p[0::5], p[1::5], p[2::5]], float).T.reshape(-1, 3), _descriptors(p[4::5]),
                         np.array(p[3::5], int)), alive

    def features(self) -> Features:
        self._send(b"E")
        e = self._readline().split()
        if e[0] != "E":
            raise self._error(f"unexpected reply {e[:2]}")
        uv = np.array([e[2::3], e[3::3]], float).T.reshape(-1, 2)          # undistorted already
        return Features((uv - [self.cam.cx, self.cam.cy]) / [self.cam.fx, self.cam.fy], _descriptors(e[4::3]))

    def reset(self) -> None:
        """A fresh ORB-SLAM3 (new process): the next frame starts a new map."""
        self.close()
        self._map_offset += 1000
        self._start()

    def finish(self, results: list[TrackResult]) -> tuple[list[TrackResult], dict[int, Landmarks]]:
        """Stops ORB-SLAM3 and replaces the online poses of OK results by its final ones (same time, map may be
        renumbered by a merge). An OK result without a final pose (its keyframe went to a discarded map) becomes
        LOST. Returns the results and the final points of every map. The tracker is closed afterwards."""
        out = self.workdir / "final"
        if out.exists():
            shutil.rmtree(out)
        out.mkdir()
        path = str(out).encode()
        self._send(b"Q" + struct.pack("<I", len(path)) + path)
        reply = self._readline()
        if not reply.startswith("Q"):
            raise self._error(f"unexpected reply {reply!r}")
        self._proc.wait(timeout=30)
        self.close()

        frames = out / "frames.txt"
        fr = np.loadtxt(frames, ndmin=2) if frames.stat().st_size else np.empty((0, 9))    # empty: never had a map
        pts = [line.split() for line in (out / "points.txt").read_text("ascii").splitlines()]
        final_t = fr[:, 0] if len(fr) else np.empty(0)
        new = []
        for r in results:
            if r.state is not TrackState.OK:
                new.append(r)
                continue
            i = int(np.searchsorted(final_t, r.t))
            j = min((x for x in (i - 1, i) if 0 <= x < len(final_t)), key=lambda x: abs(final_t[x] - r.t),
                    default=None)
            if j is None or abs(final_t[j] - r.t) > 1e-4:
                new.append(replace(r, state=TrackState.LOST, T_map_cam=None))
            else:
                new.append(replace(r, T_map_cam=_pose(fr[j, 2:9]), map_id=self._map_offset + int(fr[j, 1])))
        by_map: dict[int, list] = {}
        for p in pts:
            by_map.setdefault(self._map_offset + int(p[0]), []).append(p)
        points = {m: Landmarks(np.array([p[1:4] for p in ps], float), _descriptors([p[5] for p in ps]),
                               np.array([p[4] for p in ps], int)) for m, ps in by_map.items()}
        return new, points
