"""Offline processing of a recording, started from Flight review: ``pawn.sh cloud`` and ``pawn.sh vision``.

Each job is the repository's ``pawn.sh`` run as its own process (own session, so it outlives a GCS restart and
its windows stay open): ``cloud`` densifies the recording and opens the point cloud in Rerun, ``vision`` runs the
vision modules over ``video.mp4`` in a window and writes ``vision.mp4`` into the session folder. Their output goes to
``cloud.log`` / ``vision.log`` in the session folder. Nothing here talks to a drone.

``cloud`` takes the flight pawn.sh picks (the last one the video covers) or a chosen one; each flight's cloud is a job
of its own (``cloud_flight<n>``), so two Rerun windows can be open side by side. :meth:`OfflineJobs.flights` lists
a session's flights with ``pawn_slam``'s own Session (system python3, the package from the source tree), so the
list is the one pawn.sh decides on.

``pawn.sh`` is found next to the workspace (``<repo>/pawn.sh``) or at ``$PAWN_SH``.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable

KINDS = ("cloud", "vision")
MIN_FLIGHT_FRAMES = 30          # as pawn.sh: a flight with fewer video frames has nothing to densify

_FLIGHTS_PY = """
import json, sys
from pawn_slam.offline.session import Session
s = Session(sys.argv[1]); ft = s.frame_t
print(json.dumps([dict(n=k, start=f.t_start, end=f.t_end, frames=int(((ft >= f.t_start) & (ft <= f.t_end)).sum()))
                  for k, f in enumerate(s.flights(), 1)]))
"""


def find_pawn_sh(project_root: Path) -> Path | None:
    env = os.environ.get("PAWN_SH", "").strip()
    for p in ([Path(env)] if env else []) + [project_root.parents[2] / "pawn.sh"]:
        if p.is_file():
            return p.resolve()
    return None


def child_env() -> dict[str, str]:
    """The GCS's environment without its own virtualenv: pawn.sh needs the system python3 (ROS, torch, apt OpenCV).

    Not only PATH: importing the venv's pip OpenCV points LD_LIBRARY_PATH, QT_QPA_PLATFORM_PLUGIN_PATH and
    QT_QPA_FONTDIR into the venv, and the apt OpenCV of a child then loads those Qt plugins and aborts (SIGABRT,
    "Could not load the Qt platform plugin xcb"). So every path entry inside the venv is dropped, from any variable."""
    env = dict(os.environ)
    env.pop("PYTHONHOME", None)
    if sys.prefix == sys.base_prefix:
        return env
    venv = os.path.abspath(sys.prefix)
    inside = lambda d: os.path.isabs(d) and os.path.commonpath([os.path.abspath(d), venv]) == venv
    for k, v in list(env.items()):
        parts = v.split(os.pathsep)
        if not any(inside(d) for d in parts):
            continue
        keep = [d for d in parts if d and not inside(d)]
        if keep:
            env[k] = os.pathsep.join(keep)
        else:
            del env[k]
    env.pop("VIRTUAL_ENV", None)
    return env


def job_id(kind: str, flight: int | None) -> str:
    return f"{kind}_flight{flight}" if flight else kind


class Job:
    def __init__(self, kind: str, flight: int | None, folder: Path, proc: subprocess.Popen, log: Path) -> None:
        self.kind, self.flight, self.folder, self.proc, self.log = kind, flight, folder, proc, log
        self.id = job_id(kind, flight)
        self.t0 = time.time()
        self.t1: float | None = None
        self.code: int | None = None

    def as_dict(self) -> dict:
        state = "running" if self.code is None else "ok" if self.code == 0 else "failed"
        return {"kind": self.kind, "flight": self.flight, "state": state, "code": self.code, "log": self.log.name,
                "start": self.t0, "end": self.t1}


class OfflineJobs:
    def __init__(self, project_root: Path, publish: Callable[[str, dict], None],
                 event: Callable[[str, str], None]) -> None:
        self.script = find_pawn_sh(project_root)
        self.slam_src = project_root.parent / "pawn_slam"      # pawn_ws/src/pawn_slam
        self._publish, self._event = publish, event
        self._jobs: dict[tuple[Path, str], Job] = {}
        self._lock = threading.Lock()

    def status(self, folder: Path) -> dict:
        folder = folder.resolve()
        with self._lock:
            return {k: j.as_dict() for (f, k), j in self._jobs.items() if f == folder}

    def uses(self, folder: Path) -> bool:
        """True while a job still runs on ``folder`` (it may be writing into it)."""
        folder = folder.resolve()
        with self._lock:
            return any(f == folder and j.code is None for (f, _), j in self._jobs.items())

    def flights(self, folder: Path) -> list[dict]:
        """The session's flights: [{n, start, end, frames}] (frames: video frames inside the flight)."""
        env = child_env()
        env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(self.slam_src), env.get("PYTHONPATH", "")]))
        r = subprocess.run(["python3", "-c", _FLIGHTS_PY, str(folder)], env=env, capture_output=True, text=True,
                           timeout=60)
        if r.returncode:
            raise RuntimeError((r.stderr.strip().splitlines() or ["flight list failed"])[-1])
        out = json.loads(r.stdout)
        for f in out:
            f["video"] = f["frames"] >= MIN_FLIGHT_FRAMES
        return out

    def start(self, folder: Path, kinds=KINDS, flight: int | None = None) -> dict:
        """Start the jobs not already running on this session; ``flight`` (1-based) is for cloud only, None = the
        flight pawn.sh picks. Returns {job id: status}."""
        if self.script is None:
            raise FileNotFoundError("pawn.sh not found (set PAWN_SH)")
        if flight is not None and (not isinstance(flight, int) or isinstance(flight, bool) or flight < 1):
            raise ValueError("flight must be a number from 1")
        folder = folder.resolve()
        out = {}
        for kind in kinds:
            if kind not in KINDS:
                raise ValueError(f"unknown job {kind!r}")
            fl = flight if kind == "cloud" else None
            jid = job_id(kind, fl)
            with self._lock:
                cur = self._jobs.get((folder, jid))
                if cur and cur.code is None:
                    out[jid] = {**cur.as_dict(), "note": "already running"}
                    continue
                log = folder / f"{jid}.log"
                f = open(log, "w", encoding="utf-8")
                try:
                    proc = subprocess.Popen(["bash", str(self.script), "--no-build", kind, str(folder),
                                             *([str(fl)] if fl else [])],
                                            cwd=self.script.parent, env=child_env(), stdin=subprocess.DEVNULL,
                                            stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
                finally:
                    f.close()                      # the child has its own copy
                job = self._jobs[(folder, jid)] = Job(kind, fl, folder, proc, log)
            threading.Thread(target=self._wait, args=(job,), daemon=True).start()
            self._event(f"{jid}: started for {folder.name} (log: {log.name})", "info")
            out[jid] = job.as_dict()
        self._publish("jobs", {"session": folder.name, "jobs": self.status(folder)})
        return out

    def _wait(self, job: Job) -> None:
        code = job.proc.wait()
        with self._lock:
            job.code, job.t1 = code, time.time()
        if code == 0:
            self._event(f"{job.id}: finished for {job.folder.name}", "success")
        else:
            self._event(f"{job.id}: exited with code {code} for {job.folder.name} — see {job.log.name}", "error")
        self._publish("jobs", {"session": job.folder.name, "jobs": self.status(job.folder)})
