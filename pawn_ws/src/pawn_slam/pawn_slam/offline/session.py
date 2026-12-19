"""Reader for a PAWN GCS recording session (pawn_gcs 3.1+), the input of every offline SLAM tool.

A session folder holds (see pawn_gcs/core/recorder.py):
    meta.json        drone, start time; ``video`` summary; ``end`` only if the GCS closed the log cleanly
    telemetry.csv    every Tello state packet: ``t`` (unix s, GCS receive time) + raw fields + rc sent
    frames.csv       one row per video.mp4 frame: ``frame``, ``t`` (decode time, same clock), ``src_id``
    video.mp4        every decoded frame exactly once, in frames.csv order

Telemetry is kept as received (Tello SDK units): pitch/roll/yaw deg (aircraft signs, see
``transforms.tello_attitude_to_rot``), vgx/vgy/vgz dm/s, h/tof cm, agx/agy/agz mg, baro m, time s (motor time),
bat %, templ/temph degC. Missing values (e.g. mission-pad fields of a non-EDU Tello) are NaN.
"""
from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator

import numpy as np

ANGLE_FIELDS = ("pitch", "roll", "yaw")


@dataclass(frozen=True, eq=False)
class VideoFrame:
    index: int          # row in frames.csv == frame number in video.mp4
    t: float            # decode time, unix s (telemetry clock)
    src_id: int         # decoder frame id; a jump > 1 means frames lost before the writer
    image: np.ndarray   # BGR


@dataclass(frozen=True)
class Flight:
    t_start: float      # first state packet with the motors running
    t_end: float        # last one


class Telemetry:
    """Numeric telemetry columns, sorted by ``t``, with interpolated lookup."""

    def __init__(self, columns: dict[str, np.ndarray]) -> None:
        order = np.argsort(columns["t"], kind="stable")
        self.columns = {k: v[order] for k, v in columns.items()}
        self.t = self.columns["t"]
        # yaw jumps -180 <-> 180: interpolate it unwrapped (NaN-safe), wrap the result back
        yaw = self.columns.get("yaw")
        self._yaw_unwrapped = None
        if yaw is not None:
            ok = ~np.isnan(yaw)
            u = np.full_like(yaw, np.nan)
            u[ok] = np.degrees(np.unwrap(np.radians(yaw[ok])))
            self._yaw_unwrapped = u

    def __len__(self) -> int:
        return len(self.t)

    def __getitem__(self, field: str) -> np.ndarray:
        return self.columns[field]

    @property
    def fields(self) -> list[str]:
        return [k for k in self.columns if k != "t"]

    def at(self, t: float) -> dict[str, float] | None:
        """Every field linearly interpolated at time ``t``; None outside the recorded span."""
        if len(self.t) == 0 or t < self.t[0] or t > self.t[-1]:
            return None
        out = {}
        for k, v in self.columns.items():
            if k == "t":
                continue
            src = self._yaw_unwrapped if k == "yaw" else v
            out[k] = _interp(t, self.t, src)
            if k == "yaw" and not math.isnan(out[k]):
                out[k] = (out[k] + 180.0) % 360.0 - 180.0
        out["t"] = float(t)
        return out


def _interp(t: float, ts: np.ndarray, v: np.ndarray) -> float:
    i = int(np.searchsorted(ts, t, side="right"))
    if i == 0:
        return float(v[0])
    if i >= len(ts):
        return float(v[-1])
    t0, t1, v0, v1 = ts[i - 1], ts[i], v[i - 1], v[i]
    if math.isnan(v0) or math.isnan(v1):
        return float(v0 if t - t0 <= t1 - t else v1)
    if t1 == t0:
        return float(v1)
    return float(v0 + (v1 - v0) * (t - t0) / (t1 - t0))


def _read_numeric_csv(path: Path, skip: tuple[str, ...] = ()) -> dict[str, np.ndarray]:
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f))
    if not rows:
        raise ValueError(f"{path} is empty")
    header, body = rows[0], rows[1:]
    cols = {}
    for j, name in enumerate(header):
        if name in skip:
            continue
        vals = np.full(len(body), np.nan)
        for i, r in enumerate(body):
            if j < len(r) and r[j] != "":
                try:
                    vals[i] = float(r[j])
                except ValueError:
                    pass
        cols[name] = vals
    return cols


class Session:
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        if not (self.path / "telemetry.csv").exists():
            raise FileNotFoundError(f"{self.path} is not a GCS session (no telemetry.csv)")
        meta_p = self.path / "meta.json"
        self.meta: dict = json.loads(meta_p.read_text("utf-8")) if meta_p.exists() else {}
        self.telemetry = Telemetry(_read_numeric_csv(self.path / "telemetry.csv", skip=("raw",)))

        self.frame_t = np.empty(0)
        self.frame_src_id = np.empty(0, dtype=int)
        fp = self.path / "frames.csv"
        if fp.exists():
            fc = _read_numeric_csv(fp)
            idx = fc["frame"].astype(int)
            if not np.array_equal(idx, np.arange(len(idx))):
                raise ValueError(f"{fp}: frame column is not 0..N-1")
            self.frame_t = fc["t"]
            self.frame_src_id = fc["src_id"].astype(int)

    # ----------------------------------------------------------------- summary
    @property
    def name(self) -> str:
        return self.path.name

    @property
    def has_video(self) -> bool:
        return len(self.frame_t) > 0 and (self.path / "video.mp4").exists()

    @property
    def closed_cleanly(self) -> bool:
        """False when the GCS was killed before closing the log (meta.json has no ``end``)."""
        return "end" in self.meta

    @property
    def lost_frames(self) -> int:
        """Frames missing between decoder and video.mp4 (src_id jumps), e.g. dropped by a slow writer."""
        if len(self.frame_src_id) < 2:
            return 0
        d = np.diff(self.frame_src_id)
        return int(np.sum(d[d > 1] - 1))

    def flights(self, min_duration: float = 1.0) -> list[Flight]:
        """Spans where the motors run: the Tello's ``time`` field (motor seconds) advances."""
        mt, t = self.telemetry["time"], self.telemetry.t
        running = np.zeros(len(t), bool)
        running[1:] = np.diff(mt) > 0
        # a packet arriving between two increments (10 Hz telemetry, 1 s resolution) still counts as flying
        idx = np.flatnonzero(running)
        out, start, prev = [], None, None
        for i in idx:
            if start is None:
                start = prev = i
            elif t[i] - t[prev] > 1.5:
                out.append((start, prev))
                start = i
            prev = i
        if start is not None:
            out.append((start, prev))
        # the first increment comes ~1 s after motor start
        flights = [Flight(float(t[a] - 1.0), float(t[b])) for a, b in out]
        return [f for f in flights if f.t_end - f.t_start >= min_duration]

    def summary(self) -> str:
        t = self.telemetry.t
        lines = [f"session        {self.name}",
                 f"telemetry      {len(t)} packets, {t[-1] - t[0]:.1f} s" if len(t) else "telemetry      empty"]
        if self.has_video:
            ft = self.frame_t
            fps = (len(ft) - 1) / (ft[-1] - ft[0]) if len(ft) > 1 and ft[-1] > ft[0] else float("nan")
            lines.append(f"video          {len(ft)} frames, {ft[-1] - ft[0]:.1f} s, {fps:.1f} fps, "
                         f"{self.lost_frames} lost, starts {ft[0] - t[0]:+.1f} s after telemetry")
        else:
            lines.append("video          none")
        for k, f in enumerate(self.flights()):
            cover = ""
            if self.has_video:
                a, b = max(f.t_start, self.frame_t[0]), min(f.t_end, self.frame_t[-1])
                cover = f", video covers {max(0.0, b - a) / (f.t_end - f.t_start):.0%}"
            lines.append(f"flight {k + 1}       {f.t_start - t[0]:6.1f} .. {f.t_end - t[0]:6.1f} s "
                         f"({f.t_end - f.t_start:.1f} s{cover})")
        if not self.closed_cleanly:
            lines.append("note           log not closed cleanly (no 'end' in meta.json)")
        return "\n".join(lines)

    # ------------------------------------------------------------------- video
    def frames(self, t_start: float | None = None, t_end: float | None = None, step: int = 1) -> Iterator[VideoFrame]:
        """Video frames in order, optionally only those with ``t_start <= t <= t_end``, every ``step``-th one."""
        if not self.has_video:
            return
        import cv2
        lo = 0 if t_start is None else int(np.searchsorted(self.frame_t, t_start, side="left"))
        hi = len(self.frame_t) if t_end is None else int(np.searchsorted(self.frame_t, t_end, side="right"))
        cap = cv2.VideoCapture(str(self.path / "video.mp4"))
        if not cap.isOpened():
            raise IOError(f"cannot open {self.path / 'video.mp4'}")
        try:
            i = 0
            # decode sequentially: seeking in a long-GOP H.264 file is slow and not always frame-exact
            while i < hi:
                if i < lo or (i - lo) % step:
                    if not cap.grab():
                        break
                else:
                    ok, img = cap.read()
                    if not ok:
                        break
                    yield VideoFrame(i, float(self.frame_t[i]), int(self.frame_src_id[i]), img)
                i += 1
            if i < hi:
                raise IOError(f"video.mp4 ended after {i} frames, frames.csv lists {len(self.frame_t)}")
        finally:
            cap.release()

    def frames_with_telemetry(self, **kw) -> Iterator[tuple[VideoFrame, dict | None]]:
        """Like :meth:`frames`, each frame paired with the telemetry interpolated at its time."""
        for fr in self.frames(**kw):
            yield fr, self.telemetry.at(fr.t)


def main(argv=None) -> int:
    import argparse
    ap = argparse.ArgumentParser(description="Summarise GCS recording sessions")
    ap.add_argument("sessions", nargs="+", type=Path)
    a = ap.parse_args(argv)
    for i, p in enumerate(a.sessions):
        if i:
            print()
        print(Session(p).summary())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
