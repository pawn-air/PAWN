"""Dead-reckoned trajectory from Tello telemetry alone: the baseline SLAM is compared with.

    python3 -m pawn_slam.offline.telemetry_track <session> [--flight N] [-o track.tum] [--plot track.png]

Tello velocity frame (verified 2026-12-19 on the 3_meter_back_and_forth recordings against the rc sticks sent
and the height rate): vgx points along the heading where the Tello's yaw reads 0, vgy to its right, vgz down;
dm/s. The axes do NOT turn with the drone: yawed 145 deg, a forward stick shows up mostly in vgy.

Track frame ``world``: gravity aligned, FLU (x forward, y left, z up), m. x is the heading at the first sample
(yaw0), so "fly forward 3 m" is +3 m in x. Horizontal origin: the position at the first sample; z = 0 at the
takeoff ground (z is the Tello's height ``h``, cm in 10 cm steps).

x, y: trapezoidal integral of the horizontal velocity; never across a telemetry gap longer than ``max_gap``.
Orientation: ``tello_attitude_to_rot(roll, pitch, yaw - yaw0)``.

Accuracy: the velocities come in 0.1 m/s steps from the Tello's downward optical flow, which drifts over plain
floors: expect decimetres over a 3 m leg. A sanity reference for SLAM, not ground truth.
"""
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..common.pose_buffer import PoseBuffer
from ..common.trajectory_io import write_tum
from ..common.transforms import Pose, tello_attitude_to_rot
from .session import Session, Telemetry

NEEDED = ("roll", "pitch", "yaw", "vgx", "vgy", "h")


def tello_velocity_to_world(vgx, vgy, vgz, yaw0_deg: float) -> np.ndarray:
    """Tello vgx/vgy/vgz (dm/s; x = yaw-0 heading, y right, z down) -> (N, 3) m/s in the track's world frame
    (FLU, x = the heading where the Tello's yaw read ``yaw0_deg``)."""
    c, s = math.cos(math.radians(yaw0_deg)), math.sin(math.radians(yaw0_deg))
    # Tello velocity frame -> FLU (flip y, z) -> rotate by +yaw0 so x = heading at yaw0
    vx_flu, vy_flu = 0.1 * np.asarray(vgx, float), -0.1 * np.asarray(vgy, float)
    return np.stack([c * vx_flu - s * vy_flu, s * vx_flu + c * vy_flu, -0.1 * np.asarray(vgz, float)], axis=-1)


@dataclass
class TelemetryTrack:
    t: np.ndarray        # (N,) unix s
    p: np.ndarray        # (N, 3) position of base_link in world, m
    R: np.ndarray        # (N, 3, 3) R_world_base
    yaw0_deg: float      # Tello yaw that world x points along
    gaps: int            # telemetry gaps longer than max_gap (not integrated across)

    def __len__(self) -> int:
        return len(self.t)

    def pose(self, i: int) -> Pose:
        return Pose(self.R[i], self.p[i])

    def poses(self) -> list[Pose]:
        return [self.pose(i) for i in range(len(self))]

    def pose_buffer(self, max_gap: float | None = 0.5) -> PoseBuffer:
        buf = PoseBuffer(max_gap=max_gap)
        for i in range(len(self)):
            buf.add(float(self.t[i]), self.pose(i))
        return buf

    def write_tum(self, path, comment: str | None = None) -> None:
        write_tum(path, self.t, self.poses(), comment)


def telemetry_track(tel: Telemetry, t_start: float | None = None, t_end: float | None = None,
                    max_gap: float = 0.5) -> TelemetryTrack:
    t = tel.t
    m = np.ones(len(t), bool)
    if t_start is not None:
        m &= t >= t_start
    if t_end is not None:
        m &= t <= t_end
    for k in NEEDED:
        m &= ~np.isnan(tel[k])
    if not m.any():
        raise ValueError("no telemetry samples with roll/pitch/yaw/vgx/vgy/h in the requested span")
    t = t[m]
    roll, pitch, yaw, vgx, vgy, h = (tel[k][m] for k in NEEDED)

    yaw0 = float(yaw[0])
    v = tello_velocity_to_world(vgx, vgy, np.zeros_like(vgx), yaw0)[:, :2]

    p = np.zeros((len(t), 3))
    gaps = 0
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if dt > max_gap:
            gaps += 1
            p[i, :2] = p[i - 1, :2]
        else:
            p[i, :2] = p[i - 1, :2] + 0.5 * (v[i - 1] + v[i]) * dt
    p[:, 2] = h / 100.0
    R = np.stack([tello_attitude_to_rot(roll[i], pitch[i], yaw[i] - yaw0) for i in range(len(t))])
    return TelemetryTrack(t, p, R, yaw0, gaps)


# --------------------------------------------------------------------- report
def stats(tr: TelemetryTrack) -> dict[str, float]:
    xy = tr.p[:, :2]
    step = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    return {
        "duration_s": float(tr.t[-1] - tr.t[0]),
        "path_xy_m": float(step.sum()),
        "max_dist_xy_m": float(np.linalg.norm(xy - xy[0], axis=1).max()),
        "x_extent_m": float(np.ptp(xy[:, 0])),
        "y_extent_m": float(np.ptp(xy[:, 1])),
        "end_offset_xy_m": float(np.linalg.norm(xy[-1] - xy[0])),
        "max_height_m": float(tr.p[:, 2].max()),
        "yaw_range_deg": float(np.ptp(np.degrees(np.unwrap(np.radians(
            [math.degrees(math.atan2(R[1, 0], R[0, 0])) for R in tr.R]))))),
    }


def plot(tr: TelemetryTrack, path, title: str = "") -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = tr.t - tr.t[0]
    yaw = np.degrees(np.unwrap(np.arctan2(tr.R[:, 1, 0], tr.R[:, 0, 0])))
    fig = plt.figure(figsize=(11, 6.5))
    ax = fig.add_subplot(1, 2, 1)
    # top view with x (forward at t0) up and y (left) to the left, as seen from above
    ax.plot(-tr.p[:, 1], tr.p[:, 0], lw=1.5)
    ax.plot(-tr.p[0, 1], tr.p[0, 0], "o", color="tab:green", label="start")
    ax.plot(-tr.p[-1, 1], tr.p[-1, 0], "s", color="tab:red", label="end")
    ax.set_xlabel("right  [m]  (= -y)")
    ax.set_ylabel("forward at start  [m]  (x)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(alpha=0.3)
    ax.legend(loc="best", fontsize=8)
    ax.set_title("top view")
    for k, (data, lab) in enumerate([(tr.p[:, 0], "x [m]"), (tr.p[:, 1], "y [m]"), (tr.p[:, 2], "z = h [m]"),
                                     (yaw, "yaw from start [deg] (+ = left)")]):
        a = fig.add_subplot(4, 2, 2 * k + 2)
        a.plot(t, data, lw=1)
        a.set_ylabel(lab, fontsize=8)
        a.grid(alpha=0.3)
        if k < 3:
            a.tick_params(labelbottom=False)
    a.set_xlabel("time [s]")
    fig.suptitle(title or "telemetry track")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Trajectory from Tello telemetry (velocity integral + height)")
    ap.add_argument("session", type=Path, help="GCS session folder")
    ap.add_argument("--flight", type=int, help="only flight N (1-based, as session_info lists them)")
    ap.add_argument("-o", "--output", type=Path, help="write the track as a TUM file")
    ap.add_argument("--plot", type=Path, help="write a PNG: top view, x/y/z/yaw over time")
    ap.add_argument("--max-gap", type=float, default=0.5, help="do not integrate across longer gaps, s")
    a = ap.parse_args(argv)

    s = Session(a.session)
    t0 = t1 = None
    label = s.name
    if a.flight is not None:
        fl = s.flights()
        if not 1 <= a.flight <= len(fl):
            print(f"{s.name} has {len(fl)} flights", file=sys.stderr)
            return 2
        f = fl[a.flight - 1]
        t0, t1 = f.t_start, f.t_end
        label += f" flight {a.flight}"
    tr = telemetry_track(s.telemetry, t0, t1, a.max_gap)
    st = stats(tr)
    print(f"{label}: {len(tr)} samples, yaw0 {tr.yaw0_deg:.0f} deg, {tr.gaps} gaps > {a.max_gap} s")
    for k, v in st.items():
        print(f"  {k:16s} {v:8.2f}")
    if a.output:
        tr.write_tum(a.output, comment=f"pawn_slam telemetry_track: {label}\nframe: world (FLU, x = heading at start)")
        print(f"wrote {a.output}")
    if a.plot:
        plot(tr, a.plot, title=label)
        print(f"wrote {a.plot}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
