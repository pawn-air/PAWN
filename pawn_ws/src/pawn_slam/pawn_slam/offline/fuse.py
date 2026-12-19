"""Metric, gravity-aligned trajectory of a run: tracker poses fused with the telemetry (fusion/metric.py).

    python3 -m pawn_slam.offline.fuse ../pawn_gcs/recordings/<session> --flight 1 -o /tmp/fused
    python3 -m pawn_slam.offline.fuse synthetic:forward_back -o /tmp/fused                  # exact ground truth
    python3 -m pawn_slam.offline.fuse <source> -o /tmp/fused --track /tmp/eval/<run>/orbslam3   # reuse a run

Uses the tracker's online poses by default, so the filter sees what a live system would; ``--final`` uses the poses
after ORB-SLAM3's refinement. The video/telemetry time offset is estimated from the whole sequence (or given with
``--offset``): the one thing here that is not causal.

Synthetic sequences get simulated Tello telemetry (quantised, noisy, delayed) and are compared with the ground
truth WITHOUT any alignment beyond the common start point: scale and gravity errors count. Recordings have no
ground truth; there the length of the first forward leg is printed, to compare with a tape measure.

Writes ``fused.tum`` (T_world_base), ``telemetry.tum`` (telemetry alone) and ``fused.png``.
"""
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ..common.align import Sim3
from ..common.metrics import path_length
from ..common.trajectory_io import write_tum
from ..common.transforms import Pose, mount_from_yaml, tello_attitude_to_rot
from ..fusion.metric import FusedPose, MetricFusion, TelemetrySample, estimate_time_offset
from ..tracking.base import TrackResult, read_results
from .session import Session, Telemetry
from .telemetry_track import NEEDED, telemetry_track, tello_velocity_to_world
from .track import TRACKERS, build_parser, config_path, track

SIM_DELAY = 0.15            # s, telemetry delay simulated for synthetic sequences
MAX_GAP = 0.5               # s, no interpolation across longer telemetry gaps
MAX_TOF_CM = 500.0          # readings above are out of range, not distances
SIGMA_TOF, SIGMA_H = 0.05, 0.10     # m: error of the time-of-flight distance (real flights: 1-5 cm) and of h


class TelemetrySampler:
    """Telemetry at any time as fusion samples, in the world frame of ``telemetry_track`` (same yaw0)."""

    def __init__(self, tel: Telemetry, yaw0_deg: float, offset: float = 0.0) -> None:
        ok = np.all([~np.isnan(tel[k]) for k in (*NEEDED, "vgz")], axis=0)
        self._tel = Telemetry({k: tel[k][ok] for k in ("t", *NEEDED, "vgz")})
        tof = tel["tof"][ok] if "tof" in tel.fields else np.full(int(ok.sum()), np.nan)
        self._has_tof = bool(np.any(~np.isnan(tof)))
        self._tof = np.where(tof <= MAX_TOF_CM, tof, np.nan)       # out of range reads as 6553
        self.yaw0, self.offset = yaw0_deg, offset
        self._v = tello_velocity_to_world(*(self._tel[k] for k in ("vgx", "vgy", "vgz")), yaw0_deg)

    def _covered(self, t: np.ndarray) -> np.ndarray:
        ts = self._tel.t
        i = np.clip(np.searchsorted(ts, t, side="right"), 1, len(ts) - 1)
        return (t >= ts[0]) & (t <= ts[-1]) & (ts[i] - ts[i - 1] <= MAX_GAP)

    def __call__(self, t_image: float) -> TelemetrySample | None:
        t = t_image + self.offset
        if len(self._tel) < 2 or not self._covered(np.array([t]))[0]:
            return None
        d = self._tel.at(t)
        v = np.array([np.interp(t, self._tel.t, self._v[:, k]) for k in range(3)])
        R = tello_attitude_to_rot(d["roll"], d["pitch"], d["yaw"] - self.yaw0)
        if not self._has_tof:
            return TelemetrySample(R, v, d["h"] / 100.0, SIGMA_H)
        return TelemetrySample(R, v, float(np.interp(t, self._tel.t, self._tof)) / 100.0 * R[2, 2], SIGMA_TOF)

    def speed(self, t: np.ndarray) -> np.ndarray:
        """|velocity| at telemetry times ``t``, NaN where there is none."""
        v = np.stack([np.interp(t, self._tel.t, self._v[:, k]) for k in range(3)], axis=-1)
        return np.where(self._covered(t), np.linalg.norm(v, axis=-1), np.nan)


def fuse(results: list[TrackResult], sampler: TelemetrySampler, mount: Pose, **kw) -> list[FusedPose]:
    f = MetricFusion(mount, **kw)
    return [f.step(r, sampler) for r in results]


def fuse_maps(results: list[TrackResult], sampler: TelemetrySampler, mount: Pose,
              **kw) -> tuple[list[FusedPose], dict[int, Sim3]]:
    """As :func:`fuse`, and where each map ended up in the world: {map_id: map -> world}."""
    f, fused, maps = MetricFusion(mount, **kw), [], {}
    for r in results:
        fused.append(f.step(r, sampler))
        placed = f.map_to_world(r)
        if placed is not None:
            maps[r.map_id] = placed
    return fused, maps


def first_leg(p: np.ndarray, back: float = 0.5) -> float:
    """Forward distance (x) of the first leg: the first maximum of x followed by ``back`` metres of return."""
    x = p[:, 0] - p[0, 0]
    top = np.maximum.accumulate(x)
    turned = np.nonzero((top - x > back) & (top > back))[0]
    return float(top[turned[0]] if len(turned) else top[-1])


@dataclass
class FuseSummary:
    label: str
    offset: float
    correlation: float
    fused: list[FusedPose]
    slam_fraction: float
    leg_fused: float
    leg_telemetry: float
    error: float | None = None              # m, RMS vs ground truth, no alignment (synthetic only)
    error_telemetry: float | None = None    # the same for telemetry alone
    path: float = math.nan                  # m, reference path
    maps: dict[int, Sim3] = field(default_factory=dict)       # map -> world, at each map's last pose
    track_dir: Path | None = None


def run(a: argparse.Namespace) -> FuseSummary:
    a.output.mkdir(parents=True, exist_ok=True)
    mount = mount_from_yaml(a.mount or config_path("tello1_mount.yaml"))
    track_dir = a.track
    if track_dir is None:
        track_dir = a.output / "track"
        args = [a.source, "-o", str(track_dir), "--tracker", a.tracker, "--step", str(a.step)]
        args += ["--flight", str(a.flight)] if a.flight else []
        args += ["--mount", str(a.mount)] if a.mount else []
        track(build_parser().parse_args(args))
    results = read_results(track_dir / ("final.csv" if a.final else "online.csv"))

    gt = None
    t0 = t1 = None
    label = a.source if a.source.startswith("synthetic:") else Path(a.source).name
    if a.source.startswith("synthetic:"):
        from ..synthetic.scene import TRAJECTORIES, parse_sequence
        from ..synthetic.telemetry import simulate_telemetry
        traj = TRAJECTORIES[parse_sequence(a.source.split(":", 1)[1])[0]](30.0)
        tel = simulate_telemetry(traj, delay=SIM_DELAY)
        gt = np.array([t for t, _ in traj]), np.array([p.t for _, p in traj])
    else:
        s = Session(a.source)
        tel = s.telemetry
        if a.flight:
            f = s.flights()[a.flight - 1]
            t0, t1 = f.t_start, f.t_end
            label += f" flight {a.flight}"
    base = telemetry_track(tel, t0, t1)

    sampler = TelemetrySampler(tel, base.yaw0_deg)
    off, corr = estimate_time_offset(results, sampler.speed)
    used = a.offset if a.offset is not None else (off if corr >= 0.8 else 0.0)
    sampler.offset = used
    fused, maps = fuse_maps(results, sampler, mount)

    have = [f for f in fused if f.T_world_base is not None]
    if not have:
        raise ValueError(f"{label}: no telemetry at any image time")
    t = np.array([f.t for f in have])
    p = np.array([f.T_world_base.t for f in have])
    # telemetry alone at the image times, same start point
    q = np.stack([np.interp(t + used, base.t, base.p[:, k]) for k in range(3)], axis=1)
    q[:, :2] += p[0, :2] - q[0, :2]
    out = FuseSummary(label, used, corr, fused, sum(f.source == "slam" for f in fused) / len(fused),
                      first_leg(p), first_leg(q), path=path_length(q), maps=maps, track_dir=track_dir)
    print(f"{label}: time offset {used * 1000:+.0f} ms" + (f" (estimated {off * 1000:+.0f} ms, correlation {corr:.3f})"
                                                           if not math.isnan(corr) else " (could not be estimated)"))
    for m in dict.fromkeys(f.map_id for f in fused if f.source == "slam"):
        sc = [f for f in fused if f.source == "slam" and f.map_id == m]
        v = np.array([f.scale for f in sc])
        print(f"  map {m}: scale {v[0]:.3f} -> {v[-1]:.3f} m/unit (min {v.min():.3f}, max {v.max():.3f}), "
              f"1-sigma {100 * sc[-1].scale_sigma:.1f} %, metric from {sc[0].t - results[0].t:.1f} s")
    print(f"  poses: {100 * out.slam_fraction:.0f} % SLAM, the rest telemetry dead reckoning")
    ref = None
    if gt is not None:
        ref = np.stack([np.interp(t, gt[0], gt[1][:, k]) for k in range(3)], axis=1)
        ref[:, :2] += p[0, :2] - ref[0, :2]
        out.path = path_length(ref)
        out.error, out.error_telemetry = (float(np.sqrt(np.mean(np.sum((x - ref) ** 2, axis=1)))) for x in (p, q))
        print(f"  error vs ground truth (no alignment): fused {100 * out.error:.1f} cm, telemetry alone "
              f"{100 * out.error_telemetry:.1f} cm, path {out.path:.2f} m")
    print(f"  first forward leg: fused {out.leg_fused:.2f} m, telemetry alone {out.leg_telemetry:.2f} m")

    write_tum(a.output / "fused.tum", t, [f.T_world_base for f in have], comment=f"{label}: SLAM + telemetry, world")
    base.write_tum(a.output / "telemetry.tum", comment=f"{label}: telemetry alone, world")
    _plot(have, t, p, q, ref, a.output / "fused.png", label)
    return out


def _plot(have, t, p, q, ref, path, title) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    tt = t - t[0]
    slam = np.array([f.source == "slam" for f in have])
    fig = plt.figure(figsize=(12, 7.5))
    top = fig.add_subplot(1, 2, 1)
    axes = [fig.add_subplot(4, 2, 2 * k + 2) for k in range(4)]
    curves = [(q, "tab:blue", "telemetry alone"), (p, "tab:orange", "fused")]
    if ref is not None:
        curves.insert(0, (ref, "0.4", "ground truth"))
    for c, color, name in curves:
        top.plot(-c[:, 1], c[:, 0], color=color, lw=1.3, label=name)
        for k in range(3):
            axes[k].plot(tt, c[:, k], color=color, lw=1)
    for ax, lab in zip(axes, ["x [m]", "y [m]", "z [m]", "scale [m/unit]"]):
        ax.set_ylabel(lab, fontsize=8)
        ax.grid(alpha=0.3)
        ax.fill_between(tt, 0, 1, where=~slam, transform=ax.get_xaxis_transform(), color="0.85", lw=0, zorder=0)
    axes[3].plot(tt, [f.scale if f.source == "slam" else np.nan for f in have], color="tab:green", lw=1)
    axes[3].set_xlabel("time [s]   (grey: telemetry only)")
    top.set_aspect("equal", adjustable="datalim")
    top.set_xlabel("right [m]")
    top.set_ylabel("forward [m]")
    top.grid(alpha=0.3)
    top.legend(fontsize=8)
    fig.suptitle(f"SLAM + telemetry, metric: {title}")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Fuse tracker poses with Tello telemetry into a metric trajectory")
    ap.add_argument("source", help="GCS session folder, or synthetic:forward_back / synthetic:square")
    ap.add_argument("-o", "--output", type=Path, required=True)
    ap.add_argument("--flight", type=int, help="only flight N of the session (1-based)")
    ap.add_argument("--tracker", choices=TRACKERS, default="orbslam3")
    ap.add_argument("--track", type=Path, help="reuse the output folder of an earlier track run of the same source")
    ap.add_argument("--final", action="store_true", help="use the tracker's refined poses instead of the online ones")
    ap.add_argument("--offset", type=float, help="telemetry time = image time + OFFSET (s); default: estimated")
    ap.add_argument("--step", type=int, default=2, help="use every N-th video frame (default 2: 15 fps)")
    ap.add_argument("--mount", type=Path, default=None, help="mount YAML (default: config/tello1_mount.yaml)")
    run(ap.parse_args(argv))
    return 0


if __name__ == "__main__":
    sys.exit(main())
