"""Run a tracker over a recording (or a synthetic sequence) and compare it with a reference.

    python3 -m pawn_slam.offline.track ../pawn_gcs/recordings/<session> --flight 1 -o out/
    python3 -m pawn_slam.offline.track synthetic:forward_back -o out/
    python3 -m pawn_slam.offline.track ../pawn_gcs/recordings/<session> --flight 1 -o out/ --tracker orbslam3

Writes into the output folder: ``map<k>.tum`` (camera poses in each map's own frame and scale), ``track.png``
(each map Sim(3)-aligned to the reference: top view, x/y/z over time, inliers), ``frame.jpg`` (an image with
the tracked keypoints), ``online.csv`` and ``final.csv`` (every image's state and pose, as the tracker returned it
and after its final refinement), ``landmarks.npz`` and ``keyframes.npz`` (map points and keyframe
features, for merging runs: merge.py). The reference is the ground truth for synthetic sequences and the telemetry track
(camera position via the mount) for recordings: telemetry is a rough reference, not ground truth.

With ``--bag`` it also writes ``bag/``, a ROS 2 bag (MCAP) of the aligned run for RViz2 / Rerun: see export_bag.py.
That needs a sourced ROS 2 environment; the rest does not.
"""
from __future__ import annotations

import argparse
import re
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from ..common.align import ate
from ..common.metrics import RPE, local_scale, path_length, rpe
from ..common.camera_model import PinholeCamera
from ..common.trajectory_io import write_tum
from ..common.transforms import Pose, mount_from_yaml
from ..tracking.base import Tracker, TrackState, segments, write_map, write_results
from ..tracking.reference_vo import ReferenceVO

TRACKERS = ("reference", "orbslam3")


def make_tracker(name: str, cam: PinholeCamera, fps: float, workdir: Path, realtime: bool = True) -> Tracker:
    if name == "reference":
        return ReferenceVO(cam)
    if name == "orbslam3":
        from ..tracking.orbslam3 import ORBSLAM3Tracker
        return ORBSLAM3Tracker(cam, fps, realtime=realtime, workdir=workdir)
    raise ValueError(f"unknown tracker {name!r}, one of {TRACKERS}")


def config_path(name: str) -> Path:
    """A file of pawn_slam/config: from the source tree, else from the installed share folder."""
    src = Path(__file__).resolve().parents[2] / "config" / name
    if src.exists():
        return src
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("pawn_slam")) / "config" / name


def config_path_or_none(name: str) -> Path | None:
    try:
        path = config_path(name)
    except (LookupError, ImportError):      # neither a source tree nor an installed package
        return None
    return path if path.exists() else None


def drone_config(drone: str, kind: str) -> tuple[Path, bool]:
    """``config/<drone>_<kind>.yaml`` (kind: camera_info or mount; sim1, sim2 ... share ``sim_``), and True. Without
    that file: tello1's, and False. Another drone's calibration gives wrong distances, so the caller should say so."""
    name = "sim" if re.fullmatch(r"sim\d*", drone) else drone
    path = config_path_or_none(f"{name}_{kind}.yaml")
    return (path, True) if path else (config_path(f"tello1_{kind}.yaml"), False)


class _Source:
    """Frames and the reference for one run: ``ref_base(t)`` is the reference T_world_base (or None)."""

    def __init__(self, label, frames, ref_base, ref_name, ns, mount: Pose):
        self.label, self.frames, self.ref_base, self.ref_name, self.ns, self.mount = \
            label, frames, ref_base, ref_name, ns, mount

    def ref_cam(self, t: float):
        """Reference camera position at t, or None."""
        b = self.ref_base(t)
        return None if b is None else (b @ self.mount).t


def _source(args, cam: PinholeCamera) -> _Source:
    mount = mount_from_yaml(args.mount)
    if args.source.startswith("synthetic:"):
        from ..synthetic.scene import SyntheticSequence
        seq = SyntheticSequence.make(cam, args.source.split(":", 1)[1], fps=30.0 / args.step, T_base_cam=mount)
        gt = {round(t, 6): T_wb for t, T_wb in seq.trajectory}
        # the synthetic camera and mount are tello1's: same topic names, so the same RViz config works
        return _Source(args.source, seq.frames(), lambda t: gt.get(round(t, 6)), "ground truth",
                       args.ns or "tello1", mount)

    from .session import Session
    from .telemetry_track import telemetry_track
    s = Session(args.source)
    t0 = t1 = None
    label = s.name
    if args.flight:
        f = s.flights()[args.flight - 1]
        t0, t1 = f.t_start, f.t_end
        label += f" flight {args.flight}"
    buf = telemetry_track(s.telemetry, t0, t1).pose_buffer()
    frames = ((fr.t, fr.image) for fr in s.frames(t0, t1, step=args.step))
    return _Source(label, frames, buf.lookup, "telemetry (rough, not ground truth)",
                   args.ns or s.meta.get("drone", "tello1"), mount)


_STATE_BGR = {TrackState.OK: (0, 220, 0), TrackState.INITIALIZING: (0, 200, 255), TrackState.LOST: (0, 0, 255)}


def debug_image(img: np.ndarray, r, scale: float = 1.0) -> np.ndarray:
    """BGR image with the tracked keypoints and the tracker state drawn, resized by ``scale``."""
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img.copy()
    if scale != 1.0:
        vis = cv2.resize(vis, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    color = _STATE_BGR[r.state]
    if r.keypoints is not None:
        for u, v in np.asarray(r.keypoints) * scale:
            cv2.circle(vis, (int(round(u)), int(round(v))), max(2, round(3 * scale)), color, 1, cv2.LINE_AA)
    text = f"{r.state.value}  map {r.map_id}  {r.n_inliers} inliers" + ("  KF" if r.keyframe else "")
    fs = 0.9 * max(scale, 0.5)
    cv2.putText(vis, text, (10, int(10 + 30 * fs)), cv2.FONT_HERSHEY_SIMPLEX, fs, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(vis, text, (10, int(10 + 30 * fs)), cv2.FONT_HERSHEY_SIMPLEX, fs, color, 2, cv2.LINE_AA)
    return vis


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Run a tracker on a recording or a synthetic sequence")
    ap.add_argument("source", help="GCS session folder, or synthetic:forward_back / synthetic:square")
    ap.add_argument("-o", "--output", type=Path, required=True, help="output folder")
    ap.add_argument("--flight", type=int, help="only flight N of the session (1-based)")
    ap.add_argument("--step", type=int, default=2, help="use every N-th video frame (default 2: 15 fps)")
    ap.add_argument("--camera", type=Path, default=None, help="camera_info YAML (default: config/tello1_camera_info.yaml)")
    ap.add_argument("--mount", type=Path, default=None, help="mount YAML (default: config/tello1_mount.yaml)")
    ap.add_argument("--bag", action="store_true", help="also write OUTPUT/bag, a ROS 2 bag for RViz2 / Rerun "
                                                       "(needs a sourced ROS 2 environment)")
    ap.add_argument("--bag-scale", type=float, default=0.5, help="debug image size in the bag (default 0.5)")
    ap.add_argument("--bag-jpeg", action="store_true", help="JPEG images in the bag: ~10x smaller, Rerun reads them, "
                                                            "RViz needs ros-jazzy-compressed-image-transport")
    ap.add_argument("--tracker", choices=TRACKERS, default="reference",
                    help="reference (OpenCV VO in this package) or orbslam3 (needs scripts/build_orbslam3.sh)")
    ap.add_argument("--fast", action="store_true", help="orbslam3: feed frames as fast as it takes them instead of "
                                                       "at the recorded rate (results then differ from live)")
    ap.add_argument("--ns", help="drone namespace for bag topics and frames (default: the session's drone id)")
    return ap


@dataclass
class MapStats:
    map_id: int
    n_poses: int
    t_start: float                  # s after the first image
    t_end: float
    aligned: bool = False           # enough reference poses for a Sim(3) alignment
    ate: float = float("nan")       # m, RMS after Sim(3) alignment
    path: float = float("nan")      # m, reference path length over the map's poses
    scale: float = float("nan")     # metres per map unit (the alignment's scale)
    rpe: RPE | None = None          # over 1 s
    scale_lo: float = float("nan")  # local scale (tracker / reference) over 1 m stretches: min, max
    scale_hi: float = float("nan")


@dataclass
class RunSummary:
    label: str
    tracker: str
    ref_name: str
    n_images: int
    n_ok: int
    n_initializing: int
    n_lost: int
    duration: float                 # s, first to last image
    t_first_ok: float | None        # s after the first image
    ms_per_image: float             # tracker processing time (not counting waits for the recorded rate)
    maps: list[MapStats] = field(default_factory=list)

    @property
    def aligned(self) -> list[MapStats]:
        return [m for m in self.maps if m.aligned]

    @property
    def ate(self) -> float:
        """RMS over the poses of all aligned maps (each map aligned on its own)."""
        a = self.aligned
        n = sum(m.n_poses for m in a)
        return float(np.sqrt(sum(m.ate ** 2 * m.n_poses for m in a) / n)) if n else float("nan")

    @property
    def path(self) -> float:
        return float(sum(m.path for m in self.aligned)) if self.aligned else float("nan")

    @property
    def rpe_relative(self) -> float:
        a = [m for m in self.aligned if m.rpe is not None and m.rpe.n]
        n = sum(m.rpe.n for m in a)
        return float(sum(m.rpe.relative * m.rpe.n for m in a) / n) if n else float("nan")


def track(a: argparse.Namespace) -> RunSummary:
    """The whole run: track, write the outputs into a.output, return the numbers."""
    a.camera = a.camera or config_path("tello1_camera_info.yaml")
    a.mount = a.mount or config_path("tello1_mount.yaml")
    cam = PinholeCamera.from_yaml(a.camera)
    src = _source(a, cam)
    label, ref_name = src.label, src.ref_name
    if a.bag:
        from .export_bag import Sim3, write_track_bag   # imports ROS 2: only when asked
    a.output.mkdir(parents=True, exist_ok=True)
    results, snapshot, images, clouds, keyframes = [], None, [], {}, {}
    busy = 0.0
    with make_tracker(a.tracker, cam, 30.0 / a.step, a.output / a.tracker, realtime=not a.fast) as vo:
        for k, (t, img) in enumerate(src.frames):
            idle0, c0 = vo.idle_s, time.perf_counter()
            r = vo.track(t, img)
            busy += time.perf_counter() - c0 - (vo.idle_s - idle0)
            results.append(r)
            if r.state is TrackState.OK and snapshot is None and k > 30:
                snapshot = (img, r)
            if r.keyframe:
                keyframes[t] = vo.features()
            if a.bag:
                images.append(cv2.imencode(".jpg", debug_image(img, r, a.bag_scale),
                                           [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes())
                if r.keyframe:
                    clouds[k] = vo.map_points()
        online_ok = sum(r.state is TrackState.OK for r in results)
        write_results(a.output / "online.csv", results)     # as a live system sees them
        results, final_points = vo.finish(results)
    if not results:
        raise ValueError(f"{label}: no images")
    write_results(a.output / "final.csv", results)          # refined afterwards (the same for the reference VO)
    write_map(a.output, final_points, keyframes)
    for mid, pts in final_points.items():      # the final map points at each map's last tracked image
        last = max((i for i, r in enumerate(results) if r.map_id == mid and r.state is TrackState.OK), default=None)
        if last is not None:
            clouds[last] = pts.xyz

    states = [r.state for r in results]
    t0 = results[0].t
    first_ok = next((r.t - t0 for r in results if r.state is TrackState.OK), None)
    summary = RunSummary(label, vo.name, ref_name, len(results), states.count(TrackState.OK),
                         states.count(TrackState.INITIALIZING), states.count(TrackState.LOST),
                         results[-1].t - t0, first_ok, 1000 * busy / len(results))
    print(f"{label}: {len(results)} images  OK {summary.n_ok}  initializing {summary.n_initializing}  "
          f"lost {summary.n_lost}" + (f"  (online OK {online_ok}: final poses differ)" if online_ok != summary.n_ok
                                       else ""))
    segs = segments(results)
    aligned, sims = {}, {}
    for mid, (ts, ps) in segs.items():
        write_tum(a.output / f"map{mid}.tum", ts, ps, comment=f"{vo.name} on {label}, map {mid} (own frame and scale)")
        ms = MapStats(mid, len(ts), ts[0] - t0, ts[-1] - t0)
        pairs = [(t, p.t, src.ref_cam(t)) for t, p in zip(ts, ps) if src.ref_cam(t) is not None]
        line = f"  map {mid}: {len(ts)} poses {ms.t_start:6.1f} .. {ms.t_end:6.1f} s"
        if len(pairs) >= 10:
            tt = np.array([x[0] for x in pairs])
            est, rp = np.array([x[1] for x in pairs]), np.array([x[2] for x in pairs])
            e = ate(est, rp)
            sc = local_scale(e.aligned, rp, 1.0)
            ms.aligned, ms.ate, ms.path, ms.scale = True, e.rmse, path_length(rp), e.scale
            ms.rpe = rpe(tt, e.aligned, rp, 1.0)
            if len(sc):
                ms.scale_lo, ms.scale_hi = float(sc.min()), float(sc.max())
            aligned[mid] = (tt, e.aligned, rp)
            if a.bag:
                sims[mid] = Sim3(e.scale, e.R, e.t)
            line += (f", ATE vs {ref_name}: {e.rmse * 100:.1f} cm ({100 * e.rmse / max(ms.path, 1e-9):.1f} % of "
                     f"{ms.path:.2f} m), RPE(1 s) {100 * ms.rpe.relative:.1f} %")
        else:
            line += ", too few reference poses to align"
        summary.maps.append(ms)
        print(line)

    _plot(results, aligned, a.output / "track.png", f"{vo.name}: {label}", ref_name)
    if snapshot is not None:
        cv2.imwrite(str(a.output / "frame.jpg"), debug_image(*snapshot))
    if a.bag:
        from ..ros.msgs import scaled_camera
        n = write_track_bag(a.output / "bag", results, images, sims, src.ref_base, src.mount,
                            scaled_camera(cam, a.bag_scale), clouds, src.ns, jpeg=a.bag_jpeg)
        print(f"  bag: {n} messages, maps {sorted(sims)} aligned, namespace /{src.ns}")
    print(f"wrote {a.output}/: " + ", ".join(sorted(p.name for p in a.output.iterdir())))
    return summary


def main(argv=None) -> int:
    track(build_parser().parse_args(argv))
    return 0


def _plot(results, aligned, path, title, ref_name) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = results[0].t
    fig = plt.figure(figsize=(12, 7.5))
    top = fig.add_subplot(1, 2, 1)
    axes = [fig.add_subplot(4, 2, 2 * k + 2) for k in range(4)]
    first = True
    for mid, (tt, est, rp) in aligned.items():
        top.plot(-rp[:, 1], rp[:, 0], color="tab:blue", lw=1.5, label=ref_name if first else None)
        top.plot(-est[:, 1], est[:, 0], color="tab:orange", lw=1, label="tracker, Sim(3)-aligned" if first else None)
        for k in range(3):
            axes[k].plot(tt - t0, rp[:, k], color="tab:blue", lw=1)
            axes[k].plot(tt - t0, est[:, k], color="tab:orange", lw=1)
        first = False
    top.set_aspect("equal", adjustable="datalim")
    top.set_xlabel("right [m]")
    top.set_ylabel("forward [m]")
    top.grid(alpha=0.3)
    top.legend(fontsize=8)
    top.set_title("top view (each map aligned separately)")
    for k, lab in enumerate(["x [m]", "y [m]", "z [m]"]):
        axes[k].set_ylabel(lab, fontsize=8)
        axes[k].grid(alpha=0.3)
        axes[k].tick_params(labelbottom=False)
    tt = np.array([r.t - t0 for r in results])
    axes[3].plot(tt, [r.n_inliers for r in results], lw=1, color="tab:green")
    lost = [r.t - t0 for r in results if r.state is TrackState.LOST]
    axes[3].plot(lost, [0] * len(lost), "rx", ms=4, label="lost")
    axes[3].set_ylabel("inliers", fontsize=8)
    axes[3].set_xlabel("time [s]")
    axes[3].grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


if __name__ == "__main__":
    sys.exit(main())
