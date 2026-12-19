"""One map from several runs: recordings of different drones, or of one drone in several flights.

    python3 -m pawn_slam.offline.merge <session>#1 <other session>#1 -o /tmp/merged
    python3 -m pawn_slam.offline.merge synthetic:forward_back synthetic:forward_back@0.5,1.2,-20 -o /tmp/merged

``<session>#N`` is flight N of a recording. Every run is tracked and fused with its telemetry on its own (fuse.py, the
refined poses), so each has its own metric world that starts at its takeoff. Then the places they share align those
worlds (mapping/registration.py). Nothing is assumed about where or when the flights started. The global frame is the
first run's world, its scale the mean of all runs' estimates; a run without a common view with the others is reported and left out.

Writes ``merged.ply`` (one colour per run), ``merged.png`` (top and side view), ``run<k>.tum`` (T_global_base, while tracked) and
``run<k>/`` (the fuse output). ``--reuse`` takes the runs already in the output folder. For synthetic runs the
alignment is compared with the truth.
"""
from __future__ import annotations

import argparse
import math
import multiprocessing
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..common.align import Sim3
from ..common.trajectory_io import write_tum
from ..common.transforms import Pose, mount_from_yaml, rot_to_rpy
from ..mapping.cloud import write_ply
from ..mapping.global_map import GlobalMap
from ..mapping.submaps import DroneMap
from ..tracking.base import TrackState, read_map, read_results
from . import fuse
from .track import TRACKERS, config_path

COLORS = np.array([[255, 150, 30], [60, 140, 255], [60, 200, 90], [230, 70, 160]])


@dataclass
class MergeSummary:
    global_map: GlobalMap
    placed: dict[str, Sim3]             # {run name: its world -> global}
    xyz: np.ndarray
    errors: dict[str, tuple[float, float]]      # synthetic: {run name: (m, deg)} of the alignment


def _fuse_one(source: str, folder: Path, tracker: str, reuse: bool, step: int) -> fuse.FuseSummary:
    path, _, flight = source.partition("#")
    ns = argparse.Namespace(source=path, output=folder, flight=int(flight) if flight else None, tracker=tracker,
                            track=folder / "track" if reuse and (folder / "track" / "landmarks.npz").exists() else None,
                            final=True, offset=None, step=step, mount=None)
    return fuse.run(ns)


def run(sources: list[str], output: Path, tracker: str = "orbslam3", reuse: bool = False, step: int = 2) -> MergeSummary:
    output.mkdir(parents=True, exist_ok=True)
    names = [f"run{k + 1}" for k in range(len(sources))]
    # two at a time: ORB-SLAM3 itself uses several cores. spawn: fork can hang with the threads of OpenCV
    with ProcessPoolExecutor(min(2, len(sources)), mp_context=multiprocessing.get_context("spawn")) as ex:
        runs = list(ex.map(_fuse_one, sources, [output / n for n in names], [tracker] * len(sources),
                           [reuse] * len(sources), [step] * len(sources)))

    gm = GlobalMap(names, keep_samples=1000)
    keyframes, cameras = {}, {}
    cam_base = mount_from_yaml(config_path("tello1_mount.yaml")).inverse()
    for name, r in zip(names, runs):
        maps, features = read_map(r.track_dir)
        drone = DroneMap()
        for m, lm in maps.items():
            drone.update(m, lm, r.maps.get(m))
        gm.set_points(name, drone.landmarks())
        # with the final place of every map, also for the poses from before its scale was known well
        poses = {x.t: r.maps[x.map_id].pose(x.T_map_cam) for x in read_results(r.track_dir / "final.csv")
                 if x.state is TrackState.OK and x.map_id in r.maps}
        cameras[name] = poses
        keyframes[name] = [(f, poses[t]) for t, f in features.items() if t in poses]
    for name, kfs in keyframes.items():
        for f, T in kfs:
            gm.add_keyframe(name, f, T)

    # a run's scale is as uncertain as that of its last map
    sigma = {}
    for name, r in zip(names, runs):
        s = [f.scale_sigma for f in r.fused if f.source == "slam"]
        if s:
            sigma[name] = s[-1]
    placed, pairs = gm.placed(sigma), gm.alignments()
    print()
    for name, src, r in zip(names, sources, runs):
        print(f"{name}: {src}, {len(r.maps)} map(s), {len(keyframes[name])} keyframes")
    for (a, b), x in pairs.items():
        yaw = math.degrees(rot_to_rpy(x.a_b.R)[2])
        print(f"{b} in {a}: {' '.join(f'{v:+.2f}' for v in x.a_b.t)} m, yaw {yaw:+.1f} deg, scale {x.a_b.s:.3f} "
              f"({x.n} of {x.n_total} matched keyframes agree, {100 * x.rms:.0f} cm RMS)")
    print("scale corrections (mean of the runs' own estimates): "
          + ", ".join(f"{n} x {p.s:.3f}" for n, p in placed.items()))
    errors = {}
    for name, src in zip(names, sources):
        if name not in placed:
            print(f"{name}: NOT aligned (no common view with the others found), left out of the map")
        elif src.startswith("synthetic:") and sources[0].startswith("synthetic:") and name != names[0]:
            gt, T = _truth(sources[0], src), placed[names[0]].inverse() @ placed[name]
            errors[name] = float(np.linalg.norm(T.t - gt.t)), abs(math.degrees(rot_to_rpy(gt.R.T @ T.R)[2]))
            print(f"{name}: alignment error {100 * errors[name][0]:.1f} cm, {errors[name][1]:.1f} deg")

    xyz, who = gm.cloud(placed)
    i = np.clip(np.round(who).astype(int), 0, len(names) - 1)
    write_ply(output / "merged.ply", xyz, COLORS[i % len(COLORS)])
    paths = {}
    for name, r in zip(names, runs):
        if name in placed:
            t = list(cameras[name])
            poses = [placed[name].pose(T) @ cam_base for T in cameras[name].values()]
            write_tum(output / f"{name}.tum", t, poses, comment=f"{r.label}, global frame")
            paths[name] = np.array([p.t for p in poses])
    _plot(xyz, i, paths, names, sources, output / "merged.png")
    print(f"map: {len(xyz)} points; wrote {output}/merged.ply, merged.png")
    return MergeSummary(gm, placed, xyz, errors)


def _truth(a: str, b: str) -> Pose:
    from ..synthetic.scene import parse_sequence
    Ta, Tb = (parse_sequence(s.split(":", 1)[1])[1] for s in (a, b))
    return Ta.inverse() @ Tb


def _plot(xyz, who, paths, names, sources, path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (top, side) = plt.subplots(2, 1, figsize=(11, 11), height_ratios=(2.2, 1))
    for k, name in enumerate(names):
        if name not in paths:
            continue
        c = COLORS[k % len(COLORS)] / 255
        p, m = paths[name], xyz[who == k]
        for ax, j, sign in ((top, 1, 1), (side, 2, 1)):
            ax.plot(m[:, 0], sign * m[:, j], ".", ms=2, color=c, alpha=0.6)
            ax.plot(p[:, 0], sign * p[:, j], color=c * 0.6, lw=1.5, label=f"{name}: {Path(sources[k]).name}")
    for ax, lab in ((top, "y, left [m]"), (side, "z, up [m]")):
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x, forward [m]")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
        if len(xyz):                # the bulk of the points; a few distant ones would shrink everything
            ax.set_xlim(*(np.percentile(xyz[:, 0], (1, 99)) + (-1, 1)))
    top.legend(fontsize=8)
    top.set_title("merged map (dots) and flights (lines)")
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Merge several runs into one metric map")
    ap.add_argument("sources", nargs="+", help="<session>, <session>#FLIGHT, or synthetic:KIND[@x,y,yaw_deg]")
    ap.add_argument("-o", "--output", type=Path, required=True)
    ap.add_argument("--tracker", choices=TRACKERS, default="orbslam3")
    ap.add_argument("--reuse", action="store_true", help="do not track again the runs already in OUTPUT")
    ap.add_argument("--step", type=int, default=2, help="use every N-th video frame (default 2: 15 fps)")
    a = ap.parse_args(argv)
    run(a.sources, a.output, a.tracker, a.reuse, a.step)
    return 0


if __name__ == "__main__":
    sys.exit(main())
