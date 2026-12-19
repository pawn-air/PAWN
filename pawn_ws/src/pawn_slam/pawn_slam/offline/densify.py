"""Dense coloured point cloud of a run: plane sweep stereo (mapping/dense.py) on the images with the SLAM poses.

    python3 -m pawn_slam.offline.densify ../pawn_gcs/recordings/<session> --flight 1 -o /tmp/dense
    python3 -m pawn_slam.offline.densify <source> -o /tmp/dense --track /tmp/fused/track      # reuse a run

Tracks and fuses the run like fuse.py (refined poses), measures a depth map every ``--spacing`` metres of flight from
the images around it and keeps what several depth maps agree on. Offline only: about half a second per depth map. Writes ``dense.ply`` (x, y, z in the run's world, metres, with the image's colours), ``dense.png`` (views
from above and from the side) and ``depth.jpg`` (some images with their depth)."""
from __future__ import annotations

import argparse
import os
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from ..common.camera_model import PinholeCamera
from ..mapping.cloud import crowded, voxel_downsample, write_ply
from ..mapping.dense import DepthMap, Undistorter, View, consistent, plane_sweep, points
from ..tracking.base import TrackState, read_results
from . import fuse
from .track import TRACKERS, build_parser, config_path
from .track import _source as open_source


@dataclass
class DenseSummary:
    xyz: np.ndarray
    rgb: np.ndarray
    maps: list[DepthMap]
    masks: list[np.ndarray]
    K: np.ndarray


IMAGE_STEP = 0.1        # m between the images loaded
BASELINE = 0.3          # m: neighbours are about 1 to 4 times this far away. Less measures distant walls badly.


def choose(t: np.ndarray, p: np.ndarray, R: np.ndarray, spacing: float, max_turn_deg: float = 10.0) -> list[int]:
    """Indices of images ``spacing`` metres (or ``max_turn_deg``) apart along the flight."""
    out = [0]
    for i in range(1, len(t)):
        turn = np.degrees(np.arccos(np.clip((np.trace(R[out[-1]].T @ R[i]) - 1) / 2, -1, 1)))
        if np.linalg.norm(p[i] - p[out[-1]]) >= spacing or turn >= max_turn_deg:
            out.append(i)
    return out


def neighbours(k: int, p: np.ndarray, R: np.ndarray, spacing: float = BASELINE, n: int = 4) -> list[int]:
    """The ``n`` images best placed to measure the depth of image k: 1 to 4 ``spacing`` away, same direction."""
    d = np.linalg.norm(p - p[k], axis=1)
    facing = np.einsum("nij,ij->n", R, R[k]) > 1 + 2 * np.cos(np.radians(15.0))         # trace of the turn
    ok = np.flatnonzero((d > 0.8 * spacing) & (d < 4.5 * spacing) & facing)
    return list(ok[np.argsort(np.abs(d[ok] - 2.2 * spacing))][:n])


def run(a: argparse.Namespace) -> DenseSummary:
    a.output.mkdir(parents=True, exist_ok=True)
    f = fuse.run(argparse.Namespace(source=a.source, output=a.output / "fused", flight=a.flight, tracker=a.tracker,
                                    track=a.track, final=True, offset=None, step=2, mount=a.mount))
    poses = {r.t: f.maps[r.map_id].pose(r.T_map_cam) for r in read_results(f.track_dir / "final.csv")
             if r.state is TrackState.OK and r.map_id in f.maps}
    if len(poses) < 3:
        raise ValueError(f"{f.label}: no metric SLAM poses")
    t = np.array(list(poses))
    p, R = np.array([T.t for T in poses.values()]), np.array([T.R for T in poses.values()])
    ix = choose(t, p, R, IMAGE_STEP)
    wanted = {round(float(x), 5): k for k, x in enumerate(t[ix])}
    p, R = p[ix], R[ix]

    cam = PinholeCamera.from_yaml(a.camera or config_path("tello1_camera_info.yaml"))
    args = build_parser().parse_args([a.source, "-o", str(a.output)] + (["--flight", str(a.flight)] if a.flight else []))
    args.mount = a.mount or config_path("tello1_mount.yaml")
    und = Undistorter(cam, a.scale)
    views: dict[int, View] = {}
    colours: dict[int, np.ndarray] = {}
    for ti, img in open_source(args, cam).frames:
        k = wanted.get(round(ti, 5))
        if k is not None:
            views[k] = View(und(img), poses[t[ix[k]]])
            colours[k] = und.colour(img)

    refs = []
    for k in sorted(views):
        nb = [j for j in neighbours(k, p, R) if j in views]
        close = [np.linalg.norm(p[k] - p[q]) < a.spacing and np.trace(R[k].T @ R[q]) > 2.97 for q, _ in refs]
        if len(nb) >= 2 and sum(close) < 2 and not any(close[-1:]):         # a second time over a place, no more
            refs.append((k, nb))
    if not refs:
        raise ValueError(f"{f.label}: the drone hardly moved, nothing to measure depth with")
    print(f"{f.label}: {len(views)} images, {len(refs)} depth maps ...", flush=True)
    threads = cv2.getNumThreads()
    cv2.setNumThreads(1)                        # the maps run in parallel instead
    with ThreadPoolExecutor(max(1, min(6, (os.cpu_count() or 4) // 2))) as ex:       # ~0.2 GB each
        depth = list(ex.map(lambda r: plane_sweep(views[r[0]], [views[j] for j in r[1]], und.K), refs))
    cv2.setNumThreads(threads)
    maps = [DepthMap(d, views[k].T_world_cam) for d, (k, _) in zip(depth, refs)]
    maps = consistent(maps, und.K, a.min_views)
    masks = [~np.isnan(m.depth) for m in maps]

    xyz = [points(m, und.K)[ok] for m, ok in zip(maps, masks)]
    rgb = [colours[k][ok][:, ::-1] for (k, _), ok in zip(refs, masks)]
    xyz, rgb = np.concatenate(xyz), np.concatenate(rgb)
    if len(xyz):
        xyz, rgb = voxel_downsample(xyz, a.voxel, rgb)
        ok = crowded(xyz, 3 * a.voxel, 12)
        xyz, rgb = xyz[ok], rgb[ok]
    write_ply(a.output / "dense.ply", xyz, rgb)
    share = np.mean([ok.mean() for ok in masks])
    print(f"  depth for {100 * share:.0f} % of the pixels, {len(xyz)} points ({100 * a.voxel:.0f} cm voxels)")
    _pictures(a.output, f.label, xyz, rgb, p, [(colours[k], m.depth, ok) for (k, _), m, ok in zip(refs, maps, masks)])
    print(f"wrote {a.output}/dense.ply, dense.png, depth.jpg")
    return DenseSummary(xyz, rgb, maps, masks, und.K)


def _pictures(folder: Path, label: str, xyz, rgb, p, samples) -> None:
    rows = []
    for k in np.unique(np.linspace(0, len(samples) - 1, 4).astype(int)):
        img, d, ok = samples[k]
        c = cv2.applyColorMap(np.uint8(np.clip(255 * (1 / np.where(ok, d, np.inf)) / 0.7, 0, 255)), cv2.COLORMAP_TURBO)
        rows.append(np.vstack([img, np.where(ok[..., None], c, 0).astype(np.uint8)]))
    cv2.imwrite(str(folder / "depth.jpg"), np.hstack(rows))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (top, side) = plt.subplots(2, 1, figsize=(11, 11), height_ratios=(2, 1))
    for ax, j, lab, order in ((top, 1, "y, left [m]", xyz[:, 2]), (side, 2, "z, up [m]", -xyz[:, 1])):
        o = np.argsort(order)
        ax.scatter(xyz[o, 0], xyz[o, j], s=1, c=rgb[o] / 255, linewidths=0)
        ax.plot(p[:, 0], p[:, j], color="red", lw=1)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x, forward [m]")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
        ax.set_facecolor("0.92")
    top.set_title(f"dense map: {label} (red: flight)")
    fig.tight_layout()
    fig.savefig(folder / "dense.png", dpi=100)
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Dense point cloud from a run's images and SLAM poses")
    ap.add_argument("source", help="GCS session folder, or synthetic:KIND")
    ap.add_argument("-o", "--output", type=Path, required=True)
    ap.add_argument("--flight", type=int, help="only flight N of the session (1-based)")
    ap.add_argument("--tracker", choices=TRACKERS, default="orbslam3")
    ap.add_argument("--track", type=Path, help="reuse the output folder of an earlier track run of the same source")
    ap.add_argument("--spacing", type=float, default=0.3, help="metres of flight between depth maps (default 0.3)")
    ap.add_argument("--scale", type=float, default=0.5, help="image size used (default 0.5)")
    ap.add_argument("--voxel", type=float, default=0.02, help="metres between points (default 0.02)")
    ap.add_argument("--min-views", type=int, default=3, help="other depth maps that must confirm a depth (default 3)")
    ap.add_argument("--camera", type=Path, default=None, help="camera_info YAML (default: config/tello1_camera_info.yaml)")
    ap.add_argument("--mount", type=Path, default=None, help="mount YAML (default: config/tello1_mount.yaml)")
    run(ap.parse_args(argv))
    return 0


if __name__ == "__main__":
    sys.exit(main())
