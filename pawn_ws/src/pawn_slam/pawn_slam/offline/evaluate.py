"""Run every tracker on every sequence and compare: one table for "is tracker A better than B on our data".

    python3 -m pawn_slam.offline.evaluate -o /tmp/eval                       # default set, both trackers
    python3 -m pawn_slam.offline.evaluate -o /tmp/eval --trackers orbslam3 ../pawn_gcs/recordings/<session>:2

Sources: ``synthetic:<kind>``, a session folder (its flights of at least --min-flight seconds that were filmed) or
``<session>:<flight>``. Default: both synthetic sequences and every flight of every recording in
pawn_gcs/recordings. Writes ``report.md`` (table + notes), ``results.csv`` and per run a folder with the track
outputs (track.png, map<k>.tum, ...).

Metrics per run (each map Sim(3)-aligned to the reference on its own, as in track.py):
  tracked   OK images / all images;  init  seconds until the first OK pose;  maps  number of maps (resets)
  ATE       RMS position error, cm and % of the reference path
  RPE       error of the motion over 1 s, % of that motion (local accuracy, does not grow with length)
  scale     the tracker's local metres per reference metre over 1 m stretches, min..max (monocular drift)
  ms        tracker processing time per image
The recordings' reference is the telemetry track: rough (velocity in 0.1 m/s steps, height in 10 cm steps),
so differences of a few cm there mean nothing; the synthetic sequences have exact ground truth.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
import traceback
from pathlib import Path

from .track import TRACKERS, RunSummary, build_parser, track

RECORDINGS = Path(__file__).resolve().parents[3] / "pawn_gcs" / "recordings"
SYNTHETIC = ["synthetic:forward_back", "synthetic:square"]


def expand_sources(sources: list[str], min_flight: float) -> list[tuple[str, int | None, str]]:
    """[(source, flight or None, short name)]."""
    from .session import Session
    out = []
    for s in sources:
        if s.startswith("synthetic:"):
            out.append((s, None, s.split(":", 1)[1]))
            continue
        path, flight = s, None
        if ":" in s and s.rsplit(":", 1)[1].isdigit():
            path, flight = s.rsplit(":", 1)[0], int(s.rsplit(":", 1)[1])
        sess = Session(path)
        if not sess.has_video:
            continue
        if flight is not None:
            out.append((path, flight, f"{sess.name}_f{flight}"))
            continue
        for k, f in enumerate(sess.flights(), 1):
            recorded = ((sess.frame_t >= f.t_start) & (sess.frame_t <= f.t_end)).sum()
            if f.t_end - f.t_start < min_flight:
                continue
            if recorded < 10:
                print(f"skipping {sess.name} flight {k}: no video during it")
            else:
                out.append((path, k, f"{sess.name}_f{k}"))
    return out


def default_sources() -> list[str]:
    rec = sorted(p for p in RECORDINGS.iterdir() if (p / "telemetry.csv").exists()) if RECORDINGS.exists() else []
    return SYNTHETIC + [str(p) for p in rec]


def row(name: str, tracker: str, s: RunSummary | None, error: str = "") -> dict:
    if s is None:
        return {"sequence": name, "tracker": tracker, "error": error}
    a = s.aligned
    return {
        "sequence": name, "tracker": tracker, "reference": s.ref_name, "images": s.n_images,
        "tracked_pct": round(100 * s.n_ok / s.n_images, 1), "init_s": None if s.t_first_ok is None else
        round(s.t_first_ok, 2), "maps": len(s.maps), "lost": s.n_lost,
        "ate_cm": round(100 * s.ate, 1) if a else None,
        "ate_pct": round(100 * s.ate / s.path, 2) if a and s.path > 0 else None,
        "path_m": round(s.path, 2) if a else None,
        "rpe_pct": round(100 * s.rpe_relative, 1) if a and not math.isnan(s.rpe_relative) else None,
        "scale_lo": round(min(m.scale_lo for m in a), 2) if a and any(not math.isnan(m.scale_lo) for m in a) else None,
        "scale_hi": round(max(m.scale_hi for m in a), 2) if a and any(not math.isnan(m.scale_hi) for m in a) else None,
        "ms_per_image": round(s.ms_per_image, 1), "error": error,
    }


def report(rows: list[dict], path: Path, title: str) -> None:
    def cell(r, k, f=".1f"):
        v = r.get(k)
        return "–" if v is None else (format(v, f) if isinstance(v, float) else str(v))

    lines = [f"# {title}", "",
             "| sequence | tracker | tracked % | init s | maps | ATE cm | ATE % path | path m | RPE 1 s % | "
             "local scale | ms/img |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        if r.get("error"):
            lines.append(f"| {r['sequence']} | {r['tracker']} | failed: {r['error']} |" + " |" * 8)
            continue
        sc = "–" if r["scale_lo"] is None else f"{r['scale_lo']:.2f}..{r['scale_hi']:.2f}"
        lines.append(f"| {r['sequence']} | {r['tracker']} | {cell(r, 'tracked_pct')} | {cell(r, 'init_s', '.2f')} | "
                     f"{r['maps']} | {cell(r, 'ate_cm')} | {cell(r, 'ate_pct', '.2f')} | {cell(r, 'path_m', '.2f')} | "
                     f"{cell(r, 'rpe_pct')} | {sc} | {cell(r, 'ms_per_image')} |")
    lines += ["", "Reference: ground truth for synthetic sequences, the telemetry track (rough) for flights. "
              "Each map is Sim(3)-aligned on its own; see the module docstring of pawn_slam.offline.evaluate."]
    path.write_text("\n".join(lines) + "\n", "utf-8")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Compare trackers on synthetic sequences and recorded flights")
    ap.add_argument("sources", nargs="*", help="synthetic:<kind>, a session folder, or <session>:<flight> "
                                               "(default: both synthetic sequences + every recorded flight)")
    ap.add_argument("-o", "--output", type=Path, required=True)
    ap.add_argument("--trackers", nargs="+", choices=TRACKERS, default=list(TRACKERS))
    ap.add_argument("--min-flight", type=float, default=10.0, help="skip flights shorter than this (s)")
    ap.add_argument("--step", type=int, default=2)
    ap.add_argument("--fast", action="store_true", help="orbslam3: do not wait for the recorded frame rate")
    a = ap.parse_args(argv)

    runs = expand_sources(a.sources or default_sources(), a.min_flight)
    print(f"{len(runs)} sequences x {len(a.trackers)} trackers")
    a.output.mkdir(parents=True, exist_ok=True)
    rows = []
    for src, flight, name in runs:
        for tr in a.trackers:
            args = [src, "-o", str(a.output / name / tr), "--tracker", tr, "--step", str(a.step)]
            if flight is not None:
                args += ["--flight", str(flight)]
            if a.fast:
                args.append("--fast")
            print(f"\n=== {name} / {tr}")
            try:
                rows.append(row(name, tr, track(build_parser().parse_args(args))))
            except Exception as e:      # one failing run must not lose the others
                traceback.print_exc()
                rows.append(row(name, tr, None, f"{type(e).__name__}: {e}".splitlines()[0][:120]))
            report(rows, a.output / "report.md", "pawn_slam tracker evaluation")

    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(a.output / "results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print("\n" + (a.output / "report.md").read_text())
    return 0 if not any(r.get("error") for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
