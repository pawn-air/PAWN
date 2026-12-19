"""Metrics, simulated telemetry and the evaluation command."""
import csv

import numpy as np
import pytest

from pawn_slam.common.metrics import local_scale, path_length, rpe
from pawn_slam.offline import evaluate
from pawn_slam.offline.telemetry_track import telemetry_track
from pawn_slam.offline.track import MapStats, RunSummary
from pawn_slam.synthetic.scene import forward_back, square
from pawn_slam.synthetic.telemetry import simulate_telemetry


def line(n=101, speed=1.0):
    t = np.linspace(0, 10, n)
    return t, np.stack([speed * t, 0 * t, 0 * t], axis=1)


def test_rpe_sees_drift_rate_not_offset():
    t, ref = line()
    assert path_length(ref) == pytest.approx(10.0)
    r = rpe(t, ref + [5.0, 1.0, 0.0], ref)                 # a constant offset is no motion error
    assert r.rmse == pytest.approx(0, abs=1e-12) and r.n == 91
    r = rpe(t, 1.1 * ref, ref)
    assert r.relative == pytest.approx(0.1) and r.rmse == pytest.approx(0.1)


def test_rpe_skips_gaps():
    t, ref = line()
    keep = (t < 3) | (t > 8)
    assert rpe(t[keep], ref[keep], ref[keep]).n < rpe(t, ref, ref).n - 40
    assert rpe(t[:3], ref[:3], ref[:3]).n == 0


def test_local_scale_shows_drift():
    _, ref = line()
    est = ref.copy()
    est[50:, 0] = est[50, 0] + 1.5 * (ref[50:, 0] - ref[50, 0])
    s = local_scale(est, ref, 1.0)
    assert s[0] == pytest.approx(1.0) and s[-1] == pytest.approx(1.5)
    assert len(local_scale(ref[:3], ref[:3], 1.0)) == 0


@pytest.mark.parametrize("kind", [forward_back, square])
def test_simulated_telemetry_matches_the_trajectory(kind):
    traj = kind(30.0)
    tr = telemetry_track(simulate_telemetry(traj, delay=0.2))
    T, P = np.array([t for t, _ in traj]), np.array([p.t for _, p in traj])
    gt = np.stack([np.interp(tr.t - 0.2, T, P[:, k]) for k in range(3)], axis=1)
    gt[:, :2] -= gt[0, :2]
    assert np.abs(tr.p - gt).max() < 0.2                   # only quantisation and velocity noise left


def _summary(label, error=0.02):
    return RunSummary(label, "x", "ground truth", 100, 90, 8, 2, 10.0, 0.5, 20.0,
                      [MapStats(0, 60, 0.5, 6, True, error, 4.0, 1.0, rpe(*line()[:1], line()[1], line()[1]), 0.9, 1.1),
                       MapStats(1, 30, 7, 10)])


def test_evaluate_reports_every_run_and_survives_a_failure(tmp_path, monkeypatch):
    def fake_track(a):
        if a.tracker == "orbslam3":
            raise RuntimeError("boom")
        return _summary(a.source)

    monkeypatch.setattr(evaluate, "track", fake_track)
    assert evaluate.main(["synthetic:forward_back", "synthetic:square", "-o", str(tmp_path)]) == 1
    rows = list(csv.DictReader(open(tmp_path / "results.csv")))
    assert [(r["sequence"], r["tracker"]) for r in rows] == [
        ("forward_back", "reference"), ("forward_back", "orbslam3"), ("square", "reference"), ("square", "orbslam3")]
    assert rows[0]["ate_cm"] == "2.0" and rows[0]["ate_pct"] == "0.5" and rows[0]["maps"] == "2"
    assert "boom" in rows[1]["error"]
    table = [x for x in (tmp_path / "report.md").read_text().splitlines() if x.startswith("|")]
    assert len(table) == 6 and len({x.count("|") for x in table}) == 1        # same number of columns everywhere
