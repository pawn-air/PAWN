import math

import numpy as np
import pytest

from pawn_slam.common.trajectory_io import read_tum
from pawn_slam.offline.session import Telemetry
from pawn_slam.offline.telemetry_track import stats, telemetry_track

T0 = 1_800_000_000.0


def _tel(segments, dt=0.1, yaw0=0.0):
    """segments: (duration s, forward m/s, right m/s, yaw rate deg/s, height cm) in the drone's body frame.
    Produces telemetry the way the Tello reports it: vgx/vgy in dm/s along the yaw-0 heading / its right."""
    rows = []
    t, yaw = T0, yaw0
    for dur, fwd, right, yaw_rate, h in segments:
        for _ in range(int(round(dur / dt))):
            ps = math.radians(yaw)
            vgx = 10 * (fwd * math.cos(ps) - right * math.sin(ps))
            vgy = 10 * (fwd * math.sin(ps) + right * math.cos(ps))
            rows.append((t, 0.0, 0.0, (yaw + 180) % 360 - 180, vgx, vgy, h))
            t += dt
            yaw += yaw_rate * dt
    a = np.array(rows)
    return Telemetry({k: a[:, i] for i, k in enumerate(["t", "roll", "pitch", "yaw", "vgx", "vgy", "h"])})


def test_forward_leg_with_drone_yawed():
    # like 3_meter_back_and_forthv2: the drone faces 145 deg, flies 3 m forward and back
    tel = _tel([(1, 0, 0, 0, 0), (6, 0.5, 0, 0, 100), (6, -0.5, 0, 0, 100), (1, 0, 0, 0, 0)], yaw0=145)
    tr = telemetry_track(tel)
    assert tr.p[:, 0].max() == pytest.approx(3.0, abs=0.06)
    assert np.abs(tr.p[:, 1]).max() < 1e-9
    assert np.allclose(tr.p[-1, :2], 0, atol=1e-9)
    assert tr.yaw0_deg == pytest.approx(145)
    assert np.allclose(tr.R[0], np.eye(3))


def test_right_turn_then_forward():
    # 1 m forward, turn 90 deg right (clockwise from above) in place, 1 m forward: ends 1 m ahead, 1 m right
    tel = _tel([(2, 0.5, 0, 0, 100), (3, 0, 0, 30, 100), (2, 0.5, 0, 0, 100)])
    tr = telemetry_track(tel)
    assert tr.p[-1, :2] == pytest.approx([1.0, -1.0], abs=0.06)       # FLU: right = -y
    assert tr.R[-1] @ [1, 0, 0] == pytest.approx([0, -1, 0], abs=0.02)  # nose points right
    assert tr.p[-1, 2] == pytest.approx(1.0)


def test_sideways_and_height():
    tel = _tel([(2, 0, -0.5, 0, 50)])      # 1 m to the left at 50 cm
    tr = telemetry_track(tel)
    assert tr.p[-1, :2] == pytest.approx([0.0, 0.95], abs=0.01)   # last sample is one dt short of 2 s
    assert np.all(tr.p[:, 2] == 0.5)


def test_attitude_into_orientation():
    tel = _tel([(1, 0, 0, 0, 100)])
    tel.columns["pitch"][:] = 10.0      # nose up
    tel.columns["roll"][:] = 20.0       # right side down
    tr = telemetry_track(tel)
    nose, left = tr.R[0] @ [1, 0, 0], tr.R[0] @ [0, 1, 0]
    assert nose[2] == pytest.approx(math.sin(math.radians(10)))
    assert left[2] > 0


def test_gap_is_not_integrated_and_duplicates_are_harmless():
    tel = _tel([(2, 0.5, 0, 0, 100), (2, 0.5, 0, 0, 100)])
    t = tel.columns["t"]
    t[20:] += 100.0                      # 100 s without telemetry between the two halves
    t[5] = t[4]                          # a repeated timestamp
    tel = Telemetry(dict(tel.columns))
    tr = telemetry_track(tel)
    assert tr.gaps == 1
    assert tr.p[-1, 0] == pytest.approx(2 * 0.95, abs=0.06)   # each half one dt short of 1 m


def test_window_nan_rows_and_errors():
    tel = _tel([(4, 0.5, 0, 0, 100)])
    tel.columns["vgx"][10] = np.nan
    tr = telemetry_track(tel, t_start=T0 + 1, t_end=T0 + 3)
    assert tr.t[0] >= T0 + 1 and tr.t[-1] <= T0 + 3 and len(tr) == 20   # 21 samples in [1, 3] s, one NaN
    with pytest.raises(ValueError):
        telemetry_track(tel, t_start=T0 + 100)


def test_stats_and_tum_roundtrip(tmp_path):
    tel = _tel([(6, 0.5, 0, 0, 100), (6, -0.5, 0, 0, 100)])
    tr = telemetry_track(tel)
    st = stats(tr)
    assert st["max_dist_xy_m"] == pytest.approx(3.0, abs=0.06)
    # 120 samples = 119 intervals; the one where +0.5 turns into -0.5 m/s averages to 0: 118 * 0.05 m
    assert st["path_xy_m"] == pytest.approx(5.9, abs=1e-4)    # float64 unix times: ~0.2 us steps
    p = tmp_path / "t.tum"
    tr.write_tum(p, comment="test")
    times, poses = read_tum(p)
    assert np.allclose(times, tr.t)
    assert np.allclose([q.t for q in poses], tr.p, atol=1e-6)
    assert np.allclose([q.R for q in poses], tr.R, atol=1e-6)
    buf = tr.pose_buffer()
    assert buf.lookup(T0 + 3.05).t[0] == pytest.approx(1.525, abs=0.01)
