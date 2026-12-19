import csv
import json

import numpy as np
import pytest

from pawn_slam.offline.session import Session

T0 = 1_800_000_000.0
FIELDS = ["pitch", "roll", "yaw", "vgx", "vgy", "vgz", "templ", "temph", "tof", "h", "bat", "baro", "time",
          "agx", "agy", "agz", "mid", "x", "y", "z"]


def _write_session(root, n_tel=100, n_frames=30, src_gap_at=None, video=True, meta_end=True):
    """10 Hz telemetry over 10 s, motors running from t0+2 s, motor clock frozen from t0+7 s; video frames at 3 fps from t0+1 s.
    Frame k is a flat gray image of intensity 8*k so the test can tell which frame it got."""
    import cv2
    root.mkdir()
    meta = {"drone": "tello1", "start": T0}
    if meta_end:
        meta["end"] = T0 + 10
    with open(root / "telemetry.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", *FIELDS, "rc_lr", "rc_fb", "rc_ud", "rc_yw", "raw"])
        for i in range(n_tel):
            t = T0 + 0.1 * i
            yaw = 170 + 2 * i            # crosses +180 -> wraps to -180
            yaw = (yaw + 180) % 360 - 180
            # like the Tello: whole seconds the motors have run (0 during the first second)
            motor = 0 if t < T0 + 2 else int(min(t, T0 + 7) - (T0 + 2) + 1e-9)
            row = {"pitch": 0, "roll": 0, "yaw": yaw, "vgx": 0, "vgy": 0, "vgz": 0, "templ": 60, "temph": 62,
                   "tof": 10, "h": float(i), "bat": 90, "baro": 100.0, "time": motor, "agx": 0, "agy": 0,
                   "agz": -1000, "mid": "", "x": "", "y": "", "z": ""}
            w.writerow([f"{t:.3f}", *[row[k] for k in FIELDS], 0, 0, 0, 0, "pitch:0;..."])
    if video:
        with open(root / "frames.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["frame", "t", "src_id"])
            src = 100
            for k in range(n_frames):
                if src_gap_at is not None and k == src_gap_at:
                    src += 3                 # 3 decoder frames never reached the writer
                w.writerow([k, f"{T0 + 1 + k / 3:.6f}", src])
                src += 1
        vw = cv2.VideoWriter(str(root / "video.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (64, 48))
        for k in range(n_frames):
            vw.write(np.full((48, 64, 3), 8 * k, np.uint8))
        vw.release()
        meta["video"] = {"frames": n_frames}
    (root / "meta.json").write_text(json.dumps(meta))
    return root


def _frame_no(img):
    return int(round(float(img.mean()) / 8))


def test_reads_all_frames_in_order(tmp_path):
    s = Session(_write_session(tmp_path / "s"))
    frames = list(s.frames())
    assert [f.index for f in frames] == list(range(30))
    assert [_frame_no(f.image) for f in frames] == list(range(30))
    assert np.allclose([f.t for f in frames], T0 + 1 + np.arange(30) / 3)
    assert s.has_video and s.closed_cleanly and s.lost_frames == 0


def test_time_window_and_step(tmp_path):
    s = Session(_write_session(tmp_path / "s"))
    got = [f.index for f in s.frames(t_start=T0 + 2, t_end=T0 + 4, step=2)]
    assert got == [3, 5, 7, 9]    # frames 3..9 lie in [t0+2, t0+4] (both ends included); every 2nd
    got = [f.index for f in s.frames(t_start=T0 + 2.1, t_end=T0 + 3.9)]
    assert got == [4, 5, 6, 7, 8]
    assert [_frame_no(f.image) for f in s.frames(t_start=T0 + 5)] == list(range(12, 30))


def test_telemetry_interpolation_and_yaw_wrap(tmp_path):
    s = Session(_write_session(tmp_path / "s"))
    tel = s.telemetry.at(T0 + 0.25)
    assert tel["h"] == pytest.approx(2.5)
    # yaw: 170 + 2*i, wrapped; at i = 4.5 -> 179, at i = 5.5 -> 181 == -179
    assert s.telemetry.at(T0 + 0.45)["yaw"] == pytest.approx(179.0)
    assert s.telemetry.at(T0 + 0.55)["yaw"] == pytest.approx(-179.0)
    assert np.isnan(tel["mid"])                  # empty field -> NaN, not an error
    assert s.telemetry.at(T0 - 1) is None and s.telemetry.at(T0 + 100) is None
    pairs = list(s.frames_with_telemetry(step=10))
    assert [p[1]["h"] for p in pairs] == pytest.approx([10.0, 43.333333, 76.666667])


def test_flights_from_motor_time(tmp_path):
    s = Session(_write_session(tmp_path / "s"))
    (f,) = s.flights()
    assert f.t_start == pytest.approx(T0 + 2, abs=0.15) and f.t_end == pytest.approx(T0 + 7, abs=0.15)


def test_lost_frames_unclean_and_no_video(tmp_path):
    s = Session(_write_session(tmp_path / "a", src_gap_at=10, meta_end=False))
    assert s.lost_frames == 3 and not s.closed_cleanly
    assert "not closed cleanly" in s.summary()
    s = Session(_write_session(tmp_path / "b", video=False))
    assert not s.has_video and list(s.frames()) == [] and "video          none" in s.summary()


def test_short_video_is_an_error(tmp_path):
    root = _write_session(tmp_path / "s")
    with open(root / "frames.csv", "a", newline="") as f:
        csv.writer(f).writerow([30, f"{T0 + 20:.6f}", 200])     # frames.csv lists one frame more than the mp4
    with pytest.raises(IOError):
        list(Session(root).frames())


def test_not_a_session(tmp_path):
    with pytest.raises(FileNotFoundError):
        Session(tmp_path)
