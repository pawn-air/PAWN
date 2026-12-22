"""Unit tests: protocol parsing, settings, unsolicited drone replies. No network needed."""
import json
from pathlib import Path

import pytest

from pawn_gcs.config import DroneConfig, Settings, load_config
from pawn_gcs.core.tello import TelloLink, parse_state


def test_parse_state_full_string():
    raw = ("pitch:1;roll:-2;yaw:45;vgx:3;vgy:0;vgz:-1;templ:60;temph:63;tof:85;h:70;bat:87;"
           "baro:112.34;time:12;agx:-10.00;agy:5.00;agz:-998.00;\r\n")
    st = parse_state(raw)
    assert st["pitch"] == 1 and st["roll"] == -2 and st["yaw"] == 45
    assert st["bat"] == 87 and st["h"] == 70 and st["baro"] == pytest.approx(112.34)
    assert len(st) == 16


def test_parse_state_edu_fields_and_garbage():
    st = parse_state("mid:-1;x:0;y:0;z:0;mpry:0,0,0;pitch:0;junk;bad:abc;")
    assert st["mid"] == -1 and st["mpry_p"] == 0 and "bad" not in st


def test_settings_merge_and_persist(tmp_path: Path):
    s = Settings(tmp_path / "s.json")
    assert s.get("safety.stick_max") == 60
    s.update({"safety": {"stick_max": 40}})
    s2 = Settings(tmp_path / "s.json")
    assert s2.get("safety.stick_max") == 40 and s2.get("safety.deadman_ms") == 400


def test_settings_drop_removed_options(tmp_path: Path):
    """settings.json from the full-featured version must not bring back auto-land & co."""
    p = tmp_path / "s.json"
    p.write_text(json.dumps({"safety": {"battery_land": 10, "battery_autoland": True, "stick_max": 30},
                             "odometry": {"velocity_frame": "world"}}))
    s = Settings(p)
    assert s.all()["safety"] == {"stick_max": 30, "deadman_ms": 400}
    assert "odometry" not in s.all()
    s.update({"geofence": {"on": True}})
    assert "geofence" not in s.all()


def test_old_config_toml_still_loads(tmp_path: Path):
    p = tmp_path / "config.toml"
    p.write_text('[paths]\nplugin_dirs = ["plugins"]\nmissions_dir = "missions"\n'
                 '[[drones]]\nid = "a"\nhome_x = 1.0\nhome_yaw = 0.0\n')
    cfg = load_config(p)
    assert cfg.drones[0].id == "a"


def test_unsolicited_and_late_replies_are_surfaced():
    got = []
    link = TelloLink(DroneConfig(), lambda *a: None, lambda *a: None, on_unsolicited=got.append)
    link._on_reply(b"error Auto land", None)       # nothing pending -> surfaced
    link._pending = "battery?"
    link._on_reply(b"87", None)                    # pending -> queued as the reply
    assert got == ["error Auto land"] and link._replies.get_nowait() == "87"


def test_binary_packets_are_never_taken_as_a_reply():
    got = []
    link = TelloLink(DroneConfig(), lambda *a: None, lambda *a: None, on_unsolicited=got.append)
    link._pending = "command"
    link._on_reply(bytes.fromhex("cc18010b9a560071010000"), None)   # Tello app protocol packet
    link._on_reply(b"ok", None)
    assert link._replies.get_nowait() == "ok" and link._replies.empty()
    assert got == ["binary packet, 11 bytes"]


def test_each_flight_gets_its_own_recording_with_video(tmp_path: Path, monkeypatch):
    """A takeoff from the ground closes the open recording and starts a new one (YYYYMMDD-HHMMSS_<drone>) with
    video before the command goes out; a takeoff in the air splits nothing; once the motors stop after landing
    (land or emergency) the recording is closed. All three are settings."""
    import asyncio
    import re
    import time

    from pawn_gcs.core.bus import EventBus
    from pawn_gcs.core.node import DroneNode
    from pawn_gcs.core.recorder import Recorder
    from pawn_gcs.core.tello import CommandResult

    def make(name):
        s = Settings(tmp_path / f"{name}.json")
        node = DroneNode(DroneConfig(), EventBus(), s)
        node.recorder = Recorder(node, tmp_path / name, s)
        seen = []

        async def command(text, *a, **k):
            r = node.recorder
            seen.append((text, r.session.name if r.session else None, r.status()["video"]))
            return CommandResult(text, True, "ok", 0.0)
        monkeypatch.setattr(type(node.link), "is_open", property(lambda self: True))
        node.link.command = command
        monkeypatch.setattr(node.link, "send_raw", lambda text: None)
        return node, s, seen

    def motors(node, on):                      # state packets: the drone's motor timer counting, or standing still
        node.link.last_state_t = time.monotonic()
        if on:
            node._on_state({"time": 4.0}, "time:4;")
            node._on_state({"time": 5.0}, "time:5;")
        else:
            node._on_state({"time": 5.0}, "time:5;")
            node._motor_time_t -= 10.0         # unchanged for 10 s: motors off
            node._on_state({"time": 5.0}, "time:5;")

    async def flights():
        node, _, seen = make("on")
        node.bus.bind_loop(asyncio.get_running_loop())
        node.recorder.start_log()                  # as on connect
        connect = node.recorder.session.name
        motors(node, False)
        await node.cmd("takeoff")
        first = node.recorder.session.name
        motors(node, True)
        await node.cmd("takeoff")                  # in the air: same recording
        await node.cmd("land")
        motors(node, True)                         # still coming down: still recording
        assert node.recorder.session.name == first
        motors(node, False)                        # landed
        assert node.recorder.session is None and not node.recorder.status()["video"]
        motors(node, False)
        await node.cmd("takeoff")
        second = node.recorder.session.name
        motors(node, True)
        await node.cmd("emergency")
        motors(node, False)
        assert node.recorder.session is None
        node.recorder.flush()
        assert [x[:2] for x in seen] == [("takeoff", first), ("takeoff", first), ("land", first), ("takeoff", second)]
        assert all(x[2] for x in seen)
        return tmp_path / "on", connect, first, second

    root, connect, first, second = asyncio.run(flights())
    assert len({connect, first, second}) == 3
    assert all(re.fullmatch(r"\d{8}-\d{6}_tello1(_\d+)?", n) for n in (connect, first, second))
    assert sorted(p.name for p in root.iterdir()) == sorted([connect, first, second])
    meta = lambda n: json.loads((root / n / "meta.json").read_text("utf-8"))
    assert "video" in meta(first) and "video" in meta(second) and "video" not in meta(connect)
    assert "duration_s" in meta(first) and "duration_s" in meta(second)          # closed properly
    assert "Landed: recording stopped" in (root / first / "events.jsonl").read_text("utf-8")

    async def settings_off():
        node, s, seen = make("off")
        node.bus.bind_loop(asyncio.get_running_loop())
        s.update({"recording": {"video_on_takeoff": False, "session_per_takeoff": False, "stop_on_landing": False}})
        node.recorder.start_log()
        motors(node, False)
        await node.cmd("takeoff")
        motors(node, True)
        motors(node, False)
        assert seen == [("takeoff", node.recorder.session.name, False)]   # same recording, no video, still open
        node.recorder.stop_log()
    asyncio.run(settings_off())


def test_rename_session_moves_the_folder(tmp_path: Path):
    """Rename = the session folder is renamed on disk, files untouched; bad, taken, reserved and busy names refused."""
    from pawn_gcs.core.recorder import SessionIndex

    idx = SessionIndex(tmp_path)
    old = tmp_path / "20261222-101500_tello1"
    (old / "snapshots").mkdir(parents=True)
    (old / "meta.json").write_text('{"start": 2000000000, "end": 2000000060}', "utf-8")   # newer than "taken" (mtime)
    (old / "telemetry.csv").write_text("t\n", "utf-8")
    (tmp_path / "taken").mkdir()

    assert idx.rename(old.name, "  Uçuş 3 — koridor  ".replace("—", "-")) == "Uçuş 3 - koridor"
    new = tmp_path / "Uçuş 3 - koridor"
    assert not old.exists() and sorted(p.name for p in new.iterdir()) == ["meta.json", "snapshots", "telemetry.csv"]
    assert [s["id"] for s in idx.list()] == ["Uçuş 3 - koridor", "taken"]     # by start time, not by name
    assert idx.rename(new.name, new.name) == new.name             # unchanged name: nothing to do

    for bad in ("", "   ", "../x", "a/b", ".hidden", "x.", "_lead", "snapshots", "a\\b", "x" * 121, "a:b"):
        with pytest.raises(ValueError):
            idx.rename(new.name, bad)
    with pytest.raises(FileExistsError):
        idx.rename(new.name, "taken")
    with pytest.raises(FileNotFoundError):
        idx.rename("nope", "fine")
    with pytest.raises(RuntimeError):
        idx.rename(new.name, "fine", busy=lambda p: p.resolve() == new.resolve())
    assert new.is_dir() and not (tmp_path / "fine").exists()


def test_recorder_reports_the_folders_it_still_writes(tmp_path: Path):
    from pawn_gcs.core.bus import EventBus
    from pawn_gcs.core.node import DroneNode
    from pawn_gcs.core.recorder import Recorder

    s = Settings(tmp_path / "s.json")
    node = DroneNode(DroneConfig(), EventBus(), s)
    rec = Recorder(node, tmp_path / "rec", s)
    name = rec.start_log()
    folder = tmp_path / "rec" / name
    assert rec.uses(folder) and not rec.uses(tmp_path / "rec" / "other")
    rec.stop_log()
    assert not rec.uses(folder)
    rec._finishing.add(folder)                                     # its video still being finalised
    assert rec.uses(folder)


def test_offline_jobs_run_pawn_sh_per_session(tmp_path: Path, monkeypatch):
    """Cloud + Vision runs `pawn.sh --no-build <kind> <session>` once per kind, logs into the session folder,
    reports running / ok / failed, and marks the folder in use while a job runs."""
    import time

    from pawn_gcs.core import jobs as J

    script = tmp_path / "pawn.sh"
    script.write_text('echo "args: $*"; [ "$2" = vision ] && exit 3; sleep 0.5; exit 0\n')
    monkeypatch.setenv("PAWN_SH", str(script))
    events, published = [], []
    jobs = J.OfflineJobs(tmp_path / "a" / "b" / "c", lambda t, d: published.append(d), lambda m, l: events.append((l, m)))
    sess = tmp_path / "My flight"
    sess.mkdir()

    first = jobs.start(sess)
    assert set(first) == {"cloud", "vision"} and first["cloud"]["state"] == "running"
    assert jobs.uses(sess) and not jobs.uses(tmp_path)
    assert jobs.start(sess, ("cloud",))["cloud"]["note"] == "already running"
    with pytest.raises(ValueError):
        jobs.start(sess, ("rm",))
    for _ in range(100):
        if not jobs.uses(sess):
            break
        time.sleep(0.05)
    st = jobs.status(sess)
    assert st["cloud"]["state"] == "ok" and st["vision"] == {**st["vision"], "state": "failed", "code": 3}
    assert (sess / "cloud.log").read_text() == f"args: --no-build cloud {sess.resolve()}\n"
    assert (sess / "vision.log").read_text().startswith("args: --no-build vision ")
    assert any(l == "error" and "vision" in m for l, m in events) and published[-1]["session"] == "My flight"


def test_offline_jobs_env_leaves_the_gcs_venv(monkeypatch, tmp_path: Path):
    import sys

    from pawn_gcs.core import jobs as J

    venv = tmp_path / "venv"
    (venv / "bin").mkdir(parents=True)
    monkeypatch.setattr(sys, "prefix", str(venv))
    monkeypatch.setattr(sys, "base_prefix", "/usr")
    monkeypatch.setenv("PATH", f"{venv / 'bin'}:/usr/bin:/bin")
    monkeypatch.setenv("VIRTUAL_ENV", str(venv))
    # what `import cv2` (pip opencv-python) does to the GCS's environment
    monkeypatch.setenv("LD_LIBRARY_PATH", f"{venv}/lib/python3.12/site-packages/cv2/../../lib64:/opt/ros/jazzy/lib")
    monkeypatch.setenv("QT_QPA_PLATFORM_PLUGIN_PATH", f"{venv}/lib/python3.12/site-packages/cv2/qt/plugins")
    monkeypatch.setenv("QT_QPA_FONTDIR", f"{venv}/lib/python3.12/site-packages/cv2/qt/fonts")
    monkeypatch.setenv("DISPLAY", ":1")
    env = J.child_env()
    assert env["PATH"] == "/usr/bin:/bin" and "VIRTUAL_ENV" not in env
    assert env["LD_LIBRARY_PATH"] == "/opt/ros/jazzy/lib" and env["DISPLAY"] == ":1"
    assert "QT_QPA_PLATFORM_PLUGIN_PATH" not in env and "QT_QPA_FONTDIR" not in env
    monkeypatch.delenv("PAWN_SH", raising=False)
    assert J.OfflineJobs(tmp_path / "x" / "y" / "z", print, print).script is None
    with pytest.raises(FileNotFoundError):
        J.OfflineJobs(tmp_path / "x" / "y" / "z", print, print).start(tmp_path)


def test_offline_jobs_cloud_per_flight(tmp_path: Path, monkeypatch):
    """A chosen flight goes to `pawn.sh cloud <session> <n>` as a job of its own (own log, runs next to another)."""
    import time

    from pawn_gcs.core import jobs as J

    script = tmp_path / "pawn.sh"
    script.write_text('echo "args: $*"; sleep 0.3\n')
    monkeypatch.setenv("PAWN_SH", str(script))
    jobs = J.OfflineJobs(tmp_path / "a" / "b" / "c", lambda t, d: None, lambda m, l: None)
    sess = tmp_path / "s"
    sess.mkdir()
    for bad in (0, -1, "2", True, 1.5):
        with pytest.raises(ValueError):
            jobs.start(sess, ("cloud",), bad)
    out = {**jobs.start(sess, ("cloud",), 2), **jobs.start(sess, ("cloud",), 1), **jobs.start(sess, ("cloud", "vision"))}
    assert set(out) == {"cloud_flight2", "cloud_flight1", "cloud", "vision"} and out["cloud_flight2"]["flight"] == 2
    while jobs.uses(sess):
        time.sleep(0.05)
    assert (sess / "cloud_flight2.log").read_text() == f"args: --no-build cloud {sess.resolve()} 2\n"
    assert (sess / "vision.log").read_text() == f"args: --no-build vision {sess.resolve()}\n"     # no flight for vision


def test_offline_jobs_lists_flights_with_their_video(tmp_path: Path):
    """The flight list comes from pawn_slam's Session (system python3): flight 1 inside the video, flight 2 after it."""
    from pawn_gcs.core import jobs as J

    sess = tmp_path / "s"
    sess.mkdir()
    rows, motor = ["t,time"], 0.0
    for i in range(400):                      # 40 s at 10 Hz; motors on 5-15 s and 25-35 s
        t = i / 10
        if 5 <= t < 15 or 25 <= t < 35:
            motor += 0.1
        rows.append(f"{t:.1f},{int(motor)}")
    (sess / "telemetry.csv").write_text("\n".join(rows) + "\n")
    frames = ["frame,t,src_id"] + [f"{k},{4 + k / 30:.4f},{k}" for k in range(360)]      # video 4-16 s
    (sess / "frames.csv").write_text("\n".join(frames) + "\n")
    (sess / "video.mp4").write_bytes(b"")
    project = Path(__file__).resolve().parents[1]                     # pawn_ws/src/pawn_gcs -> ../pawn_slam
    fl = J.OfflineJobs(project, print, print).flights(sess)
    assert [(f["n"], f["video"]) for f in fl] == [(1, True), (2, False)]
    assert fl[0]["frames"] > 250 and fl[1]["frames"] == 0
