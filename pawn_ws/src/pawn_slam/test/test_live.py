"""Live parts without ROS: the GCS listener against a fake GCS, the pipeline against the offline fusion."""
import asyncio
import json
import math
import struct
import threading
import time

import numpy as np
import pytest

from pawn_slam.common.transforms import base_to_optical
from pawn_slam.live.pipeline import FIELDS, OPTIONAL, LiveSlam
from pawn_slam.offline.fuse import TelemetrySampler, fuse
from pawn_slam.synthetic.scene import forward_back
from pawn_slam.synthetic.telemetry import simulate_telemetry
from pawn_slam.tracking.base import Tracker, TrackState

from test_metric_fusion import fake_tracker

websockets = pytest.importorskip("websockets")
from pawn_slam.live.gcs_client import GcsClient, pick_drone  # noqa: E402

MOUNT = base_to_optical(11.6, (0.037, 0.0, 0.0))


class Replay(Tracker):
    """Returns prepared results instead of looking at the images."""

    def __init__(self, results):
        self.results = {r.t: r for r in results}

    def track(self, t, image):
        return self.results[t]

    def reset(self):
        pass

    def map_points(self):
        return np.array([[0.0, 0.0, 1.0]])


def play(live, tel, frames, drop=lambda t: False):
    """Everything in arrival order, polling after every event like the node."""
    events = [(t, 1, None) for t in frames] + [(t, 0, i) for i, t in enumerate(tel.t) if not drop(t)]
    out = []
    for t, kind, i in sorted(events, key=lambda e: e[:2]):
        if kind:
            live.add_image(t, np.zeros((4, 4), np.uint8))
        else:
            assert live.add_telemetry(t, {k: tel[k][i] for k in (*FIELDS, OPTIONAL)})
        out += live.poll()
    return out


def test_live_equals_offline_fusion():
    res = fake_tracker(forward_back(15.0), [(0.0, 2.0, (0.3, 0.2, 1.0))])
    tel = simulate_telemetry(forward_back(30.0), delay=0.05)
    out = play(LiveSlam(Replay(res), MOUNT, time_offset=0.05), tel, [r.t for r in res])
    sampler = TelemetrySampler(tel, float(tel["yaw"][0]), 0.05)
    ref = {f.t: f for f in fuse(res, sampler, MOUNT)}
    assert len(out) >= len(res) - 3                            # the last ones still wait for telemetry
    for o in out:
        a, b = o.fused, ref[o.result.t]
        assert a.source == b.source
        if b.T_world_base is not None:
            assert np.allclose(a.T_world_base.matrix, b.T_world_base.matrix, atol=1e-9)
    # the map is placed so that its camera is where the fused camera is
    o = out[-1]
    cam = (o.fused.T_world_base @ MOUNT).t
    assert np.allclose(o.map_to_world.points(o.result.T_map_cam.t), cam)


def test_goes_on_when_telemetry_stops():
    res = fake_tracker(forward_back(15.0), [(0.0, 1.0, (0.0, 0.0, 0.0))])
    tel = simulate_telemetry(forward_back(30.0), delay=0.0)
    out = play(LiveSlam(Replay(res), MOUNT, time_offset=0.0), tel, [r.t for r in res], drop=lambda t: t > 5.0)
    assert out[-1].result.t > res[-1].t - 0.6                  # not stuck: max_wait
    assert out[-1].fused.source == "slam"                      # scale known: SLAM alone carries on
    assert np.linalg.norm(out[-1].fused.T_world_base.t - [0.2, 0.0, 1.0]) < 0.4


def test_rejects_bad_telemetry_and_old_images():
    live = LiveSlam(Replay(fake_tracker(forward_back(15.0), [(0.0, 1.0, (0, 0, 0))])), MOUNT)
    good = dict.fromkeys(FIELDS, 0.0)
    assert live.add_telemetry(1.0, good) and not live.add_telemetry(1.0, good)
    assert not live.add_telemetry(2.0, {**good, "h": None}) and not live.add_telemetry(2.0, {"h": 1})
    assert not live.add_telemetry(2.0, {**good, "yaw": math.nan})
    img = np.zeros((4, 4), np.uint8)
    assert live.add_image(0.0, img).state is TrackState.OK and live.add_image(0.0, img) is None


class FakeGcs:
    """Speaks the GCS's two sockets and records everything a client sends."""

    def __init__(self):
        self.received, self.paths, self.open, self.port = [], [], set(), None
        self.ready = threading.Event()
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self._run, daemon=True).start()
        assert self.ready.wait(5)

    def _run(self):
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._listen(0))
        self.ready.set()
        self.loop.run_forever()

    async def _listen(self, port):
        self.server = await websockets.serve(self._serve, "127.0.0.1", port)
        self.port = self.server.sockets[0].getsockname()[1]

    async def _serve(self, ws, path=None):
        path = path or ws.path
        self.paths.append(path)
        self.open.add(ws)

        async def listen():
            async for m in ws:
                self.received.append(m)

        task = asyncio.ensure_future(listen())
        try:
            if path == "/ws":
                await ws.send(json.dumps({"topic": "hello", "data": {"drones": []}}))
            k = 0
            while True:
                if path == "/ws":
                    batch = [{"topic": "event", "data": {"msg": "x"}}] + [
                        {"topic": "telemetry", "data": {"drone": d, "t": 100.0 + k, "state": {"h": k}, "raw": "h:1;"}}
                        for d in ("tello1", "tello2")]
                    await ws.send(json.dumps({"topic": "batch", "data": batch}))
                else:
                    await ws.send(struct.pack("<Id", k, (200.0 + k) * 1000) + b"JPEG")
                k += 1
                await asyncio.sleep(0.02)
        except websockets.ConnectionClosed:
            pass
        finally:
            task.cancel()
            self.open.discard(ws)

    def call(self, coro):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(5)

    def restart(self):
        async def again():
            self.server.close()
            # websockets 10 on Python 3.12 does not close open connections in server.close(): do it here
            for ws in list(self.open):
                await ws.close(1001)
            await self._listen(self.port)
        self.call(again())


def wait_for(cond, timeout=8.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.01)


def test_gcs_client_only_listens_and_reconnects():
    gcs = FakeGcs()
    tel, img, status = [], [], []
    c = GcsClient(f"http://127.0.0.1:{gcs.port}/", "tello1", lambda t, m: tel.append((t, m)),
                  lambda t, b: img.append((t, b)), status.append, retry_s=0.05).start()
    try:
        wait_for(lambda: len(tel) > 5 and len(img) > 5)
        assert {m["drone"] for _, m in tel} == {"tello1"}
        assert tel[3][0] == 100.0 + tel[3][1]["state"]["h"]
        assert img[0] == (200.0, b"JPEG")
        gcs.restart()
        wait_for(lambda: sum("connected to" in s for s in status) >= 4)
        assert any("closed by the GCS" in s for s in status)
        tel.clear(), img.clear()
        wait_for(lambda: tel and img)
    finally:
        c.stop()
    assert not c._thread.is_alive()
    assert set(gcs.paths) == {"/ws", "/ws/video/tello1"}
    assert gcs.received == []                                  # not one message towards the GCS


def test_pick_drone_finds_the_gcs_id_of_drone_n():
    drones = {"drones": [{"id": "tello1"}, {"id": "sim1"}, {"id": "tello2"}]}
    assert pick_drone(drones, 1) == "tello1" and pick_drone(drones, 2) == "tello2"
    assert pick_drone({**drones, "sim": True}, 1) == "sim1"           # the GCS runs its simulator
    assert pick_drone({"drones": [{"id": "a"}, {"id": "b"}]}, 2) == "b"   # other names: the n-th drone
    assert pick_drone({"drones": [{"id": "a"}]}, 2) is None
    assert pick_drone({"drones": []}, 1) is None and pick_drone({}, 1) is None
