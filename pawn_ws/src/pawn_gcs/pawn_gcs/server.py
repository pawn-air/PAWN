"""HTTP + WebSocket API (FastAPI). Interactive docs at /docs.

WebSockets
  /ws                 JSON: server pushes bus topics; client sends sticks / ping
  /ws/video/{drone}   binary: 12-byte header (uint32 frame_id, float64 unix_ms, LE) + JPEG
"""
from __future__ import annotations

import asyncio
import json
import struct
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from .app import VERSION, GcsApp
from .config import AppConfig
from .core.ros_feedback import validate_autonomy_action
from .core.tello import STATE_FIELDS

WEB = Path(__file__).resolve().parent / "web"


def create_app(cfg: AppConfig) -> FastAPI:
    gcs = GcsApp(cfg)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        await gcs.start()
        yield
        await gcs.stop()

    api = FastAPI(title="PAWN Ground Control", version=VERSION, lifespan=lifespan,
                  description="Ground control station API for DJI Tello (PAWN project).")
    api.state.gcs = gcs

    def node(drone: str):
        try:
            return gcs.node(drone)
        except KeyError:
            raise HTTPException(404, f"unknown drone {drone}")

    # ------------------------------------------------------------- status
    @api.get("/api/status")
    def status():
        return gcs.status()

    @api.get("/api/meta")
    def meta():
        return {"state_fields": {k: {"unit": u, "label": l} for k, (u, l) in STATE_FIELDS.items()},
                "version": VERSION}

    @api.get("/api/events")
    def events(limit: int = 500):
        return list(gcs.events)[-limit:]

    # ------------------------------------------------------------- drones
    @api.post("/api/drones/{drone}/connect")
    async def connect(drone: str):
        ok = await node(drone).connect()
        return {"ok": ok, "status": node(drone).status()}

    @api.post("/api/drones/{drone}/disconnect")
    async def disconnect(drone: str):
        await node(drone).disconnect()
        return {"ok": True}

    @api.post("/api/drones/{drone}/command")
    async def command(drone: str, body: dict = Body(...)):
        text = str(body.get("text", "")).strip()
        if not text:
            raise HTTPException(400, "empty command")
        r = await node(drone).cmd(text, source=body.get("source", "api"))
        return r.as_dict()

    @api.post("/api/drones/{drone}/emergency")
    async def emergency(drone: str):
        return (await node(drone).cmd("emergency")).as_dict()

    @api.post("/api/drones/{drone}/hover")
    async def hover(drone: str):
        node(drone).hover()
        return {"ok": True}

    @api.get("/api/drones/{drone}/frame.jpg")
    def frame(drone: str):
        n = node(drone)
        fr = n.video.store.latest()
        if fr is None:
            raise HTTPException(404, "no video")
        return Response(gcs.jpeg(n, fr), media_type="image/jpeg")

    @api.post("/api/drones/{drone}/snapshot")
    async def snapshot(drone: str):
        name = node(drone).recorder.snapshot()
        if not name:
            raise HTTPException(409, "no video frame")
        return {"file": name}

    @api.post("/api/drones/{drone}/record")
    async def record(drone: str, body: dict = Body(...)):
        r = node(drone).recorder
        what, on = body.get("what", "video"), bool(body.get("on", True))
        if what == "video":
            r.start_video() if on else r.stop_video()
        else:
            r.start_log() if on else r.stop_log()
        return r.status()

    # ------------------------------------------------------------- ros feedback
    @api.post("/api/drones/{drone}/vision/hud")
    async def post_vision_hud(drone: str, request: Request):
        node(drone)
        raw = await request.body()
        try:
            seq = gcs.ros_feedback.set_hud(drone, raw)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        gcs.bus.publish("vision_hud", {"drone": drone, "seq": seq, "t": time.time()})
        return {"ok": True, "seq": seq, "bytes": len(raw)}

    @api.get("/api/drones/{drone}/vision/hud.jpg")
    def get_vision_hud(drone: str):
        node(drone)
        hud = gcs.ros_feedback.get_hud(drone)
        if hud is None:
            raise HTTPException(404, "no vision hud")
        _seq, _ts, jpeg = hud
        return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @api.post("/api/drones/{drone}/ros/state")
    def post_ros_state(drone: str, body: dict = Body(...)):
        node(drone)
        merged = gcs.ros_feedback.update_state(drone, body)
        gcs.bus.publish("ros_state", {"drone": drone, **merged})
        return merged

    @api.get("/api/drones/{drone}/ros/state")
    def get_ros_state(drone: str):
        node(drone)
        return gcs.ros_feedback.get_state(drone)

    @api.post("/api/drones/{drone}/autonomy/result")
    def post_autonomy_result(drone: str, body: dict = Body(...)):
        node(drone)
        action = str(body.get("action", "")).strip()
        success = bool(body.get("success", False))
        message = str(body.get("message", "")).strip()
        try:
            entry = gcs.ros_feedback.record_autonomy_result(drone, action, success, message)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        gcs.bus.publish("autonomy_result", {"drone": drone, **entry})
        gcs.bus.publish("ros_state", {"drone": drone, **gcs.ros_feedback.get_state(drone)})
        level = "success" if entry["success"] else "warn"
        detail = entry["message"] or ("OK" if entry["success"] else "rejected")
        gcs.bus.event(f"Autonomy {entry['action']}: {detail}", level, drone=drone)
        return {"ok": True, **entry}

    @api.post("/api/drones/{drone}/autonomy/{action}")
    def post_autonomy_action(drone: str, action: str):
        node(drone)
        try:
            action = validate_autonomy_action(action)
        except ValueError as exc:
            raise HTTPException(400, str(exc))
        gcs.bus.publish("autonomy_request", {"drone": drone, "action": action, "t": time.time()})
        gcs.bus.event(f"Autonomy request: {action}", "info", drone=drone)
        return {"ok": True, "drone": drone, "action": action}

    # ------------------------------------------------------------- recordings
    def recorder_busy(p: Path) -> bool:   # still written by a recorder (open log, video being saved)
        return any(n.recorder and n.recorder.uses(p) for n in gcs.nodes.values())

    @api.get("/api/recordings")
    def recordings():
        out = gcs.sessions.list()
        for s in out:
            s["jobs"] = gcs.jobs.status(gcs.sessions.path(s["id"]))
        return out

    @api.get("/api/recordings/{sid}/flights")
    def recording_flights(sid: str):
        """Flights (motor-on spans) and how many video frames each has, as pawn.sh cloud sees them."""
        try:
            p = gcs.sessions.path(sid)
        except ValueError:
            raise HTTPException(400, "bad path")
        if not (p / "telemetry.csv").is_file():
            raise HTTPException(404, "no such session")
        try:
            return gcs.jobs.flights(p)
        except Exception as e:
            raise HTTPException(500, f"flight list failed: {e}")

    @api.post("/api/recordings/{sid}/process")
    def recording_process(sid: str, body: dict = Body(default={})):
        """Run ``pawn.sh cloud`` (point cloud in Rerun) and ``pawn.sh vision`` (vision.mp4, shown in a window)."""
        try:
            p = gcs.sessions.path(sid)
        except ValueError:
            raise HTTPException(400, "bad path")
        if not p.is_dir():
            raise HTTPException(404, "no such session")
        if not (p / "video.mp4").is_file():
            raise HTTPException(400, "this session has no video.mp4")
        if recorder_busy(p):
            raise HTTPException(409, "this session is still being recorded — stop the log / wait for the video to be saved")
        try:
            flight = body.get("flight")
            return {"ok": True, "jobs": gcs.jobs.start(p, tuple(body.get("what") or ("cloud", "vision")),
                                                       None if flight in (None, "", "auto") else flight)}
        except FileNotFoundError as e:
            raise HTTPException(500, str(e))
        except ValueError as e:
            raise HTTPException(400, str(e))

    @api.get("/api/recordings/{sid}/{file:path}")
    def recording_file(sid: str, file: str):
        try:
            p = gcs.sessions.path(sid, file)
        except ValueError:
            raise HTTPException(400, "bad path")
        if not p.is_file():
            raise HTTPException(404, "not found")
        return FileResponse(p)

    @api.post("/api/recordings/{sid}/rename")
    def recording_rename(sid: str, body: dict = Body(...)):
        busy = lambda p: recorder_busy(p) or gcs.jobs.uses(p)
        try:
            new = gcs.sessions.rename(sid, str(body.get("name", "")), busy)
        except ValueError as e:
            raise HTTPException(400, f"bad name: {e}")
        except FileNotFoundError:
            raise HTTPException(404, "no such session")
        except FileExistsError:
            raise HTTPException(409, "a session with that name already exists")
        except RuntimeError as e:
            raise HTTPException(409, str(e))
        except OSError as e:
            raise HTTPException(500, f"rename failed: {e}")
        if new != sid:
            gcs.bus.event(f"Recording renamed: {sid} → {new}", "info", src="recorder")
        return {"ok": True, "id": new}

    @api.delete("/api/recordings/{sid}")
    def recording_delete(sid: str):
        gcs.sessions.delete(sid)
        return {"ok": True}

    # ------------------------------------------------------------- settings
    @api.get("/api/settings")
    def settings_get():
        return gcs.settings.all()

    @api.post("/api/settings")
    async def settings_set(body: dict = Body(...)):
        s = gcs.settings.update(body)
        if "video" in body:
            for n in gcs.nodes.values():
                n.video.set_relay(gcs.settings.get("video.relay_udp", []))
        gcs.bus.event("Settings updated: " + json.dumps(body, separators=(",", ":")), "info")
        return s

    @api.post("/api/settings/reset")
    def settings_reset():
        return gcs.settings.reset()

    # ------------------------------------------------------------- websockets
    @api.websocket("/ws")
    async def ws_main(ws: WebSocket):
        await ws.accept()
        gcs.clients += 1
        q: asyncio.Queue = asyncio.Queue(maxsize=4000)

        def on_any(topic: str, data: dict):
            if topic == "command" and data.get("cmd", "").startswith("rc "):
                return
            try:
                q.put_nowait({"topic": topic, "data": data})
            except asyncio.QueueFull:
                pass

        unsub = gcs.bus.subscribe("*", on_any)
        await ws.send_text(json.dumps({"topic": "hello", "data": {**gcs.status(), "settings": gcs.settings.all(),
                                                                    "events": list(gcs.events)[-500:],
                                                                    "ros_state": gcs.ros_feedback.all_states()}}, default=str))

        async def sender():
            while True:
                msg = await q.get()
                batch = [msg]
                while not q.empty() and len(batch) < 100:
                    batch.append(q.get_nowait())
                await ws.send_text(json.dumps({"topic": "batch", "data": batch}, default=str))

        send_task = asyncio.ensure_future(sender())
        try:
            while True:
                msg = json.loads(await ws.receive_text())
                typ, drone = msg.get("type"), msg.get("drone")
                if typ == "sticks" and drone in gcs.nodes:
                    gcs.nodes[drone].set_pilot_sticks(*msg.get("v", [0, 0, 0, 0])[:4])
                elif typ == "ping":
                    await ws.send_text(json.dumps({"topic": "pong", "data": {"t": msg.get("t")}}))
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            send_task.cancel()
            unsub()
            gcs.clients -= 1

    @api.websocket("/ws/video/{drone}")
    async def ws_video(ws: WebSocket, drone: str):
        await ws.accept()
        if drone not in gcs.nodes:
            await ws.close(code=4404)
            return
        n = gcs.nodes[drone]
        last = 0

        async def until_closed():
            # the viewer never sends anything: receive() only returns when the socket closes. Without this the
            # loop below never notices a close while no frames arrive, and server shutdown waits for it forever
            while (await ws.receive())["type"] != "websocket.disconnect":
                pass

        closed = asyncio.create_task(until_closed())
        try:
            while not closed.done():
                fr = await asyncio.to_thread(n.video.store.wait_newer, last, 0.5)
                if fr is None:
                    continue
                min_dt = 1.0 / max(1, int(gcs.settings.get("video.max_fps", 30)))
                last = fr.id
                data = await asyncio.to_thread(gcs.jpeg, n, fr)
                await ws.send_bytes(struct.pack("<Id", fr.id, fr.t * 1000) + data)
                await asyncio.sleep(min_dt * 0.5)
        except (WebSocketDisconnect, RuntimeError, ConnectionError):
            pass
        finally:
            closed.cancel()

    # ------------------------------------------------------------- static UI
    # The JS/CSS are served under a per-start URL prefix, so a browser can never keep running
    # modules cached from an older version (ES-module imports ignore a normal reload in some browsers).
    ui = f"/ui-{int(time.time())}"

    @api.get("/")
    def index():
        html = (WEB / "index.html").read_text("utf-8")
        html = html.replace('href="/css/', f'href="{ui}/css/').replace('src="/js/', f'src="{ui}/js/')
        return HTMLResponse(html, headers={"Cache-Control": "no-cache"})

    api.mount(ui, StaticFiles(directory=WEB), name="ui")
    api.mount("/", StaticFiles(directory=WEB), name="web")

    @api.exception_handler(KeyError)
    async def keyerr(_, exc):
        return JSONResponse({"detail": f"not found: {exc}"}, status_code=404)

    return api
