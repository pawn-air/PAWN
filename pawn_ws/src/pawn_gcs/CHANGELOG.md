# Changelog

## Unreleased
* New: Mission tab — drag & drop list of Tello SDK commands (takeoff, land, moves, turns, flip, speed, wait, any
  SDK text). Sent only when Run is pressed, one step after the drone's reply to the last, from the browser
  (a closed tab sends nothing more). Stick input, Takeoff / Hover / Land / Emergency, a console command,
  another drone selected, a lost link, a hidden tab or a refused step stops it; `rc` is not allowed in the list.
* New: rename a recording in Flight review. The session folder in `recordings/` is renamed on disk (files inside
  keep their names); refused while the session is still being written (open log, or its video being saved), for
  a name already taken, and for names that are not plain letters / digits / space / `. _ - ( ) +`.
* New: "☁ Cloud + Vision" in Flight review runs, for that recording, `pawn.sh --no-build cloud <session>` (dense
  point cloud, opened in Rerun) and the new `pawn.sh --no-build vision <session>` (the vision modules over
  `video.mp4`, shown in a window, written to `vision.mp4` in the session folder). Both are processes of their
  own, outside the GCS's virtualenv; their output goes to `cloud.log` / `vision.log` in the session folder and
  their state (running / done / failed) shows in Flight review. Refused while the session is still recorded;
  rename is refused while they run. Separate "☁ Cloud" and "▶ Vision" buttons, and a flight picker for the cloud
  (the session's flights with their video frames, from pawn_slam's Session; flights without video can't be
  picked). Each flight's cloud is a job of its own (`cloud_flight<n>.log`), so two can be open side by side.
* Flight review lists sessions newest first by their recorded start time instead of by folder name, so a
  renamed session keeps its place.
* `pawn.sh cloud` takes the last flight the video covers (was: the last flight, which failed with "no images"
  when the video had stopped before it); none → hand-carried fixed scale; a chosen flight without video is refused.
* New: the stick circles can be dragged with the mouse or touch (spring back on release, added to the keys).
* Fix: Ctrl+C did not stop the server while a browser tab was open and no video frames were arriving (drone
  off, link lost, `streamoff`): the video WebSocket never noticed the close, so the server waited forever and
  a second Ctrl+C killed it without closing the recording (no `end` in `meta.json`, tail of `udp.log` lost,
  and a video still recording would not have been finalised). The video socket now watches for the close.

## 3.1.0 — recordings usable as SLAM datasets
* `video.mp4` holds every decoded frame exactly once with its real time (variable frame rate); frames are no
  longer duplicated or skipped to fake a constant 30 fps.
* New `frames.csv` per video: frame index → decode time `t` (same clock as `telemetry.csv`) → decoder frame id.
* `meta.json` gets a `video` summary: frames, dropped frames, first/last frame time, encoder.
* Frames the writer has to drop are counted (shown in the "Video saved" event) instead of vanishing silently.
* New setting `recording.video_crf` (default 18, was a fixed 23) for less re-encoding loss.

## 3.0.0 — minimal GCS
* Stripped to video, keyboard control, raw telemetry and logs. The GCS never flies on its own.
* Removed: missions, map, vision plugins, autonomy, target localisation, RTH/backtracking, coverage, search patterns,
  collision guard, 3D dataset, reports, voice, gamepad/touch sticks, fleet sync, pre-flight takeoff blocking,
  battery/temperature/geofence/client-loss failsafes, odometry, HUD.
* Kept as empty tabs: Map, Mission, Vision, Autonomy (module slots, see docs/ARCHITECTURE.md).
* Safety = stick limit clamped on the GCS, dead-man, link-lost timeout.
* Telemetry shows only the fields the drone sends, one chart each, plus the raw packet stream.
* Unsolicited drone messages (late replies, `error Auto land`, …) are shown and logged.
* Telemetry CSV now carries the raw state string and the rc sent.
* Old settings.json / config.toml keys of removed features are ignored.

## 2.0.0 — search & rescue release
* **3D target localisation**: detection rays triangulated across viewpoints + known-size ranging, data association,
  1σ uncertainty, tentative → confirmed; operator click-to-mark on the video (`K`).
* **Backtracking**: rescue route per target along the flown trail; **RTH along breadcrumbs** (`Shift+H`),
  go-to-target; **smart RTH battery** with learned drain rate (`safety.smart_rth`).
* **Coverage heat map** + explored area; **IAMSAR search-pattern generator** (expanding square, parallel track,
  sector, orbit, scan grid); bookmarks (`M`); SAR summary panel.
* **Collision guard**: monocular time-to-contact (LK looming) plugin `collision_ttc` + automatic brake (`stop`).
* **3D twin dataset** in every flight log: keyframes + `transforms.json` (nerfstudio/3DGS) + COLMAP model.
* **Post-flight report** (HTML/PDF), session & dataset zip export.
* Voice call-outs (EN/TR), gamepad / RC-transmitter axis learning, PWA manifest.
* Simulator: textured walls (posters/panels) for feature tracking & SLAM; room shell drawn first.
* Standalone builds (PyInstaller) for Windows/macOS/Linux + release workflow; 43 tests.

## 1.0.0
* Live video + HUD, telemetry, missions, vision plugins, autonomy controllers, flight logs & review,
  multi-drone, safety failsafes, simulator, REST/WS API.
