# `pawn_autopilot`

Autonomous frontier exploration, obstacle- & hazard-aware 3D A* path planning, and Return-to-Home (RTH) for PAWN UAVs (implements `FR-032` – `FR-041`).

## Architecture

* **Pure-Python core (runs & tests natively on macOS without ROS 2):**
  * `models.py` — REP-103 FLU types (`Vec3`, `Pose3D`, `Frontier`, `HazardZone`, `AutopilotMode`, `ControlCommand`)
  * `frontier_planner.py` — Utility-based frontier selection with hazard exclusion and visited/unreachable tracking
  * `path_planner.py` — 3D voxel A* with robot-radius obstacle inflation, hazard buffer zones, and line-of-sight smoothing
  * `controller.py` — Exploration/RTH state machine, waypoint follower, reactive obstacle repulsion, localization-loss hover, and manual override
* **Thin ROS 2 wrapper:** `autopilot_node.py` + `launch/autopilot.launch.py` (accepts `drone_id`, compatible with `pawn_bringup` and `compose.autopilot.yaml`).
  * Subscribes to `/hazards/confirmed_3d` (`pawn_interfaces/Hazard3D`) automatically when `pawn_interfaces` is installed, and degrades gracefully without it.

## Running tests on macOS (without ROS 2)

```bash
cd pawn_ws/src/pawn_autopilot
python3 -m unittest discover -s test -v
```

## Docker Compose (`docker-compose` branch)

```bash
PAWN_AUTOPILOT_SOURCE=./pawn_ws/src/pawn_autopilot \
PAWN_AUTOPILOT_LAUNCH=autopilot.launch.py \
./docker/up.sh --bridge --autopilot ...
```
