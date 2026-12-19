# PAWN (PİYON) — Architecture, ROS 2 Contracts & Team Rules

This document defines the strict software boundaries, ROS 2 topic/message contracts, and Git workflow for the **PAWN** multi-drone Search & Rescue (SAR) and post-earthquake structural risk analysis system.

---

## 1. System Paradigm: "Ultra-Light Drone, Offboard Brain"
* **Onboard the Drones:** Only capture and stream **Video + Raw IMU** (with hardware timestamps) to the Ground Station. No heavy SLAM or ML runs onboard.
* **On the Ground Station:** Runs all ROS 2 nodes (`pawn_slam`, `pawn_orbslam3`, `pawn_vision`, `pawn_autopilot`, `pawn_gcs_bridge`) and aggregates everything into the **FastAPI + WebSocket Web Ground Control Station (`pawn_gcs`)**, connected via `pawn_gcs_bridge` (REST + `/ws`, with live `Vision`, `Autonomy`, and 2D `Map` tabs).

---

## 2. Workspace Ownership & Package Boundaries

All ROS 2 code lives inside `pawn_ws/src/`. **Do not put loose Python scripts in the repository root.**

---

## 3. Multi-Drone Namespace & TF Tree Rules

Every drone-specific node and topic **MUST** be namespaced as `/drone_<id>/...` (e.g., `/drone_1`, `/drone_2`). Never hardcode `/camera/image_raw` in your code.

### Coordinate Frames (`tf2` Standard: REP-103)
* All 3D coordinates use **Right-Handed FLU** ($X$ Forward, $Y$ Left, $Z$ Up) in **meters**.
* **TF Tree Hierarchy:**
  * `world` (Global merged SLAM map frame)
    * `└── drone_1/odom` $\rightarrow$ `drone_1/base_link` $\rightarrow$ `drone_1/camera_optical_frame`
    * `└── drone_2/odom` $\rightarrow$ `drone_2/base_link` $\rightarrow$ `drone_2/camera_optical_frame`

---

## 4. The Official ROS 2 Topic & Message Contract

Sub-teams must publish and subscribe **strictly** to these topics so the Web GCS (`pawn_gcs` via `pawn_gcs_bridge`) and Autopilot work without rewiring:

### A. Inputs (Drone Receiver $\rightarrow$ ROS 2)
* `/drone_<id>/camera/image_raw` (`sensor_msgs/msg/Image`) — Raw synced video stream.
* `/drone_<id>/imu/data_raw` (`sensor_msgs/msg/Imu`) — Raw synced IMU packets.

### B. ML Team Outputs (`pawn_vision` $\rightarrow$ SLAM Raycaster, Autopilot & Web GCS)
* `/drone_<id>/vision/detections_2d` (`pawn_interfaces/msg/Detection2D`)
  * Published whenever a **Human (`HUMAN`)**, **Fall Risk (`FALL_RISK`)**, **Wall Crack (`CRACK`)**, **Fire (`FIRE`)**, **Smoke (`SMOKE`)**, or **Hazard Sign (`HAZARD_SIGN`)** is detected.
  * Must copy the exact `header.stamp` from the input image so the SLAM team can look up the exact camera pose at that millisecond!
* `/drone_<id>/vision/hud_annotated` (`sensor_msgs/msg/Image`)
  * Composite image with bounding boxes / crack masks drawn for the `pawn_gcs` live `Vision` tab.
* `/drone_<id>/vision/risk_report` (`std_msgs/msg/String`)
  * Structured risk summary payload forwarded to `pawn_gcs` via `pawn_gcs_bridge`.
* `/drone_<id>/vision/active_inspection_goal` (`std_msgs/msg/String`)
  * Active perception inspection target published to trigger `pawn_autopilot` `INSPECTING` behavior.

### C. SLAM Team Outputs (`pawn_slam` / `pawn_orbslam3` $\rightarrow$ Autopilot & Web GCS 2D `Map` Tab)
* `/global_map/pointcloud` (`sensor_msgs/msg/PointCloud2`)
  * Voxel-downsampled 3D map in the `world` frame (published at 2–5 Hz for autopilot and GCS 2D `Map` rendering).
* `/drone_<id>/slam/pose` (`geometry_msgs/msg/PoseStamped`)
  * Real-time 6-DoF pose of the drone in the `world` frame (20–30 Hz).
* `/drone_<id>/slam/tracking_state` (`std_msgs/msg/String`)
  * ORB-SLAM3 publishes on transitions and once per second. `WAITING` means the camera has yet to deliver a frame or has been silent for at least two seconds. `INITIALIZING` means the initial map is being built. `TRACKING_OK` indicates successful tracking. `LOST` indicates tracking loss or a frame processing error.
* `/hazards/confirmed_3d` (`pawn_interfaces/msg/Hazard3D`)
  * Created by raycasting `Detection2D` pixels against the 3D SLAM map. Deduplicated so the same crack or human isn't spawned 100 times.

### D. Autopilot Outputs & Services (`pawn_autopilot` $\rightarrow$ `pawn_gcs_bridge` & Web GCS)
* `/drone_<id>/autopilot/cmd_vel` (`geometry_msgs/msg/Twist`) — Velocity commands forwarded by `pawn_gcs_bridge` to the drone/simulator.
* `/drone_<id>/autopilot/command` (`std_msgs/msg/String`) — Discrete flight commands (`takeoff`, `land`, `hover`) forwarded by `pawn_gcs_bridge`.
* `/drone_<id>/autopilot/state` (`std_msgs/msg/String`) — Active autopilot FSM state displayed in the `pawn_gcs` `Autonomy` tab.
* `/drone_<id>/autopilot/planned_path` (`nav_msgs/msg/Path`) — Planned spline rendered in the `pawn_gcs` 2D `Map` tab.
* `/autopilot/frontiers` (`visualization_msgs/msg/MarkerArray`) — Target frontier spheres and no-fly fall-risk cylinders.
* **Services (`std_srvs/srv/Trigger`):**
  * `/drone_<id>/autopilot/start_explore` (`std_srvs/srv/Trigger`) — Starts autonomous frontier exploration.
  * `/drone_<id>/autopilot/rth` (`std_srvs/srv/Trigger`) — Triggers autonomous Return-to-Home.
  * `/drone_<id>/autopilot/manual_override` (`std_srvs/srv/Trigger`) — Switches to manual operator override and zeroes `cmd_vel`.

---

## 5. Custom Message Definitions (`pawn_interfaces`)

### `Detection2D.msg`
```text
std_msgs/Header header          # MUST match the timestamp of the source video frame
uint8 drone_id                  # 1, 2, ...
string hazard_type              # Strictly: "HUMAN", "FALL_RISK", "CRACK", "FIRE", "SMOKE", or "HAZARD_SIGN"
float32 confidence              # 0.0 to 1.0
float32 severity_score          # 0.0 to 10.0 (used for crack angle/width & fall risk)
float32[4] bbox_xywh            # Normalized [x_center, y_center, w, h] (0.0 to 1.0)
float32[2] raycast_uv           # Normalized [u, v] target pixel to project onto 3D SLAM wall/floor
sensor_msgs/CompressedImage crop_thumbnail
```

### `Hazard3D.msg`
```text
std_msgs/Header header          # frame_id: "world"
uint32 hazard_id                # Unique deduplicated ID
uint8 drone_id                  # Drone that discovered it
string hazard_type              # Strictly: "HUMAN", "FALL_RISK", "CRACK", "FIRE", "SMOKE", or "HAZARD_SIGN"
float32 confidence              # 0.0 to 1.0
float32 severity_score          # 0.0 to 10.0
geometry_msgs/Point position    # 3D [X, Y, Z] coordinates in "world" frame
geometry_msgs/Vector3 normal    # Surface normal of the wall/floor at [X, Y, Z]
sensor_msgs/CompressedImage crop_thumbnail
```
