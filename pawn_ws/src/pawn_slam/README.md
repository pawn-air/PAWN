# pawn_slam

Monocular SLAM for DJI Tello drones, run offboard on the ground station. Work in progress.

```
pawn_slam/
  common/            shared math used by the ROS nodes and offline tools
    transforms.py    SE(3) Pose, quaternions (x, y, z, w), rpy, base_link (FLU) <-> camera_optical_frame
    camera_model.py  pinhole + plumb_bob distortion, loads ROS camera_info YAML
    pose_buffer.py   time-stamped poses, interpolated lookup (no extrapolation)
    trajectory_io.py TUM trajectory files (t tx ty tz qx qy qz qw)
    metrics.py       relative pose error, local scale (drift)
    align.py         Umeyama Sim(3)/SE(3) alignment, absolute trajectory error
  offline/
    session.py       GCS recording reader: video frames in order with their times, telemetry with
                     interpolated lookup (yaw wrap-safe), flights from the motor clock
    telemetry_track.py  trajectory from telemetry alone (velocity integral + height): the SLAM baseline
    track.py         run a tracker on a recording / synthetic sequence, compare with a reference
    evaluate.py      every tracker on every sequence: comparison table (report.md, results.csv)
    fuse.py          tracker poses + telemetry -> metric, gravity-aligned trajectory
    export_bag.py    a tracking run as a ROS 2 bag (MCAP), aligned to the reference, for RViz2 / Rerun
  ros/               needs a sourced ROS 2 (the rest of the package does not)
    msgs.py          numpy / Pose <-> ROS messages (pose, path, TF, image, camera_info, point cloud)
    bag.py           write / read MCAP bags without a running ROS graph
  fusion/
    metric.py        causal EKF (position, ln scale) + gravity from the attitude, video/telemetry time offset
  tracking/
    base.py          Tracker interface: TrackState, TrackResult (T_map_cam, map_id, inliers), run, segments
    reference_vo.py  OpenCV keyframe VO (no bundle adjustment): pipeline test and sanity baseline
    orbslam3.py      ORB-SLAM3 monocular through the pawn_orbslam3 driver (separate program, pipe)
  synthetic/
    scene.py         textured box room ray-cast through the camera model + trajectories with ground truth
    telemetry.py     Tello-like telemetry for those trajectories (rounding, rate, noise, delay)
  live/              live system without ROS
    gcs_client.py    read-only listener on a running PAWN GCS (WebSocket), never sends anything
    pipeline.py      tracker + fusion, image by image
  nodes/             ROS 2 nodes: gcs_bridge, session_player, slam_node
  tools/
    calibrate_camera.py  checkerboard video (GCS recording) -> ROS camera_info YAML
config/
  tello1_camera_info.yaml  Tello 1 intrinsics (9x6 board, 25 mm squares, k3 fixed at 0)
  tello1_mount.yaml        Tello 1 camera tilt (11.6 deg down) and offset (37 mm forward), measured
rviz/
  offline_slam.rviz  RViz2 view of a live run or a `track --bag` replay
launch/
  live_slam.launch.py  bridge or player + slam_node + RViz
backends/orbslam3/   pawn_orbslam3 driver (C++, links ORB-SLAM3: GPLv3) + the ORB-SLAM3 patch it needs
scripts/
  build_orbslam3.sh  builds Pangolin 0.6, ORB-SLAM3 and the driver into ~/pawn_deps (no sudo)
test/                pytest (colcon test, or plain pytest on a machine without ROS)
```

Frames follow REP-103: `base_link` is FLU (x forward, y left, z up, meters), `camera_optical_frame` is
x right, y down, z forward. `Pose` named `T_a_b` maps points from frame b to frame a.

`tello_attitude_to_rot`: the Tello reports aircraft angles (roll + right side down, pitch + nose up,
yaw + clockwise from above), verified on Tello 1. `base_to_optical` takes the camera tilt/offset;
`mount_from_yaml("config/tello1_mount.yaml")` gives the measured one (tilt 11.6 deg down, 37 mm forward of the body centre).

## Camera calibration

Record a GCS session (motors off) while moving a printed 9x6-inner-corner, 25 mm checkerboard slowly
through the whole image at different distances and tilts, then:

```bash
cd pawn_ws/src/pawn_slam
python3 -m pawn_slam.tools.calibrate_camera ../pawn_gcs/recordings/<session> -o config/tello1_camera_info.yaml --name tello1
# after colcon build: ros2 run pawn_slam calibrate_camera ...
```

It prints the reprojection RMS (should be well under 1 px) and a 3x3 coverage grid (every cell should be 1).
k3 is fixed at 0 by default (`--free-k3` to estimate it).

## Recordings

```bash
python3 -m pawn_slam.offline.session ../pawn_gcs/recordings/<session> ...   # or: ros2 run pawn_slam session_info
```

prints the telemetry/video span, lost frames, each flight and how much of it the video covers.

```python
from pawn_slam.offline.session import Session
s = Session("../pawn_gcs/recordings/3_meter_back_and_forthv2")
f = s.flights()[0]
for frame, tel in s.frames_with_telemetry(t_start=f.t_start, t_end=f.t_end):
    ...   # frame.image (BGR), frame.t (unix s), tel["h"] (cm), tel["yaw"] (deg) ...
```

## Telemetry track

```bash
python3 -m pawn_slam.offline.telemetry_track ../pawn_gcs/recordings/<session> --flight 1 -o track.tum --plot track.png
```

The Tello's `vgx`/`vgy`/`vgz` are **not** body-frame: x points along the heading where the Tello's yaw reads 0,
y to its right, z down, in dm/s (checked against the sticks sent and the height rate). The track integrates them
in a gravity-aligned FLU frame whose x is the heading at the start, with z from the height `h`. On the two
3 m tape flights the first forward leg came out 2.99 m and 2.96 m.

## Tracking

```bash
python3 -m pawn_slam.offline.track synthetic:forward_back -o /tmp/vo_syn
python3 -m pawn_slam.offline.track ../pawn_gcs/recordings/<session> --flight 1 -o /tmp/vo_real
```

writes `map<k>.tum` (camera poses in each map's own frame and scale), `track.png` (each map Sim(3)-aligned to
the reference: ground truth for synthetic, the telemetry track for recordings) and `frame.jpg` (tracked
keypoints). The reference VO tracks the synthetic room to ~0.2 % of the path; on real flights it follows the
motion, but its scale drifts (no bundle adjustment): ORB-SLAM3 is the production tracker.

## ORB-SLAM3 backend

```bash
pawn_ws/src/pawn_slam/scripts/build_orbslam3.sh          # once, ~15 min, into ~/pawn_deps ($PAWN_DEPS)
python3 -m pawn_slam.offline.track ../pawn_gcs/recordings/<session> --flight 1 -o /tmp/orb --tracker orbslam3
```

ORB-SLAM3 (Campos et al., T-RO 2021; UZ-SLAMLab, commit 4452a3c) runs monocular in its own process: the
`pawn_orbslam3` driver reads frames on stdin and answers with the pose, state, map id and tracked keypoints
(protocol at the top of `backends/orbslam3/pawn_orbslam3.cc`). At the end it writes the final poses (after
bundle adjustment and loop closing) of every map, which replace the online ones. Frames are fed at their
recorded rate by default, because ORB-SLAM3 maps in a separate thread; `--fast` feeds them at full speed. The
ORB-SLAM3 console output is in `<output>/orbslam3/orbslam3.log`, next to the generated `settings.yaml`.

The build is pinned to Pangolin v0.6 (GLEW; Pangolin >= 0.7 needs libepoxy and C++17) and keeps JOBS=3: one
ORB-SLAM3 file needs ~2 GB of RAM to compile. Everything in `backends/orbslam3/` is GPLv3 (it links
ORB-SLAM3; see the LICENSE there); the rest of pawn_slam only runs the driver as a separate program.

## Comparing trackers

```bash
python3 -m pawn_slam.offline.evaluate -o /tmp/eval       # both trackers, synthetic + every filmed flight, ~5 min
```

writes `report.md` and `results.csv` (tracked %, time to initialise, maps, ATE, RPE over 1 s, local scale, ms per
image). 2026-12-19, reference VO / ORB-SLAM3, ATE in % of the path:

| sequence | reference | ORB-SLAM3 | compared with |
|---|---|---|---|
| synthetic forward_back | 0.22 | 0.04 | ground truth |
| synthetic square | 0.23 (3 maps) | 0.15 (3 maps) | ground truth |
| 3_meter_back_and_forth flight 1 | 2.47 (2 maps) | 2.43 | telemetry (rough) |
| 3_meter_back_and_forthv2 flight 1 | 4.03 | 1.73 | telemetry (rough) |

Both lose the map when the drone turns in place: a single camera gets no parallax from a pure rotation.

## Metric trajectory (SLAM + telemetry)

```bash
python3 -m pawn_slam.offline.fuse ../pawn_gcs/recordings/<session> --flight 1 -o /tmp/fused
python3 -m pawn_slam.offline.fuse synthetic:square -o /tmp/fused         # against exact ground truth
```

Gives `T_world_base` in metres with z up: gravity from the attitude, scale from velocity and height, dead reckoning
on the telemetry while SLAM has no pose. Method and noise model: top of `fusion/metric.py`. It is causal except for
the video/telemetry time offset, which is estimated from the whole run. Horizontal position drifts, like any
odometry. Results with ORB-SLAM3's online poses: synthetic 2.8 cm (forward_back) and 7.1 cm (square) RMS without
alignment, telemetry alone 5.0 and 8.1 cm; the tape-measured 3 m legs come out as 2.99 m and 2.86 m, telemetry
alone 2.99 and 2.96 m.

## Live SLAM

```bash
cd pawn_ws && colcon build --packages-select pawn_slam && source install/setup.bash
ros2 launch pawn_slam live_slam.launch.py                                   # GCS running (./start.sh), Connect pressed
ros2 launch pawn_slam live_slam.launch.py session:=<recording folder> flight:=1             # no drone needed
ros2 launch pawn_slam live_slam.launch.py drone:=sim1                       # GCS started with ./start.sh --sim
```

`gcs_bridge` listens to the GCS's WebSockets and republishes `/tello1/camera/image_raw/compressed` and
`/tello1/telemetry` (JSON, the state packet as received). It has no way to send anything to the GCS or the drone, and
the GCS is unchanged. `slam_node` runs ORB-SLAM3 and the telemetry fusion and publishes the same topics as the bags
below, in metres, plus `/tello1/slam/status` (JSON: state, map, scale, and whether the position comes from SLAM or is
dead reckoned). Start it while the drone stands on the ground: `world` x is its heading at that moment. Its
`time_offset` parameter (telemetry minus image time, default 0.03 s, the mean of two flights) replaces the offline
estimate.

Checked 2026-12-19: the GCS simulator's `forward 200` measured 2.02 m; the recorded 3 m leg of
3_meter_back_and_forthv2 2.99-3.00 m; image to pose ~90 ms (most of it waiting for the next telemetry packet).
Not flown live yet. ORB-SLAM3 is multi-threaded, so runs differ by a few cm.

## Viewing a run (RViz2, Rerun)

`--bag` also writes `<output>/bag/`, a ROS 2 bag (MCAP, zstd) of the run in the reference's `world` frame, each
map Sim(3)-aligned to the reference first (needs a sourced ROS 2):

```bash
source /opt/ros/jazzy/setup.bash
python3 -m pawn_slam.offline.track ../pawn_gcs/recordings/<session> --flight 1 -o /tmp/vo_real --bag

ros2 bag play /tmp/vo_real/bag --loop             # terminal 1
rviz2 -d rviz/offline_slam.rviz                   # terminal 2 (installed: share/pawn_slam/rviz/)

~/.venvs/pawn-viz/bin/rerun /tmp/vo_real/bag/*.mcap   # or Rerun (pip venv), no ROS needed to view
```

| topic (`tello1` = the session's drone id, `--ns`) | type | |
|---|---|---|
| `/tf` | TFMessage | `world` -> `tello1/base_link` (tracker) -> `tello1/camera_optical_frame` (mount) |
| `/tello1/slam/pose`, `/tello1/slam/path` | PoseStamped, Path | tracker, aligned (path: current map) |
| `/tello1/slam/map_points` | PointCloud2 | the current map's points, at each keyframe |
| `/tello1/slam/debug_image` + `camera_info` | Image (bgr8) | keypoints and tracker state drawn, half size |
| `/tello1/reference/pose`, `/tello1/reference/path` | PoseStamped, Path | ground truth or telemetry track |

RViz shows blue = reference, orange = tracker. Raw images make ~5 MB per second of flight; `--bag-jpeg` writes
JPEG (`debug_image/compressed`, ~10x smaller), which Rerun reads directly and RViz only with
`ros-jazzy-compressed-image-transport` installed. Rerun has no `nav_msgs/Path` support: it shows the poses, map
points and camera image, not the path lines.

## Tests

Without ROS (Mac or Linux):

```bash
pip install numpy pyyaml pytest opencv-python   # opencv only for the cross-check test
cd pawn_ws/src/pawn_slam && python -m pytest
```

With ROS 2:

```bash
cd pawn_ws
colcon build --packages-select pawn_slam
colcon test --packages-select pawn_slam && colcon test-result --verbose
```
