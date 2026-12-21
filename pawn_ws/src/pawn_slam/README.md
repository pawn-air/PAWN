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
    merge.py         several runs (drones or flights) -> one metric map
    densify.py       dense coloured point cloud of a run
    export_bag.py    a tracking run as a ROS 2 bag (MCAP), aligned to the reference, for RViz2 / Rerun
  ros/               needs a sourced ROS 2 (the rest of the package does not)
    msgs.py          numpy / Pose <-> ROS messages (pose, path, TF, image, camera_info, point cloud)
    bag.py           write / read MCAP bags without a running ROS graph
  fusion/
    metric.py        places every SLAM map in the metric world (scale, tilt, height), video/telemetry time offset
  mapping/
    submaps.py       all maps of one drone in its world
    registration.py  where one drone's world is in another's, from places both saw
    global_map.py    the drones' maps joined into one
    cloud.py         voxel grid, isolated points, PLY files
    dense.py         plane sweep stereo: depth images from known poses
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
  nodes/             ROS 2 nodes: gcs_bridge, session_player, slam_node, global_map_node
  tools/
    calibrate_camera.py  checkerboard video (GCS recording) -> ROS camera_info YAML
config/
  tello1_camera_info.yaml  Tello 1 intrinsics (9x6 board, 25 mm squares, k3 fixed at 0)
  tello1_mount.yaml        Tello 1 camera tilt (11.6 deg down) and offset (37 mm forward), measured
rviz/
  offline_slam.rviz  RViz2 view of a live run or a `track --bag` replay
  two_drones.rviz    the global map with drone_1 and drone_2
launch/
  live_slam.launch.py  bridge or player + slam_node for each drone, global_map_node, RViz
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
tape flights the first forward leg came out 2.99 m and 2.96 m; it really was about 3.25 m and 3.13 m (see "Metric
trajectory"): the optical-flow velocity can be ~10 % off for seconds.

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

Gives `T_world_base` in metres with z up. Each SLAM map is placed in the world as a whole; its scale, level and height
are fitted to the velocity and the time-of-flight height, and the position is dead reckoned while SLAM has no pose.
Method and error model: top of `fusion/metric.py`. It is causal except for the video/telemetry time offset, which is
estimated from the whole run. Horizontal position drifts, like any odometry.

**Accuracy** (2026-12-19). Synthetic, RMS without alignment: 2.2 cm (forward_back) and 6.7 cm (square); telemetry alone
5.0 and 8.1 cm. The two real flights were checked against the tape measure on the floor: its end, 3.00 m from the
takeoff point, was triangulated in each map from the images. The scale is 1-3 % too small on the first flight and 7-8 %
too large on the second (the method before this one: -4 % and +12 %). The reference itself is good to about 3 %: the
takeoff point was not measured. The pilot flew past the tape end, so the first legs were about 3.25 m and 3.13 m, not
3 m; that telemetry alone says 2.99 m is a coincidence of two errors. In the first seconds of a map the scale can be
off by 10-15 %; it settles when the drone climbs or descends.

## Global map, several drones

```bash
python3 -m pawn_slam.offline.merge <session>#1 <other session>#1 -o /tmp/merged      # recordings; #N = flight N
python3 -m pawn_slam.offline.merge synthetic:forward_back synthetic:forward_back@0.5,1.2,-20 -o /tmp/merged
```

Every drone maps on its own, in its own world. Where one drone's keyframe shows something another one has mapped, the
two worlds are aligned (position, yaw, scale); takeoff places and times do not matter. A drone that shares no view with
the others is left out, not guessed. Drones facing opposite ways do not recognise the same place (ORB features). Method:
`mapping/registration.py`. Writes `merged.ply` (MeshLab, CloudCompare), `merged.png` and the trajectories.

Checked 2026-12-19: synthetic pair aligned within 1.6 cm and 0.1 deg of the truth. The two real flights, taken as two
drones: 224 of 224 matched keyframes agree within 3 cm, and the scale ratio agrees with the tape (0.87 in map units,
both ways). No flight with two drones in the air yet.

Live, `global_map_node` does the same and publishes:

| topic | type | |
|---|---|---|
| `/global_map/pointcloud` | PointCloud2, latched | x, y, z in `world` (m), `drone` = index of the drone; 5 cm voxels |
| `/global_map/status` | String (JSON), latched | points; per drone: placed or not, where, on how many matches |
| `/tf_static` | | `world` -> `<drone>/world` for every placed drone (only with several drones) |
| `/global_map/save` | std_srvs/Trigger | writes a PLY into `output` (default `~/pawn_maps`) |

The global frame is the world of the first drone in the list. TF cannot hold a scale, so a drone's axes can be a few
percent off against the cloud far from where it was matched.

## Dense map (offline, optional)

```bash
python3 -m pawn_slam.offline.densify ../pawn_gcs/recordings/<session> --flight 1 -o /tmp/dense
```

Plane sweep stereo on the SLAM poses (`mapping/dense.py`, no extra packages): a coloured cloud `dense.ply`, about half
a minute after tracking. On the real flights it gives depth for 12-13 % of the pixels: edges and textured surfaces.
Blank walls and the shiny floor stay empty, and the floor's reflections appear as points below z = 0. Against the SLAM
points the median depth error is 0.8 %, with 6 % outliers (> 10 %).

A recording carried by hand has no takeoff, so no velocity or height in the telemetry and no metric scale. With
`--fixed-scale M` densify skips the telemetry and takes the biggest SLAM map as it is, 1 map unit = M metres:

```bash
python3 -m pawn_slam.offline.densify ../pawn_gcs/recordings/<session> -o /tmp/dense --fixed-scale 2
```

ORB-SLAM3 starts a map with the median distance to the scene as 1 unit, so M is about how far the camera was from what it
saw at the start (2 in a room). The cloud is only as metric as that guess, and a guess several times off puts the scene
outside the 0.7-12 m the depth search covers. Walk sideways or forward with the camera: turning on the spot gives
almost no depth.

## Live SLAM

```bash
cd pawn_ws && colcon build --packages-select pawn_slam && source install/setup.bash
ros2 launch pawn_slam live_slam.launch.py                                   # GCS running (./start.sh), Connect pressed
ros2 launch pawn_slam live_slam.launch.py session:=<recording folder> flight:=1             # no drone needed
ros2 launch pawn_slam live_slam.launch.py drone_id:=1,2                     # two drones, one global map
ros2 launch pawn_slam live_slam.launch.py drone_id:=1,2 session:=<folder>,<folder> flight:=1,1
```

In the whole PAWN stack `pawn_bringup`'s `bringup.launch.py` starts this launch file (see `docs/LOCAL_INTEGRATION.md`).

Drone n runs under the ROS namespace `/drone_<n>`, as everywhere in PAWN. Its GCS id (tello1 ...) is separate:
`gcs_bridge` asks the GCS which drone is number n (`tello<n>`) unless
`gcs_drone:=` names it, and `slam_node` takes the calibration of the drone the telemetry names.

`gcs_bridge` listens to the GCS's WebSockets and republishes `/drone_1/camera/image_raw/compressed` and
`/drone_1/telemetry` (JSON, the state packet as received). It has no way to send anything to the GCS or the drone, and
the GCS is unchanged; it only reads `/api/status` once to find the drone. (`pawn_gcs_bridge`, the stack's other
bridge, is a different program: it also forwards the autopilot's commands.) `slam_node` runs ORB-SLAM3 and the
telemetry fusion and publishes the same topics as the bags below, in metres, plus `/drone_1/slam/status` (JSON: state, map, scale, and whether the position comes from SLAM or is
dead reckoned). Start it while the drone stands on the ground: `world` x is its heading at that moment. Its
`time_offset` parameter (telemetry minus image time, default 0.03 s, the mean of two flights) replaces the offline
estimate.

Checked 2026-12-19: image to pose ~90 ms (most of it waiting for the next telemetry packet), no images dropped, also with
both recordings played at once as two drones (the second was placed about 10 s after the start). Not flown
live yet.

Each drone uses `config/<GCS id>_camera_info.yaml` and `config/<GCS id>_mount.yaml`; without them `slam_node` warns and takes
tello1's, and distances can be wrong. A second Tello needs its own calibration.

SLAM can report a good track and be wrong. If the telemetry moved clearly over the last 2 s and SLAM did not follow,
`slam_node` warns and the position goes on with the telemetry until the map fits again. On the two recorded flights this
never triggered (at most 70 % of the limit).

ORB-SLAM3 is multi-threaded, so runs differ by a few cm.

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

| topic (`drone_1` by default, `--ns`) | type | |
|---|---|---|
| `/tf` | TFMessage | `world` -> `drone_1/base_link` (tracker) -> `drone_1/camera_optical_frame` (mount) |
| `/drone_1/slam/pose`, `/drone_1/slam/path` | PoseStamped, Path | tracker, aligned (path: current map) |
| `/drone_1/slam/map_points` | PointCloud2 | the current map's points, at each keyframe |
| `/drone_1/slam/debug_image` + `camera_info` | Image (bgr8) | keypoints and tracker state drawn, half size |
| `/drone_1/reference/pose`, `/drone_1/reference/path` | PoseStamped, Path | ground truth or telemetry track |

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
