# `pawn_gcs_bridge`

ROS 2 bridge connecting `pawn_gcs` (FastAPI REST + WebSocket Ground Control Station) to the PAWN ROS 2 graph.

## Topics (`/drone_<id>/...`)

| Direction | Topic | Type | Description |
| :--- | :--- | :--- | :--- |
| Pub | `camera/image_raw` | `sensor_msgs/Image` | Decoded `bgr8` frames from `/ws/video/{id}` with original frame timestamp |
| Pub | `imu/data_raw` | `sensor_msgs/Imu` | Orientation + acceleration converted to REP-103 FLU |
| Pub | `gcs/battery` | `std_msgs/Float32` | Drone battery percentage (`0..100`) |
| Pub | `gcs/state_json` | `std_msgs/String` | Full telemetry JSON payload |
| Sub | `autopilot/cmd_vel` | `geometry_msgs/Twist` | FLU velocity commands converted to Tello RC `[lr, fb, ud, yaw]` |
| Sub | `autopilot/command` | `std_msgs/String` | Discrete commands (`takeoff`, `land`, `hover`, `emergency`) |

## Running tests on macOS (without ROS 2)

```bash
cd pawn_ws/src/pawn_gcs_bridge
python3 -m unittest discover -s test -v
```

## Docker Compose (`docker-compose` branch)

```bash
PAWN_BRIDGE_SOURCE=./pawn_ws/src/pawn_gcs_bridge \
PAWN_BRIDGE_PACKAGE=pawn_gcs_bridge \
PAWN_BRIDGE_LAUNCH=gcs_bridge.launch.py \
./docker/up.sh --bridge ...
```
