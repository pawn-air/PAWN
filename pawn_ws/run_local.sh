#!/usr/bin/env bash
# Launch the integrated PAWN ROS 2 stack locally on ROS 2 Jazzy.
#
# Usage examples:
#   ./pawn_ws/run_local.sh
#   ./pawn_ws/run_local.sh drone_id:=1 gcs_url:=http://127.0.0.1:8080
#   ./pawn_ws/run_local.sh enable_autopilot:=true
#   ./pawn_ws/run_local.sh camera_source:=euroc dataset_path:=/path/to/MH01 rviz:=true

set -eo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "[ERROR] /opt/ros/jazzy/setup.bash not found." >&2
  exit 1
fi

if [ ! -f "${REPO_ROOT}/pawn_ws/install/setup.bash" ]; then
  echo "[ERROR] Workspace not built yet. Run colcon build inside pawn_ws first." >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/pawn_ws/install/setup.bash"

if [ -d "${REPO_ROOT}/.venv" ]; then
  export PATH="${REPO_ROOT}/.venv/bin:${PATH}"
  VENV_SITE="$(echo "${REPO_ROOT}"/.venv/lib/python*/site-packages)"
  export PYTHONPATH="${VENV_SITE}:${PYTHONPATH:-}"
fi

export ORB_SLAM3_DIR="${ORB_SLAM3_DIR:-$HOME/ORB_SLAM3}"

exec ros2 launch pawn_bringup bringup.launch.py "$@"
