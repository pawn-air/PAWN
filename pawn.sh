#!/usr/bin/env bash
# One command: build the workspace, start the GCS, run SLAM + bridge + RViz.
#
#   ./pawn.sh                     real Tello (connect to TELLO-XXXX Wi-Fi first, then Connect in the GCS)
#   ./pawn.sh sim [N]             GCS simulator with N drones (default 1); ROS stack follows drone_id (default 1)
#   ./pawn.sh replay <session> [flight]
#                                 replay a recording, no GCS (name from pawn_ws/src/pawn_gcs/recordings or a path)
#
# Options (before the mode):  --no-build   skip colcon build
#                             --no-rviz    no RViz window
# Anything of the form key:=value is passed to pawn_bringup, e.g.
#   ./pawn.sh sim enable_autopilot:=true
#   ./pawn.sh enable_vision:=true        (vision needs torch; off by default)
# Env: PAWN_GCS_PORT (default 8080), PAWN_GCS_ARGS (extra GCS args, e.g. "--no-browser").
# Ctrl+C stops everything this script started.

set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$ROOT/pawn_ws"
GCS_DIR="$WS/src/pawn_gcs"
RECORDINGS="$GCS_DIR/recordings"
GCS_PORT="${PAWN_GCS_PORT:-8080}"
GCS_URL="http://127.0.0.1:$GCS_PORT"

say() { echo -e "\033[1;36m[pawn]\033[0m $*"; }
die() { echo -e "\033[1;31m[pawn]\033[0m $*" >&2; exit 1; }

BUILD=1
RVIZ=true
while [[ "${1:-}" == --* ]]; do
  case "$1" in
    --no-build) BUILD=0 ;;
    --no-rviz) RVIZ=false ;;
    -h|--help) sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) die "unknown option $1 (see ./pawn.sh --help)" ;;
  esac
  shift
done

MODE=real
SIM_N=1
SESSION=""
FLIGHT=""
case "${1:-}" in
  sim)
    MODE=sim; shift
    [[ "${1:-}" =~ ^[0-9]+$ ]] && { SIM_N="$1"; shift; } ;;
  replay)
    MODE=replay; shift
    [[ -n "${1:-}" && "$1" != *:=* ]] || die "usage: ./pawn.sh replay <session> [flight]"
    SESSION="$1"; shift
    [[ "${1:-}" =~ ^[0-9]+$ ]] && { FLIGHT="$1"; shift; } ;;
  ""|*:=*) ;;
  *) die "unknown mode '$1' (real | sim [N] | replay <session> [flight])" ;;
esac
for a in "$@"; do [[ "$a" == *:=* ]] || die "unexpected argument '$a' (expected key:=value)"; done

# --- environment -----------------------------------------------------------
[ -f /opt/ros/jazzy/setup.bash ] || die "/opt/ros/jazzy/setup.bash not found"
set +u; source /opt/ros/jazzy/setup.bash
PAWN_DEPS="${PAWN_DEPS:-$HOME/pawn_deps}"
[ -x "$PAWN_DEPS/bin/pawn_orbslam3" ] || die "ORB-SLAM3 driver missing in $PAWN_DEPS. Build it once: $WS/src/pawn_slam/scripts/build_orbslam3.sh"
export PAWN_DEPS

# --- build -----------------------------------------------------------------
if [ "$BUILD" = 1 ]; then
  say "colcon build ..."
  (cd "$WS" && colcon build) || die "build failed"
fi
[ -f "$WS/install/setup.bash" ] || die "workspace not built (run without --no-build)"
source "$WS/install/setup.bash"

# --- session path ----------------------------------------------------------
if [ "$MODE" = replay ]; then
  if [ -d "$SESSION" ]; then SESSION="$(cd "$SESSION" && pwd)"
  elif [ -d "$RECORDINGS/$SESSION" ]; then SESSION="$RECORDINGS/$SESSION"
  else die "session '$SESSION' not found. Available:\n$(ls "$RECORDINGS")"; fi
fi

# --- cleanup on exit -------------------------------------------------------
GCS_PID=""
cleanup() {
  trap - EXIT INT TERM
  say "stopping ..."
  [ -n "$GCS_PID" ] && kill -TERM "$GCS_PID" 2>/dev/null && wait "$GCS_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# --- GCS -------------------------------------------------------------------
gcs_up() { curl -fs -m 1 "$GCS_URL/api/status" >/dev/null 2>&1; }
if [ "$MODE" != replay ]; then
  if gcs_up; then
    say "GCS already running at $GCS_URL, using it"
  else
    GCS_ARGS=(--port "$GCS_PORT")
    [ "$MODE" = sim ] && GCS_ARGS+=(--sim "$SIM_N")
    read -r -a EXTRA <<<"${PAWN_GCS_ARGS:-}"; GCS_ARGS+=("${EXTRA[@]}")
    say "starting GCS ${GCS_ARGS[*]}  (log: $WS/log/gcs.log)"
    mkdir -p "$WS/log"
    "$GCS_DIR/start.sh" "${GCS_ARGS[@]}" >"$WS/log/gcs.log" 2>&1 &
    GCS_PID=$!
    for _ in $(seq 60); do gcs_up && break; kill -0 "$GCS_PID" 2>/dev/null || die "GCS exited, see $WS/log/gcs.log"; sleep 0.5; done
    gcs_up || die "GCS did not answer on $GCS_URL, see $WS/log/gcs.log"
  fi
  say "GCS: $GCS_URL"
fi

# --- ROS stack -------------------------------------------------------------
LAUNCH_ARGS=(rviz:="$RVIZ" enable_vision:=false gcs_url:="$GCS_URL")
if [ "$MODE" = replay ]; then
  LAUNCH_ARGS+=(session:="$SESSION")
  [ -n "$FLIGHT" ] && LAUNCH_ARGS+=(flight:="$FLIGHT")
fi
LAUNCH_ARGS+=("$@")   # user key:=value last, so they win

say "ros2 launch pawn_bringup bringup.launch.py ${LAUNCH_ARGS[*]}"
ros2 launch pawn_bringup bringup.launch.py "${LAUNCH_ARGS[@]}" || true   # foreground: Ctrl+C reaches it directly
