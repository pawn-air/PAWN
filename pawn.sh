#!/usr/bin/env bash
# One command: build the workspace, start the GCS, run SLAM + bridge + RViz.
#
#   ./pawn.sh                     real Tello (connect to TELLO-XXXX Wi-Fi first, then Connect in the GCS)
#   ./pawn.sh replay <session> [flight]
#                                 replay a recording, no GCS (name from pawn_ws/src/pawn_gcs/recordings or a path)
#   ./pawn.sh cloud [session] [flight]
#                                 dense coloured point cloud of a recording, opened in Rerun. Default: the newest
#                                 recording and its last flight the video covers; none (carried by hand): fixed scale
#                                 (PAWN_FIXED_SCALE, default 2 m per SLAM unit). Kept in ~/pawn_clouds/<name>/.
#   ./pawn.sh vision [session]    run the vision modules over a recording's video.mp4, shown in a window while it
#                                 runs (q stops early), written to <session>/vision.mp4. Default: the newest recording.
#
# Options (before the mode):  --no-build   skip colcon build
#                             --no-rviz    no RViz window
#                             --redo       cloud: compute again even if ~/pawn_clouds has it
# Anything of the form key:=value is passed to pawn_bringup, e.g.
#   ./pawn.sh enable_autopilot:=true
#   ./pawn.sh enable_vision:=false       (vision is on when python3 has torch + ultralytics, or the venv
#                                         PAWN_VISION_VENV (default ~/.venvs/pawn-vision) has them;
#                                         its weights are downloaded once and checksum-verified)
# Env: PAWN_GCS_PORT (default 8080), PAWN_GCS_ARGS (extra GCS args, e.g. "--no-browser"),
#      PAWN_VISION_VENV (a venv made with --system-site-packages holding torch + ultralytics).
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
REDO=0
while [[ "${1:-}" == --* ]]; do
  case "$1" in
    --no-build) BUILD=0 ;;
    --no-rviz) RVIZ=false ;;
    --redo) REDO=1 ;;
    -h|--help) sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) die "unknown option $1 (see ./pawn.sh --help)" ;;
  esac
  shift
done

MODE=real
SESSION=""
FLIGHT=""
case "${1:-}" in
  replay)
    MODE=replay; shift
    [[ -n "${1:-}" && "$1" != *:=* ]] || die "usage: ./pawn.sh replay <session> [flight]"
    SESSION="$1"; shift
    [[ "${1:-}" =~ ^[0-9]+$ ]] && { FLIGHT="$1"; shift; } ;;
  cloud)
    MODE=cloud; shift
    [[ -n "${1:-}" && ! "${1}" =~ ^[0-9]+$ ]] && { SESSION="${1%/}"; shift; }
    [[ "${1:-}" =~ ^[0-9]+$ ]] && { FLIGHT="$1"; shift; }
    [ $# -eq 0 ] || die "usage: ./pawn.sh cloud [session] [flight]" ;;
  vision)
    MODE=vision; shift
    [[ -n "${1:-}" ]] && { SESSION="${1%/}"; shift; }
    [ $# -eq 0 ] || die "usage: ./pawn.sh vision [session]" ;;
  ""|*:=*) ;;
  *) die "unknown mode '$1' (real | replay <session> [flight] | cloud [session] [flight] | vision [session])" ;;
esac
for a in "$@"; do [[ "$a" == *:=* ]] || die "unexpected argument '$a' (expected key:=value)"; done

# --- environment -----------------------------------------------------------
[ -f /opt/ros/jazzy/setup.bash ] || die "/opt/ros/jazzy/setup.bash not found"
set +u; source /opt/ros/jazzy/setup.bash
PAWN_DEPS="${PAWN_DEPS:-$HOME/pawn_deps}"
[ "$MODE" = vision ] || [ -x "$PAWN_DEPS/bin/pawn_orbslam3" ] || die "ORB-SLAM3 driver missing in $PAWN_DEPS. Build it once: $WS/src/pawn_slam/scripts/build_orbslam3.sh"
export PAWN_DEPS

# --- build -----------------------------------------------------------------
if [ "$BUILD" = 1 ]; then
  say "colcon build ..."
  (cd "$WS" && colcon build) || die "build failed"
fi
[ -f "$WS/install/setup.bash" ] || die "workspace not built (run without --no-build)"
source "$WS/install/setup.bash"

# --- session path ----------------------------------------------------------
if { [ "$MODE" = cloud ] || [ "$MODE" = vision ]; } && [ -z "$SESSION" ]; then
  # the newest recording with a video, by its start time in meta.json
  SESSION="$(python3 - "$RECORDINGS" <<'EOF'
import json, sys
from pathlib import Path
def start(d):
    try:
        return float(json.loads((d / "meta.json").read_text("utf-8"))["start"])
    except Exception:
        return d.stat().st_mtime
runs = [d for d in Path(sys.argv[1]).iterdir() if (d / "video.mp4").exists()]
print(max(runs, key=start) if runs else "")
EOF
)"
  [ -n "$SESSION" ] || die "no recording with a video in $RECORDINGS"
fi
if [ "$MODE" != real ]; then
  if [ -d "$SESSION" ]; then SESSION="$(cd "$SESSION" && pwd)"
  elif [ -d "$RECORDINGS/$SESSION" ]; then SESSION="$RECORDINGS/$SESSION"
  else die "session '$SESSION' not found. Available:\n$(ls "$RECORDINGS")"; fi
fi

# --- vision environment ----------------------------------------------------
# vision_env sets VISION=true when the ROS Python has torch + ultralytics and the weights are there; otherwise
# it says why not (the GCS HUD then waits forever). torch + ultralytics may live in a venv made with
# --system-site-packages (apt OpenCV and numpy 1.x stay): its site-packages go on ROS_PYTHONPATH, used only for
# the ROS launch and vision, so the GCS keeps its own packages.
VISION=false
VISION_WEIGHTS="$WS/src/pawn_vision/weights"
VISION_VENV="${PAWN_VISION_VENV:-$HOME/.venvs/pawn-vision}"
ROS_PYTHONPATH="$PYTHONPATH"
for site in "$VISION_VENV"/lib/python3*/site-packages; do
  [ -d "$site" ] && ROS_PYTHONPATH="$site${PYTHONPATH:+:$PYTHONPATH}"
done
vision_env() {
  if PYTHONPATH="$ROS_PYTHONPATH" python3 -c "import torch, ultralytics" >/dev/null 2>&1; then
    mkdir -p "$WS/log"
    if bash "$VISION_WEIGHTS/download_weights.sh" >"$WS/log/vision_weights.log" 2>&1; then
      VISION=true
      export PAWN_VISION_WEIGHTS="$VISION_WEIGHTS"
    else
      say "vision OFF: model weights could not be fetched, see $WS/log/vision_weights.log"
    fi
  else
    say "vision OFF: no torch/ultralytics in python3 or $VISION_VENV"
  fi
}

video_readable() {   # the session's video.mp4 can be decoded (not still being recorded)
  python3 - "$SESSION/video.mp4" <<'EOF' || die "$(basename "$SESSION"): video.mp4 cannot be read yet. Still recording? Stop REC in the GCS first."
import sys, cv2
c = cv2.VideoCapture(sys.argv[1])
sys.exit(0 if c.isOpened() and c.get(cv2.CAP_PROP_FRAME_COUNT) > 0 else 1)
EOF
}

# --- vision: a recording's video through the vision modules -----------------
if [ "$MODE" = vision ]; then
  video_readable
  vision_env
  [ "$VISION" = true ] || die "vision cannot run (see above)"
  OUT="$SESSION/vision.mp4"
  say "vision -> $OUT  (window: q stops early)"
  PYTHONPATH="$ROS_PYTHONPATH" exec python3 -m pawn_vision.sar_video_pipeline --source "$SESSION/video.mp4" --output "$OUT" --display
fi

# --- cloud: densify + Rerun ------------------------------------------------
if [ "$MODE" = cloud ]; then
  RERUN="${PAWN_RERUN:-$HOME/.venvs/pawn-viz/bin/rerun}"
  [ -x "$RERUN" ] || die "Rerun not found at $RERUN (set PAWN_RERUN)"
  VIZ_PY="${PAWN_VIZ_PYTHON:-$(dirname "$RERUN")/python}"   # the Python with the rerun-sdk
  NAME="$(basename "$SESSION")"
  video_readable
  # flights (motor-on spans) and those the video covers (>= 30 frames): the video may start after a flight or
  # stop before the next one, and a flight without frames has nothing to densify ("no images")
  read -r FLIGHTS VIDEO_FLIGHTS < <(python3 - "$SESSION" <<'EOF'
import sys
from pawn_slam.offline.session import Session
s = Session(sys.argv[1])
fl, ft = s.flights(), s.frame_t
with_video = [k for k, f in enumerate(fl, 1) if ((ft >= f.t_start) & (ft <= f.t_end)).sum() >= 30]
print(len(fl), ",".join(map(str, with_video)) or "-")
EOF
) || die "$NAME: cannot read the session"
  LAST_VIDEO="${VIDEO_FLIGHTS##*,}"
  if [ -n "$FLIGHT" ]; then
    [ "$FLIGHT" -ge 1 ] && [ "$FLIGHT" -le "$FLIGHTS" ] || die "$NAME has $FLIGHTS flight(s), not $FLIGHT"
    [[ ",$VIDEO_FLIGHTS," == *",$FLIGHT,"* ]] || die "$NAME flight $FLIGHT has no video (flights with video: $VIDEO_FLIGHTS)"
    DENSE_ARGS=(--flight "$FLIGHT"); OUT="$HOME/pawn_clouds/${NAME}_flight$FLIGHT"
  elif [ "$LAST_VIDEO" != "-" ]; then
    DENSE_ARGS=(--flight "$LAST_VIDEO"); OUT="$HOME/pawn_clouds/${NAME}_flight$LAST_VIDEO"
    [ "$FLIGHTS" -gt 1 ] && say "$NAME: $FLIGHTS flights, video in flight(s) $VIDEO_FLIGHTS: taking flight $LAST_VIDEO (./pawn.sh cloud $NAME <n> for another)"
  else
    SCALE="${PAWN_FIXED_SCALE:-2}"
    DENSE_ARGS=(--fixed-scale "$SCALE"); OUT="$HOME/pawn_clouds/${NAME}_hand"
    if [ "$FLIGHTS" -gt 0 ]; then
      say "$NAME: $FLIGHTS flight(s), none during the video (carried by hand?): fixed scale, 1 SLAM unit = $SCALE m"
    else
      say "$NAME: no flight in it (carried by hand?): fixed scale, 1 SLAM unit = $SCALE m"
    fi
  fi
  if [ "$REDO" = 1 ] || [ ! -f "$OUT/dense.ply" ] || [ ! -f "$OUT/path.tum" ] || [ "$SESSION/video.mp4" -nt "$OUT/dense.ply" ]; then
    say "densify -> $OUT  (a minute or two)"
    python3 -m pawn_slam.offline.densify "$SESSION" -o "$OUT" "${DENSE_ARGS[@]}" || die "densify failed"
  else
    say "already computed: $OUT/dense.ply  (--redo to compute again)"
  fi
  POINTS="$(grep -a -m1 '^element vertex' "$OUT/dense.ply" | awk '{print $3}')"
  [ "${POINTS:-0}" -gt 0 ] || die "$NAME: the cloud is empty: the camera hardly moved sideways or forward (turning on the spot gives no depth). See $OUT/dense.png"
  PORT="$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1])')"
  "$VIZ_PY" -m pawn_slam.offline.view_cloud "$OUT" || die "could not write $OUT/cloud.rrd"
  say "opening Rerun: $OUT/cloud.rrd  (red: camera path, green: start; close the window to finish)"
  exec "$RERUN" --port "$PORT" "$OUT/cloud.rrd"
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
[[ " $* " == *" enable_vision:=false "* ]] || vision_env
[ "$VISION" = true ] && say "vision ON (weights: $VISION_WEIGHTS)"

LAUNCH_ARGS=(rviz:="$RVIZ" enable_vision:="$VISION" gcs_url:="$GCS_URL")
if [ "$MODE" = replay ]; then
  LAUNCH_ARGS+=(session:="$SESSION")
  [ -n "$FLIGHT" ] && LAUNCH_ARGS+=(flight:="$FLIGHT")
fi
LAUNCH_ARGS+=("$@")   # user key:=value last, so they win

say "ros2 launch pawn_bringup bringup.launch.py ${LAUNCH_ARGS[*]}"
PYTHONPATH="$ROS_PYTHONPATH" ros2 launch pawn_bringup bringup.launch.py "${LAUNCH_ARGS[@]}" || true   # foreground: Ctrl+C reaches it directly
